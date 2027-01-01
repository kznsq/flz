# FLZ: how it codes each kind of data, and its file format

This document describes the coding modes of FLZ, the models and transforms it
applies to each kind of data, the layout of its archives and the exact layout
of a `.flz` file. The [README](README.md) has an overview, measurements against
other compressors and the usage; its section
[How the modes work](README.md#how-the-modes-work) explains the ideas this
document builds on (matches and literals, Huffman codes, context models and
range coding) from the start.

## Modes and models

With `-1` (the FLZ 1.0 format, which the library writes when no coding is asked
for), FLZ trades speed for density: it parses the input three times with
different field widths ("contexts"), picks the cheapest context for each
stretch of input, and codes literal bytes through a frequency-sorted alphabet
in ranges of similar values. With `-x` it parses once instead and codes every
symbol (flags, literal bytes, match offsets and lengths) through adaptive
context models and a range coder: the output is 10–25% smaller, and
decompression runs at a few megabytes per second instead of hundreds. With `-y`
it codes whole bytes through Huffman tables chosen by their context, and each
match together with the number of literals before it as one Huffman-coded
command, found by a price-based optimal parse; in tables of records it codes
literals as their differences from the bytes the most recent match distance
points at. The output is 10–50% smaller than classic FLZ and, over a mix of
text, source code and executables, slightly smaller than `xz -9e`, while
decompression stays at well over a hundred megabytes per second; compression
takes about a quarter longer than classic FLZ. With no option or `-z` (the
library's `token_cells`) it codes text without looking for matching bytes at
all: the text is cut into tokens (words and the runs of other characters
between them), and each token is picked from a table of the tokens that
followed the same tokens before, or the same words with the separators between
them skipped; the state of the coder names a cell of the table, and the token
in that cell is the output. A token the tables miss is found among the tokens
used lately or by its rank among all tokens, or is spelled, and a run of tokens
that stood earlier in the same order is copied as one repeat. On text of a
megabyte or more the output is 9–14% smaller than with `-y` (a third smaller on
a system log) and from 3.5% smaller than `-x` to 3.6% larger. Decompression is
far slower than with `-y` and faster than with `-x`: 2.5 times as fast on
prose, 1.2 to 1.8 times on source code, manual pages and HTML. Compression
usually takes a third to a sixth of the time of `-y`. Level 4 uses more
contexts: about 1% smaller, a quarter slower to decompress. Input that is not
text, or is shorter than 256 KiB, is coded as with `-y`. XML documents are
coded both ways at once, on two threads, and the smaller kept: byte codes,
which take them through the XML transform below, win on documents rich in
attributes (24% smaller on a theme file), token cells on documents of text and
numbers (21% smaller on a scripting dictionary). So are PDF documents whose
pages are plain text, and files that are text only in part. Level 4 does the
same for all text of 4 KiB or more.

At level 4 the context models also code text of 16 KiB to 1 GiB (from 512 bytes
with the primer, below) as words with classes the encoder chooses (kind 23,
below), and the smaller output is kept, the word code only when it is a
fiftieth smaller at least, as it unpacks about four times as slowly: up to 128
MiB on a thread of their own, beside the context models; larger texts after
them, so that the two never hold their memory at once. The encoder reads the
whole text first and sorts its words into 128 to 512 classes, the more the more
words come 64 times or more (always 512 above 128 MiB), by how they are used
(exchange clustering on neighbouring words), so that a word
is predicted through its class; a word is coded as the path to its class along
a tree of the classes, its place in the class, and its spelling the first time
only. A small network that learns as it codes (version 3 of the word code)
votes on each decision of the path and the place, from sixteen classes and
tokens before the word; from version 4 the coder also follows the structure of
the text (open tags of markup, open brackets, strings and comments, columns of
tables) for six more contexts and three more inputs of the network. From
version 6 the coder recalls the last 256 words: each is kept with the network's
hidden values before it as a key, and before a word every key is weighed
against the hidden values now, by how alike they are and, less, by how recent
the word is (attention, with whole numbers); on every decision of the path and
the place, the remembered words that agree with the decisions so far give two
more inputs to the mixing, one counting them alike and one by their weights. On
eleven text files of 0.1 to 41 MB this makes the word code 0.56% smaller (0.2%
on prose, 0.9% on source code) in about 28% more time to pack and to unpack;
with `-smax` the separators recall theirs too, 0.08% smaller again in about a
third more time.

Codes from version 6 on may also have the renamed repeat (flag 64). The match
follows an earlier copy only while every token is the same, and text often
repeats a piece with some names swapped throughout: the same loop over `j` in
place of `i`, a table row, a log line or a record with other values. The
renamed repeat stays aligned with such a copy through a word that differs,
keeps the pair (old word, new word), at most 16, one to one, and from then on
guesses the token that stood there before, renamed. It finds a copy by the last
eight tokens as they are or, failing that, by their skeleton, in which the
separators are themselves and each word is the place where it first stands
among the eight, the same for two copies under one renaming (parameterized
matching, B. S. Baker, 1993). It drops the copy at a separator that differs, or
once new pairs come faster than agreeing tokens pay for them (a new pair costs
two, an agreeing token pays back one, more than four is too many). Its guess is
one more vote on every decision of the path and the place, trusted by a table
of how often it was right, by the length of the copy, whether it has pairs and
whether the match agrees. On the eleven text files the word code gets 0.51%
smaller for about 5% more time: logs and C headers 2%, chemical records, XML,
source code and web pages 1% to 1.4%, man pages 0.8%, prose 0.03% to 0.4%.
Through the whole program, on ten of these files and Silesia's samba, `-x -m4`
packs 0.83% smaller (samba 1.4%), and `-smax`, where the coder beside the bytes
already knows much of it, 0.26% (logs 1.0%, C headers 0.7%, source code 0.5%,
XML and web pages 0.4%, prose under 0.1%).

Text of 512 bytes to 8 MiB is coded as words after a primer too (version 12),
and the smaller of the two is kept: both ends first code the same built-in text
of 100 KB, to nowhere, and start on the real text with the words, their classes,
the tables, the network and the recall that this leaves. A short text then does
not pay for learning what a language, a source file or a page of markup looks
like, nor for its class tree. The word code of 28 text files of 2 to 130 KB from
a Mac's system folders (program source, scripts, manuals, web pages), which took
no part in making the primer, is 29% smaller with it on average, 99,919 bytes in
all against 126,197; that of ten manuals of 7 to 275 KB 22%; that of 14 pieces
of 60 to 100 KB of books, laws, reports, speeches and program source 10%; and
that of a novel 11% at 50 KB, 3% at 250 KB and 0.7% at 1 MB. An archive has one
such text, or two when it holds PDF documents, however many files it packs, so
the primer's time (0.13 to 0.17 s) is spent once or twice. Its size is a choice
between the two: in a trial primers of 53, 101, 200 and 397 KB saved 10.1%,
11.8%, 13.1% and 14.9%, and the time grows as the size.

After the primer the coders ask a list of 71,950 English words too
([src/word_list.hpp](src/word_list.hpp)). A word costs most when it comes for
the first time and is spelled (20 to 30 bits in prose), and the primer has few
of the words that a text will bring. The list is a tree of letters; a word that
has come, in the primer or in the text, is struck off it, and what is left below
the letters so far gives the chances of the next letter or of the end. Two votes
from them join the mixing of the spelling, and with `-smax` that of the coder of
bytes, which asks at every word, as it does not know which are new. The word
code gets smaller by, with `-x -m4` / beside the coder of bytes: a piece of a
novel of 50 KB 10.4 / 9.8%, 250 KB 7.4 / 6.8%, 1 MB 4.3 / 4.1%; of essays 9.0 /
8.1%, 6.4 / 5.9%, 4.4 / 4.2%; the 14 pieces above 6.5 / 6.1% on average, the ten
manuals 3.3 / 3.1%, the 28 system files 2.0 / 2.1%. The list is counted from 1.5
GB of text in the public domain: books, reports, laws and court opinions of the
United States, speeches, texts on health, technical texts and program source.
Five kinds of text weigh the same in it, however long they are, and a word is
taken only when texts of two sources or more have it, in four places or more, so
that the names and terms of one long work stay out. It takes 101 KB in the
program, 45 to 60 ms to unpack, once, and 4 to 5 MB of memory. Both together
still pay on texts of some megabytes: the word code of a novel of 2.5 MB is 2.6
/ 2.2% smaller than without them, that of HTML help of 5.6 MB 1.2 / 1.3%, and
that of a Polish text of 1 MB 0.8 / 0.5% larger (the smaller code is kept). In
longer texts new words are a smaller part (0.2 to 0.3% on a novel of 10 MB), and
coding both ways takes the memory of both: there neither is used. `-smax` codes
texts of over 2 MiB first the one way, then the other, for the same reason, in
up to twice the time. What does not pay: the order of word classes in general
English beside the list (0.06 to 0.17% more), and finer steps of how common a
word is than the four there are (none at all cost 0.2 to 0.7%).

With `-smax`, and `-sN` where the time reaches, the word code beside its coder
of bytes (versions 8 and 13, below) has a third coder too (version 10): a frozen
table of how often words follow one word and two words in English, counted once
from 1,012 MB of books in the public domain (fiction, essays, science, reference
works, periodicals, books for children, drama and verse), with the list of words
asked also without the primer. Most of the bits of the word code go to words
that the text has not yet had after the words before them; the table foretells
them from what the language is like. It holds 200,000 items (words in small
letters and the runs of marks between them), the words that follow 43,189 items
and 333,728 pairs of items, 2.6 million followers in all, with their counts in a
few levels: 2,530,397 bytes in the program, about a byte for each follower. For
a word the table gives the chance of each word after the two items before, by
three ways (from the list after both, from the list after the one before, by the
word's own count) that are mixed by bits back, then its case and, the first
time, its class; whether the table or FLZ's own two coders have a word is chosen
by bits back as well, with a prior learned by context. FLZ's own coders learn
every token as without the table, so the encoder writes the code without the
table in the same pass and keeps the smaller; without the primer that pass also
asks the list, which version 8 does not, so the code of version 8 is made apart
there unless the table's code is the smallest by 1/256 or more. Under a limit on
the memory the table's own memory may lower the scale of that pass; its code
without the table is then not the one of version 8 or 13, which is made apart at
its own scale. Under a limit on the time the table takes time that the inputs
after it would use: it is tried only for an input coded whole whose spare time
goes to nothing after it (a file by itself, the last piece of an archive), and
its time is charged only where its code is kept, so that otherwise the pace goes
on as without it. Over seven pieces of 2 MB (a novel, Wikipedia, web pages,
manual pages, source code, a dictionary, XML) the word code gets 3.0% smaller
(0.4% to 6.4%: the novel 6.4%, the dictionary 5.0%), seven other pieces (a
novel, Wikipedia, C headers, a log, source code, a dictionary) 3.8%, a novel of
7.6 MB 4.4%; text in other languages, logs and C headers, and short program text
keep their code. Unpacking reads the table in about 0.4 s, once (on a thread of
its own, while the coders make their own tables), then takes about 0.25 µs more
for each byte of prose and about 100 MB more memory, 35 MB of which the table
keeps: on 2 MB of a novel 8% to 9% longer than the same way without the table,
and about as long as FLZ's code without it, which there is the code after the
primer. Packing English takes about 2% more wall time and 12% more processor
time; text that the table does not help, from 16 KiB on, is coded once more, for
the code without the primer and without the table.

On eleven text files of 5 to 41 MB `-x -m4` packs 13–34% smaller than without
it; the five text files of the Silesia corpus pack to 8,308,371 bytes,
against 11,552,175 before and 12,121,648 with 7-Zip's PPMd; about 0.6 MB of the
gain comes from the molecules of nci (kind 31). Unpacking those texts takes
about four times as long as before (0.9 to 2.8 MB/s) and about 700 MB. Above
128 MiB the tables are larger (from version 2 of the word code, below): enwik9,
1 GB of Wikipedia, packs with `-x -m4` to 138,242,981 bytes (138,624,960 with
version 3), against 186,646,097 before, in 9.9 GB, and unpacks in 12.3 GB.

With `-x` and `-y`, the machine code of an executable (Mach-O, also universal,
ELF or PE, for 64-bit Arm or x86) is transformed before compression and
restored after decompression: a call stores the distance to the function it
calls, so calls to the same function from different places are different bytes;
the transform stores the target itself, which makes them alike, and does the
same for the addresses of global data. x86 code is also taken apart instruction
by instruction, as the "disfilter" of Fabian Giesen's kkrunchy packer does:
displacements, immediates and branch targets move to eight streams of their
own, one per kind of field, and the opcodes stay together in the main stream. A
64-bit Arm application compresses about a third smaller this way, x86 libraries
15–30% smaller, and both decompress faster. The unwind and exception tables of
ELF files, which describe every function for stack unwinding and C++
exceptions, are transformed as well: their pointers become distances from the
pointer before, and the index of the functions is predicted from the functions
themselves. Linux and Android libraries compress 2–9% smaller this way, the
most where C++ exceptions are used.

At the highest level of `-x` (and with `-smax`, and `-sN` where the time allows)
the code of programs for 64-bit Arm and for 32-bit and 64-bit x86 is coded by a
model of instructions instead (kind 28, below), which follows the registers: it
knows of each register how the value in it came to be, and foresees the fields
of an instruction from that. In Arm code it also knows a piece of code that was
there before with other registers, and reads from the program's own tables where
its functions start, which strings it holds and where its code goes on after an
exception. The checksums of its pages that a signed Mac program carries, and the
relocation table of a Windows program, are left out in every coding but the
classic one and computed again. So are, where the instructions are coded, the
tables by which a program finds a function by its name. Programs for Alpha processors in the ECOFF
format have their sections sorted by kind (kind 27, below), and their code goes
through a model like Arm's, which reads from their tables what each function
does at its start and its end and where a call leads. The tables themselves,
of names, symbols, functions, classes and relocations, are foreseen from each other.

In the same modes, other binary data (tables of records, databases, the data
of programs) is coded byte by byte by its place in the records that the
encoder finds in it (kind 29, below), where that is smaller than the context
models; the pictures of GIF files by a model that looks at the pixels around
(kind 25, below), as are black-and-white pictures of one bit a pixel, such as
scanned pages, wherever they lie uncompressed or in a PDF document (kind 33,
below); and text that lies among other data is packed apart (kind 30, below).

SQLite databases, the files that most programs of phones and desktops keep
their data in, are opened in every coding but the classic one: the values of
each table go column by column into streams of numbers and of texts, and an
index, which repeats columns of its table sorted, is left out and sorted again
when unpacking (kind 34, below).

Strings of "random" characters that one of the classic generators of random
numbers wrote, as test tables and the data of benchmarks hold them, are
replaced by the seeds that made them, which are often a list in some order
(kind 35, below); in every coding but the classic one.

XML documents (those that start with an XML declaration) are transformed
too: a closing tag that closes the innermost open element becomes one byte,
and attribute values move to streams of their own, one per attribute name, so
that numbers, colours and identifiers sit with their kind. Documents rich in
attributes compress up to a quarter smaller this way, others up to 6% (a list
of words in a property list 17% at level 4); at level 3 a few grow by up to
0.3%, while level 4 keeps whichever of the document and its transform packs
smaller. Text coded as words is left as it is.

Program source text (C, C++ and languages written like them) has its indents
transformed: the white space at the start of each line is predicted from the
brackets around it and from how the line starts, and a line indented as
predicted keeps no white space at all. C, C++ and Swift sources compress 0.3–5.5%
smaller this way, in every mode but `-1` (headers of flat declarations the
least, deeply indented code the most); the encoder uses the transform only when
it takes away at least 1/32 of the text, which prose, logs and lists never let
it.

Raw photographs whose sensor data is stored uncompressed (Sony's uncompressed
ARW, Fujifilm's uncompressed RAF with its X-Trans pattern, uncompressed DNG and
NEF, and other TIFF-based raw files) have that data coded by a model of its own:
each sample is predicted from the samples of its colour around it and the greens
beside it, and the residual is coded in contexts of colour, brightness and how
much the neighbours missed. The rest of the file, its directories, maker notes
and preview, is coded as usual, and the file comes back byte for byte.
24-megapixel Sony files of 49 MB pack to 24–48% of their size, 13–17% smaller
than `-x` packs them otherwise, their sensor data 8–11% smaller than with JPEG
XL's lossless mode; 16-megapixel Fujifilm X-T1 files of 34 MB pack to 40–58%,
13–17% smaller than `-x` and 7–14% smaller than with JPEG XL. On 12 cores the
Sony files pack in about 1.4 seconds and unpack in 1.3, and the Fujifilm ones
take about half a second either way, where `-x` otherwise takes 22–47 seconds to
pack and over 10 to unpack. Fujifilm's losslessly compressed RAF files have
their sensor data decoded and coded by the same model, and unpacking encodes it
into Fujifilm's compression again, byte for byte: files of 21–52 MB from the
X-T2, X-E4, X-S10, GFX 50S and GFX 50R pack to 87–95% of their size (their
previews coded as below), 5–11% smaller than `-x` or `-y` packs them otherwise
(98–101%), in 0.8–1.4 seconds instead of 25–62, and unpack in 0.6–1.3 seconds.

Sensor data a camera packed or compressed in other ways is decoded too, coded by
the same model, and written again byte for byte when unpacking: lossless JPEG
(Canon CR2, most compressed DNG files, Sony's lossless ARW), samples packed in
fewer than 16 bits (DNG, NEF, NRW and others, rows padded or not), and the
compressions of Nikon (NEF, lossless and lossy), Olympus (ORF), Sony (ARW),
Panasonic (RW2 and RWL of raw format 4) and Phase One (IIQ L). Where the samples
do not settle what the camera wrote, a short list in the stream does. In the
corpus below, and before the neural networks, the compressed kinds pack to
70–87% of their size where `-x` packs them to 79–99% otherwise (CR2 81.3% from
92.5%, compressed NEF 78.6% from 89.8%, Sony's ARW 73.4% from 80.3%, Panasonic's
RW2 70.0% from 79.0%, DNG with lossless JPEG 82.5% from 93.5%, ORF 80.6% from
92.6%, IIQ 86.5% from 99.2%) and packed samples to 43–53% from 52–63% (but
Olympus's 12-bit packed ORF files to 52.7% from 51.9%), 10 to 30 times as fast.
Camera data no model here takes and that hardly shrinks (Canon's CR3, which is
kept so whatever, Phase One's IIQ L16, Panasonic's raw format 8, Hasselblad's
3FR and others: a quick test codes 32 slices of it with byte codes at the lowest
level and keeps it as it is when they keep 97 of every 100 bytes) is not coded
at all, so a file of it packs in seconds instead of minutes, a point or two
larger.

The JPEG previews of raw files (up to a fifth of the file), and JPEG images in
any other input without machine code, a JPEG photograph itself among them,
sequential or progressive, are decoded into their DCT coefficients, coded by a
model of their own and written again byte for byte. 41 previews of 4 KB to 9.6
MB (39 MB in all) from Canon, Fujifilm, Hasselblad, Nikon, Olympus, Panasonic,
Pentax and Sony raw files pack to 75.8% of their size, where JPEG XL's lossless
JPEG recompression reaches 79.9% (79.5% at effort 9). FLZ packs them at 16.6
MB/s and unpacks them at 19.0 MB/s on 12 cores, where JPEG XL packs at 7.2 MB/s
and unpacks at 12.9 MB/s, and it needs at most 239 MB to pack and 234 MB to
unpack, against JPEG XL's 1,133 and 244 MB. Raw files of every maker pack 0.4–4%
smaller for it, and faster: a 60 MB Canon CR3 in 49 seconds instead of 77 with
`-x`, 3% smaller; a 94 MB Nikon D850 NEF in 1.3 seconds instead of 11. With
`-y`, which unpacks the rest of a file faster than this model unpacks a JPEG
image, files unpack at most about 0.1 seconds slower than without it, and most
of them faster.

On 4,152 photographs of 35 GB, 2,729 JPEG files and 1,423 raw files in 21
formats from about 40 makers, every file unpacked byte for byte. With `-x` the
JPEG files pack to 76.7% of their size and the raw files to 68.7% (73.7% without
the camera codecs above, in 4.6 times as long), all of them to 69.2%. JPEG XL's
lossless JPEG recompression (effort 7) packs the JPEG files to 81.2%, and FLZ
packs 2,684 of the 2,729 smaller. These are sizes without the neural networks
for raw files (kind 14 below). On every third of the raw files (475 of 11.8 GB,
all unpacked byte for byte) the networks bring 66.9% down to 65.2%. They code
the sensor data of 284 of them, the Bayer ones a model takes, and make each of
these files smaller, by 0.6–9.6% (half of them by more than 3.7%) and by 3.4%
together. On 56 raw files of 54 camera models that had no part in their
training, the archives shrink by 4.1%. The networks cost time: on one core a
sample takes about 300 nanoseconds to pack and 360 to unpack, against 90 and 100
without them. The JPEG model codes all of the JPEG files but one smaller than 4
KB; the 14 progressive ones among them pack to 85.0% (98.1% before the model
took them, 89.1% with JPEG XL). It codes the previews of 1,195 of the raw files;
most of the others have no JPEG image inside.

PNG images in any input without machine code, a PNG file itself among them,
are decompressed into their pixels, coded by a model of their own, and their
compressed data written again byte for byte. Encoders make different choices
within deflate, so the stream is not compressed again from scratch: a replay
of zlib's encoder runs along it and the code keeps only where the stream
differs from what the replay predicts. Streams that zlib wrote, and those of
Apple's ImageIO (macOS screenshots among them), cost about a hundredth of a
percent of their size that way; those of zlib-ng (Pillow, OpenCV) 7–15%, and
those of stb_image_write 11–15%. On a sample of 784 PNG files of 1.27 GB
(icons, screenshots, masks, renders and photographs, drawn from 7,716 files on
one Mac and its external disk), every file unpacked byte for byte. With `-x`
they pack to 58.2% of their size (62.4% without the pixel networks described
under kind 17), where FLZ packed them to 95.9% before it coded their pixels;
JPEG XL's lossless mode (effort 7), which keeps only the pixels and cannot give
the file back, reaches 53.3%. 625 of the files pack smaller than before FLZ
coded their pixels and 15 larger, by 77 KB in all: nearly blank or few-colour
images (textures, logos, masks, maps), whose deflate data the context models
packed better as it was. The networks make 606 of the files smaller, by 52 MB
in all, and 2 larger by a byte each.
Only the image data goes through the pixel model; the other chunks (colour
profiles, text, editing metadata) stay with the rest of the input. Large
photographs pack at 1.2–2 MB/s and unpack at 2.5–4 MB/s on 12 cores without
the pixel networks; with them, about 15% more slowly to pack and 20% more
slowly to unpack (medians over the 35 files of the sample above 8 MB).

H.264 videos (MP4, QuickTime or Annex B) have the slice data of their CABAC
slices coded by a model of the arithmetic coder's decisions (kind 19, below):
the decisions repeat where the picture repeats, from frame to frame and from
key frame to key frame, though CABAC's changing state hides the repeat from any
coding of the bytes. Unpacking decodes the decisions and writes the slice data
again with the standard's CABAC encoder, segments of 1 to 6 MiB side by side.

PDF documents in any input have the compressed streams that FLZ can write
again exactly decompressed in place (kind 18, below), and the input so
transformed is coded as any other: page content as text, fonts and pictures as
bytes, JPEG images through their coefficients. Unpacking writes each stream's
deflate data again from its decompressed bytes with the same replay of zlib's
encoder as for PNG images, on all cores. The streams of a document mostly come
from one encoder, so the replays that its longest streams take are tried
first on the others. Streams that deflate shrank to less than an eighth of
their size are left as they are, except with `-x`: decompressed, they pack
smaller, but in many times the time (on one document, 8% smaller in 6.7 times
as long). On a sample of 530 PDF files of 240 MB (from the 2,822 on one Mac),
every file unpacked byte for byte. With no option they pack to 67.1% of their
size, where FLZ packed them to 77.1% before and xz `-9e` to 77.4%; with `-x`,
to 62.7%. Packing took about twice as long and unpacking 1.6 times as long,
one program start per file counted; 15 files packed larger than before, by 9
KB in all.

ZIP and gzip files in any input have their deflate members decompressed in
place the same way (kind 20, below): the members of ZIP files and of the
formats built on ZIP (Office and OpenDocument files, Java and Android
packages, EPUB books, Python wheels, browser extensions), found by their local
headers wherever they are, and the members of gzip files. Members inside
members are decompressed by a second and a third transform. Every member is
taken whatever it decompresses into, except one that deflate only stored. On a
sample of 1,690 such files of 1.27 GB from one Mac, every file unpacked byte
for byte. With no option they pack to 59.0% of their size, where FLZ packed
them to 80.7% before and xz `-9e` to 80.9%: gzip files 40% smaller than
before, Python wheels 35%, Java archives 33%, ZIP archives 24%, browser
extensions 19%, Office documents and books 13%. Packing took 3.3 times as long
and unpacking 2.8 times as long, one program start per file counted; 4 files
packed larger than before, by 3 KB in all.

Text that is largely numbers has its numerals taken out and coded as numbers
(kind 21, below): tables such as CSV files, logs, colour tables, 3D models
written as text. A text coder takes a numeral digit by digit, though the
numerals of such a text follow each other arithmetically. Each numeral is
predicted from the numerals that stood in the same place of a line before it
and from those just before it, by a plane through its neighbours in a table
or a grid, and only its distance from the prediction is coded; a numeral that
repeats an earlier one is named by a guess or by how lately it was used. The
input is packed both ways at once, with and without its numerals, and the
smaller is kept, so no input packs larger. On 22 such files of 55 MB (colour
tables, tables, a log, 3D models written as text, a package index), every file
unpacked byte for byte. With no option they pack to 6.7% of their size, where
FLZ packed them to 10.0% before and xz `-9e` to 9.3%: colour tables 54% smaller
than before, a log 41%, 3D models 40%, tables 28%; with context models, 6.7%
against 9.3% before. Packing took 1.1 to 1.3 times as long and unpacking 1.3 to
1.4 times as long. The 290 colour tables of one application (274 MB of
decimals) pack as one archive to 24.2 MB, where they took 51.8 MB before, and
unpack in half the time.

Uncompressed sound and pictures, and other arrays of binary numbers of a
fixed width, are taken out of the input and coded as samples (kind 22,
below), whatever file format holds them: WAV, AIFF, BMP, TIFF, PPM, arrays
saved as they are, archives of such files. No format is read. The arrays are
found by what the bytes cost as bytes and as numbers of 1 to 4 bytes; the
number of channels, the start of a frame and the row of a picture are found
by coding a part each way. Each sample is predicted from its neighbours (the
samples before it, the one above it in a picture, the other channels, and two
weighted sums that learn as they go), and only its distance from the best
prediction is coded, all in whole numbers. Numbers of four bytes are taken as
whole numbers or as floats, which are read by their bits as a whole number of
small steps and the bits those steps leave out; low bits that are 0 in every
number are left out; samples of one or two bytes in rows are also tried as a
picture, with the coder of PNG pixels, and the smaller code is kept. An array
is taken only where its code, tried on a part of it, is at most 15/16 of what
the coding asked for makes of the same part; nothing is taken from
executables and raw photographs, which have codings of their own. On 33 files
of 150 MB every file unpacked byte for byte and none packed larger. With no
option, seven sound files of 16 and 24 bits pack to 17.6% of their size,
where FLZ packed them to 72.3% before and FLAC at its strongest packs them to
19.5%; a sound of 32-bit floats made from 16-bit numbers to 9.9% (44.5%
before), one of floats after resampling to 45.3% (83.4%), one of 24 bits
stored in 32 to 8.0% (46.8%); two 16-bit photographs to 44.9% (62.3% before,
45.4% as PNG files); eight pictures and graphics of 8 bits to 22.2% (31.4%
before, 21.6% as PNG files); two arrays of half floats to 23.7% (39.0%
before); a picture of 32-bit floats to 51.0% (66.7%); a tar file of sound,
pictures, text and a program to 24.7% (60.0% before). The ten files in which
no array is taken (text, a program, a PDF document, a JPEG image, noise, two
3D models, a nearly silent sound, a picture of stars, a sound of floats that
are 16-bit numbers times one factor, which the general coder packs better)
pack to the bytes they packed to before. With context models the 33 files
pack to 30.5% against 43.6% before. Packing them took 22.0 s where it took
64.2 s before, as the samples no longer go through the general coder (the two
photographs, 42 MB: 2.8 s against 23.9 s); a candidate that is not taken
costs a few tenths of a second. Unpacking took 5.4 s against 1.2 s: every
sample is predicted again, at 10 to 30 MB a second. Of 39 other files of 189
MB (text, programs, fonts, images, documents, application assets, 3D models)
38 pack to the bytes they packed to before and one 3D model packs 21%
smaller, through its tables of floats and of 16-bit numbers; packing them
all took 62 s against 48 s, most of the difference in two asset catalogues
whose many embedded arrays are tried and then left, as they come again
elsewhere in the file.

### As fast to unpack as xz

With `-s` (the library's `xz_speed`) an input is packed as small as it gets
while it unpacks no slower than xz unpacks the same input, on a computer with
four cores or more. Nothing is timed while packing, so an input always packs to
the same bytes. Measured on files of every kind, xz takes 28 ns for every
packed byte and 1.6 ns for every unpacked one, whatever the data, and byte codes
take 5 ns and 1 ns; so byte codes leave three quarters of xz's time, and that
goes to the coders that save the most for theirs. [src/unpack_time.hpp](src/unpack_time.hpp)
holds these numbers and those of every other coder. How small xz would pack the
input is estimated from byte codes at the lowest level over parts of it; blocks
whose bytes look random count as stored by xz, and are stored here too.

Most of the coders that learn while they unpack are too slow for this: the
picture coder takes 160 ns for a sample where xz takes 10 to 20. A quick
picture coder ([src/quick_picture.hpp](src/quick_picture.hpp)) takes their
place: the weights of a linear prediction and static tables for how far it
misses are found while packing and stand at the start of each piece, so
unpacking a sample takes 10 to 15 ns on one core. It codes uncompressed
pictures, the pixels of PNG images and the sensor data of raw photographs with
Bayer filters. Pictures of 8 bits come out 0 to 16% larger than by the
adaptive coder with its networks, 16-bit photographs 2 to 3% smaller, and
Bayer data 0 to 7% larger than by its own model. Sound and other arrays keep the sample
coder, cut into more pieces.

When several inputs are unpacked one after the other, as the files of an
archive, time that one leaves over goes to the next. Text leaves much, and lets
the coders of PNG, JPEG, ZIP and PDF files and of numbers in, which never fit
into the time of their own files: xz only copies compressed data.

### More time than xz's: one setting for every coding

`-sN` (the library's `time_allowed`, in hundredths) lets unpacking take N
times as long as xz would take; `-s` is `-s1`. The time over goes first to the
coders above, and then, for each stream that is left to byte codes, to the
slowest coder for whole streams whose unpacking fits into what is left:

* for text, the word code beside its coder of bytes (from about 630 times xz's
  time on prose), else alone (from about 130 times on prose; from
  about 100 times without its recall of the words before; after the primer,
  for texts of 512 bytes to 8 MiB, where 0.22 s more fit; a text of over 2 MiB
  inside a larger file only where that is at most a 64th of the time left, as the
  other parts gain more by it), else the
  context models (from about 20 times), else token cells (from about 6 times);
* for other data, the context models.

Their costs stand in [src/unpack_time.hpp](src/unpack_time.hpp), at the slow
end of what was measured on the Silesia corpus: token cells 80 ns for each byte
that byte codes would pack the stream to plus 45 ns for each byte of it, the
context models 700 ns for each such byte; the word code 1,290 ns for each
byte of the stream alone, 930 ns without its recall and its renamed repeat
(version 5 of the code, which is written where only that fits), and 5,870 ns
beside the coder of bytes (version 8), with the table 300 ns more and 0.42 s
to read the table once (version 10, tried first where that fits and the
input's spare time goes to nothing after it). The
size that byte codes would pack to is the estimate described above, made
first from small parts, so that most inputs find quickly that nothing slower
fits. The slower coders nearly always pack smaller, but not always: byte codes
beat the context models on some tables of records, and token cells beat them
on some text. So the next quicker way that fits, or else byte codes, is coded
beside the chosen one, the smaller is kept and the time of the other given
back. Where the time allows, the text of PDF documents is taken out of their
drawing operators too (82 ns for each byte of text, or 145 where its numbers
follow from the lines; where only the first fits, they are coded as they are).

On the Silesia corpus (211.9 MB; Apple M3 Pro, wall-clock times of the
whole program), against the fixed codings:

| setting | size | unpack | fixed coding | size | unpack |
|---|---|---|---|---|---|
| `-s` (`-s1`) | 43.52 MB | 0.78 s | xz -9e | 48.11 MB | 1.90 s |
| `-s4` | 41.53 MB | 1.53 s | `-y` | 43.00 MB | 1.14 s |
| `-s16` | 37.63 MB | 12.2 s | `-z` | 41.87 MB | 6.0 s |
| `-s32` | 35.25 MB | 27.6 s | `-x` | 39.02 MB | 18.2 s |
| `-s128` | 28.51 MB | 116 s | `-x -m4` | 26.55 MB | 181 s |
| `-s1000` | 25.37 MB | 609 s | | | |
| `-smax` | 25.29 MB | 684 s | | | |

What the models of programs, records, molecules, rules and pictures (kinds 25
and 27 to 32, below) do shows in the single files, with `-x -m4`:

| file | what it is | without them | with them | unpack |
|---|---|---|---|---|
| mozilla | a tar file with 134 programs and libraries for Alpha processors | 11,468,380 | 6,379,262 | 47 s |
| nci | a database of molecules | 935,831 | 354,572 | 1.6 s |
| ooffice | a Windows library, 32-bit x86 | 1,866,807 | 1,318,276 | 10.1 s |
| sao | a star catalogue | 4,262,674 | 1,866,854 | 8.0 s |
| osdb | a database | 2,354,006 | 1,826,606 | 16.5 s |
| samba | a tar file of source, with GIF pictures | 2,321,417 | 2,007,264 | 27.9 s |
| mr | a magnetic resonance scan | 1,790,063 | 1,384,635 | 0.5 s |
| x-ray | an X-ray picture | 3,573,440 | 3,455,127 | 1.2 s |
| reymont | a PDF file | 740,708 | 737,207 | 2.4 s |

So the corpus packs to 26,546,395 bytes with `-x -m4`, where it would take
about 36.5 million without them. The price is the time to unpack: 47 s for
mozilla instead of 10 s, and 181 s for the corpus instead of 129 s.

No file of the corpus took longer to unpack than its setting allows, from
`-s4` up, nor any of 45 files of every kind with `-s16`. `-s` on its own keeps
its bytes; on files that xz unpacks in a hundredth of a second or less, the
start of the program decides, and it takes up to 1.2 times xz's time there.

The time is shared per stream, not per part of one: a tar file of mixed
files gets one coder for all of it. Pictures and sound keep the quick coders
of `-s` even where the slower ones would fit, but for the filters trained on a
picture (kind 25): with them the magnetic resonance scan of the corpus packs
to 1,385,051 bytes with `-s16`, where `-s` makes 1,900,406.

### The smallest output: `-smax`

`-smax` (the library's `time_allowed = kNoTimeLimit`) sets no limit on the
time: the paced coding at the largest time, and each stream coded as with
`-x -m4` and every slow and wide model too, on a thread of its own, the smaller
kept. The slow coders (the text's two coders side by side, records, trained
filters, molecules, rules) work in the second coding alone, as both would make
the same of them. The second also keeps the slower coders of pictures and
arrays, which the paced one leaves to the quick ones, so `-smax` is never
larger than `-x -m4`, and packing makes both at once. In an archive the choice
is made per stream, one for each kind of file. With `-MN` only the paced
coding is made: the memory of the other is not estimated.

Where that second coding takes the word code, the separators recall the
separators before too (flag 4 of the word code), which `-x -m4` leaves out
for its time.

On the Silesia corpus `-smax` gives 25,285,713 bytes, against 26,546,395
with `-x -m4` and 25,365,578 with `-s1000`. The most comes from the text's two
coders side by side and the table of English beside them: the dictionary webster
packs 9% smaller than with `-x -m4`, the source code of Samba 13%, the novels of
Dickens 6%. The wide models of instructions and records take 5% off mozilla and
2% off ooffice. On 45 files of
every kind `-smax` is 0.8% smaller than `-x -m4`: texts 9%, XML documents 8%,
executables 4%, network models and pictures 0.7%, and raw photographs, JPEG and
PNG images the same.

The price is time and memory. Over the corpus packing takes 871 s on 12 cores,
against 281 s with `-x -m4`, and 4.2 times the processor time; unpacking takes
684 s against 181 s. The largest file, mozilla of 51 MB, needs 13.6 GB to pack
and 5.8 GB to unpack (5.7 GB and 2.3 GB with `-x -m4`), a text of 41 MB 4.9 GB
and 3.5 GB.

### A memory limit for unpacking

`-MN` with `-s`, `-sN` or `-smax` (the library's `memory_allowed`, in bytes) limits the
memory unpacking takes beyond the packed and the unpacked data, which the
decoder holds whole, to N MiB. Each coder the time setting may choose has a
memory cost next to its time cost ([src/unpack_memory.hpp](src/unpack_memory.hpp)),
at the high end of what was measured:

* byte codes about 4 MiB, always left, and what they hold whole beside the
  output: the bytes around picture regions, which unpack into a buffer of
  their own; a transformed source text; the branch or field streams of
  machine code;
* token cells 64 bytes per slot of each context, the ring of the latest
  tokens and 2 bytes per byte (44 to 49 MB at their usual sizes);
* the context models 104 MiB and 6.25 bytes per byte (55 to 299 MB
  measured);
* the word code its tables exactly, as the decoder sizes them from the
  number of tokens and the scale, plus a byte per byte and 4 MiB (measured
  within 1 to 10 MiB); after the primer, its bytes and tokens count too, and
  9 MiB more, 5 of them for the list of words: 84 MiB for the shortest text, 61
  MiB at the smallest scale; with the table, 100 MiB for reading it (about 35
  of them stay) and 8 MiB and a quarter byte per byte for the voice;
* data opened while unpacking, held whole while the files are written
  again: ZIP and gzip members 96 MiB and 1.25 times their opened size, PDF
  streams 8 MiB and 1.75 times, GIF pictures 8 MiB and twice;
* SQLite databases 8 MiB and their opened size, and when they are put together
  again what the encoder counts for the largest: of one table at a time its
  records and 16 bytes per row, and of the tree being written its records, 64
  bytes per row and, for an index, 16 per value. That is about the size of
  the database for half of 81 real ones and at most 4 times it, and up to 9 times
  for rows of a byte or two;
* the text of PDF drawing operators taken out: the text and the rest, and
  the model of the literals' numbers (up to 20 MiB, sized after the text, or up
  to 38 where the numbers follow from the lines);
* numbers 64 MiB and 12 bytes per numeral, arrays of samples 8 MiB and a
  byte per byte, the quick coder of raw photographs 16 MiB and a byte per
  byte, JPEG images 8 MiB and 24 bytes per byte, PNG pixels 16 MiB and twice
  their rows, video 160 MiB; the bytes around pictures unpack beside them, by
  the context models only where both fit;
* the models of instructions, which take their memory only after everything
  else is unpacked, their tables exactly: 64 bytes per slot bucket of each
  context (16 for Arm and Alpha, 32 for x86, and 8 more made of these; 40, 24 and
  56 in the wide ones), 30 MiB to 3 GiB by the size of the code; and what the
  coder notes of the instructions, with the slots of the rankings and the lists of
  the places where the same was done: 21 to 66 MiB for 0.2 MB of code, 81 to 134
  MiB for 1 MB, 0.3 to 0.4 GiB for 8 MB and 0.5 to 0.8 GiB for 24 MB; the light
  versions take a third to two thirds of all that; the relocation tables 10 MiB
  and 8 bytes per byte of the largest, the
  names 192 bytes per symbol of the program with most;
* the record coder the same per slot bucket of 24 contexts, 1.5 to 384 MiB,
  and its lists of places; that of tables of numbers the same of 48 contexts, and
  the tables that others follow from; the model of pictures of 16 contexts, 1 to
  256 MiB and 14 MiB, of which it takes at most an eighth of the memory left;
  black-and-white pictures the model of 32 contexts, one for each of up to four
  sheets at a time, and the rows of those that a fax code stands for;
* the seeds of generated strings 32 bytes per string;
* the word code's coder of bytes the same per slot bucket of its contexts, its
  lists of places, and a block of text; pictures with trained filters the misses
  of the rows that their bands need and the tables of each band;
* the tables of molecules the model's 24 MiB or so, their text and the rest; the
  numbers by rules the unpacked size once more and 16 bytes per number.

A coder that does not fit is left out, as one whose time does not fit; what
opened data holds counts against what lies inside it. Where two streams
unpack side by side, as the text and the rest of a PDF document do, each
gets a share of the memory left, after their sizes. Token cells take fewer
slots and a shorter window as far as they must, and the word code a lower
scale, down to −6; the models of instructions, records and pictures take fewer
buckets, down to 2^10 per context, and those of instructions halve the tables of
their candidates as often. Code for whose models even that is too much goes to
their plain versions, and then to their light ones, which follow less and take 8
to 17 bytes per byte for their notes. Where the streams of machine code do not fit, 32-bit code
is filtered in place and 64-bit code keeps its fields where they are; a
source text that does not fit transformed is coded as it is.

On the Silesia corpus (as above; working memory is the peak of the whole
program less the packed and the unpacked data, the largest of any one file):

| setting | size | unpack | working memory, at most |
|---|---|---|---|
| `-s16` | 37.63 MB | 12.2 s | 1,189 MiB |
| `-s16 -M256` | 38.44 MB | 7.0 s | 138 MiB |
| `-s16 -M64` | 42.02 MB | 1.70 s | 54 MiB |
| `-s16 -M16` | 49.15 MB | 0.88 s | 14 MiB |
| `-s1000` | 25.37 MB | 609 s | 5,547 MiB |
| `-s1000 -M256` | 31.67 MB | 154 s | 236 MiB |
| `-s1000 -M64` | 40.07 MB | 30.5 s | 64 MiB |
| xz -9e | 48.11 MB | 1.9 s | its window, up to 64 MiB |

No file of the corpus took more working memory than its limit, nor any of 45
files of every kind with `-s16 -M64`. On those 45 files that limit costs
4.3%, most of it on the raw photographs. On the corpus, the ZIP members inside
mozilla need 96 MiB to be written again and stay compressed below that, and
the model of its instructions does not fit into 256 MiB beside its sections;
webster, 41 MB of text, needs 90 MiB for the word code at its smallest scale
and takes token cells under 64 MiB; under 16 MiB the pictures lose their quick
coders. What the system keeps of the memory that one stream gives back before
the next one asks for it counts too where little is left (`kGivenBack`). To
keep that small, tables of 128 KiB and more do not come from the allocator,
which may hold on to what is freed, but as pages from the system, and go
straight back to it; the many short lists of places that the context models
keep share such pages ([src/page_memory.hpp](src/page_memory.hpp)).

The limit counts working memory only: unpacking still holds the packed and
the unpacked data whole, where xz streams them and holds no more than its
window. Unpacking in a stream is what would close that gap.

## Archives of directories

`flz dir` packs a whole directory into `dir.flza`; `flz dir.flza` unpacks it
into a new directory `dir` (`flz -t dir.flza` checks it without writing).
Every file is sorted into one of six kinds: machine code (the executables FLZ
transforms), text, compressed media (JPEG, PNG, GIF, ZIP, gzip, MP4 and the
like), raw photographs (those whose sensor data FLZ codes, below), large
binary data (1 MiB and more, such as network weights) and small binary data. The files of each kind are packed together as one stream, in
order of extension and path, so repeats between files are found as within one
file. A stream is cut into pieces of at most 512 MiB, which FLZ codes one
after another; a file may run on into the next piece, but a 16-bit twin (below)
and the files rewritten against it start a new piece together when they would
not fit in the current one. Executables keep their transforms: each is recognized at its own start
in the stream (`member_starts` below). So do raw photographs: each one's sensor
data is coded by the sensor model, and a photograph starts a new piece when it
would not fit whole in the current one. JPEG images among the compressed media
are coded through their coefficients, PNG images through their pixels, and
every compressed file likewise starts
a new piece when it would not fit. Byte codes code every kind, except text,
which takes token cells; with `-x`, context models code machine code, text and
small binary data, at the cost of slow unpacking.

Binary files that have little in common pack smaller apart: several coders
follow one length of records or one kind of samples through all that they are
given, and byte codes have one set of tables for a block. Files of a kind pack
smaller joined, by up to a third. So a piece of small or of large binary data
may be cut between its files, from level 3 on (with `-x` at any level).
Neighbours with the same extension go together up to 64 KB or a 32nd of the
piece; for these units it is counted how often each byte follows each other
byte, and the neighbours whose joined counts take the fewest bits more than
their own do (16 bits for every count that is not zero) are joined, one pair
after the other, while that saves anything. Where more than one group is left,
the piece is coded whole and in these groups, side by side up to 64 MiB, and
the smaller is kept, so no archive grows by it. The format is the same as
before: a cut is the end of a piece. As one folder, the three binary files of
the Canterbury corpus take 48,000 bytes with `-smax` instead of 62,000, and the
four of the Calgary corpus 9% less; of eleven folders of programs, sounds, colour
profiles and games six get 0.1 to 1% smaller without an option, and five stay as
they were. Packing takes 0 to 2 seconds longer there, `-x -m4` and `-smax` up
to twice as long.

A network is often shipped twice, with 32-bit weights and with the same
weights rounded to 16 bits. The archive finds such twins by content (anchors
of 32 bytes chosen by their hash, taken from the 16-bit roundings of the
32-bit file and looked up in the other large files) and rewrites each run of
32-bit floats in the twin as its 16-bit roundings followed by what the
rounding dropped, the twin's copy placed just before it. The roundings then
repeat the twin byte for byte, and only the dropped bits are coded: about 13
bits per weight instead of about 27. Weights that do not round to a normal
16-bit number are listed apart. The rewriting works on integers only, and
without a twin a file is left as it is, since the split alone does not pay.

Unpacking decodes several pieces at once on threads of their own, up to
1 GiB of them ahead of the piece whose files are being written. Each piece is
decoded into memory mapped from the system and given back as soon as its files
are written, the packed pieces are read through a mapping of the archive, and
a rewritten weight file is rebuilt and written one run of floats at a time, so
memory stays near the pieces in flight: about twice the piece size plus the
pieces decoded ahead. With `-l` unpacking decodes one piece at a time: about
half the memory (a little over twice the piece size) and twice the time.

Folders, symbolic links, permissions and modification times (to the
nanosecond) are kept; owners, hard links and extended attributes are not.
Every piece and the catalog carry a 64-bit checksum. Unpacking refuses paths
that would leave the target directory, writes no file through a link (links
are made last) and never writes into an existing directory. The layout is
described in [tools/archive.hpp](tools/archive.hpp).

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
| 0 | header flags: 1 = literals go through an alphabet (with 8 or 16: a code region table follows), 2 = context 2 offsets are 24 bits wide (else 15; with 8: offsets are 31 bits wide, else 24), 4 = context 1 lengths are 7 bits wide (else 3; with 8: matches may name their source by its head, code 4), 8 = context model, 16 = byte codes, 32 = word contexts, 64 = text contexts, 128 = rich text contexts (8 and 16 together, with no other flag or with 1 alone: token cells; otherwise 16 never together with another flag; 8 only with at most one of 32, 64 and 128, and with 2 and 4; 32, 64 and 128 only with 8) |
| 1–4 | only with flag 1 without 8 and 16: offset of the alphabet, counted from byte 1, little-endian |
| … | only with flag 1 and 8 or 16: the code region table, then the branch streams when a region has kind 4, the field streams when a region has kind 10 or 11, the XML stream table when the region has kind 12, the size of the transformed text when the region has kind 13, or the layout and code of each region of kind 14 and the code of each region of kind 15 or 17 (below) |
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

* there is a single context, with 24-bit offsets (31-bit with header flag 2,
  which the encoder sets only when a match reaches further back than 24 bits
  allow; a value that fits 24 bits is coded the same either way) and 15-bit
  lengths;
* there are no blocks, literal switches or context switches;
* codes 0, 2 and 3 are matches at the most recent, second and third most recent
  distinct match distances (runs do not count), followed by a length *n*: copy
  *n* + 3 bytes from that distance; the distance used moves to the front, and
  every other match puts its distance at the front (code 5 is invalid, and
  code 4 without header flag 4);
* with header flag 4, code 4 is a match that names its source by its head:
  a length *n*, then the first two bytes of the match coded as literals, then
  a rank *r* coded like a length, with statistics of its own by *n* (*n* + 3 = 3,
  4, 5–7 or more). Of the earlier places of the stream that start with the
  same two bytes, the *r*-th nearest (0 the nearest) is the source, at most
  2^24 bytes back; the match copies *n* + 3 bytes from it and counts as a
  match with that offset. With
  the flag, after every other match whose offset is not a recent distance
  (an offset or code 1), the literal model also learns the first two bytes of
  the match as if they were literals, so that it holds the same statistics
  however each match was coded;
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

A head is what a match starts with, and the bytes before the match predict it
far better than an offset can: after "of " a match very likely starts with
"th", yet an offset costs the same however expected the copied text is. The
compressor codes each match that needs a new offset both ways in its head:
it runs the literal model on the match's first two bytes (the model learns
them either way), prices the head, the rank and their code and length
against the offset, its code and length, and takes the head unless it costs
more than 2 bits over the offset, since every head taken makes the next one
cheaper. On text, source, web pages and logs most such matches take their
head: a two-byte head costs about 2 to 6 bits and its rank 6 to 8, against
13 to 16 for an offset. The decoder keeps, for each pair of bytes, the list
of the places that start with it, made the first time a head comes, and
drops places more than 2^24 bytes back. A stream gets header flag 4 only if
its heads have saved at least a 1024th of the bits written at every MiB and
at its end; as soon as they have not, it is coded again without heads, so
network weights and other data where heads do not pay pack to the same
bytes, and unpack as fast and in as little memory, as before.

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
* the context mode (3 bits), for mode 5 the record length *r* less one (8 bits;
  *r* is at least 3), the number of literal tables less one (8 bits)
  and, when there are several, the context map: the table of each previous byte
  (256 entries) for mode 0, of each of the *r* · 2^*b* contexts for mode 5, of
  each context (1,024 entries) otherwise, each entry of just enough bits;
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
byte before it times 4 plus its position modulo 4. Mode 5 is for records of one
length *r*, as in star catalogues and tables of a database: the context is the
literal's position modulo *r*, times 2^*b*, plus the top *b* bits of the byte
before it, with the largest *b* ≤ 8 for which *r* · 2^*b* ≤ 1,024. Modes 6 and
7 are for tables whose lines differ in length. Both look at the byte *a* that
distance kind 0 would copy from at that point (0 while there is no recent
distance) and at the number *n* of literals directly before this one, 3 when
there are more, since the last copy or the start of the block: mode 6 takes
*a* times 4 plus *n*; mode 7 takes the kind of the byte before times 128, plus
the kind of *a* times 16, plus *n* times 4, plus the class of the byte two
before, as in mode 2. The kinds are 0 for a zero byte, 1 for white space
(space and bytes 9–13), 2 for digits, 3 for small letters, 4 for capital
letters, 5 for other printable characters, 6 for other control characters and
7 for bytes from 0x80 up. In a block whose literals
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

**Token cells (header flags 8 and 16 together).** The data is taken as tokens:
runs of word bytes (letters, digits, `_` and bytes from 0x80 up) and runs of
all other bytes, of at most 32 bytes each. A token spelled for the first time
gets the next number, from 1, while fewer than 2^*v* − 1 tokens are numbered;
later new tokens stay without a number and are spelled every time they come.

Byte 1 is the model version, 1. Bytes 2–5 hold four limits: the number of
contexts *c* (1–8), the slot bits *s* (8–18, and no more than the bit width
of the unpacked size less 2 when that is above 8), the vocabulary bits *v*
(4–22) and the window bits *w* (4–24). Blocks follow until the output is
complete: a varint with the size of the block, then its bytes.

The coder is an asymmetric numeral system with a 32-bit state *x* kept in
[2^23, 2^31). A step divides 2^*b* cells among its outcomes; the low *b* bits
of *x* name a cell and with it the outcome. When the outcome has *f* cells, of
which the named one is number *r*, *x* becomes *f* × (*x* >> *b*) + *r*, and
while *x* is below 2^23 it is shifted left by 8 bits and the next byte of the
block is added. A block starts with the four bytes of *x*, most significant
first. It ends after the event that brings its number of steps to 2^18, or
with the output; *x* is then 2^23 and every byte of the block has been read.
The models carry over from block to block.

Each event is one token or one repeat. A token is coded at the first of four
levels that has it:

1. *The cells.* A context is some of the eight tokens before, by number,
   together with the kind of token expected: a word after another kind of
   token and the reverse, or the same kind again after a token of 32 bytes.
   The stream takes the first *c* of these contexts: the 1, 2, 3 and 4
   tokens before, the tokens 2 and 4 back, the token 2 back, the tokens 2,
   4 and 6 back, and the tokens 2, 4, 6 and 8 back (before a word, the
   tokens 1, 3, 5 and 7 back are usually separators, so these contexts are
   words alone). Each context has a slot, found by hashing among 2^*s* per
   context, that keeps the last 14 tokens that followed it, the newest
   first. The
   slots found share 1,024 cells. Between 1 and 512 are kept for "none of
   these", by how often the cells failed in the same situation; the rest are
   split among the slots by the square of how often slots in the same state
   held the token; and each slot deals its cells to its followers in turn,
   the newest first, so a token that followed several times holds several.
   The cell that *x* names is the token, and its cells in all the slots
   together are the outcome.
2. *The tokens used lately:* up to 256 per expected kind, the latest first. A
   16-way table gives the bit width of the token's place (0–8), and the bits
   below the leading one follow as they are. The place is counted without
   the tokens that held cells at level 1, which this token cannot be. Value
   9 starts a repeat instead, and 15 passes to the next level.
3. *The rank.* The numbered tokens are kept in order of use: a token used
   once more changes places with the first of those used as often. A 16-way
   table gives the class of the rank plus one (0: below 64; 1–13: 7–19 bits;
   14: 20 bits and more; 15: pass on), and its bits follow.
4. *The spelling:* the length less one as two 16-way values (the high and the
   low four bits), then each byte the same way, each value through a mix of
   two tables: the one chosen by the kind and the byte before, and the one
   chosen by a hash of the kind and the two bytes before, which weighs 0, 1,
   2 or 3 quarters when it was used 0 times, once, 2–3 times or more.

A repeat says that the next *n* ≥ 2 tokens are those that stood *d* tokens
back, in the same order; the two stretches may overlap. After value 9 at
level 2 come the count, a 16-way value (*n* − 2 itself for 0–7, a bit width
class with the bits below the leading one up to 1,023, or 15 with *n* − 1,026
in 16 bits), and the distance, another (0: the distance of the repeat
before; 1: below 256, in 8 bits; 2–14: 9–21 bits; 15: in 28 bits). *d* is
below 2^*w*, and a repeat holds no token without a number. Its tokens are
copied without being coded, and enter the slots, the tokens used lately and
the order by use as coded tokens do.

A 16-way table divides 2^15 among its values and moves towards each value
that comes: by a half, a quarter, an eighth and a sixteenth for the first
four, by 1/32 from then on; every value keeps at least 32.

The encoder prices every token as coded with no repeats, then takes a repeat
wherever it costs fewer bits than the tokens it replaces (level 0 takes
none; higher levels try more earlier places). It uses 5 contexts below level
4 and all 8 at level 4, 2^16 slots per context for inputs of 512 KiB and
more, fewer below, *v* = 22 and *w* = 22.
The models are defined by [src/token_coding.hpp](src/token_coding.hpp); any
change to them changes the format.

**Code regions (header flag 1 with 8 or 16).** The table that follows byte 0
lists regions of the unpacked data that hold machine code or unwind tables,
which the encoder transformed before coding and the decoder restores after
decoding. Numbers in the table are LEB128 varints (7 bits per byte, least
significant first, the top bit set on every byte but the last). It holds the
number of regions, then for each region, in order and without overlaps: its
kind (one byte: 1 = 64-bit Arm, 2 = 32-bit x86 by byte scan, 3 = 64-bit x86,
4 = 32-bit x86 with branch streams, 5 to 9 = unwind and exception tables, 10 =
64-bit x86 with field streams, 11 = 32-bit x86 with field streams, 12 = an XML
document, 13 = a source text, 14 = the sensor data of a raw photograph, 15 = a
JPEG image, 16 = camera data kept as it is, 17 = a PNG image's data, 18 = the
whole input with the zlib streams of its PDF documents decompressed, 19 = the
whole input with the slice data of its H.264 videos coded by a model, 20 = the
whole input with the deflate members of its ZIP and gzip files decompressed,
21 = the whole input with its numerals coded as numbers, 22 = the whole input
with its arrays of binary samples coded as samples, 23 = the whole input, a
text coded as words with classes, 24 = the whole input with the text of its PDF
documents taken out, 25 = the whole input with its GIF pictures decompressed,
26 = the whole input with the instructions of its programs coded by a model of
their own (an earlier form of 28, read but not written), 27 = the whole input
with the sections of its Alpha files sorted by kind, 28 = the whole input with
the instructions of its programs coded by models of their own and its
relocation tables left out, 29 = the whole input, coded byte by byte by its
place in records, 30 = the whole input with its text packed apart, 31 = the
whole input with its tables of molecules taken out, 32 = the whole input with
the numbers that follow rules taken out, 33 = the whole input with its
black-and-white pictures taken out, 34 = the whole input with its SQLite
databases opened into columns, 35 = the whole input with the strings that a
generator of random numbers wrote replaced by their seeds, below),
its distance from the end of the region before (from the start of the data for
the first) and its size. 64-bit Arm regions start and end on multiples of 4.
Positions below are offsets in the whole unpacked data.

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
* x86 with field streams (kind 10 in 64-bit mode, kind 11 in 32-bit mode): the
  region is decoded instruction by instruction as for kinds 3 and 4. Each
  instruction is its head (prefixes, opcode, ModRM and SIB bytes), then a
  displacement, then an immediate (branch displacements and the addresses of
  A0–A3 count as immediates); both may be empty. The head stays in the data;
  the displacement and the immediate leave it, each to the end of one of eight
  field streams: (0) the displacement of a memory operand relative to the
  instruction pointer, as the position of its target; (1) the displacement of
  a CALL (E8), as the position of its target; (2) the displacement of a JMP
  (E9) or conditional jump (0F 80–8F) with 32 bits, as it is; (3) the 8-bit
  displacement of a jump (70–7F, E0–E3, EB); (4) other 1-byte displacements;
  (5) other displacements; (6) other 1-byte immediates; (7) other immediates.
  Positions are the displacement plus the position of the end of the
  instruction, modulo 2^32; the entries of streams 0, 1 and 2 are four bytes,
  most significant first, those of the others the bytes of the field as they
  are. The walk ends as for 64-bit x86. The main stream codes the bytes left,
  in order.

**Unwind and exception tables (kinds 5 to 9).** These regions hold the tables
of ELF files that describe every function: `.eh_frame` (5), `.eh_frame_hdr`
(6), `.gcc_except_table` (7), `.ARM.exidx` (8) and `.ARM.extab` (9). Their
pointers become distances from the pointer before, in place: a number of *b*
bytes (little-endian) changes modulo 2^(8*b*); a LEB128 number of *n* bytes
changes modulo 2^(7*n*) and is written back in *n* bytes with the same top bits;
a 31-bit offset (the low 31 bits of a word, relative to the word) changes modulo
2^31 and keeps bit 31. A pointer encoding (as in DWARF) that the transforms
change is one of 2, 4 or 8 bytes (low four bits 2, 3, 4, A, B or C), absolute
or relative to its own position (high four bits 0 or 1); a relative pointer
is taken as its value plus its position. The decoder restores kinds 5 and 8
before 6, 7 and 9, which read pointers in them; the encoder transforms them
after.

* `.eh_frame` (kind 5): records from the start of the region, each a 4-byte
  length and that many bytes, the first 4 of them an id. The walk ends at a
  length below 4, at FFFFFFFF, at a record that does not end inside the region,
  and at an FDE whose CIE is not a CIE before it in the region. Id 0 starts a
  CIE: version 1 or 3, an augmentation string of at most 8 letters starting with
  `z`, two LEB128 numbers, the return address register (a byte in version 1, else
  LEB128) and the LEB128 length of the augmentation data; then per letter after
  the `z`, `R` and `L` an encoding byte, `P` an encoding byte and a pointer in
  that encoding (FF: none), `S`, `B` and `G` nothing. Any other letter, an `R`
  encoding the transforms do not change, or such an `L` encoding (other than FF),
  leaves the FDEs of the CIE alone but for their id. Any other id starts an FDE
  and is the distance back from the id to its CIE: it becomes the CIE's distance
  from the start of the region plus 1. In an FDE of a CIE with an `R` encoding of
  *b* bytes, the function start that follows the id becomes its distance from
  the end of the function of the FDE before (start + the *b*-byte size that
  follows it; 0 before the first). When the CIE has an `L` encoding of *c*
  bytes and the augmentation data after the size (a LEB128 length, then the
  data) holds *c* bytes or more, the LSDA pointer at its start becomes its
  distance from the LSDA pointer of the FDE before (0 before the first).
* `.eh_frame_hdr` (kind 6), when it starts 01 1B 03 3B: the FDEs of the kind 5
  regions give pairs (function start − region start, FDE position − region
  start) modulo 2^32, sorted by the first number as a signed number, then by the
  second; of pairs with the same first number only the first stays. The table at
  byte 12, of as many pairs as the 4 bytes at byte 8 say (at most (size − 12) / 8),
  holds each number less the number in the same place of the predicted pairs
  (0 past their end), modulo 2^32.
* `.gcc_except_table` (kind 7): the LSDA pointers of the FDEs of the kind 5
  regions, when their encoding is relative and they lead into the region,
  sorted; each LSDA is visited when it does not start before the end of the
  bytes the visit before read. An LSDA it changes starts FF, then a type table
  encoding (unless FF, followed by a LEB128 number), then 01 and the LEB128
  length of a call-site table that ends inside the region; each call site is
  four LEB128 numbers of at most 9 bytes (start, length, landing pad, action),
  and the visit stops at a call site that is not. The start becomes its distance
  from the end of the call site before (start + length; 0 before the first). A
  landing pad other than 0 becomes its distance *d* from the last landing pad
  other than 0 before it (0 before the first), and when *d* is 0 it becomes
  instead the distance of 0 from that landing pad. The bytes a visit reads end
  at the end of the call-site table, or where the LSDA turned out not to be one it
  changes.
* `.ARM.exidx` (kind 8): entries of two words. The function, a 31-bit offset in
  the first word, becomes its distance from the function of the entry before (0
  before the first). The second word, unless it is 1 or has bit 31 set, is a
  31-bit offset to an `.ARM.extab` entry, which becomes its distance from the
  entry of such a word before (0 before the first); when that distance is 1, the
  word becomes instead what 1 would have become.
* `.ARM.extab` (kind 9): the entries the second words of the kind 8 regions
  lead to, when 8 bytes of them lie in the region, sorted, visited as in kind 7.
  An entry whose first word has bit 31 set holds unwind instructions; the visit
  reads that word only. Otherwise the first word, a 31-bit offset to the
  personality routine, becomes the routine's position modulo 2^31; the top byte
  of the second word counts further words of unwind instructions, and the LSDA
  after them, when it starts in the region, gets the call-site transform of
  kind 7.

**Branch streams.** When a region has kind 4, the region table is followed by
three entries, for calls, jumps and conditional jumps in this order: a varint
holding twice the number of displacements in the stream, plus 1 when the
stream holds displacements rather than target positions; then, when that
number is not zero, a varint with the size of the packed stream and the packed
stream itself: a header byte with flag 8 or 16 (never 1) and its stream. The
main stream follows; it unpacks to the unpacked size less four bytes per
displacement. The encoder stores the targets of calls and the displacements
of conditional jumps, and codes jumps both ways and keeps the smaller.

**Field streams.** When a region has kind 10 or 11, the region table is
followed by eight entries, for the field streams in order: a varint with the
number of bytes of the stream; then, when it is not zero, a varint with the
size of the packed stream and the packed stream itself: a header byte with
flag 8 or 16 (never 1) and its stream. The main stream follows; it unpacks to
the unpacked size less the bytes of the field streams. A table never holds
kinds 4 and 10 or 11 together.

**XML documents (kind 12).** A region of kind 12 covers the whole unpacked
data and is the only one. The region table is followed by a varint with the
size of the main stream, a varint with the number of containers (at most 64),
and per container a varint holding twice its number of bytes, plus 1 when it
shares the shared stream; then, for each container that does not share it in
order, and last for the shared stream when any container shares it, a varint
with the size of the packed stream and the packed stream (a header byte with
flag 8 or 16, never 1). The shared stream holds the containers that share it,
one after the other. The main stream follows.

The decoder walks the main stream with this parser, writing the document:
content runs up to "<"; "<?" starts a processing instruction up to "?>",
"<!--" a comment up to "-->", "<![CDATA[" a section up to "]]>", any other
"<!" a declaration up to the first ">" outside square brackets (each up to the
end of the data when it does not end); "</" starts a closing tag up to ">";
"<" followed by a byte that is not white space, "/" or ">" starts a start tag,
any other "<" is content. A start tag has a name (up to white space, "/" or
">") and then, up to ">", white space, "/", other single bytes, and attributes:
a name (bytes other than white space, "=", ">", "/", quotes), optional white
space, "=", optional white space, and a value in double or single quotes. Open
elements form a stack of at most 65,536 names: a start tag pushes its name
unless the last byte before its ">" that is not white space is "/"; a closing tag whose name is the innermost one pops it, and
one that names an element among the 64 innermost pops up to it. Two bytes of
the main stream stand for what the encoder took out: 01 in content for the
closing tag ("</", name, ">") of the innermost open element, which it pops;
02 right after the opening quote of a value for the next value of the
attribute's container, which ends at a 00 there. Containers are numbered by
the first value of each attribute name; the 64th and later names share the
last container (63). A value whose closing quote is missing stays in the main
stream, with the rest of the data. The encoder transforms documents that
start with an XML declaration (after a UTF-8 byte order mark and white space)
and hold no byte 00, 01 or 02; containers of fewer than 4 KiB share the
shared stream, and documents of fewer than 256 KiB, and every document at
level 4, are also coded as they are, the smaller kept.

**Source text (kind 13).** A region of kind 13 covers the whole unpacked data
and is the only one. The region table is followed by a varint with the size
of the transformed text, to which the stream unpacks; with token cells (header
flags 8, 16 and 1, below) the table follows byte 0 the same way and the token
cell stream follows it. The transformed text has as many lines (ended by 0A)
as the text, and each line stands for one line of the text:

* an empty line for an empty line;
* 07 followed by a line for that line as it is;
* a byte *r* from 01 to 03 followed by a line for the line with the indent of
  rank *r* in front, and any other line for itself with the indent of rank 0
  in front (such a line never starts with a space or a tab).

The indent of a line is its leading spaces and tabs; a line with nothing else
is blank. The decoder ranks four predictions of each indent, from the lines
before and from the rest of the line, which it reads first:

1. *from line*: the base is the indent of the line that opened the innermost
   open bracket, or no indent when no bracket is open or the line starts with
   "#"; none inside a block comment or a raw string;
2. *from column*: the base is that indent followed by spaces up to the column
   just after the innermost open bracket when it is "(" or "[";
3. *previous*: the indent of the last line that is not blank;
4. *none*: no indent.

A base gives a prediction once a line of the same kind has had an indent that
starts with the base followed by copies of one byte (the change is that many
of that byte) or that the base starts with (the change is minus the
difference); the prediction is the base changed likewise, cut at no indent.
The kind of a line: inside a block comment, by whether it starts with "*";
inside a raw string; starting with "#"; otherwise how it starts ("}", ")",
"]", the word `case` or `default`, `public`, `private` or `protected` followed
by ":", "//" or "/*", "{", one of `< > & | + - * / ? : . , =`, anything else),
whether the last code byte before it that is not white space is other than
";", "{", "}", ":" (and "#" after a preprocessor line) — not counted for a
line that starts with a closing bracket — and, inside brackets, the innermost
open bracket ("{", "(", "[") with the first word of the line that opened it
(`namespace`, `class`, `struct`, `union`, `enum`, `switch`, `extern`,
`template`, anything else). Rank 0 goes to the prediction that has been right
most often for the kind, the first of the four in a tie; ranks 1 to 3 to the
other three in order.

After each line the decoder walks it: "//" ends the code of the line, "/*"
starts a block comment up to "*/", a double quote a string up to the next
unescaped one (a raw string up to its closing delimiter when the quote follows
"R" and "(" comes within 17 bytes), a single quote not after a letter or digit
a character literal; a line starting with "#" outside comments and strings is
a preprocessor line, continued while a line ends with a backslash (before any
carriage returns). Outside those, "{", "(" and "[" open a bracket (at most 256
stay open, the outermost dropped) and a closing bracket closes the innermost
one when it matches. The encoder transforms text that has no byte 01 to 07,
is text (as for text contexts) and loses at least 1/32 of its bytes to the
transform; texts of fewer than 256 KiB, and every text at level 4, are also
coded as they are, the smaller kept.

**Sensor data (kind 14).** Regions of kind 14 hold the samples of a camera
sensor: 16-bit numbers, two bytes each, behind a colour filter mosaic, either
Bayer (2x2 cells, two green cells on a diagonal) or a pattern of red, green and
blue that repeats every *n* samples both ways, 2 ≤ *n* ≤ 8 (X-Trans: 6); or
Fujifilm's lossless compression of such samples, or other cameras' packed or
compressed forms of them. A table with a region of kind 14, 15, 16 or 17 holds
no other kinds than these four. After the table come, for each region in order,
for kinds 15 and 17 a varint with the size of its code and the code (below), for kind 16
a varint with its size and its bytes as they are, for kind 14 a varint with its
width in samples (without bits 3 and 4 below, the region's size is a whole
number of rows of twice that many bytes), a layout byte (bit 0 set: the samples
are big-endian, else little-endian; bit 1 set, Bayer: the green cells are those
whose row and column add up to an even number, else to an odd one; bit 2 set: a
pattern, and bit 1 clear; bit 3 set: Fujifilm's compressed data, and bit 0
clear; bit 4 set: data a camera packed or compressed otherwise, below, and bits
0 and 3 clear; bit 5 set: the samples are coded by the quick picture coder,
below, either bit 2 clear and the width even, or bit 2 set and a pattern of 6
by 6; bit 6 set: the residuals are coded with
neural networks, below, and bit 5 clear; the other bits 0), with bit 2 a byte *n* and *n*² bytes with the
colours of the pattern row by row from the region's first sample (0 red, 1
green, 2 blue), with bit 3 the 16 bytes of the compressed data's header and the
colours that place its samples (36 for X-Trans, 6 rows of 6; 4 for Bayer), with
bit 4 a byte naming the coding (1 packed, 2 lossless JPEG, 3 Nikon's, 4
Olympus's, 5 Sony's, 6 Panasonic's, 7 Phase One's) and a varint with the size of
its parameters and the parameters, then a varint with the size of the region's
code and the code. The main stream follows; it unpacks to the unpacked size less
the regions' bytes, which are the bytes before, between and after the regions in
order.

With bit 4 the region's code holds the samples of a grid that the camera's data
fills, and the decoder writes that data again from them:
[src/raw_codecs.hpp](src/raw_codecs.hpp) is the definition, with
[lossless_jpeg.hpp](src/lossless_jpeg.hpp),
[nikon_coding.hpp](src/nikon_coding.hpp),
[olympus_coding.hpp](src/olympus_coding.hpp),
[sony_coding.hpp](src/sony_coding.hpp),
[panasonic_coding.hpp](src/panasonic_coding.hpp) and
[phase_one_coding.hpp](src/phase_one_coding.hpp). In short: the data is pieces
(strips, tiles or rows) on a grid, in the file's order row by row, column by
column or as listed, each with the bytes before its data (a lossless JPEG
frame's markers) and after it up to the next piece kept as they are; the samples
leave out the low bits that are 0 in all of them. Packed data holds each row in
a given number of bits per sample, in one of four bit orders, its rows padded or
not. Lossless JPEG frames fill their tile row by row, or two by two for four
components; Canon's fill vertical slices. Nikon's data is coded with one of its
six tables from given starting predictions; Olympus's, Sony's, Panasonic's and
Phase One's with their own codes. Where the samples do not settle what the
camera wrote (which place of two holds a block's largest value, a larger shift
or bit length than needed, a step of 0 that keeps a value), the parameters list
the exceptions. The data written again must be exactly the region's.

Writing it again need not take one core: the rows of Nikon's and Olympus's
data, and of a lossless JPEG frame of 2^21 samples or more, are coded on their
own from samples all known by then, so the decoder writes bands of rows on all
cores and joins their bits in order (a JPEG frame's are padded and stuffed after
that); the bytes are those written in one piece.

With bit 3 the region's code holds the samples of the compressed data, the
height its header gives, and the width either the image's (the samples past
it, up to the width rounded up to whole blocks, are then zero) or the rounded
width; the decoder encodes them into Fujifilm's data again:
[src/fuji_coding.hpp](src/fuji_coding.hpp) is the definition. In short: the
header, the size of each block's data, zeros up to a multiple of 16 bytes, and
the blocks, vertical strips of the image coded on their own, each padded with
zeros to a multiple of 16 bytes. A block is coded in groups of 6 rows, as 12
lines of one colour each (red and blue a line per two rows, green a line per
row), in 6 passes of two lines, with predictions from the lines above and
adaptive Golomb-Rice codes in 41 contexts.

A region's code is a varint with its number of bands, a varint per band with
the size of the band's range code, then those range codes (the LZMA-style coder
of the context model, without its leading zero byte). The bands are runs of
whole rows from the top, *r* rows each and the last one shorter, where *r* is
the height divided by *b* = ⌊*s* / 2^21⌋ for *s* samples (at least 1, at most
64), rounded up to a multiple of the period (2 for Bayer, else *n*). Each band is coded on its own, from fresh
models, so the decoder can work on all of them at once. Its samples are coded
row by row, left to right, as residuals from a prediction made from samples
already coded in the band; [src/sensor_coding.hpp](src/sensor_coding.hpp) is
the definition. In short: ten sub-predictions of each sample (from the nearest
greens for a green sample, and for the other colours from the nearest samples of
the same colour, alone and corrected by the change of the greens beside them)
are blended with weights of 2^40 / *e*², where *e* is 1 plus each
sub-prediction's error at the samples of the same colour to the left and above
plus half of those at the two diagonal ones above; a running bias per context
is added. The residual's magnitude is coded through a value model (an exponent
tree and four bits below the leading one, the rest at probability one half) and
its sign through a counter keyed by the sign before; both are chosen by the
context: the colour (green, other colour on even rows, on odd rows), the
prediction in half octaves (the top 12 of 32) and a bucket of the residuals at
those neighbours. Samples in the first two rows of a band, the first four
columns or the last three are predicted by the nearest sample of the same
colour to the left, else above, else 0, with a fixed bucket.

With bit 5 the region's code is that of the quick picture coder, defined with
kind 22, for a mosaic: a byte with the bits of a sample (2 to 16, the samples
counted from the middle of that range), then for each band but the last a
varint with the size of its code, then the codes. The bands are ⌊*s* / 2^20⌋
(at least 1, at most 64) of as many rows each as it takes to share the height
out, rounded up to an even number (with a pattern, to a multiple of 6). A
pattern's rows are coded as pictures of 6 channels, ⌈*w* / 6⌉ pixels wide, the
last pixel filled up with copies of the row's last sample.

With bit 6 of the layout byte, which the encoder sets for every region that
the quick picture coder does not take (and not with `-s`), two small neural
networks, one for the greens and one for the other colours, say
how the residual is distributed; the prediction, its contexts and all they learn
from stay the same. [src/sensor_network.hpp](src/sensor_network.hpp) is the
definition and [src/sensor_network_weights.hpp](src/sensor_network_weights.hpp)
holds the weights. The networks have layers of 64, 32 and 32 and three outputs
(17,606 weights in all, 17 KB) and are computed in integers like the pixel
networks of PNG images (below). What they see is relative to the size the
residual is expected to have: the mean magnitude of the residuals of its context
so far (their sum and number are halved whenever the number reaches 256) and of
four residuals more, each as large as the mean at the four neighbours above,
left and above counted double; in sixteenths, and at least 4 of them. Their
inputs are, as sixteenths of that size clipped to −127..127: the ten
sub-predictions and 25 samples of the same colour around a green (23 around a
red or blue) minus the prediction; 12 samples of each of the other two colours
(18 greens and 8 of the third colour), up to 6 rows above, 8 columns to the left
and 6 to the right, minus the mean of the nearest 4 (8 for the greens) of their
own; and the residuals at 17 neighbours. Two linear predictors per colour learn
from these 76 inputs while coding: their weights, with 20 fractional bits, start
at 0, and after each sample move by each input times the predictor's error
(clipped to ±64), shifted right by 3 in one and by 6 in the other; what they
predict for the residual is two inputs more. Eight last inputs give, as
logarithms, the sizes of the residuals at four distances and of the prediction
against the expected size, and that size; and whether the prediction is 0 and
the parity of the row. The outputs are a correction of the prediction, in 1/256
of the expected size; the spread, exp(*i* / 16) / 2 of it, *i* from −96 to 96;
and the share, in 1/256, of the normal distribution with 1.7 times the spread as
its standard deviation in a mixture with the logistic distribution of that
spread, both from tables like that of the pixel networks.

The residual is then coded as its magnitude and its sign. The magnitude's
exponent (its bit width) starts at the one residuals of this spread have most
often: one bit says whether it reaches that, and one bit more for each exponent
further up or down. Each of these bits is mixed from a counter, chosen by the
context, the exponent and the direction, and the mixture's probability of the
bit given the bits before. The four bits below the leading one take the
mixture's probability alone, the rest even odds, and the sign is mixed from the
counter described above and the mixture's probability. Samples in the first six
rows of a band, the first eight columns or the last seven lack some neighbours:
their magnitudes go through a value model chosen by the expected size in quarter
octaves, and their signs through the counters. The networks were trained on 6.2
million samples from 524 public-domain (CC0) raw photographs of 490 camera
models from raw.pixls.us.

A pattern is coded the same way with other sub-predictions, made per place in
the pattern from the nearest samples of the same colour already coded (up to
12 within 6 rows above and 6 columns either side, nearest first): the nearest,
the second, the mean of the first 2, 4 and 8, least-squares planes through the
first 4, 6 and 10 (weights with 12 fraction bits, computed with integers), the
first plus the second minus their parallelogram's fourth corner when it is
there, and for red and blue the nearest corrected by the change of the greens
left, above left, above and above right of both; for green, the mean of the
nearest and the 4-point plane. Errors are taken at the first four neighbours.
The colour class of the context is red, blue, green with a green beside it, or
another green. Samples within 7 rows of the top of a band or 7 columns of an
edge, and places with fewer than 10 such neighbours, take the nearest sample
of the same colour inside the band, or 0.

With bit 6 a pattern's residuals go through the networks as a Bayer mosaic's
do, with a pair of networks of their own
([src/sensor_network_pattern_weights.hpp](src/sensor_network_pattern_weights.hpp),
the same shape and the same tables) and with the samples they see chosen per
place in the pattern: the nearest of its own colour already coded, 25 around a
green and 23 around a red or blue; around a green the nearest 12 reds and 12
blues, around a red or blue the nearest 18 greens and 8 of the third colour;
all within 6 rows above, 8 columns to the left and 7 to the right, nearest
first (by the square of the distance, then row by row from the top, left to
right). Where a colour has fewer, the nearest of that colour fills the rest (the
sample to the left when there is none).
The colour the linear predictors and the networks take is green, red or blue;
the eighth last input is still the parity of the row. These networks were
trained on 6.2 million samples from 488 public-domain (CC0) raw photographs of
82 scenes of the RawNIND dataset, taken with Fujifilm X-T1 and X-T2 cameras.

**JPEG images (kind 15).** A region of kind 15 is a JPEG image of the kind
cameras, phones and the previews in raw files hold: sequential DCT with
Huffman codes (markers C0 and C1), 8-bit samples, 1 to 4 components with
sampling factors of 1 to 4 and at most 10 blocks per MCU, every component in
one scan, with or without restart markers. The region runs from the first
marker after the start of image marker and the application segments (APPn,
COM) that follow it, up to and including the end of image marker; the start
of image marker and the application segments stay in the main stream. The
region's code is a varint with the size of its marker segments up to and
including the start of scan, those segments as they are, a byte with the
restart marker after the last MCU (0 for none, 1 to 8 for D0 to D7: some
encoders write one), a varint with the number of bands, a varint per band
with the size of its range code, then those range codes. The decoder writes
the entropy-coded data from the coefficients the way the standard describes
(a DC difference from the component's block before, reset at each restart;
ZRL only before a non-zero coefficient; EOB after the last non-zero one unless
it is the 63rd), each restart interval and the scan padded with 1 bits, the
restart markers D0 to D7 in turn, then the end of image marker; the encoder
takes only images whose data is exactly that.

A region of kind 15 may also hold a progressive JPEG image (marker C2) with
8-bit samples and components as above, its coefficients written in several
scans, each of a band of frequencies and some of their bits. The scans must
follow each other as the standard allows (each coefficient first coded once,
then refined a bit at a time; each component's first DC scan before its AC
scans), the quantisation tables must come before the first scan, and between
scans only Huffman tables, restart intervals, comments and application
segments may come. The code is a varint with the size of the marker segments,
those segments as they are without the entropy-coded data between them (up to
and including each scan's start of scan, then those after the last scan);
per scan a byte with the restart marker after its last MCU, for a refinement
scan of AC coefficients a varint with its limit of waiting correction bits
(below), a varint with the number of its exceptions and a varint per
exception (the first its block, each other the blocks after the one before);
then the bands of the image's final coefficients, as above. The decoder
writes each scan from the coefficients as the standard describes. The one
choice left to an encoder is where an end-of-band run ends, a run of blocks
with nothing more to code in the band, written as one code: a run ends before
a block with codes of its own, at a restart and at the end of the scan;
otherwise the decoder ends it when it reaches 32,767 blocks and, in a
refinement scan, when more correction bits wait to be written with it than the
scan's limit (937 as libjpeg has it; the encoder chooses the limit that fits
the image best), except after the blocks listed as exceptions, where it does
the opposite. Unpacking a progressive image holds all its coefficients, 128
bytes per block, where a sequential one is written band by band.

The bands are runs of whole MCU rows: *b* = ⌊*B* / 2^16⌋ bands for *B*
blocks (at least 1, at most the number of MCU rows), band *i* starting at MCU
row ⌊*R* · *i* / *b*⌋ of *R*. Each band is coded on its own, from fresh models,
component after component in the order of the scan, each component's blocks
row by row; [src/jpeg_coding.hpp](src/jpeg_coding.hpp) is the definition. In
short: every decision is binary, its probability made by a mixer from two to
three adaptive contexts. Per block come the count of its inner non-zero
coefficients (neither frequency 0); its inner coefficients in zigzag order up
to the last non-zero one (whether zero, the bit width in unary, the bits below
the leading one, the sign), in contexts of the position, the non-zero ones
still to come, the size of the same coefficient in the blocks above, to the
left, above left and above right, and of the coefficients above and to the
left of it in the block; its first row and first column, each coefficient in
contexts of a prediction from the block above (left): the pixels at the
boundary continue the neighbour's last two rows (columns) with their
gradient, which, the inner coefficients known, gives the row's (column's)
coefficients; and the DC coefficient as the difference from the mean of such
estimates from every row and column at the boundaries, keyed by their spread.

**PNG images (kind 17).** A region of kind 17 is the IDAT chunks of a PNG
file, from the length field of the first to the end of the CRC of the last;
the signature, the image header and the other chunks stay in the main stream.
The file holds an image of 8- or 16-bit samples, grey, grey and alpha, RGB or
RGBA (colour types 0, 4, 2 and 6), not interlaced, whose IDAT chunks follow
each other and hold one zlib stream. The region's code is the image header's
width and height as varints and its bit depth and colour type, a byte each; a
flags byte (bit 0: the IDAT chunks' CRCs follow, 4 bytes each, since they are
not those of the chunks; bit 1: the zlib stream's Adler-32 follows, 4 bytes,
for the same reason; bit 2: the chunks' lengths are listed one by one; bit 3:
the pixels are coded with the pixel networks, set for every 8-bit image and
never for a 16-bit one; bit 4: the pixels are coded in small bands, below;
bit 5: they are coded by the quick picture coder, with bits 3 and 4 clear; the
other bits 0); a varint with the number of IDAT chunks, then as varints
either the length of every chunk (bit 2) or, when there are two chunks or
more, the length each chunk but the last has and then the last one's; the
CRCs and the Adler-32 the flags call for; the zlib header's two bytes; a
varint with the number of bytes after the zlib stream in the IDAT data and
those bytes; a varint with the size of the deflate code and that code; a
varint with the size of the filter code and that code; then the pixels'
code. The decoder decodes the pixels, filters each row with its filter type
as PNG defines them, writes the deflate stream from those bytes, the Adler-32
and the bytes after it, and cuts the IDAT data into chunks of those lengths,
each with its type and CRC. The encoder takes only chunks whose data comes
back exactly so.

The deflate code is a byte with the replay's level (1 to 9, four bits), its
strategy (0 default, 1 filtered, 2 Huffman codes only, 3 run lengths, two bits)
and bit 6 for a stream in pieces (bit 7 is 0), a byte with zlib's memory level
(8 or 9) and, above it, the window's bits (8 to 15, from the zlib header), then
a range code, or the pieces;
[src/deflate_coding.hpp](src/deflate_coding.hpp) is the definition.

A stream in pieces has a varint with their number (two or more), for every
piece after the first a varint with the decompressed bytes of the piece before
it, for every piece but the last a varint with the size of its range code, then
the range codes. A piece is a run of whole deflate blocks, coded with fresh
models as a stream of its own, the last one with the bits after the last block;
its replay starts with the window before the piece in the hash chains and no
match pending, which is how zlib stands after a match that ends there. That is
all a replay needs at the levels that search lazily (4 to 9, default and
filtered strategy), the slow ones and the only ones that may be in pieces. The
encoder cuts at the first block boundary 512 KiB or more after the cut before.
Pieces are coded and unpacked on all threads, and cost some ten bytes each.

 The replay
is zlib's encoder with these settings: its hash of three bytes and chains of
the earlier positions with the same hash, its chain, lazy, good and nice
lengths, its lazy matching, its block size and the Huffman trees it builds.
It follows the stream's own tokens (literals and matches), predicting each
from the state zlib would be in had it written the tokens before. In short:
the range code holds the number of blocks; per block its type, for a stored
block its padding bits and size, for another its number of tokens unless it
is the last (whether it equals the one before, else the number); each token:
whether the replay predicted it, else whether it is a match, its length
(whether it is the predicted length, else the length) and its distance as its
rank among the chain's positions that match at least as long, up to 8,192 of
them in chain order, or, when the chain does not reach it, the distance
itself; for a block with codes of its own, whether its code lengths are those
zlib builds from the block's symbol counts and whether its header writes them
as zlib does, else the lengths and the header; then the bits after the last
block. All of it through adaptive bit models. The encoder tries the replays
on the first tokens, up to 8,192 of them and no more than decompress into 32
KiB (every level with memory levels 8 and 9, levels 4 to 9 also filtered, and
level 1 with run lengths and with Huffman codes only), those of the level the
zlib header names first, and takes at once one whose code of them is small (16
bytes and a 256th of a byte a token); otherwise it keeps the cheapest of the
three cheapest on the first tokens, up to 65,536 of them and 128 KiB. Replays
that other streams of the same document took (PDF documents, below) are tried
before the others: the cheapest of them on the first tokens is taken when that
code is small and its code of the whole stream is small too (18 bytes and a
256th of a byte a token); otherwise the search runs as well, and the smaller
code is kept.

The filter code holds each row's filter type (0 to 4) through the range coder,
in the context of the one before. The pixels' code is a varint with the number
of bands, a varint per band with the size of its range code, then those range
codes: *b* = ⌊*S* / 2^21⌋ bands for *S* samples (at least 1, at most 64 and
the number of rows), band *i* starting at row ⌊*H* · *i* / *b*⌋ of *H*, each
coded on its own, from fresh models, or, with small bands, *b* = ⌊*S* / 2^19⌋
(at most 12) with every band after the first starting from the models as the
first left them; the encoder takes small bands for images of 2^20 to 2^23
samples, which unpack two to three times as fast for up to 0.5% more. A band
is coded pixel by pixel, the green channel first
in a colour image; [src/image_coding.hpp](src/image_coding.hpp) is the
definition. In short: each sample is predicted by 12 sub-predictions (the
neighbours left, above, above left and above right, gradients and means of
them, and for the channels after the first the same neighbours corrected by
how the first channel changes from them to this pixel), blended with weights
that fall with the square of each one's errors at the neighbours, and corrected
by the running bias of its context. The residual's bit width is coded in unary
and its first three bits below the leading one, each bit mixed from three
contexts (the size of the residuals and the texture around it; the residuals
left, above and diagonally apart; the spread of the sub-predictions and the
predicted value), the other bits at even odds, then its sign. A table keeps
the pixel that last followed each combination of the four neighbours left,
above left, above and above right; once the same pixel has followed them
twice, each of its samples is first offered with one bit.

With bit 3 of the flags, small neural networks also predict the first three
channels in coding order of an 8-bit image (green, red, blue; for grey and
grey-and-alpha images the first only; alpha is coded as above);
[src/pixel_network.hpp](src/pixel_network.hpp) is the definition and
[src/pixel_network_weights.hpp](src/pixel_network_weights.hpp) holds the
weights. There is one network per channel, with layers of 64, 64 and 32 and
two outputs (25,638 weights in all, 25 KB), computed in integers only: int8
weights times 8-bit inputs into 32-bit sums, a bias and a multiplier with 24
fractional bits per output, clamped to 0..255. The inputs for the channel coded
*k*-th are, clipped to −127..127: the 15 samples of the causal window (three
to the left, the row above from three left to three right, the row two up from
two left to two right) of each channel coded so far, this one included, minus
that channel's median edge reference (the median of left, above and left + above
− above left, with left taken as above in the first column, above as left on
the band's first row and 128 at its first pixel; 0 for samples outside the
band); the residuals of the channels
before it at this pixel against their references; its own reference minus 128;
64 on the first row of the band and 64 in its first column. The two outputs
give the mean, in sixteenths of a sample, and the scale exp(*i* / 16 − 3), *i*
from 0 to 144, of a logistic distribution of the sample, whose distribution
function comes from a table of the logistic function at steps of 1/64 times
2^31, linear between its points; all values below 0 belong to 0 and all above
the largest to the largest. From it the coder takes, for every bit it codes
of the residual's magnitude (each unary step of the bit width, each of the
three modelled bits below the leading one) and for its sign, the probability
of that bit given the bits before, and mixes it with the three probabilities
of the contexts as one more input (a mixer of its own for these bits). The
networks were trained on crops of 613 public-domain (CC0) raw photographs
from raw.pixls.us developed to 8-bit sRGB, at full, half and quarter size.

**PDF documents (kind 18).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 18, the whole
unpacked data. The table of the zlib streams follows: a varint with the size of
the transformed input (the input with each stream's zlib data replaced by the
bytes it decompresses into; at most 16 times the unpacked size and 64 MiB, and
below 2^32), a varint with the number of streams (one or more), then per
stream, in order: a varint with the number of bytes kept as they are between
the end of the stream before (or the start) and the stream's zlib header,
counted in the transformed input; a varint with the number of bytes it
decompresses into (one or more); a flags byte (bit 0: the zlib header is that
of the stream before; bit 1: the Adler-32 check is not that of the
decompressed bytes; bit 2: the deflate code names the replay of the stream
before; the other bits 0); the zlib header's two bytes unless bit 0; the check's
four bytes, most significant first, if bit 1; a varint with the size of the
deflate code and the code (as for PNG images, above), without its first two
bytes if bit 2. Then a whole packed stream, with its own byte 0, that unpacks
to the transformed input; it is never itself a stream of byte 0 = 17 whose
table's one region is of kind 18, 19 or 20, though it may be one of kind 21,
22 or 24. The decoder unpacks the transformed
input, writes each stream's deflate data from its decompressed bytes and its
code, on all cores, the longest first, and puts the input together: the bytes
kept, then per stream its zlib header, its deflate data and its check.

The encoder looks for streams in input with `%PDF-` in it, after the first
`%PDF-`: after each `stream` keyword that does not end `endstream`, followed by
a carriage return, a line feed or both, two bytes that make a zlib header of
deflate data without a preset dictionary, unless `endstream` follows within 80
bytes, too few to pay for a code. It codes the four longest streams of
each window size (by the distance to the next stream) side by side, trying
every replay, and then the others side by side, the longest first, trying first
the replays the first ones took, those that took the most decompressed bytes
first. A stream is taken when its deflate data comes back exactly, its 4-byte
check follows, its deflate code and 6 bytes are at most an eighth of its bytes,
and, except with context models, when it decompresses into less than 8 times
its size: data that deflate packs that well packs little better decompressed,
at many times the time. Streams are taken in order, none overlapping the one
before or running across the start of a joined file, while the transformed
input stays within its limit; the starts of joined files move with the
streams before them. The transformed input is coded as any other input,
except that the automatic coding codes its text both ways, with token cells
and with byte codes, and keeps the smaller, as for the decompressed members
of ZIP files: the decompressed streams of a document are text here and other
data there. The classic coding never transforms PDF documents.

**H.264 video (kind 19).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 19, the whole
unpacked data. The video table follows: a byte with the model version (1); a
varint with the size of the reduced input (the input without the slice data
taken out; at least 1 and below the unpacked size); a varint with the bit
width of the decision history (20 to 26, and at most the bit width of 24
times the unpacked size when above 20); a varint with the number of entries
(one or more), then per entry, in decoding order: a varint of zigzag(start -
end of the entry before) times 2, plus 1 for a parameter set, where start is
the place of the NAL unit's header byte in the reduced input and the first
entry's previous end is 0; a varint with the size of a parameter set, or with
the number of bytes of a slice's NAL unit before its slice data (two or more);
per slice, a varint with the number of bytes of slice data taken out. The
slices' places increase. Then a varint with the number of segments (one or
more, at most the number of entries), per segment a varint with the number of
entries it holds (the entries in order, all of them) and a varint with the
size of its code, then the codes. Then a whole packed stream, with its own
byte 0, that unpacks to the reduced input; it is never itself a stream of byte
0 = 17 whose table's one region is of kind 18, 19, 20, 21 or 22.

The decoder unpacks the reduced input, reads the parameter sets of the entries
from it in order to know those in force at the start of each segment, and
decodes the segments side by side, at most six at once, each with a fresh
model and a range decoder over its code. For each slice it reads the slice
header from the reduced input (it must end exactly where the entry says),
walks the macroblock layer, taking every decision from the model, and writes
the slice data with the standard's CABAC encoder; the first bytes of those,
escaped as the NAL unit needs after the header's last bytes, as many as the
entry says, go into the output after the header. The slice data's bytes after
them (an encoder's own end of the arithmetic code, cabac_zero_words) were never
taken out of the reduced input.

The model codes each decision with a probability mixed from twelve inputs:
CABAC's own probability (from the context's state), a slow and a fast counter
per context, counters by the context's count within the macroblock, by the last
four decisions, by the slice QP and slice type, by the decision before, and by
a detail of the syntax (coefficients so far, the previous level, the block), and
two matches into the history of decisions, each as a counter of how well it
predicted at its length and misses and as its prediction scaled by its length.
One match finds repeats through anchors: places whose rolling hash of the last
24 decisions has its top three bits zero. The other restarts each macroblock at
the place where the same macroblock started in the last frame of the same slice
type. A match follows the decision it predicts only while the decision's context
is the one being coded, and it survives up to eight differing decisions. Inside
a repeat of 64 decisions or more without a miss, one counter by the repeat's
length stands in for the mixer. Mixer weights are chosen by the context and the
two matches' predictions; a final map refines the mixed probability by context.
Bypass bins (signs, suffixes) get contexts of their own by the regular context
before them and their run; terminating bins and I_PCM samples have small models
of their own.

The encoder finds video in an MP4 or QuickTime file with an H.264 track (avc1 or
avc3, one sample description; the parameter sets of its avcC first, then each
sample's NAL units through the sample tables) or in an Annex B stream, in the
input or in each joined file. A slice is taken when it uses CABAC on a
progressive frame in 4:0:0, 4:2:0 or 4:2:2, its slice header is read, and its
macroblock layer is followed to the end; the encoder writes the standard CABAC
bytes of its decisions alongside and takes out as many of the slice data's bytes
as they reproduce. Segments start at a frame start once the segment before holds
its share of slice data: the input divided by six, or by a multiple of six that
brings the share near 4 MiB, at least 1 MiB (a size the decoder does not depend
on: with 192 MiB, a video of 27 MB packed 0.03% smaller at most and unpacked
five times as slowly); the history holds 24 decisions per byte of the longest
group of pictures (from one IDR picture to the next), within its limits. Videos
with less than 4 KiB of slice data are left as they are. The classic coding never
transforms video.

**ZIP and gzip files (kind 20).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 20, the whole
unpacked data. The table of the members follows: a varint with the size of
the transformed input (the input with each member's deflate data replaced by
the bytes it decompresses into, and for a gzip member whose trailer is
written again, its trailer removed; within the same limits as for PDF
documents), a varint with the number of members (one or more), then per
member, in order: a varint with the number of bytes kept as they are between
the end of the member before (or the start) and the member's deflate data,
counted in the transformed input; a varint with the number of bytes it
decompresses into (one or more); a flags byte (bit 0: the deflate code names
the replay of the member before; bit 1: the deflate data is followed by the
CRC-32 and the size (modulo 2^32) of the decompressed bytes, four bytes each,
least significant first, as in a gzip trailer, which the decoder writes again;
the other bits 0); a varint with the size of the deflate code and the code (as
for PNG images, above), without its first two bytes if bit 0. Then a whole
packed stream, with its own byte 0, that unpacks to the transformed input; it
may be a stream of kind 18, so that the PDF documents inside ZIP and gzip files
have their streams decompressed too, of kind 21, 22 or 34, or of kind 20 again, for
members inside members, as long as at most three streams of kind 20 nest, but
never one of kind 19. The decoder unpacks the transformed input, writes each member's
deflate data from its decompressed bytes and its code, on all cores, the
longest first, and puts the input together: the bytes kept, then per member
its deflate data and, with bit 1, its trailer.

The encoder looks for members anywhere in the input: after each ZIP local
file header (the signature `PK` 3 4, method 8, deflate, and bit 0 of the flags,
encryption, clear), at the end of its name and extra field; and after each
gzip member header (1F 8B 08, the reserved flag bits clear, extra flags 0, 2 or
4, a system of 0 to 13 or 255), past its optional fields. The sizes the
headers give are not used: a member's deflate data ends where its last block
ends, so members with data descriptors are found too, and so are members of a
ZIP file inside a tar file, joined to a program or stored inside another ZIP
file. The level hint for the replays comes from the ZIP flags (bits 1 and 2)
or the gzip extra flags; the window is 2^15 bytes. As for PDF streams, the
encoder codes the four longest members (by the distance to the next start)
side by side with every replay, and then the others side by side, the longest
first, trying first the replays the first ones took. A member is taken when
its deflate data comes back exactly and its deflate code and 6 bytes are at
most an eighth of its deflate data, whatever it decompresses into: members are
mostly whole files that deflate packed, and even data that deflate packed very
well packs smaller decompressed, in little more time. A member whose deflate
data is one stored block (its first byte's three low bits 001) is not taken:
its bytes are there as they are, and members inside it are found directly.
Members are taken in order, none overlapping the one before, none running
across the start of a joined file, while the transformed input stays within
its limit; the starts of joined files move with the members before them. The
transformed input is then transformed again, looking for members only inside
the decompressed bytes of the members just taken (a ZIP file deflated inside
another, a Java package inside an Android library), up to three transforms
in all. The transformed input of a transform is coded as any other input,
except that the automatic coding codes its text both ways, with token cells
and with byte codes, and keeps the smaller, as for XML documents: the
decompressed members mix XML, text and other data, and which way packs them
smaller varies from file to file. The classic coding never transforms ZIP or
gzip files, and no coding looks for members in an input whose H.264 video it
takes (kind 19).

**Numbers (kind 21).** Byte 0 is 17 (byte codes and code regions) whatever the
coding, and the table holds one region of kind 21, the whole unpacked data.
The table of the numerals follows: a varint with the size of the skeleton
(the input with one byte, the mark, in place of every numeral taken); the
mark, a byte value the input does not use; a varint with the number of
numerals taken (one or more, as many as the skeleton has marks); a varint with
the size of their code, and the code. Then a whole packed stream, with its own
byte 0, that unpacks to the skeleton; it never holds a region of kind 18, 19,
20, 21, 22 or 24 itself, while the stream inside a kind 18, 20, 22 or 35 region,
and either stream inside a kind 24 region, may be of kind 21. The decoder unpacks the skeleton and walks it: the bytes between
marks go to the output as they are, and for every mark the next numeral is
read from the code and written as text.

A numeral is an optional sign (`-` or `+`), digits, and optionally a point
and more digits, of at most 18 digits in all. It is coded as a value (its
digits as one whole number, with its sign), the number of digits after its
point, and how it is written: the number of digits before the point (more
than the value needs when zeros fill them up, none in `.5`) and whether a plus
sign stands. The code is one stream of the range coder of the context models,
its bits adaptive (the counters of the PNG and deflate codes, with a limit of
30) or plain. Everything is computed in whole numbers; values with different
numbers of digits after the point are brought to the same number first,
rounding halves away from zero.

*Lanes.* The model keeps a record, a lane, for each of four roles of a
numeral, found by hashing what the skeleton shows before its mark: the first
12 bytes of its line up to the line's first mark, with its place in the line
(the byte before the mark, and how often that byte stood in the line before
it); the place alone; the bytes since the mark before, up to 16; the byte
before alone. A lane holds its last value and number of digits after the
point, its last step (the last value less the one before), the distances of
its last value from the three numerals before that one, how its numerals are
written, the outcomes of its last guesses, and a score for each of 27
predictions: 64 times the bit length of the prediction's miss, averaged with
a weight of a quarter for the newest. A lane of the second role that has been
used 32 times gets a history of its last 32,768 values (at most 64 lanes do).

*Predictions.* Per lane, its last value, and its last value plus its last
step; each of the 12 numerals before; each of the nearest 3 of them plus the
distance it had from the last value of the lane named first below (in a
table, the plane through the left, upper and upper-left neighbours); for a
lane with a history, once a row length is found for it, the value a row
back, the plane through that value, the value before it and the value before
the last one, and with a layer length the block through the layer; and 0.
The lane named first is the one with the lowest score of any prediction, and
its number of digits after the point is the one all predictions are made
with. The best prediction is the one with the lowest sum of scores over the
lanes found, and the second best the next that offers another value. A
history is searched when it holds 64 values, then each time it has doubled,
and from 65,536 on every 65,536 values: among its newest 16,898 values, the
row length from 2 to 8,192 whose plane predictions miss by the fewest bits
over the newest 512, if that is a quarter of a bit per value fewer than for
the last value and for the last value plus the last step; then the layer
length, greater than the row length, whose block predictions miss by a
quarter of a bit fewer again. The same search looks for a hidden grid: the
smallest of 63, 64, 127, 128 and so on up to 2^20 of which 63 in 64 of the
newest 512 values (below 2,048 in size) are whole multiples of its inverse,
rounded half to even to the 3 to 9 digits after the point they are written
with, as a table of 16-bit numbers saved as decimals has them; a grid counts
only if its step is at least 4 units of the last digit. On a grid, the best two predictions move
to the nearest multiple.

*Coding a numeral.* First the exact guesses, each one bit, until one is
right: the numeral at the place where an earlier run of numerals goes on
(the place after the last time the four numerals before stood together; the
run is followed until it has missed four numerals in a row, and gives way
after a miss to another place the four numerals point at); the numeral that
followed the two numerals before the last time; the best prediction; the
numeral that followed the numeral before; the second best prediction. A guess
that offers the same value as an earlier one is not asked. If none is right,
one bit says whether the value is named by its rank among the values used
lately (0 for the latest; its bit length through a tree, one bit under the
leading one, the rest plain) or by its distance from the best prediction:
first whether the number of digits after the point is the expected one (if
not, it follows through a tree), then, on a grid and with a value on it, one
bit saying so, after which the distance is counted in multiples; the sign of
the distance, its bit length through a tree chosen by the score of the
prediction, its two bits under the leading one and the rest plain. Then how
the numeral is written: for a value of 0 whether a minus sign stands,
otherwise for a value that is not negative whether a plus sign does, and
whether it has the expected number of digits before the point (that of the
place the same value was found at, or the lane's); if not, the number
follows through a tree. The model starts afresh every 4,194,304 numerals.
[src/number_coding.hpp](src/number_coding.hpp) has the contexts of every bit.

The encoder decides alone which numerals it takes, as the decoder only puts
one numeral in for every mark. It takes them from an input that has an unused
byte value, per joined file only where at least one byte in ten is a digit,
and only if 64 or more are taken. Digits stay in the text in words of six or
more hexadecimal digits with a letter among them (hashes, colours; not in
digits, one `e` and more digits, a number with an exponent, whose two parts
are two numerals) and in runs of 32 or more letters, digits, `+` and `/` with
four or more letters (base64 data, long names). No numeral runs across the
start of a joined file. The mark is the first unused byte of `~`, `` ` ``,
`^`, `|`, `@`, `$`, `#`, then of the control bytes from 127 down without tab
and line ends, then of the bytes from 255 down, so that the skeleton of a
text is still text. The skeleton is coded as any other input, on one thread,
while the input as it is is coded on another, and the smaller of the two
streams is kept. Only where four ninths or more of the skeleton are marks, as
in a table of nothing but numbers, the automatic coding codes it with byte
codes: it is the same few bytes over and over, each a token of its own, which
byte codes pack as small as token cells do and unpack in far less memory. The classic coding never takes numerals out, and no coding
does in an input whose H.264 video it takes (kind 19).

**Words with classes (kind 23).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 23, the whole
unpacked data. The word code follows to the end:
[src/word_coding.hpp](src/word_coding.hpp) is the definition. In short: a
version byte (6; 12 after the primer; 8 beside a coder of bytes; 13 beside it
after the primer; 10 with the table as well; 7, and 8 with the flag 16, in codes
after the first primer; 5 in codes written before the recall of the tokens
before, 4 before scales below zero, 3 before the structure of the text, 2 before
the network, 1 before the scale and the second spelling, all still read); a flag
byte (1: line breaks that stand for a space are flagged after the next word; 2:
line breaks are CR LF; 4, from version 6 on: the separators recall the
separators before as the words recall the words; 32, only after the primer: the
list of words is asked; 64, from version 6 on: the renamed repeat votes); from
version 2 on, a byte with the scale (0 to 6): the limits of the tables' sizes
are raised by that many doublings; from version 5 on a signed byte (−6 to 6),
which below zero lowers them by that many doublings, for unpacking in less
memory (at −6 the tables of a long text take 49 MiB instead of 700 to 840); a
varint with the number of separator-and-word pairs; the class tree of the
separators, then that of the words, each a varint with the number of classes
and, per class in the order of the tree's leaves, a byte with the length of its
code and a byte of flags (1: the class holds one type; 2: the class of the types
that come once); then the decisions of a binary arithmetic coder to the end.
Version 12 is version 6 after the primer
([src/word_primer.hpp](src/word_primer.hpp): the text, its class trees and the
class of each of its separators and words, all part of the format, which a test
holds to their sums): the decoder codes the primer first, as an encoder whose
output goes nowhere, and then reads the text; the count of pairs is that of the
text alone, and in place of the two class trees stand the primer's separators,
then its words, that change their class for this text: a varint with their
number, then, in bits, per move the types passed since the last one, plus one,
in Elias's gamma code, and the class in as many bits as the largest class needs,
filled up to a whole byte. The encoder moves a word that has a class only if
that saves 24 bits or more, by the pairs of neighbouring classes. With flag 32,
which codes of version 13 may have too, both coders ask the list of words
([src/word_list.hpp](src/word_list.hpp), its packed form
[src/word_list_data.hpp](src/word_list_data.hpp), part of the format, which a
test holds to its sums) from the first word of the primer on. The text is
separators and words in turn; a token is its class code, its place in the class
(or a new type, which is then spelled; a rare type is always spelled), and for a
word in lower case its case form; all decisions are mixed from adaptive
predictions in integer arithmetic, from version 3 with the votes of a small
network on the path and the place, which learns as it codes, from version 6 with
the two votes of the recall of the last 256 words (and with flag 4 of the last
256 separators): keys of 32 values in 8 bits, weights 2^(key · query − log2(age)
/ 2) to within 2^−12 of the largest, the weights of their inputs in the mixing
starting at zero; with flag 64 also with the vote of the renamed repeat (class
`RenamedRepeat`: keys of 8 tokens in two tables of as many entries as the
match's, the exact key tried first; its trust kept per kind of token, part of
the code and 96 states, starting at one half; in versions 6 and 12 its input in
the mixing starts at zero, in versions 8 and 13 it takes the spare input of the
votes).

Codes after another primer with another list of words, the first that archives
were made with, are read and no longer written: version 7 is version 12 and
version 8 with the flag 16 is version 13, but with the text and the classes of
[src/word_primer_first.hpp](src/word_primer_first.hpp) and the list of
[src/word_list_first.hpp](src/word_list_first.hpp). The two primers share the
parts that are the same in both.

Version 8 is the model of version 6 in finer steps, beside a second coder of the
same tokens, which spells each of them byte by byte from 32 contexts of bytes,
words and classes ([src/text_mixing.hpp](src/text_mixing.hpp)). The word coder
keeps 22 bits of every probability instead of 16, takes three votes of every
context instead of two (also what usually follows the last bits that its slot
saw), mixes them with six sets of weights, and has eight contexts more
(`FinePredictor`). The coder of bytes also remembers the fields of the text:
what stood in the same tag of a markup the last time, or in the same cell of a
line, by how many separators stand before it (`Fields`). The flags of version 8
say two things more (8: words are whole, not split at underscores and capitals;
16: it comes after the primer, and has the moved words in place of the class
trees; the version byte is then 13, which is refused without this flag). In
place of the arithmetic coder's decisions follow blocks, one per 256 KiB of
text: a varint with the bytes of a stack and the stack, an asymmetric numeral
system with a state of 64 bits and words of 32. For every token the decoder pops
which of the two coders has it, then the token as that coder takes it; the other
coder learns it too, and both say what it would have cost; the decoder pushes
the choice back with the chance it has now, which returns the bits that the
choice took. So a token costs what the sum of both coders' chances says, though
only one of them codes it. The two are chosen by how well each did on the tokens
before, by the class of the token before and by how long the bytes have
repeated. Types that come fewer than four times are rare here. It is written by
`-smax`, and by `-sN` where the time reaches (5.8 µs a byte); where the word
coder alone is as small, version 6 or 7 is written.

Versions 14 and 15 are version 10 and version 8 or 13 with a coder of bytes that
reads the structure of the text: 48 contexts instead of 32, and one more set of
weights, chosen by the kind of place in source code. Version 15 has the present
primer and list where flag 16 says that it comes after a primer. What it reads
it finds in the text before, the same way on both sides, so nothing is written
for it:

- A text that repeats an earlier one in other markup
  ([src/text_alignment.hpp](src/text_alignment.hpp)): a manual as SGML, as a web
  page and as a manual page. Letters and digits outside tags, entities, escapes
  and requests are a text of their own, in small letters without accents; the
  last 20 of them, or 12, or 6 near the place where the repeat was lost, find
  the earlier place, and the letter there is expected. What stood between two
  letters there, and how that was last written here, says the markup.
- The structure of source code ([src/code_state.hpp](src/code_state.hpp)):
  whether the place is code, a comment, a string, a character or a directive;
  the function whose arguments are written and which of them; and the type of
  the object whose field comes, by the last declaration of its name.
- The shape of source code ([src/code_shape.hpp](src/code_shape.hpp)): the signs
  of the statement so far, where a keyword is a sign, and so are any other word,
  any number and any string, whatever they say; the last two, three, five and
  eight signs, the statement before, the keyword that opened the block, the
  brackets that are open, and how far in the lines of this block start. What a
  program writes between its names follows from these as the code of a machine
  instruction follows from the codes before it, whatever the registers. The word
  coder has eight contexts of them too. After a name, its type and what last
  happened to it say what is done with it. In comments, in strings and where
  fewer than one sign of 16 is one of a program's, the contexts are pairs of
  words that are not neighbours, the last letters of the words before, and the
  first word of the sentence.
- The names in use there ([src/names_in_scope.hpp](src/names_in_scope.hpp)): the
  last 192 names of the code, or the last 32 fields of a type, each weighed by 19
  things known of it: what last happened to it (declared, given a value, called,
  asked for a field, indexed, passed), how long ago, in this function or not,
  whether its type fits, how often it came in ten kinds of places like this one
  and whether it was the last to do so there, and whether at this place of a
  statement of this shape the name came that was used as many names ago. A score is 2 to the sum
  of its weights; after each name every weight moves by how far the shares of
  the names it speaks for were off. The shares of the names that go on with the
  letters so far vote on every bit of the next one, against the chance, learned
  by the place, that the name is none of them. In code they are asked in place
  of the list of words.
- Columns in which each hexadecimal number stands once
  ([src/unused_numbers.hpp](src/unused_numbers.hpp)), as in tables of characters:
  the next value that has not come yet is expected.

With flag 128 a number may there also be as far from one of the eight numbers
before it as the last time at its place. `-smax` writes these versions: on 2 MB
of each, C headers pack 2.2% smaller, XML 3.3%, HTML 0.9%, manual pages 0.5%, an
encyclopedia 0.4%; the source archives of two programs 1.8 and 2.9%; a set of manuals with its sources and its web pages 16%.

Versions 16 and 17 are versions 14 and 15 with two memories of the text
([src/token_memory.hpp](src/token_memory.hpp)), one for the word coder and one
for the coder of bytes, written by `-smax -n` (the library's `text_memory`) in
their place; `-smax` alone writes versions 14 and 15, as they cost much time for
their gain. They learn as the text is coded, the same way on both sides, and
nothing of them is written:

- A gated recurrent layer of 192 cells steps once a token. Its inputs are rows
  of four tables, added: the token before, the one before that (a rare token
  by its kind alone), the pair of them (by hashes, 65,536 rows each), their
  classes with their kinds, and the kind of the token that comes. The layer's
  update and reset gates and its candidate come from these and from the state
  before, through a matrix of 192 by 576 weights.
- Where the word coder's chance of a decision on the class or the place of a
  token is less sure than 0.95, the state votes on it: the state times a row of
  votes, found by hashing the node of the class tree, or the class with the
  place bits so far. A mixer of four weights, chosen by the kind of token, the
  kind of decision and how sure the coder was (below 0.7, 0.9 or 0.95), takes
  the coder's chance and the vote, stretched, the vote limited to 2 either way,
  and a constant, and gives the chance that codes the decision. The coder itself
  still learns from its own chance. The row of votes and the mixer learn after
  each such decision.
- The layer learns back through windows of 32 tokens: the error of the votes
  goes back through the gates, every weight of the matrix and every bias moves
  by 0.001 times its gradient over the root of the running mean square of its
  gradients (the mean over about 1,000 windows, corrected for its start, the
  ratio limited to 4), and every row of the inputs by the same with one mean
  square for the row. These changes are worked out while the next window is
  coded, on a thread of its own, and made at the end of that window, so the code
  is the same with the thread and without it.
- All of it is in whole numbers: weights in 20 fractional bits, the state in 16,
  gradients in 24; the gates by the curve of `squash16`. Whatever is cut in the
  back pass is rounded to the nearest: cut down, the changes all moved the same
  way, which over a whole book lost half of what the memory saves.
- After the first 262,144 tokens of the text, where the memory has saved less
  than 0.002 bit per token (the cost of those decisions at the coder's own
  chances against the chances coded, counted by the same table on both sides),
  it is asked no more in that text.
- The coder of bytes has a memory of its own, of 128 cells, stepped by its own
  tokens (the token before and the one before that as it has read them, their
  classes, the kind of the token that comes): when packing, it codes a block of
  text ahead of the word coder on a thread of its own, so it cannot share the
  word coder's. It votes on every decision of every byte, by a row found by
  hashing the kind of token, the place in it (up to 3), the byte before, the
  node of the byte's tree and the bits left; the vote and the vote limited to 2
  either way enter its mix as those of the list of words do, and how large the
  vote is (up to 7 steps) chooses among its weights. It learns as the other.

On Silesia's dictionary the code gets 2.1% smaller, on the novels of Dickens
1.1%, on the source code of Samba 0.4%, on the Polish novel 0.4%, on the XML
0.3%; all twelve files together 129,590 bytes, 0.58%. To unpack, the dictionary
and the novels take about half more time with the word coder's memory and about
three quarters more with both (Dickens 80 s, 119 s, 139 s; the dictionary 333 s,
504 s, 611 s, on the small cores of an M3 Pro); to pack, where `-smax` codes a
text two ways at once, memories run in each. The first tries in floating point
gave the memory about what it gives here; much less than 192 cells, groups of
cells that see only their own group, or no reset gate lose a fifth of the gain or
more. Tried without effect, or worse: the state's sign patterns as contexts of
the word coder, votes on the spelling of new words, the markup and the token
three back as further inputs, and one mean square per column of the matrix.

In versions 8 and 10, flag 128 says that the coder of bytes follows the rules
between the numbers of the text
([src/number_rules.hpp](src/number_rules.hpp)), as a program leaves them that
writes a text from a table: an area in two units, a density that is one count
over an area, shares that add up to a hundred. A number that stands where one
stood before, after the same four or seven words, is expected to have the
digits that the rules of that place give from the numbers before it: a fixed
multiple, a quotient, a share, the rest to 100, a product over a third, a sum,
a difference, what a run leaves of a total, or a whole with its minutes and
seconds. The rules are found from the text itself as it is unpacked, nothing
of them is written, and all of it is computed in whole numbers. The encoder
asks for them where a text has 64 numbers with a point or a comma or more and
one for every 2048 bytes at least.

Version 10 is version 8 with a third coder of the words, the table
([src/word_table.hpp](src/word_table.hpp); its packed form
[src/word_table_data.hpp](src/word_table_data.hpp), 2,530,397 bytes, part of
the format, which a test holds to its sums): how often each of 200,000 items
(words in small letters, and runs of marks between words) follows 43,189
items and 333,728 pairs of items in English books, counted once, with each
item's own count and its usual case. Its flag byte may have 32 without 16
(the list of words is asked from the first word of the text), and after the
varint with the number of pairs come the 4 bytes of the table's 32-bit
FNV-1a hash, the lowest first; a decoder refuses a code whose hash is not its
table's before it decodes anything, and the voice's arithmetic is part of the
version. For every word the decoder first pops whether the voice has it,
with a prior chance learned by context (how much the table knows of the two
items before, how often the text has had the word before, the place for its
case, and whether the choice between the two coders leans to the word
coder): if so, it pops which of the three ways writes the word (from the
list after the two items before, from the list after the one before, by the
word's own count; a list is searched by halving over its summed weights),
the word, its case form from the item's habit and the text's own counts,
and for a type that comes for the first time its class, from five counted
estimates mixed by learned weights; then both coders learn the word as
given and the decoder pushes the way and the choice back with the chances
they have now. A word the voice cannot write (outside the table, or of a
case it cannot say) still pays the choice; a separator does not. FLZ's two
coders and their choice learn every token as in version 8, so the encoder
writes in the same pass the code of version 8 or 13 that those coders make at that
scale, and keeps the smaller (`-smax`, and `-sN` where the time for the table
reaches); where a limit on the memory gave the table's pass a lower scale
than that version takes by itself, its code is made apart.

Only the context models at level 4 and those two settings write this kind. The word code holds no other stream; the stream inside a region of
kind 18 to 22, 24, 25, 27, 28 or 30 to 35 may be of kind 23.

**GIF images (kind 25).** Byte 0 is 17 (byte codes and code regions) whatever
the coding, and the table holds one region of kind 25, the whole unpacked
data. A GIF picture's data is LZW-compressed, which packs pictures far less
than the coders after it; the LZW data of each picture is decompressed in
place into its pixels (palette indices, in the order the file stores them),
and the input so transformed is packed as any other, where context models
find what the pictures repeat. [src/gif_coding.hpp](src/gif_coding.hpp) is
the definition. The table: a varint with the size of the transformed input
(at most 16 times the unpacked size and 4096 bytes, and 1 GiB); a varint with
the number of pictures (one or more); per picture, in order, a varint with the
bytes kept as they are since the end of the picture before (or the start),
counted in the transformed input, a varint with its number of pixels (one or
more), its LZW minimum code size (2 to 8), a flags byte (1: the table is
cleared one code earlier; 2: the places of shorter strings follow; 4, only
with 2: a string with two codes is coded by the newer; 8: its pixels are coded
by a model of pictures; the other bits 0), the
length of its sub-blocks (1 to 255), with flag 8 a varint with the pixels in a
row, and with flag 2 a varint with the number
of shorter strings, then per string a varint with its step (the number of
strings before it, clear codes not counted) less that of the one before and a
varint with its length. Where pictures have flag 8, a byte with *t*, the binary
logarithm of the buckets per context of that model (10 to 18, and at most the
bit length of the number of their pixels less 4), plus 64 where the pixels are
coded as colours and plus 128 where guesses that are as good as certain take no
model, a varint with the size of the code of their pixels, and the code follow.
Then a whole packed stream, with its own byte 0, that unpacks to the transformed
input without the pixels of pictures with flag 8; it never holds a region of
kind 19, 20, 25 to 28 or 34 itself, while the stream inside a region of kind
20, 26 to 28 or 34 may be of kind 25. The decoder
unpacks the transformed input and puts the input together: the bytes kept,
then per picture its minimum code size and its LZW data written again from
its pixels, in sub-blocks of the length given (the last shorter or as long),
and a zero-length block. The LZW data is written as the encoder that most
files show: a clear code first; codes as long as the table needs, one bit
longer when the next free code reaches a power of two, up to 12 bits; when the
table is full (the next free code 4096, or with flag 1 already 4095), a clear
code and a fresh table; the end code last; the bits packed least significant
first, the last byte filled with zeros. Encoders that optimise take a shorter
string than the longest the table holds in places: at those steps the
string is as long as the table says, and the entry it makes may give a
string a second code, by which that string is coded from then on with flag 4
(by its first code without).

The model of pictures ([src/palette_coding.hpp](src/palette_coding.hpp)) codes
the pixels one by one, picture after picture, with the engine of kind 28 (16
contexts). First one decision: is the pixel the one that followed the last time
when the 20 nearest pixels before it, to the left and in the three rows above,
were the same, or, for a surrounding not seen yet, the 12 nearest, or the 4?
Where not, the index itself is coded, with the pixels around as expected
values. The contexts are 1 to 20 of the pixels around, the picture's number,
and how often the first decisions were right.

Most of those first decisions are foregone: in a plain area, or a pattern that
repeats, the guess is right in all but one of thousands. So a small model is
asked before the large one: nine numbers, how often the guess was right with
the same eight contexts and after as many right guesses in a row, are mixed into
one probability. Where that leaves less than 200 in 65,536 for a wrong guess,
the decision is coded by it alone; else the large model codes it. In drawings
and diagrams three quarters of the pixels and more go this way, and unpacking takes
a quarter to a half less time for the same size. In all, a pixel takes 100 to
250 ns, and more than 1 µs in photographs and other noisy pictures. Archives
without the flag 128 ask the large model for every pixel, by indices in the
coarser steps of its first format.

As colours, a pixel is not coded by its index, which means another colour in
the next picture, but by a number of 16 bits made of its colour in the palette:
the brightness (5 parts of red, 9 of green and 2 of blue of 16) in the high 8
bits, then red less green and blue less green in 4 bits each, and the next free
number for colours that would share one. A bit that no colour of the palette
has is not coded. The palette is the picture's own, which ends where the
picture's data starts, else that of its file; the decoder finds it in the
unpacked rest. The first decision takes the pixel that followed the last time
the most of the same pixels (20, 12 or 4) if the palette holds it, else the one
to the left. The model is wider (32 contexts, among them that guess and sums of
the brightness around) and takes 140 to 380 ns a pixel in such pictures. Both
work in the finer steps of kind 28.

The encoder uses the model with context models at level 4 and where the time of `-sN`
allows, when its code is smaller than what the context models make of the same
pixels. Against the same program without the model, with `-x -m4`, seven
animated diagrams of 60 KB or more pack 23% to 33% smaller, ten small ones 0 to
23%, three other GIF files up to 1%, and Samba's tar file (below) 13%.

The encoder looks for pictures in an input that holds `GIF8`, at every
GIF87a or GIF89a signature whose blocks it can follow to the end of the
file; a picture is taken when its picture data (from its minimum code size
byte to its terminator) is 512 bytes or more, its sub-blocks have one length
but for a shorter last one, its LZW data decodes into exactly as many pixels
as its image descriptor names, and the data written again from them is the
same, byte for byte; not across the start of a joined file, and only while
the transformed input stays within its limit. Every picture so taken is kept,
as LZW packs much worse than the coders after it. The strings of a picture
are read from its LZW data and compared with the longest the table holds;
the places where they are shorter are kept, if writing the data again with
them gives it back. Where the unpacking time is held to a limit (`-s`), the
pictures are decompressed only when writing their LZW data again (6 ns a
pixel) and the byte codes of the larger input fit into it; the classic
coding never decompresses them. The Silesia corpus's tar file of Samba's
source holds 102 GIF files, of which 92 pictures are taken: with `-x -m4`,
before the model of pictures, it
packed to 2,333,717 bytes, against 2,423,238 without, and with `-s` 11.4% smaller (3,183,268 against
3,592,346), unpacked in 0.13 s; Mozilla's tar file, whose GIF files lie in
ZIP archives, 1.1% smaller with `-x -m4`.

**SQLite databases (kind 34).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 34, the whole
unpacked data. A [database file](https://www.sqlite.org/fileformat2.html) is a
row of pages, and each of its tables and indexes is a tree of them. The cells of
a page lie from its end down in the order they were written, each a record: the
types of its values, then the values, so that a name stands beside a number and
a date, and the next name far off. An index holds nothing new: its entries are
columns of the rows of its table, sorted, each with the number of its row.
[src/database_coding.hpp](src/database_coding.hpp) is the definition.

The table: a varint with the size of the transformed input (at most 4 times the
unpacked size and 4,096 bytes, and 4 GiB less one byte); a varint with the
number of databases (one or more); per database a varint with the bytes kept as
they are since the end of the one before (or the start), one with its size, and
four with the sizes of its streams, which stand one after the other in its place
in the transformed input. Then a whole packed stream, with its own byte 0, that
unpacks to the transformed input; it never holds a region of kind 19, 20, 26,
27, 28 or 34 itself, while the stream inside a region of kind 20, 27 or 28 may
be of kind 34, and no other.

The streams: *side* (the shape of the trees, the types of the values, the order
of the cells on their pages), *numbers* (whole numbers and floats, the numbers
of rows and pages, bytes of unknown meaning), *text*, and *raw* (the first 100
bytes, what deleted cells left behind, the pages of no tree). First stands the
number of trees; then the trees, one after the other: the one that lists the
others; each table with its indexes after it, so that unpacking holds one table
at a time; and those of no such table. Last come the pages of no tree, and,
where a byte in *side* says so, the ends of all pages that the header reserves
for other programs; then up to 15 zeros, so that the streams end as far from a
multiple of 16 as the database does, for the machine code of programs after it.
The decoder refuses what no encoder writes: a byte or a bit that means nothing,
anything left over at the end of a stream. Per tree:

* a byte with its kind (0 a table, 1 a tree of rows of its own, 2 an index of
  the table before) and one with its height;
* its pages, each before its children, each the number of its cells (a varint in
  *side*) and how far its number is from that of the page after the one before
  (a varint in *numbers*, folded so that small distances of either sign are
  small numbers);
* of a table the numbers of its rows, each less that of the row before less 1;
  how far the keys of its inner pages are from the last row before them; and its
  records (below);
* of an index a byte each: whether it is sorted, which rows it holds (1: all),
  whether numbers of rows 0 and 1 are written as old versions do, and its number
  of columns; per column a byte with the table's column (255: the number of the
  row) and one with its order (1: falling, 2: small letters and capitals are the
  same); then, where it is not sorted, the numbers of its rows in its order; or,
  where it does not hold all, a mark for each row of the table (0), or for fewer
  than an eighth of them their numbers in *numbers* (2);
* the pages on which long records go on, and what is left of the last of each;
* per cell, from the end of its page down, how it was found among those left: 0
  the first, 1 the last, 2 the one whose row comes first in the table, 3 by its
  number in *numbers*; the gaps between cells; and per page what its head says
  that does not follow from the cells, and what lies in the free place in its
  middle.

Records go column by column or, where rows repeat as wholes, as when each order
names its shop, the shop's street and its city, one after the other in *raw* as
they are; the encoder packs both at the lowest level and keeps the smaller,
table by table, and then all by columns once more, where what stands in several
tables is found again. A byte says which (4: as they are), and for columns
whether the types (1) and the floats (2) stand row by row instead, as for a
curve of floats in each row. Then follow per row its number of values, and per
column the kinds of its values (nothing, a whole number, a float, bytes, a text;
where a column holds other values and whole numbers of 0 to 95 only, those
numbers stand among the kinds), its whole numbers in as many bytes as the
longest takes, as they are or as differences, its floats as they are, its texts,
each ended by a line feed or a zero byte where none of them holds one, and its
bytes, which like other texts are all of one length or stand after their
lengths. The size SQLite chooses for a whole number follows from its value;
where a column holds others they are written.

The encoder looks at every place where a database's first 16 bytes stand, takes
as many pages as the header says, follows the trees, and puts the database
together again from its streams: one that does not come back byte for byte (a
damaged one, or one of an extension that writes its pages otherwise) stays as it
is, as does one that a joined file starts in, and one whose streams pack larger
than the file at the lowest level. So does one whose pages stand in the input
once more outside of databases, as in the log SQLite writes beside it or in a
damaged copy: there they are found as repeats of the file, not of its streams.
Four places on each page are looked for, and what part of them is found counts
as saved already. A database of an old version, which does not say how many
pages it has, ends with the last that its trees reach. Whether a tree is an
index is found from the values alone: every entry must end with the number of a
row of the table that the list of trees names, and each of its other values must
stand in one column of those rows. So nothing is read of the text of `CREATE
INDEX`, and an index over an expression is packed as a tree of its own. The
order of floats and whole numbers in an index is computed in whole numbers.

Under a limit on the unpacking time a database is opened where putting it
together again (2 ns a byte, 20 ns a value or a row and 120 ns a value of an
index) and the byte codes of the larger input fit.

**Programs (kind 28).** Byte 0 is 17 (byte codes and code regions) whatever
the coding, and the table holds one region of kind 28, the whole unpacked
data. Three parts of a program are written as zeros in the input that is
packed on: machine code (64-bit Arm; 32-bit and 64-bit x86; Alpha, the
processor of Tru64 UNIX), which a model of instructions codes instead; the
checksums in the signature of a Mac program, which follow from its pages; and
the relocation table of a Windows program, which follows from its sections. And
where the data of a program holds the address of a function, a mark stands
instead, and the address is coded as the number of the function. The tables that
find a symbol by its name are zeros as well where they follow from the names,
and the places of the names are written as differences from the expected ones.
[src/program_coding.hpp](src/program_coding.hpp) is the definition, with
[src/field_model.hpp](src/field_model.hpp) for the engine of the models,
[src/instruction_coding.hpp](src/instruction_coding.hpp) for Arm and Alpha,
[src/code_hints.hpp](src/code_hints.hpp) for what programs say of their code,
[src/x86_coding.hpp](src/x86_coding.hpp) for x86,
[src/address_coding.hpp](src/address_coding.hpp) for the addresses,
[src/name_tables.hpp](src/name_tables.hpp) for the names and
[src/relocation_coding.hpp](src/relocation_coding.hpp). The
table: a varint with the number of lists of checksums; per list, in order, a
varint with its distance from the end of the list before (or the start), a
byte with the way in the low 2 bits (0 SHA-256, 1 SHA-256 cut to its first 20
bytes, 2 SHA-1, all of FIPS 180-4) and the binary logarithm of the page size (9
to 24) above them, a varint with the distance from the start of the first page
to the list, and a varint with the bytes the pages cover, the last page short
where they do not fill it (no more than that distance, and the pages of all
lists together at most 4 times the unpacked data); for each of 64-bit Arm,
32-bit x86 and 64-bit x86, in this order, a varint with the number of sections
of its code; per section, in order, a varint with its distance from the end of
the one before (or the start), a varint with its number of bytes (one or more)
and a varint with the address of the first one, both divided by 4 for Arm;
then, unless there are none, a byte with *t*, the binary logarithm of the
buckets per context of the model, plus 11, plus 64 for the wide model and 128;
for the light version (below) it has 32 in place of the 11; and a varint with the
size of the sections' code. With neither the 11 nor the 32 the code is of the
plain version, which does not weigh candidates (below), and without the 128,
which is read but not written, of the light version, too, see there. A varint
with the number of Alpha files; per file, in order, a varint
with its distance from the end of the one before (or the start) and a varint
with its size; then, unless there are none, the same byte and varint, where the
byte of the light version is the one without the 128, and none has the 11 or the 32; a varint
with the number of files whose relocation table is left out, per file the same
two varints, and, unless there are none, a varint with the size of the code of
their tables; where the byte of a machine has the 128, a varint with the size of
the code of the addresses and, unless it is 0, the two marks, 4 bytes each, the
lowest first: the one of whole addresses and the one of distances; there too a
varint with the number of programs of whose names something follows, and per
program, in order, a varint with the distance of its start from that of the one
before (or the input's) and a byte with what follows: 1 for the places of the
names, 2 for `.gnu.hash`, 4 or 8 for `.hash` with new symbols at the front or at
the end of their chain, 16 times the number of the layout of a Mach-O tree, and
128 where that tree says again what a name of another library is called there;
then the code of the Arm sections, of the 32-bit and of the 64-bit x86 sections, of the Alpha
files, of the relocation tables and of the addresses. *t* is
at least 10 and at most what the size of the code allows
(`program_detail::table_bits`): 20 for Arm and Alpha, 18 for x86. Then a whole
packed stream, with its own byte 0, that unpacks to the input with the zeros;
it never holds a region of kind 19, 20, 26 or 28 itself, while the stream
inside a kind 20 region may be of kind 28. The decoder unpacks that stream,
writes the places of the names and then the addresses back, and then unpacks the code, that of each processor by a thread of its own, as the models read
the tables of the programs, which are complete then (the code of a first
version, which needs none, is unpacked beside the stream); makes the tables of
the names again; writes the code, then the relocation tables, which are found from the whole program; and last
computes the lists of checksums in order, as a list may lie in a page of a
later one.

A region of kind 26 is the same without the x86 sections and the relocation
tables in its table, and with the first settings of the models
(`kFirstSettings`). It is read, not written.

*The code of the instructions* is one stream of the binary range coder of the
word code (kind 23) per processor, for all sections one after the other. An
instruction is coded as its fields: for Arm its top six bits, the bits that tell
the operation apart (bit 25 first, where it tells loads and stores from
operations on registers), then its registers (the one written first), then its
immediate, displacement or target, each field from its highest bit down. A call
is coded as the number (address divided by 4) of the instruction it leads to,
modulo 2^26, and an ADRP as the number of the page, modulo 2^21; the branches
inside a function as the displacement they hold, unless they are told where they
end (below). For every bit the model mixes
56 numbers: for each of 16 contexts of the field, together with the bits of it
before, the estimate of a slot, the estimate that slots with the same last seven
outcomes had, and the first again weighted by how often it was seen; and up to
six votes for the bit that an expected value of the field has, as strong as such
expectations have come true. The slots lie in buckets of 16 words with a check
of 16 bits, 2^*t* per context, two neighbours looked in, the one seen less taken
for a new context. Five sets of 16-bit weights (by the place in the field, by
which expected values still agree, by how many contexts are known, by the
operation, by the bits of the field before) learn as fast as 512 / (512 + *n*)
of the way from their first pace to their last after *n* decisions; a last
mixer, with weights by the place and by which expected value still agrees, joins
them, and two maps correct the result (kind 26 has no set by the bits before,
one last mixer per place and a slower first pace). The models that weigh
candidates mix more, see below. The contexts follow the
registers: for each register the model keeps a hash of the instruction that
wrote it alone, and one of that and of how the values it read came to be, so
that a displacement is foreseen from where its pointer came from
([docs/machine-code.md](docs/machine-code.md) says what that saves). The second
hash goes back two steps. A copy of a register and a register stored
at a place of the stack and loaded from there again keep their hashes. The
others are made of the operations and whole instructions before, the registers
written and not read yet, the argument registers set since the last call, the
last call, and the distances from it and from the start of the function. The
expected values are what the instructions after the last places like this one
hold (after the same 20, 3 and 8 instructions, compared without calls'
distances), the nearest target of the branches before, the last target, what was
called or addressed after the same calls or instructions, and the low half of an
address last used with the page in a register. What the models have beyond that is
described next. An Alpha load through the table
of addresses beside the global pointer has the name of its entry as context, a
hash of the name that the file's symbol table gives, and the two instructions
that set the global pointer again after a call are foreseen from their place.
The exact contexts, and the fields of every operation, are in the source; all of
it is computed in whole numbers.

*What else the models foresee.* This holds for Arm and x86, and for Alpha what
is said of other registers, of the part that a register plays, of where forward
branches end, of the nearest place ahead, of the length of a function, of even
steps, and the last point.

* The same done with other registers. An instruction without the numbers of its
  registers (but for those of the stack and frame pointers) is its *shape*. Two
  searches, by the last 2 and the last 5 shapes, follow the last place where the
  same was done. While a place is followed, the model learns which register here
  stands for which one there, for general and for floating-point registers
  apart, and expects the instruction there with its registers translated. A
  place followed for 12 instructions or more is kept over single differences.
  A shape leaves out the distance from the stack or frame pointer, too: the
  model learns how far the places of the stack lie from where they lay there,
  and expects them moved. For the search by 5 instructions a shape holds no
  numbers at all, so that it follows places that differ in any of them.
* The part that a register plays. The registers are kept in the order of their
  last use. For the shapes before and the parts of this instruction already
  known, the model remembers which place in that order the register had the last
  time, and expects the register that has that place now.
* Where forward branches end. For a branch inside a function one bit says
  whether it leads forward: at least one instruction (or byte of x86) and at
  most 3,000 instructions of Arm or Alpha or 12,000 bytes of x86 ahead, to a place before
  the next known start of a function and inside the section, for x86 more than
  32 bytes before the end of the section. If so, its displacement is not coded
  there, and counts as 0 wherever later code looks back at it. The branch is
  *open*, and the decoder fills the displacement in later. Before each
  instruction, as long as branches are open, one bit says whether one of them
  ends there. If one does, a bit for each open branch, from the one that left
  last back to the second, says whether it is that one; none is needed for the
  first. The same is then asked of the open branches that left before that one,
  until the answer is no. On x86 a further bit says whether the branch leads
  into the instruction before, and then 5 bits how many bytes back. While 255
  branches are open, all others have their displacements coded, as do those
  that lead back. Where candidates are weighed, so do all while more than 65,536
  bits and 4 for each instruction before were spent on which branch ends: programs
  need less than half a bit an instruction, but code whose branches all cross
  would need up to 254, and as much more time. The contexts are the instructions
  before, how long ago the branch left, how many are open, and what stood at the
  branches; expected is what happened at the last places like this one.
* What is known at a branch. A forward branch notes how the values in the
  registers came to be, and the instructions before. After a jump or a return,
  the code goes on from the branch that leads there, of several the last one,
  and not from the instruction above it. Of branches with displacements and of
  calls that may throw, at most 64 such notes are kept at a time.
* The nearest place ahead that something is known to lead to: a branch with a
  displacement, or an exception. How many instructions of Arm or bytes of x86
  are left to it, up to 14 and 24, is a context of the operation; with no such
  place, whether branches are open.
* The next constant. Compilers lay strings out in the order in which the code
  names them. When the code names one for the first time, the one after it that
  was not named yet is expected next, at most 4,096 bytes on; for Arm as a page
  and as the low half of an address. That holds for the sections of strings of a
  Mach-O file (type 2), its string objects (`__cfstring`, 32 bytes each) and its
  pointers to the names of messages and to what is in other programs (types 5
  and 6, 8 bytes each); for `.rodata` of an ELF file; and for `.rdata` of a
  Windows program: 32 sections per program.
* Where functions start. A Mach-O file lists that for debuggers
  (`LC_FUNCTION_STARTS`), and its sections of stubs have entries of a known size;
  an ELF file, of 32 or 64 bits, has a sorted table of its functions for
  exceptions (`.eh_frame_hdr`), and its stubs are in `.plt`, `.plt.sec` and
  `.plt.got`; a 64-bit Windows program lists its functions for exceptions
  (`.pdata`, without the entries for later parts of a function) and those it
  gives to other programs. 32-bit Windows programs list only the latter, which
  are too few to be of use. Where a program has any, a call is coded as one bit that
  says whether it leads to such a place, and the number of that place among all
  of them in the bits that their count needs, or the place as before. A jump has
  the same bit and, where it is set, the same number. Expected values become
  numbers as well. A function begins where the table says, with nothing known of
  the code before it, and how far the next one is counts as context. For the
  first 14 instructions so does the length of the function, in two classes for
  each doubling: a long one saves more registers and makes more room.
* Where calls may throw. The tables for exceptions of C++ name *call sites*:
  stretches of code, mostly of one call, and the *landing pad* where the function
  goes on when something is thrown there, which no branch leads to. An ELF file
  has a table for each function that needs one in `.gcc_except_table`, found
  through `.eh_frame`; a Mach-O file in `__gcc_except_tab`, found through the
  index of `__unwind_info`. Call sites are read as LEB128 numbers or as numbers
  of four bytes. A 64-bit Windows program names in its description of a C++
  function (of `__CxxFrameHandler3` or `4`, but not of functions in several
  parts) where the *state* changes, that is, what there is to be freed; each
  state counts as a call site without a pad. Three things come of it. How far
  the end of the call site here is, or up to 4 instructions of Arm or 8 bytes of
  x86 ahead its start, is a context of the operation. The next pad of the
  function is a place that something leads to. And a call notes what is known at
  it for its pad, as a branch does; there the two registers that the unwinder
  sets (`x0` and `x1`, `rax` and `rdx`) hold something new.
* How a function ends. It undoes what it did at its start, the last thing first,
  and returns. The model keeps, until the first call, what would undo each
  instruction that saves registers or makes room on the stack: for Arm the whole
  instruction (a load for a store, ADD for SUB, the return that checks a signed
  address where the start signed one), for x86 POP of the register or ADD of the
  number. The last one not yet undone is expected, field by field, while the
  instruction agrees with it, with a trust that says whether the one before was
  such a step and whether a branch leads here. After an instruction that never
  leads on, all of them are open again: a function may have several ends.
* Not for Arm: a displacement as far from the last one with the same register
  as that was from the one before. Only for x86: the bytes that fill the gap
  between two functions, by the address modulo 16.
* Only for Alpha: what each function does with the stack. The table of functions
  (`.pdata`) names for each that makes room there a record of 8 bytes (in
  `.xdata`): where in the room the return address is saved, which registers are
  saved behind it, how much room is made and by which instruction, and with
  which instruction the last register is saved. So the next of these steps is
  expected, field by field, while the function starts, and after that what undoes
  them: the loads, in the order in which the registers were saved, the
  instruction that gives the room back, and the return. The trust says how many
  steps and other instructions are left, whether the one before was such a step,
  and whether a branch leads here. After an instruction that never leads on, all
  steps of the end are open again.
* Only for Alpha: where calls lead. A call through a register holds a hint for
  the processor, the lowest 14 bits of the distance to where it will lead. While
  the register holds an address known from the table of addresses, that distance
  is expected; and in any case the one to the next multiple of 16 bytes, which
  linkers write where they do not know better. A near call (BSR) leads to the
  start of a function, or past its first four instructions, where those only set
  the global pointer: 2 bits say which, or that it is neither, and the number of
  the function follows in the bits that their count needs, or else the place.
* Only for Alpha: compilers put places that branches lead to at multiples of 16
  bytes, so where the instruction stands from one is a context of whether a
  branch ends there. And of a load or a store the register with the address is
  coded before the other one, as it says more of that than the other way round.

The tables and strings are read from the unpacked rest of the program, in which
all code is zeros, with the limits in the source. A table of function starts is
used only when all of it fits: distances that are multiples of 4 for Arm, an end
within the program, and zeros behind it. Where a compressed file inside the
program was unpacked in its place (kind 20), what follows it has moved; the
tables and the strings are then looked for as much further as the input is
longer than its headers say. A program without tables or strings is coded without them.

*Which register, which place.* The bits of a number say little where the number
is a name: a register, a place of the stack, an entry of a table. What says much
is what was done with each of those that could be meant. So before such a field
is coded bit by bit, the models weigh the *candidates* for it against each other
([src/candidate_ranking.hpp](src/candidate_ranking.hpp)). What is known of a
candidate is a list of facts. For a register there are 14, and among them are:
how its value came to be, how long ago it was read, how often since it was
written and what for, who named it the last two times, how far its number is from
the register written last, and whether this instruction named it already. Each
fact, together with the operation and the place in it that is being coded, has a
slot that has learned two things: how often such a candidate was the one, of all
the times that it could have been, and by how much all the facts together were
wrong about such candidates. The logarithms of the former, weighted, and the
latter are added up, and the exponentials of the sums, each divided by all of
them together, are the shares of the candidates. Bit by bit, the shares of those
that the bits before still leave give the chance of a 1, which is one more number
for the model to mix; and the two candidates with the largest shares are values
to expect. All of it is computed in whole numbers. The candidates are weighed
only where the bits are coded, and the slots learn only there. So are chosen:

* the registers, for all processors;
* the places of the stack that the function used, by who used each last, how and
  how long ago, and what lies there, and the places next to them that would be
  new: 8 and 16 bytes on, or more ([src/memory_ranking.hpp](src/memory_ranking.hpp),
  [src/number_ranking.hpp](src/number_ranking.hpp),
  [src/x86_ranking.hpp](src/x86_ranking.hpp)). For x86 the coder follows the
  depth of the stack through every instruction that changes it, so that a place
  is the same one by whatever register it is named, and in 32-bit code it learns
  whether a function takes its arguments away itself;
* the distances from other pointers that came before from pointers of the same
  origin;
* what a program names by its place: functions called, pages, constants,
  addresses of data, by what followed the same contexts before and by how long
  ago and by whom each was named;
* the operation, for Arm and Alpha: for Alpha all 64, for Arm whole operations
  that came after the same contexts, of which each field gets the shares of those
  that begin like it. What the values that wait in registers were read by the last
  time says much here;
* only for Alpha: the entries of the table of addresses
  ([src/alpha_entries.hpp](src/alpha_entries.hpp)): those used last in this
  program, those that came after the same contexts in any program of the input,
  known by their names, and those not used yet, as compilers number the entries
  in the order in which the code needs them; and the places in the data
  ([src/alpha_data.hpp](src/alpha_data.hpp)), which are known by what lies there,
  the same text or number in another program.

With that come three smaller things. Of what an instruction reads and what it
writes, the former is coded first. A third way to tell where a value came from
keeps the operations and numbers alone, back to the start of the function. And a
further search follows a stretch of code in which instructions were moved, left
out or added: of the instructions that followed there, it keeps which came here
already, in whatever order, and expects the first that did not. For Alpha, the
names of C++ functions say of what class they are and of what type their
arguments ([src/alpha_signature.hpp](src/alpha_signature.hpp)), so what lies in
the argument registers where a function begins is known by that.

*What a context keeps.* Most contexts are always followed by the same bits. For
those a bucket of 16 words is a waste, as four bits and how often they came say
the same: a *run*, one word. So these models divide their tables into stations of
128 bytes, with 16 runs, which any contexts that lead there may have, and one bucket for one
that different bits followed; a second such context may take the bucket of the
station beside it. A run becomes a bucket when other bits come. The tables hold
several times as many contexts so. The models also make eight more contexts,
whatever the field: of the last two values that the field had under each of
eight others, so that what is learned after one context serves all others under
which the same values came. In all they mix, for each of 16 contexts, the three
numbers named above, for each of the eight the first two, and 16 more: up to 14
expected values, a constant, and the shares of the candidates.

*A value at once.* About half the fields have an expected value that comes true
nearly always, and bit by bit each would still take a decision per bit. So the
models first pick one of the expected values, the *favourite*,
by how often the values of its class of trust came true in this field, and
estimate the chance that it is right: a set of weights of its own mixes that,
the same for the other classes that expect this value, and what 8 of the
contexts remember, each with a slot for this field that says how often the
favourite was right there. If it is wrong with a chance below 1,300 of 65,536,
one decision says whether the field has this value. If not, the bits are coded
as usual, with the favourite in a class of trust for values already refuted; and
where the chance is higher, they are coded as usual without asking. The slots
learn in all three cases. Halving the decisions makes the decoder up to a third
faster, and as the question also has contexts of its own, the code gets 0.2% to
0.9% smaller. Where the error of a decision, times the pace, is 8 or less, the
weights are left as they are: they would hardly move.

*The addresses of functions in the data.* Tables of virtual functions, tables of
commands with their handlers, the messages of Objective-C classes, the symbols
that a library gives to others: all hold addresses of functions, and where the
functions start is known. The encoder goes over the data of each program whose
code is coded so, but for the tables that say where its functions are: an ELF
file in steps of one address (8 or 4 bytes), a 64-bit Mach-O file in steps of 8
bytes, and its read-only segment in steps of 4 bytes, where a number may be the
distance from its own place. Where the lowest 32 bits of what stands there are
the address of a function (and the others can belong to one), they are replaced
by the mark, 32 bits that stand at no such place of the input; of a Mach-O file
the highest 32 stay as they are, which hold what the system needs to find the
next address. Windows programs are left out, as nothing was gained there, and so
is an input with fewer than 32 such addresses.

An address is coded as the number of its function, by a FieldModel with 24
contexts. Expected are: the function that followed the last one the time before,
as tables of derived classes repeat most of those of their base; the next one in
the row followed so, which is kept over up to 4 single differences; the function
after the last one, the one after the largest so far, and the one before the
last. Contexts are the functions before, the distance from the address before,
which of these guesses came true the last times, and the bytes around the place,
which are unpacked already. A symbol in an ELF file (sections of type 2 and 11)
has the size of its function beside the address: it is coded as its place among
the functions with that length, those after the function of the last symbol
first, and those without a symbol before the others.

*The tables that find a symbol by its name.* A library has the names of its
symbols in a table of strings, and a table of symbols with the place where each
name begins and the address it stands for. What a loader searches is made from
these two by the linker, so it is left out and made again:

* `.gnu.hash` of an ELF file (section type 0x6ffffff6) but for its first 16
  bytes, which hold the number of buckets, the first symbol that is found by it,
  and the size and the shift of its filter; and `.hash` (type 5) but for its
  first 8, with new symbols put at the front of their chain or at its end;
* the tree of the exported names of a Mach-O file. Its names are the symbols
  that others can see: of a section or a fixed number, with their addresses from
  the start of the image; or of another library, with the number of that library
  from the undefined symbol of the same name, and the name there, which is empty
  or written out. The flags are 1 for the variables of a thread, by the type of
  their section, 2 for a fixed number, but not for the header (`__mh_...`), 4 for
  a weak symbol and 8 for one of another library. Its nodes lie in one of four
  orders: 1, the names sorted, every node after its children, but the root first,
  with 5 bytes kept for each of its places; 2, the names added by their
  addresses, the nodes on the way to the first name, then those to the second,
  and so on; 3, the names added in the order of the symbols, the nodes as they
  were made; 4, the names sorted letter by letter from the order of the symbols,
  by swaps around the letter of the name in the middle, those with a smaller
  letter first, then those with a larger one, then the rest, with a node made
  wherever names part or one ends, as the linker of LLVM does it. In 2 and 3, a
  name that ends where the string of a branch was split before gets a node of its
  own behind an empty string, as Apple's older linker does it, and in 2, 3 and 4
  the places grow until all of them fit.

In the second order, names of one address stand as an unstable sort left them,
which nothing foretells. So the place of the tree holds, for each of them but the
last of every group, how many of those that are left stand before the right one
in the order of the symbols, a varint each; zeros where that order was kept.

A library whose table of symbols was stripped has its names in the tree alone,
so the tree stays (layout 5), but the places in it are changed: every node of
the first order stands behind its children, so these are the last nodes before it
that are nobody's yet, and each place is written as the difference from the
expected one, over the same bytes with the same marks for one more byte. The root
comes first in the file and last in this count. A program that was stripped may
carry a small new tree over the start of its old one. There the nodes are read
from the first position on from which node after node leads to the end, but for
fewer than 8 zeros; the bytes that this looks at stay as they are, so the decoder
finds the same position.

The place of a name is written as the difference from the end of the name
before it, over the same 32 bits: linkers write the names in the order of the
symbols, so nearly all are 0. That holds for the symbols of ELF and Mach-O
files, for the imports of Mach-O files (format 1 of the chained fixups, whose
places have 23 bits) and for the names that a Windows library exports. A symbol
without a name (place 0 or 1) is written as that plus half the range, and the
place expected next stays. The symbols that `.gnu.hash` finds are sorted by its
buckets, so there the names that no symbol has had are sorted by bucket and then
by place, and written is how many of them that are left lie before the right
one, with those of the buckets before passed over; or, with the highest bit set,
the place itself, where the name lies inside another one, was used before, or
is more than 4,096 names away.

The encoder makes every table with the function that the decoder uses and
leaves it out only when it comes back byte for byte; the places are changed
where at least half of the differences are below 16, and those in a tree that
stays where at least half are 0, and 8 or more. So 11,919 programs, libraries and
archives of them from macOS, Linux, Android and Windows, 36.6 GB, came back
exactly. 49 of 54 `.gnu.hash` followed from the names, and of the 15,325 trees of
all Mach-O files of one Mac, 593 MB, 88.3% of the bytes; another 11.4% are trees
that stay with changed places. It takes 70 ns a symbol. A damaged table is
refused: the names of an input may be read for at most 16 times its size.

*What the models start from.* Which contexts to trust, the models of Arm and x86
code know from other programs: TableGen of the LLVM project, the test program of
libpng and FLZ itself, each compiled for this with Clang, 9.4 MB of code for Arm
and 17.3 MB for x86, of 32 and 64 bits. Taught are the sets of weights by the
place, by the expected values, by the operation and, for every fourth part of
all contexts, by how many are known, and the last mixer; for Arm only the sets
that were used 1,000 times or more, for x86 those that were used most and those
by the known contexts. One byte a weight, that is
105 KB for the narrow model of Arm code and 199 KB for the wide one, 138 KB and
215 KB for x86
([src/ranked_instruction_lesson.hpp](src/ranked_instruction_lesson.hpp) and
[src/x86_ranked_lesson.hpp](src/x86_ranked_lesson.hpp); a test holds them to
their sums). The plain versions below have lessons of their own, of 74 KB to 165
KB ([src/instruction_lesson.hpp](src/instruction_lesson.hpp) and
[src/x86_lesson.hpp](src/x86_lesson.hpp)). All count as sets that saw 300
decisions; the slots start empty, so nothing of those programs is in FLZ. Eleven
programs and libraries for Arm of 0.1 to 1.5 MB that took no part packed 1.0% to
4.2% smaller with such weights and `-x -m4`, the small ones the most. These models
work in the finer steps described next, the wide and the narrow ones. So does the
model of Alpha code, but it starts from equal weights.

*Smaller tables.* The usual number of buckets per context, the 2^*t* above, is
half the largest power of two that is no more than the number of instructions,
for x86 a sixteenth of the largest that is no more than that of bytes, but at
least 2^10 and at most 2^20 or, for x86, 2^18. Where *t* is less than that, by
*n*, the candidates that are weighed have smaller tables too: those whose size
goes by the number of instructions get the one for that number divided by 2^*n*,
and the others, for Alpha, 2^*n* times fewer places, at least 2^12. With *n* = 2
the model of the code of ooffice takes 469 MiB instead of 991, and that code is
0.9% larger; with *n* = 4 it is 277 MiB and 3.3%.

*The plain versions* of the models of Arm and x86 code weigh no candidates and
keep a bucket for every context, 16 or, in the wide ones, 32, and 24 or 48 for
x86. They take half the time, and their code is 17% larger for Arm and 12% for
x86. Where the time of `-sN` is not enough for the others, they are written.

*The light versions* of all models, for code that would take too much memory
otherwise, start from equal weights, weigh no candidates either, and the narrow
ones keep to the coarser steps. For Arm, the narrow one also lacks the sixth set of weights, by
the instruction before, and both keep the whole history of a value and take bits
26 to 28 of an instruction for what tells loads and stores apart, where bits 25
and 27 do: they code plain loads and stores with the fields of operations on
registers and the other way round. They foresee nothing of the list above, and
so keep no notes for it. The light version for Alpha is the same: it keeps the
whole history of a value and knows neither what the functions do with the stack
nor the addresses in the table, but only the names there, for which it takes the
table for one part, the last that the dynamic section tells of. With tables of the
same size their code is 32% to 37% larger on two programs for Arm, 27% to 32% on
the same for x86-64 and 57% to 63% on programs for Alpha. FLZ wrote these
versions before it had the others, then without the 128 in their byte: that code
is unpacked beside the rest, and with it, for x86, the values expected of fields of
32 bits count only where they are 0, unless the byte has 32 added.

*The wide models* (flag 64) work in finer steps: probabilities of 22 bits
instead of 16 and votes up to a chance of 1 in 60,000 instead of 1 in 3,000;
only the slot's count and the nearer of the two places in a refining table learn
from a bit; a set of weights that is used for the first time starts as the
general one stands then; and the two refining tables are chosen by the expected
values as well. All full versions do so; what makes a full one wide is the number
of its contexts: 40 instead of 16 for Arm, 24 instead of 16 for Alpha and 56
instead of 32 for x86. The contexts of every kind of field stand in the order of
their worth, so the narrow model has the best of them. The wide ones code
instructions 0.1% to 0.7% smaller, in 1.1 to 1.5 times the time, and are taken by
`-smax` and by `-sN` where the time allows, not by `-x -m4`.

*The code of x86* goes the same way, with 32 contexts and a sixth set of
weights, by the opcode or by the field and the operands before it. An
instruction has 1 to 15 bytes. It is coded as its prefixes, one by one, and
its opcode, with a byte for each escape (0F, 0F 38, 0F 3A, VEX, EVEX); the REX
prefix as whether there is one and whether it widens the operands, its other
bits as the highest of the register numbers; the way of addressing, the
registers and the scale; then the displacement and the immediate. The full
version codes the way of addressing first and then each register by itself, also
one that is part of the opcode. Calls, jumps
to other functions and operands relative to the instruction pointer are coded
as the address they lead to, counted from the image's own addresses. Beside
the registers, the model follows the stack: a value stored at a distance from
the frame and read again later is known by how it came to be. What is no
instruction is taken for one, so that every byte string has a code; an
instruction cut off by the end of its section is followed by zeros.

*The relocation table* of a Windows program (`.reloc`) lists the places that
hold an address of the program, which the system corrects when it loads the
program elsewhere. The decoder walks the sections of the unpacked program byte
by byte; where a number lies between the start and the end of the image (32
bits, or 64 bits for a 64-bit program), one decision says whether the place
is listed, with 8 contexts of the bytes before, the section, and the distance
from the place before. The table follows from the places. The encoder leaves
out a table only when it comes back byte for byte: every place holds such an
address, and the entries are in order, padded to 4 bytes, as linkers write
them. The table of ooffice in the Silesia corpus, 222,376 bytes, takes 164.

The encoder finds programs by their headers wherever they lie, so also in tar
and ZIP archives, disk images and universal binaries
([src/program_files.hpp](src/program_files.hpp)). It takes a list of checksums
(SHA-256 or SHA-1, in each code directory of a signature) when every checksum in
it is that of its page. It codes the instructions of an input with 16 KiB or
more of code for one processor, with context models at level 4 and, with `-sN`
and `-smax`, where the time allows 14 µs an instruction of Arm, 10 µs one of
Alpha, or 4.2 µs a byte of x86 (20 µs, 11.5 µs and 6 µs for the wide models; 7 µs, or
2.3 µs a byte, for the plain and the light versions), and the context models for
the rest, and the memory at least the smallest tables. Under such limits the code
of every processor first gets the light version, where that fits; then each in
turn the plain one, then the one that weighs candidates, then the wide model of
the one it has; and at the end the largest tables that fit, halved as often for
each processor: no code gets the best while another is left to the context
models. When these turn out to be better for the code of one processor, or when
code has more instructions than its size lets expect, the encoder chooses again
for what is left. The code is unpacked after the rest, so each of the two may
take all the memory allowed; addresses in the data take another 4 µs each; and it keeps them only
when they are smaller than what the context models make of the same code. On
139 programs of macOS (every ninth of the 1,251 in its folders of commands and
system programs, 71.9 MB, all of them for Arm and x86 both) `-x -m4` packs
37.5% smaller so (7,187,288 bytes against 11,504,394); none is larger. The Arm
halves of ten larger ones, 22.9 MB, pack 35.6% smaller (3,067,313 bytes against
4,763,543), the x86 halves, 23.2 MB, 38.3% (3,377,555 against 5,469,752).
Unpacking takes 1.7 to 1.9 times as long as with the plain version, which needs
3.5 to 5.5 µs an instruction, and the code waits for the rest of the data.

With `-x -m4`, three x86 libraries for Linux of 2.1 to 5.3 MB (the C library, the
C++ library and a cryptographic one) and a Python library of 9.1 MB pack 28% to
35% smaller than without the model, seven Arm libraries for Android of 0.1 to 1.5
MB 23% to 44%, and five programs and libraries for Windows of 0.2 to 9.0 MB, two
of them for processors of 32 bits, 28% to 40%.
Unpacking takes 1.6 to 1.8 times as long as with the plain version, which needs
1.3 to 1.9 µs a byte of code.

**Sections by kind (kind 27).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 27, the whole
unpacked data. A program for Alpha processors in the ECOFF format has a dozen
sections of wholly different data. The sections of all such files in the input
are sorted by kind into streams, and each stream is packed as an input of its
own; what follows from other sections is left out.
[src/object_coding.hpp](src/object_coding.hpp) is the definition. The table: a
byte with the number of streams the decoder may unpack at once (1 to 4), plus
128 where tables are coded by coders of their own (below); for
each of 15 streams, or of 24 with the 128, a varint with its size and, unless it
is 0, a varint with the size of its packed stream (sizes in all at most 5/4 of
the unpacked data and 16 bytes); then the packed streams, each with its own byte
0. The last 5 of the 24 are the code of a coder: they have no second varint and
stand as they are. The packed streams never
hold a region of kind 19, 20, 26, 27 or 28 themselves, while the streams inside
a kind 20, 26 or 28 region may be of kind 27. The streams, in order: the bytes
outside the sections; the layout; `.dynstr`; `.dynsym`; `.rel.dyn`; `.msym`;
`.hash`; `.pdata`; `.xdata`; `.got`; `.rdata`; `.rconst`; `.data`; `.text`; and
`.dynamic`, `.liblist`, `.sdata`, `.init`, `.fini` and `.conflic` together. The
layout has 11 bytes for each section, in the order of the input, stored as
11 columns: its kind (0 to 17, in the order above); its form (0 as it is, 1
changed, 2 nothing but zeros, which no stream holds, 3 coded by a coder of
tables); 1 for the first section of a file, else 0; the number of bytes between
it and the section before (or
the start), taken from the first stream, in 4 bytes, the lowest first; its
size in 4 bytes. The changed forms, used when they give the same bytes back:

* `.hash`, the table that finds a symbol by its name, is its number of buckets
  alone (4 bytes): a bucket holds its first symbol and each symbol the next
  in its bucket, in the order of `.dynsym`, by the hash of System V.
* `.msym` has 8 bytes per symbol, the hash of its name and a number: the
  numbers alone.
* `.dynsym`, records of 24 bytes: the place of the name as the distance from
  the end of the name before (32 bits), and the value as the distance from
  the last value other than 0 (64 bits, a value of 0 as all ones), both as
  zigzag numbers; the records as 24 columns.
* `.rel.dyn`, records of 16 bytes: the address and the number of the symbol as
  zigzag distances from those before, then 4 bytes as they are, then the type
  in a byte of its own; 17 columns.
* `.pdata`, records of 8 bytes: both numbers as zigzag distances from those
  before, the second plus 1, or 0 as it is; 8 columns.

Bytes after the last whole record stay at the end. All codings but the
classic one take the files apart, whatever it gains.

*Tables coded from each other.* With `-x -m4`, `-smax` and, where the time and
the memory allow, `-sN`, the sections of form 3 take no bytes in the 15 streams.
A linker made them from each other and from the code, so most of what they hold
follows from the rest, and what does not is coded as a decision.
[src/object_tables.hpp](src/object_tables.hpp) puts them in an order in which
each needs only what is unpacked by then, and runs each coder over all files of
the input before the next one:

1. `.dynstr`, the names, byte by byte
   ([src/alpha_names.hpp](src/alpha_names.hpp)): the model of machine code
   (kind 28) with contexts of the parts of a C++ name, `method__5ClassXarguments`.
   Expected are the class of the name before, the arguments that the method had
   last, the method that followed the last one before, and three searches.
2. `.pdata` and `.xdata`, the functions and their records of what they do with the
   stack ([src/alpha_unwind.hpp](src/alpha_unwind.hpp)). The records stand in
   the order of the functions, and each function starts where the one before
   ends, so places and distances follow. Left are whether a function has a
   record, the 8 bytes of it, and the length of the function.
3. `.dynsym` and `.got`, the symbols and the table of addresses
   ([src/alpha_symbols.hpp](src/alpha_symbols.hpp)), a library before those that
   need it. A value is told by its place in a list: the next function without a
   symbol, the next address in its section, or what the library that has the name
   says. Most of `.got` repeats the values of the symbols.
4. The words of 8 bytes of `.rdata`, `.data` and `.sdata`
   ([src/alpha_words.hpp](src/alpha_words.hpp)). The C++ compiler writes the
   tables of virtual functions and the descriptions of classes by rules. So a word
   is told by the rule that finds it: the same class in an earlier program, the
   table of a base with the class exchanged in the names of its functions, the next
   function. Words that no rule finds, and numbers in `.data`, go to two streams
   as they are.
5. `.rel.dyn`, the relocations. Which words of the data are relocated, and by
   which symbol, follows from their contents but for few of them
   ([src/alpha_relocations.hpp](src/alpha_relocations.hpp)). Their order
   ([src/alpha_relocation_order.hpp](src/alpha_relocation_order.hpp)) looks
   random, but is what the quicksort of Version 7 Unix leaves when it sorts the
   linker's list by symbol, as that sort is not stable. The decoder makes the list
   and sorts it the same way. Of the list it must know only between which words
   of `.rdata` those of the other sections stood, object file by object file. The
   encoder has to search for these places: it tries changes at random and keeps
   those with which more of the sorted table comes out right, for up to about 25
   seconds a table. Where none is found that gives the whole table, corrections
   follow.
6. `.msym` follows from the names, the symbols and the relocations.

The streams from the 16th on: for each file with such sections, 4 bytes with
how far its first section is from its start; the words of `.rdata` and `.sdata`
that nothing foretells; the constants of `.rconst`, moved here from their
stream of the 15, and after them the numbers of `.data`, as the tables of one
follow from those of the other; the order of the relocations;
then the code of the names, of the functions, of the symbols, of the words of
the data, and of the relocations. The last two are coded by a small coder of
decisions ([src/decision_stream.hpp](src/decision_stream.hpp)), the others by the
model of kind 28. A file takes part when its headers name every kind of section
once, at most 30 in all. The encoder unpacks the tables again, all but the names,
and codes them the old way when a byte differs.

Mozilla's tar file in the Silesia corpus holds 134 such files beside its ZIP
archives. With `-x -m4` it packs to 4,290,235 bytes, against 11,468,380 without
kinds 27 to 30. The 24,230,128 bytes of Alpha code take about 1.9 MB of it, and the
16,470,760 bytes of the tables less than half of the 1,392,205 that they are as
streams alone.
With `-y`, which has the 15 streams of kind 27 and nothing else, it packs to
11,158,981 bytes, against 12,663,920.

**Records (kind 29).** Byte 0 is 17 (byte codes and code regions) whatever the
coding, and the table holds one region of kind 29, the whole unpacked data: a
table of records, a database, the data sections of a program.
[src/record_coding.hpp](src/record_coding.hpp) is the definition. Every byte
outside long runs of zeros is coded by itself, from its highest bit down, and
nothing is copied. After the table: a byte with the layout (0 none, 1 records
of one length, 2 records that start after a byte, 3 after two bytes, 4 after
two bytes with texts in them), then the length less 1, the byte, or both bytes,
and with layout 4 a byte with the room of a text, a byte with the number of
texts (1 to 16) and one with the column of each one's length, rising; a byte
with *t* (10 to 18, and at most the bit length of the unpacked size less 5),
plus 32 where a map of the parts follows, plus 64 for the wide model and plus 128
where a byte that is as good as certain is one decision; the map; a varint with
the number of runs of zeros, per run a varint with its distance from the end of
the one before (or the start) and a varint with its length; and the stream of the
range coder. The runs lie in order inside the data, and are written as they are read.

The engine is that of kind 28, with 24 contexts: the one to six and the eight
bytes before; the column, that is the place in the record, alone, with the
bytes before, and with the byte above (the one in the same column of the
record before) and its neighbours; the byte above that; the high bits of the
bytes before; and, for records of differing lengths and for none, the word of
letters and digits that is being written, with the word before, and the classes
of the bytes since the start of the record. In layout 4 the byte at the column of
a text's length says how many bytes the text has; its bytes take the columns
after it, at most as many as the room, and what follows the text goes on at the
column after the room, however long the text was, so that the columns after it
line up again. Up to four expected values: what
followed the last places with the same 24, 10 and 5 bytes before, and the byte
above. One set of weights is chosen by the column, so that the model learns for
every column which contexts are worth hearing: random bytes, sorted numbers and
names each have their own. The wide model has 40 contexts and takes half as much
time again. Both work in the finer steps of kind 28.

As with machine code (kind 28), a byte whose expected value is as good as certain
takes one decision instead of eight: whether it has that value. The decision is
worked out where one of the expected values, by the trust in it, came true more
often than not, and taken where it leaves less than 650 in 65,536 for another
value (300 in the wide model); else the bits are coded as usual. In tables whose
rows repeat a third to a half of the bytes go this way, and unpacking takes a
third to a half less time; data that repeats little takes as long as before.
Archives without the flag 128 code every byte bit by bit, the narrow model of
them in the coarser steps of its first format.

Few files hold one kind of data throughout. The *map* names parts of the data
that have rows of their own, up to 2^20 bytes long, from the first byte of the
part on, or that are blocks which begin like the last block of the same kind. The
layout of the whole goes on beside it, so that columns learned once serve all of
the data; where a part is marked plain, its records of one length do not count.
From the part come 8 more contexts (its column, the byte above in its rows with
the neighbours of that and with the bytes before, or in a block the byte at the same of the
first 64 places of the one before), one more expected value and one more set of
weights, chosen by the column. The map is written as a varint with the size of a
list, a varint with the size of its record code, or 0 where the list follows as it
is, and the one or the other. The list: varints with the bytes from the start of
one part to that of the next, the first counted from the start of the data plus
one, and a 0 behind the last; per part a varint with the length of its rows (0:
none); and per part a varint with its kind times 8, plus 4 where the column says
little, as in a picture, 2 for a block and 1 for a plain part. A part reaches to
the next. The code of the list has no map itself, and a map needs the flag 128.

The encoder prices 88 lengths of rows (1 to 64, and of those up to 4,096 the 24
at which bytes come again the most) for every 256 bytes of the data, by counts of
the bytes in a column, under the byte above, and between that and the byte before,
and takes the cheapest way through them, where a change costs 600 bits. It codes
the data with this map beside the layout found, beside none, and beside the
layout with those parts plain in which it saves little, and without a map, and
keeps the smallest. It names neither blocks nor pictures. As that doubles the
time to pack such data and saves little on most files, it looks for a map only
where the wide model is used too (`-smax`, and `-sN` with time for it). With a
map, unpacking takes a fifth more time. With `-smax` the database osdb of the
Silesia corpus packs to 1,256,733 bytes with one, against 1,267,491.

The encoder counts, over four parts of 32 KiB of the data, what adaptive
counts per column and per byte above would spend on each byte, for every length
from 2 to 256, for records after each of up to 120 pairs of bytes that are one
in 8 to 250 of all, and for lines after a line feed; the best three are
candidates, with none, and the best length where it foresees the bytes too. For
the pairs of bytes it also looks for columns whose byte is the length of a text
that follows it in nearly every row; the pair that brings the most texts in
line is a candidate too, and rows with texts are tried both ways. Data
of up to 1 MiB (runs of zeros of 512 bytes and more not counted) is coded whole
in every candidate; of larger data four parts of 128 KiB are, and the best
candidate goes on only where it comes near what the context models make of the
same parts. The input is packed as any other beside it, and the smaller stream
kept; records of more than 1 MiB of data only where they are 1/50 smaller, as
they unpack at 0.9 to 2 µs a byte, several times slower than the context models
on data that packs well. Text, and inputs an eighth or more of which are
photographs or pictures with coders of their own, are not tried. It takes
context models at level 4, or with `-sN` time for 2.3 µs a byte (3.5 µs for the
wide model) and for the context models of everything else, which save more for
their time. Where the wide model may be used, both code the data, and the
smaller is kept.

On the Silesia corpus, without the rules of kind 32, the star catalogue sao packs
to 3,732,948 bytes as records of 28 bytes, against 4,262,674 with the context
models, and the database osdb to 2,065,461 as records that start after the bytes
60 02, against 2,354,006, each unpacked in 15 to 19 s instead of 3 to 6 s. Of five databases and tables of macOS of
0.9 to 6 MB, four pack 17% to 48% smaller, and one stays with the context models.

**Tables of numbers (kind 36).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 36, the whole
unpacked data: the data sections of programs, libraries that turn one character
set into another, time zone data.
[src/number_table_coding.hpp](src/number_table_coding.hpp) is the definition. It
is the coding of records (kind 29) with three things more:

* *A layout for every stretch.* The data is divided into stretches, each with a
  record length of its own (0 to 255; 0 stands for none) and with the kind of its
  numbers: bytes, numbers of 2, 4 or 8 bytes with the lowest byte first, of 2
  bytes with the highest first, or lists of ranges.
* *The highest byte first.* The bytes of a number are coded from the highest to
  the lowest, in whatever order the data has them: the high ones repeat, and
  with them known the low ones are easier to foresee.
* *Tables that follow from others*
  ([src/number_tables.hpp](src/number_tables.hpp)). A program that turns the
  characters of one set into those of another has a table for it, and mostly
  one for the way back. The second says nothing new: where the first has the
  number *y* at place *x*, the second has *x* at place *y*. Or two tables turn
  the characters of one set into those of two others, whose order is much the
  same. In both cases the numbers of the later table go up where the partners in
  the earlier one do, so that what stands for one key says what stands for the
  next. Up to three numbers are foreseen so. Tables with few numbers leave out
  what they have nothing for, and a list of ranges beside them (the first key,
  the last, the place in the table) says which keys they have. A range follows
  from the one before it but for the gap between them, which is what is coded,
  and the keys of the earlier table say which gaps to expect. Last, in a table
  that holds every number of a range once, the numbers that are left foretell the
  next.

After the table: a byte with *t*, as for kind 29 without its flags; then the
stream of the range coder, to the end. It begins with the plan, a list of
numbers coded seven bits at a time by the model that codes the data after it:
the stretches (the distance from the one before, the length, the kind); the runs
of zeros that are left out; the tables that hold every number once (where, how
many, the least and the most); and the runs of numbers that follow from an
earlier table (where, how many, a byte of flags, the number that stands for
nothing, the key before the run; then, unless the run goes on with what the one
before it has learned, how far back the earlier table is, its size, its number
for nothing, and where the lists of ranges of both are). At most 1,048,576 of
each; an earlier table lies wholly before the run that follows from it and has
at most 131,072 numbers. Places of tables are counted in numbers of 2 bytes from
the start of the data. A plan is refused when anything in it lies outside the data or
looks at what is not unpacked by then: a run begins with a whole number of its
stretch, and no zeros are left out inside it.

The engine is that of kind 28 with 48 contexts: those of the wide model of kind
29, with the bytes of the number at hand, the numbers before it, up to four of
the ones above it, bytes at even distances, the last number with the same high
byte, and what stood after the last text or number between zeros. The expected values are those of kind 29 and what
the rules above foresee, each with its own measure of trust, and one input of the
mixer is the share of the numbers left that go on with a 1.

The encoder first looks for tables
([src/table_finder.hpp](src/table_finder.hpp)): stretches of numbers of 2 bytes
that hardly ever repeat, but for one that stands for nothing. Three numbers in a
row in one table that are as far apart as the places of three numbers in
another are a sign that one follows from the other. Signs that agree are followed
up by foreseeing the numbers as the decoder will. Then it divides the rest into
stretches ([src/stretch_choice.hpp](src/stretch_choice.hpp)).

Whether a rule saves anything shows only in what the coder makes of it, as its
contexts often know as much. So the encoder codes the data four times side by
side: with all that was found, with all but the tables that hold every number
once, with layouts alone, and as one stretch without a layout; and it notes for
every 16 bytes how much code there is. It keeps the runs and the tables that took
less than the same bytes did without them. Each part of the data then takes the
layout of the trial that made the least of it: going from part to part, the
encoder adds up for every trial what the data takes up to there when the last
part has the layout of that trial, with 3 bytes for each change of layout, and at
the end goes back along the least of these sums. The plan so made is tried in
turn, and so are up to two more that follow from its own trial, as long as each
saves a thousandth. The smallest of all is kept. Of large data, the trials are
made with smaller tables of contexts and serve for comparison only. As the rules
foresee numbers from numbers before them, the encoder unpacks the code once and
compares before it writes it.

Kind 36 is tried where kind 29 is, beside it, with `-sN` where there is time for
4 µs a byte, and the smallest stream is kept. Of more than 1 MiB of data the
encoder codes the whole only where runs that follow from others make up a 32nd of
it, or where four parts of 128 KiB come within a hundredth of the best of the
other codings.

**Text apart (kind 30).** Byte 0 is 17 (byte codes and code regions) whatever
the coding, and the table holds one region of kind 30, the whole unpacked data:
an archive of programs with their documents, a disk image.
[src/text_split.hpp](src/text_split.hpp) is the definition. The input is looked
at in blocks of 512 bytes; the table: a varint with the number of stretches of
text; per stretch, in order, a varint with its distance from the end of the one
before (or the start) and a varint with its length, both in blocks; a varint
with the size of the packed stream of the text. Then that stream, which holds
the stretches one after the other, and the packed stream of the input with
zeros in their place, each with its own byte 0. They may hold a region of kind
21, 23, 29 or 36 but none of the kinds that stand before this one (18 to 20, 22, 24
to 28 and 30). The decoder unpacks both side by side. So the words of all the
text of an archive teach the word code together, and the rest reaches the
coder of records without it.

A stretch of text begins with a block of which 95% are text (tab, line ends
and the characters from space to `~`), and goes on while 80% are; stretches
with less than two blocks between them are one, and those of less than eight
blocks are left. The encoder looks for text in
the modes of kind 29 without a memory limit, and splits only where the other data
repeats little of the text, which neither stream can copy from the other any
more: the different strings of 16 bytes that stand in both are fewer than 1/31
of the bytes of the other data that are not in runs of zeros. The rule comes
from 13 archives of programs and libraries, packed both ways: of the six it
splits, five are 0.6% to 1.8% smaller for it and one 0.4% larger; of the seven
it leaves, none would be smaller, and one would be 12% larger. For large inputs
that is all, and both parts need 64 KiB or more. Where both together have no
more than 4 MiB, and either has 8 KiB at least, the input is packed both ways and
the smaller stream is kept: of small programs, whose code is coded apart, some
get 10% smaller split and others 9% larger, and no rule told them apart.

**Molecules (kind 31).** Byte 0 is 17 (byte codes and code regions) whatever
the coding, and the table holds one region of kind 31, the whole unpacked data:
a text with tables of molecules, as chemical databases give them (MDL molfiles,
version V2000, alone or in SD files). Such a table is a drawing written as
numbers: the places of the atoms and the bonds between them.
[src/molecule_coding.hpp](src/molecule_coding.hpp) is the definition. The table:
a varint with the size of the rest; a varint with the number of molecules; three
varints with the kinds of atoms, bonds and counts lines that occur (what stands
in such a line beside the numbers coded; at most 256, 16 and 256); a varint with
the size of the code, and the code. Then the packed stream of the rest, the
input with the byte 1 in place of every table taken out, with its own byte 0; it
may hold a region of kind 21 or 23, but none of the other kinds that stand for
the whole data.

The code goes through the engine of kind 28: first the kinds, as text, then the
molecules. The bonds come first, then every atom is placed from one that it is
bound to: where the bonds of that atom part evenly and at the usual length; or
at one of the even turns; or at a turn and a length. What is still off, mostly
the last digit, follows. Lengths and angles are whole numbers, and sines and
angles come from turning step by step (CORDIC). A table is taken where writing
it again gives the same bytes: 1 to 255 atoms in a plane, four digits after the
point; the others stay in the rest. The encoder takes the tables out where they
are a quarter of the input or more, in the modes of kind 29. nci of the Silesia
corpus, 33.6 MB of such files, packs with `-x -m4` to 354,572 bytes instead of
935,831 and unpacks in 1.6 s instead of 29 s.

**Numbers by rules (kind 32).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 32, the whole
unpacked data. [src/rule_coding.hpp](src/rule_coding.hpp) is the definition.
Two rules make the numbers of binary tables short.

*Units.* Numbers with a point are often whole multiples of a unit: cents, a
thousandth of a second, a step of a scale. Written as floats of 32 or 64 bits
they look random to their last bits. The encoder looks at a window of 32 KiB in
every 128 KiB, for records of the lengths at which bytes repeat most and of 4, 8
and 12 bytes, and at every place of a record for numbers of either size and byte
order. Their unit is their greatest common divisor, found by Euclid's algorithm
on the smallest differences between them, with a bound on what rounding has
left in each step; it is fitted to all numbers and then placed where the most of
the stretches that each number allows it meet. Where a power of ten times the
unit is whole, the number is a decimal one, and dividing by that power gives its
very bits. Angles in radians that were written in degrees or hours, minutes and
seconds come out right to the last bit by the steps that programs take from one
to the other. The numbers are then replaced by their whole multiples, in as few
bytes as they need, the highest first, or by the differences of these where
that is far shorter; what a number is off by, up to 3 of the smallest steps,
stands in a byte beside it where that happens in more than one record of 1024,
and the few numbers that fit nothing are listed whole.

*Lists.* A column of the rows of a database may hold the numbers of a list in
random order: keys, or anything that rises by even steps once sorted. The
encoder sorts the column, fits a line to it, and takes the column out. Its code
says which places of the line are left out and which numbers lie beside it, and
then the order: a row holds one of the numbers that no row before it held, so
the more rows there are, the less each costs: 15.2 bits for each of 98,998 keys
instead of 16.6.

The table: a varint with the number of tables with units; for each, varints with
the bytes from the end of the one before (or the start) to it, its records, their
length (4 to 256) and its columns; per column a byte with its place, a byte (bits
0–3: 0 the multiple times the unit, 1 degrees, 2 hours, 3 decimal; bit 4: 64
bits, not 32; bit 5: the most significant byte comes first; bit 6: differences;
bit 7: a byte with the error follows), a byte with the digits after the point, a
byte with the width of the multiples (1 to 7), 8 bytes with the unit as a float
of 64 bits, the least significant first, and a varint with the smallest multiple,
the sign in its lowest bit; then a varint with the count of listed numbers, and
per number a varint with those of the table between it and the one before, and
its bytes. Then a byte with the number of lists; unless it is 0, the two bytes
that the rows start after, a varint with the rows, a varint with the places that
look like a start but are none, for each of them a varint with the starts since
the one before, and per list a byte with its place after the start (bit 7: the
most significant byte comes first), 8 bytes with the first number and 8 with the
step, in 2^−32, a varint with the size of its code, and the code. Then the
packed stream of the rest, with its own byte 0, which may hold a region of kind
21, 22, 23, 29 or 30 but none of the other kinds that stand for the whole data.

All of it is computed in whole numbers, sums, products and quotients of floats
too ([src/soft_double.hpp](src/soft_double.hpp)), so that every machine gives
the same bits. The encoder applies a rule where a simple count of the bytes
says that it saves a sixteenth, in the modes of kind 29. On the Silesia corpus
the star catalogue sao packs with `-x -m4` to 1,866,854 bytes instead of
3,732,948, and the database osdb, with its texts in line (kind 29), to 1,826,606
instead of 2,065,461; a made-up track of 30,000 positions in degrees with six
decimals packs to half.

**Files of an archive (kind 37).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 37, the whole
unpacked data. [src/tar_coding.hpp](src/tar_coding.hpp) is the definition. A tar
archive of sources holds programs, headers, manuals, web pages, scripts and
pictures as the folders have them, mixed. A coder that learns as it goes does
better where files of one kind follow each other. The files, each with its
headers and its padding, are sorted into groups by the ending of their names;
endings that are numbers are one, and a group of less than 16 KiB or of one file
joins the files without an ending. The first group is the one with the most
words, and each next one shares the most words with the one before. The table:
a varint with the bytes before the first header, a varint with the number of
files, a byte with the number of groups (2 to 64), a varint with the size of a
code and the code, which says for each file in the order of the archive whether
its group is that of the file before, and if not which one. Then the packed
stream of the archive in its new order, with its own byte 0, which may hold any
region but one of kind 19, 20 or 37. The decoder unpacks it, walks the headers,
and puts each file back. The region stands in a stream inside a region of kind
20, or in none. `-smax` writes it for archives of 16 files or more.

**Generated strings (kind 35).** Byte 0 is 17 (byte codes and code regions)
whatever the coding, and the table holds one region of kind 35, the whole
unpacked data. [src/generated_coding.hpp](src/generated_coding.hpp) is the
definition.

Test tables and the data of benchmarks fill columns with "random" characters,
and the programs that write them mostly take one of the classic generators of
random numbers. The multiplicative generator modulo the prime 2^31 − 1 of Park
and Miller, the "minimal standard", with the multiplier 16807 or 48271 (in C++
`std::minstd_rand0` and `std::minstd_rand`), gives values of 31 bits. A string
is written from a seed: each value of the generator in turn gives five
characters, six bits each from its lowest 30 bits, the lowest first or the
highest first, out of a table of 64 characters. Ten characters carry 60 bits,
and all of them are made by the 31 bits of the seed. The transform finds such
strings, writes their seeds in its table and leaves a filler in their place.

The encoder does not know the table of characters. It builds tables from the
classes of characters: the digits, the small and the capital letters, each in
its order, and two other characters; the blocks in any order, the letters also
by pairs (aA… or Aa…): 84 shapes, each tried with both multipliers and both
orders of the digits. On up to 8,192 windows of ten letters or digits, from the
whole input or, in an input of more than 1 MiB, from 16 parts of 64 KiB spread
over it, it counts the different windows that are two values of the generator,
one after the other: the characters give the lowest 30 bits of the first value,
and its 31st bit is the one under which the next value follows. A window that no
generator wrote passes once in about five hundred million. The tables that fit
any of 1,024 of these windows are tried on all of them, and the one that the
most fit is kept where 8 or more do; the two other characters are those that fit the most different windows that
hold one of them. A string that repeats counts once, so that a column of a
hundred names repeated a thousand times does not outvote a column of codes. In
files without such strings the search takes 1 to 6 ms.

Then every place where two values or more follow each other is found. Modulo
2^31 − 1, moving a value by six bits turns its bits round, and that goes with
every step of the generator: a window that starts a character before a field,
over a digit say, is two values as well, with another seed, about once in 4,096
fields. So the four starts after each place found are looked at too, and the
places that overlap make a group, of which one at most is taken. A string of
more than 16 values is taken in pieces of 16, each with its own seed. For each
length of field, 2 to 16 values, the encoder keeps the places whose seed is there only
once, as a string that repeats is better left to the coders that copy. It counts
what their seeds cost as a list in some order, as kind 32 codes a column
(*Lists*, above), taking of each group the first place whose seed lies on the
line, and as they are, 32 bits each, taking the first of each group; against 6
bits a character, the length and the coding that save the most win, with 64
fields at least. Every field is written again from its seed and compared before
it is taken.

Unpacking reads the rest from its start and takes from every run of the filler
as many fields as fit in it, one after the other; the bytes left over stay. The
filler is the rarest byte value under which this finds the fields and nothing
else; it may stand elsewhere in shorter runs. The encoder tries the 16 rarest. The rest has the size of the input,
so the rows of a table keep their layout for the lists of kind 32 and the
records of kind 29, to which the filler is a column that costs nearly nothing.

The table: a byte with flags (1: the multiplier 48271, not 16807; 2: the highest
digit first; 4: the seeds as a list); a byte with the values of a field (2 to
16); the 64 characters by their digit, all different; the byte of the filler; a
varint with the number of fields (one or more, fewer than 2^27, and at most the
unpacked size over the length of a field). Then, for a list, 8 bytes with its first number and 8
with its step, in 2^−32, the least significant first, a varint with the size of
its code, and the code, as in kind 32; else 4 bytes for each seed, the least
significant first, each from 1 to 2^31 − 2. Then the packed stream of the rest,
with its own byte 0, which may hold a region of kind 21, 22, 23, 29, 30 or 32,
but none of the other kinds that stand for the whole data; the stream inside a
region of kind 18, 20, 25, 27, 28, 33 or 34 may be of kind 35. Unpacking decodes
the seeds beside the rest, which it unpacks into the output, and writes the
strings into their places.

It is written in every coding but the classic one, for inputs of 16 KiB and
more. Under a limit on the unpacking time a field counts 150 ns and a byte half
a nanosecond. The database osdb of the Silesia corpus, a table of the AS3AP
benchmark, holds in its column `code` 99,999 strings of ten characters made by
the multiplier 16807 from the seeds 10,001, 20,001, 30,001 and on in steps of
10,000.1, shuffled; the last row holds `BENCHMARKS` instead. With `-x -m4` it
packs to 1,267,491 bytes instead of 1,810,345, and with the default settings to
2,128,163 instead of 2,761,140: the seeds cost 15.2 bits each, where the strings
took 58.6. Its names and addresses, written by the same generator, repeat, and
are left as they are. No other file of the corpus changes.

**Black-and-white pictures (kind 33).** Byte 0 is 17 (byte codes and code
regions) whatever the coding, and the table holds one region of kind 33, the
whole unpacked data. [src/bitmap_coding.hpp](src/bitmap_coding.hpp) is the
definition. Only `-x -m4`, and `-sN` and `-smax` where the time allows it, write
it.

Scanned pages, faxes, masks and halftones hold one bit a pixel. The encoder
knows no file format here: it looks for stretches whose bytes are mostly all
paper or all ink, whose other bytes hold few changes, and that are far more like
themselves at one distance, the length of a row, than at others. Where a
pattern repeats after several rows, the row is the shortest part of that length
that is a minimum of its own. So it finds bare pictures, those of PBM, BMP and
TIFF files, and those of PDF documents whose zlib streams are decompressed. It
takes 8 KiB or more in rows of 8 bytes or more; where a gap follows, what lies
before it tells the length of its rows, as another picture may come after. It
takes none across the border of
two joined files, nor from a program or a raw photograph. This comes right after
the zlib streams of PDF documents are decompressed, before their text is taken
out. A part of 128 KiB from
the middle of each is coded by this model, by the context models and by whatever
else would take it; the picture is taken only when this model saves a twentieth
or more. The largest are tried first, sixteen at a time, until none of sixteen
is taken. In an input with many stretches that look like pictures and have no
rows, the search passes over some blocks after each, a few more every time, and
may miss a small picture that lies in them.

Most scanned pages in PDF documents, and many TIFF files, hold their rows in the
fax code of ITU-T T.6 ("Group 4"). [src/fax_coding.hpp](src/fax_coding.hpp)
reads it: the streams with the filter `CCITTFaxDecode` and a K below 0, and the
strips of TIFF files with the compression 4. T.6 leaves its encoder no choice, so
the rows alone give the code back; unpacking writes it again. Some encoders write
two runs where T.6 passes over many changes; the places where they do are listed
in the table, a byte or two each. The encoder writes every row again as it reads
it, and ends the picture before the first one that would come out differently;
what follows stays in the rest. The code of T.4 ("Group 3") and JBIG2 stay as
they are. A few bytes of code can stand for a large blank page, so the rows of
all the fax codes of an input, with 40 bytes more for each row, may take no more
than 128 times its size and 16 MiB: the encoder leaves out what goes past that,
and the decoder refuses it, as it does a code that ends before its picture.

Pictures that follow each other with rows of the same length, the pages of a
document or the strips of a page, are joined into sheets of up to 8 MiB of rows
and coded as one picture, so that a page starts with the letters of the page
before: 4% to 8% less for four pages.

Every sheet has a model of its own, so that up to four unpack at once, beside
the rest of the input. A stretch of 32 paper pixels inside paper is one
decision, which more than half of a scanned page goes by. Every other pixel is
mixed from 32 contexts: templates of the pixels around, some of which were
found by a search over scanned pages; where the two rows above change; the ink
around; and what stands beside earlier places that look the same. A page of text
repeats its letters, so the encoder and the decoder keep, by two hashes of the
nearest pixels, the last eight places each, compare them over a window of 21
columns and 11 rows, follow the best two and let all vote. For halftones the
encoder writes the two offsets at which the picture is most like itself, and the
pixels there are contexts too.

**PDF text (kind 24).** Byte 0 is 17 (byte codes and code regions) whatever
the coding, and the table holds one region of kind 24, the whole unpacked
data. A PDF document draws its text with operators whose operands are
strings, and arrays of strings and numbers:
`[(Mo\273e)-334(z)-1(ap)-27(omnieli.)]TJ` draws a line of a novel with a word
space (-334) and small moves between pairs of letters, its words cut into
pieces and its letters beyond ASCII written as escapes. Each such operand, a
literal, leaves the input, and its text goes whole into a text of its own,
with its letters as bytes, a space for each word space and a line feed after
each literal; what is left (the rest) and the text are packed as any other
input, so that the text reaches the word coder, and the numbers and the
places where a string ends inside a word are coded by a model of their own.
[src/pdf_text_coding.hpp](src/pdf_text_coding.hpp) is the definition. A literal is an array
of strings and numbers before `TJ`, or a string before `Tj`, `'` or `"`,
written exactly as these rules write it from its text and numbers: in a
string, bytes below 32 and 127 as `\ddd` (three octal digits), bytes from 128
as `\ddd` with flag 2 and as they are without, `(`, `)` and `\` as `\(`, `\)`,
`\\` or with flag 4 as `\050`, `\051`, `\134`; no empty string, none with a
line feed, and with flag 1 none with a space inside an array; a number as an
optional minus sign, digits without leading zeros (one 0 before a point),
optionally a point and 1 to 6 digits, at most 15 digits, no minus before a
zero; an array as `[`, its items with nothing between them, `]`, with at least
one string. In the text, an array's strings follow each other, with flag 1 a
space where the only number between two strings is -150 or less, and every
literal ends with a line feed. The rest is the input with each literal
replaced by the mark (a byte value the encoder chooses) and every byte of
the input equal to the mark written twice; no literal is followed by the
mark in the input, so a lone mark is a literal and two marks one byte. The
table: a flags byte (1, 2, 4 as above, 8 for numbers that follow from the
lines, below, 16 where the text is packed after the rest in one stream, 32 for
places taken out of the rest, below, the other bits 0), the mark, a
varint with the size of the rest, a varint with the size of the text, a
varint with the number of literals (64 or more), a varint with the size of
the code and the code; with flag 32 a varint with the size of the rest without
the places, a varint with the size of the code of these and that code; then a
varint with the size of the packed stream of
the rest, that stream, and the packed stream of the text to the end, each
with its own byte 0; with flag 16 the first of them is the last, and holds the
rest and then the text, for a document whose words stand in the rest too, as in
an archive with its source: the encoder does so with `-smax` where a tenth of
the text's strings of 14 letters do. Neither stream holds a region of kind 18, 19, 20 or 24
itself; either may be of kind 21, 22 or 23, and the stream inside a kind 18
or 20 region may be of kind 24 (and so may the stream inside a kind 25
region). The code is one stream of the range coder of
the context models; per literal, in order: whether it is an array; for an
array, how many numbers stand before its first string, one bit per number
and one to end (at most 8), and those numbers; for each two bytes of its text
next to each other, not beside a space it holds for a word space, whether a
string ends between them, and if so whether one number stands between the
two strings, if not whether none does, if not one bit per number beyond two
(at most 64), and the numbers; the number of each word space; how many
numbers stand after its last string, and those. A number is its count of
digits after the point (whether it is that of the number of its kind before,
if not three bits) and its value: whether it is the last value in its first
context, whether it is the value before that one there, whether it lies
within 4 of the first (a sign and a step), and if none of these whether it is
0, its sign, its bit length (one bit per length passed) and its bits under
the leading one. Each bit mixes three adaptive counters found by hashing its
contexts (the font, which is the name before the latest `Tf` operator
before the literal; the two bytes on both sides; the latest small move of
the line; for word spaces, the line's last space, its other value and how
long the value has held), with a mixer whose weights the kind of the bit
chooses. All arithmetic is integer. The decoder unpacks the rest and the text
side by side and walks the rest: its bytes go to the output, two marks as
one, and for every lone mark the next line of the text is written as the
literal the code describes.

*Numbers that follow from the lines (flag 8).* A typesetting program such as
pdfTeX knows the width of each letter to a small part of a point, but the
numbers in an array are whole thousandths of the font size. So it follows two
positions, its own and the one a reader of the document arrives at, and
wherever they are half a thousandth or more apart it ends the string and
writes the difference: word spaces, kerns, and the many small moves of 1 that
make up for the rounding of the letters before. All of these follow from few
facts, and with flag 8 they are computed
([src/pdf_spacing.hpp](src/pdf_spacing.hpp)). Both sides read from the rest,
from each `%PDF-` to the next, the fonts named in `/Font` dictionaries and
their `/FirstChar` and `/Widths` (objects written as `12 0 obj` and those in
streams of objects; the later of an object written twice), and at each literal
the font, its size (`Tf`), the place on the page (`Td`, `TD`, `Tm`) and whether
the next literal within 96 bytes stands further right on the same line. The
code of an array is that above, with these decisions put before its own:

* Facts, told where they are first needed: for a font, whether its spaces are
  known, and if so their natural width, what the end of a sentence adds, and
  whether the spaces after punctuation differ (after `.`, `?`, `!` a space
  takes three times the stretch of another, after `:` twice, after `;` 1.5
  times, after `,` 1.25 times, and that much less of the shrinking; not after a
  capital letter); for a letter of a font, by how much its own width exceeds
  the one in `/Widths`; for a pair of letters of a font, at its first kern, the
  kern beyond the number written. Lengths are in 1,024ths of a thousandth.
* The first space of a line is guessed from the stretch of the line, whether
  each guess holds being one bit: the stretch of an earlier literal on the same
  line (of the last eight whose stretch is known; one in the same font first),
  so that a formula in between does not end it; the one that brings the line's end to
  where the next literal starts, with a space before it or not; the one that
  brings it to where the most lines so far ended, up to four such places; none.
* After it, the stretch is known between two bounds, and every number, and
  every place without one, narrows them, as the positions are then less than
  half a thousandth apart. A further space is the nearest number to what the
  middle of the bounds gives, or the next nearest; whether a string ends
  between two letters is a bit whose contexts are how far the difference is
  from half a thousandth and how far the bounds reach; the number there is the
  nearest one to the difference (at a kern), or 1 or -1. A guessed stretch is
  held to until the bounds exclude it, then the next guess, then the bounds
  alone.
* A space before the dot of a dotted line is that before the last dot, or one
  more or less, in contexts of how the last twelve differed.
* What does not follow from its line often depends on the letters beside it, as
  the spaces of formulas do: the last such space between the same two letters in
  the font is a guess, asked before those of the line once it has come again;
  so is the last kern of the pair in any font, and the last number before
  the first string of an array that came after the same letter and font. That
  number may also be a space of the line that the array goes on, unless each
  space of that line is stretched by more than four times the font size.

A number no guess names is coded as without flag 8, in contexts of the font and
of the letters. Each of these bits has eight contexts, whose counters vote, and
one more vote for what is known beforehand, how far the difference is from
where the number would change against how well it is known; two mixers, one
chosen by the kind of the decision and one by its aspect too, are averaged, and
a table refines the sum. After several numbers in one gap, a decimal, or a jump
of more than 30,000 the line is followed anew. The encoder finds the facts from all
lines of a font: the natural space is where the most lines have theirs, or
what makes the spaces after punctuation agree with the others; the errors of
the letters and the kerns start at 0 and at the mean of their numbers, and
wherever a line contradicts itself at every stretch, those between the two
places that contradict each other the most are moved, each by its part, just
as far as makes them agree (Kaczmarz's method), in up to twelve rounds over
the lines. It codes the numbers as they are, following the lines, and
following them without errors and kerns told (for documents that give the
letters' own widths), and keeps the smallest.

The encoder looks for literals in an input that holds `%PDF-`, after the
first `%PDF-`, at most 64 KiB each; it chooses flag 2 when no fewer bytes
from 128 are written as escapes than as they are, flag 4 when more
parentheses and backslashes are written as octal escapes than with a
backslash, and flag 1 when at most one in a hundred strings of arrays holds
a space; the mark is the input's rarest byte value. A literal that runs
across the start of a joined file, or is followed by the mark, stays in the
rest; so does every literal when fewer than 64 are found. The input is packed
as it is too, on a thread of its own, and the smaller is kept. The rest is
packed as any input (its arrays of samples and its numerals taken out where
they pay), the text as text. Where the unpacking time is held to a limit
(`-s`), and in the classic coding, no text is taken out. On the Polish novel
of the Silesia corpus, a PDF document set by TeX without compression,
`-x -m4` packs 21.7% smaller (741,690 bytes against 947,390) and unpacks in
less than half the time; on 48 PDF files of one Mac (25.8 MB) the automatic
coding packs 0.95% smaller (11 files smaller, by up to 15.5%) and `-x -m4`
0.07% smaller, in about a tenth more time to pack.

*Places that follow from the dots of a printer (flag 32).* A program that
typesets for a printer, and whose pages another one turns into PDF, leaves
every word and every piece of one as a string of its own, with a move between
them: `(the)Tj 17.04 0 Td (tide)Tj 21.6 0 Td (w)Tj`. These numbers are then
most of the rest. Yet every place is a whole number of the printer's dots, the
move starts where the last string started, so that most of it is that string's
width, which `/Widths` tells, and what remains is a space or a kern. A kern is
the same wherever its two letters meet, and the spaces of a line are stretched
alike. [src/pdf_moves.hpp](src/pdf_moves.hpp) is the definition: both sides
follow the pen in whole numbers, from the widths, the font, its size, the size
of a dot and where the dots begin, and only what does not follow is told: where
a line starts, how many dots a space has where the line does not say, a kern
that is new, which strings are joined by the same operators, and by how few
units a place missed its numerals. The operands of these `Td` and `Tm` leave
the rest, and between joined strings the operators do too. A document takes
part when 64 places or more are found, four of five of them exact, and when
their code is less than a tenth of what it takes out; the encoder puts them
back once and compares. It is rare (documents made with one version of
Ghostscript; 3 of 1,185 on one Mac), and there it is much: a German course of
371 KB packs with `-smax` to 68,490 bytes instead of 104,022, an article of 210
KB to 37,883 instead of 51,943.

**Samples (kind 22).** Byte 0 is 17 (byte codes and code regions) whatever the
coding, and the table holds one region of kind 22, the whole unpacked data.
The table of the stretches follows: a varint with the size of the rest (the
input without its stretches); a varint with the number of stretches (one or
more); per stretch a varint with the bytes of the rest between the end of the
stretch before (the start of the input for the first) and this one, a varint
with its frames (one or more), a byte (bits 0–1: the bytes of a sample less
one, 0 to 3; bit 2: the most significant byte of a sample comes first, never
set for samples of one byte; bit 3: the samples are signed; bits 4–5: the
channels less one; bit 6: the stretch is a picture, coded by the picture
coder; bit 7: the samples are floats, set only for signed samples of four
bytes that are no picture), a byte (bits 0–5: the number of low bits left out
of every value, fewer than a value has bits, 0 for a picture of the picture
coder, and two fewer at least for one of the quick coder; bit 7: the stretch
has a code of its own, and a picture is the quick coder's; bit 6, for a picture
without bit 7: it is coded with filters trained on it; with bit 7 and no
picture: the
stretch follows the latest stretch before it that has a code of its own and
follows none itself, which must be of the same width, byte order, sign,
channels, row and left-out bits, floats or not), a varint with its row (0, or
8 to 131072 frames and no more than the stretch has), and for a picture
(samples of one or two bytes, a row, a whole number of rows) or a stretch
with a code of its own a varint with the size of that code; then a varint
with the size of the code that the stretches without one of their own share,
and that code (empty when there are none); then the stretches' own codes, in
order. A stretch is its frames times its
channels samples, the channels taking turns; the stretches lie in order and
with the rest they make up the input exactly. Then, unless the rest is empty, a whole packed stream,
with its own byte 0, that unpacks to the rest; it may be a stream of kind 21,
but it never holds a region of kind 18, 19, 20 or 22 itself, while the stream
inside a kind 18, 20 or 35 region may be of kind 22. The decoder unpacks the
rest and walks the stretches: the bytes of the rest before a stretch go to the
output as they are, then the samples of the stretch are read from the code and
written.

A picture is coded by the image coder, as the pixels of a PNG image are
(above): its row is the image's width, its rows the height, its channels the
samples of a pixel, of 8 or 16 bits; signed samples are counted from the
lowest one, so that all run from 0; pictures of 8 bits are coded with the
pixel networks.

A picture with bit 6 is coded with trained filters;
[src/trained_picture.hpp](src/trained_picture.hpp) is the definition. Its
samples are the values counted from 0. The code: a byte with *K*, the number
of filters of each channel (1 to 32) less one; a byte with *N*, the taps of a
filter (1 to 128) less one; a byte with the bits left out of the misses that
are kept; a byte with the binary logarithm of the samples of a band (16 to 26);
a varint with the size of the code of the filters and that code, weights of
2^−13; a varint with the size of the code of every band but the last; and the
bands, whole rows each, which the decoder unpacks side by side. A tap is a
known sample near the one that is coded, taken as its difference from the
sample to the left; the taps of a channel are the *N* nearest among those at
most nine rows and pixels away, those of other channels among them. Every
filter foretells the sample; their forecasts are joined with weights that are
the cube of the least sum of squared misses at the 20 nearest known places over
each one's own. To that is added what the joined forecast has missed by on
average in three kinds of surroundings, so that a lean to one side is made good.
The miss is coded as its size in steps, its sign and its bits, each a decision
mixed by five sets of weights from fourteen contexts and from how often the
values that it allows have come before: a tone curve leaves values that never come.
The encoder sorts the samples into *K* groups and trains a filter on each by
weighted least squares, five times over, each time moving every sample to the
filter that does best around it. The sums are exact and the equations are
solved in whole numbers, so every machine writes the same code. With `-x -m4`,
and where `-sN` leaves 1.05 µs a sample, a picture of 128 samples a row or more
is coded with 12 filters of 60 taps beside the coding above, and the smaller
kept; `-smax` tries 24 filters of 112 taps too.

A picture with bit 7 is coded by the quick picture coder;
[src/quick_picture.hpp](src/quick_picture.hpp) is the definition. Its samples
are the values without their left-out low bits, counted from the middle of
their range. In short: the code holds a varint with the size of the head, the
head, a varint with the number of 16-bit words of the tokens' code, the first
state of that code (4 bytes), the words, and the plain bits, least significant
first. The head holds, through the range coder with adaptive bits, for every
channel the weights of the neighbours of a sample (6 for the first channel
coded, 11 for the second, 15 for the others; whole numbers of 1/4096 whose
sizes add up to 8 at most) and for every channel 16 tables with the frequencies
of 42 tokens, which add up to 4096. A sample is the weighted sum of its
neighbours, kept within the range, plus a distance; the distances 0, −1, 1, −2
and so on are numbered from 0, numbers below 16 are tokens of their own, larger
ones share a token with those of the same bit length and the same bit below the
leading one, and the bits left are plain. Tokens are read from an asymmetric
numeral system with a state of 32 bits, through the table that the tokens of
the neighbours choose. A mosaic has two columns for channels and four sets of
weights and tables, one for each place in a cell of two by two samples; its 14
neighbours are those of the same colour two columns and two rows away and those
of the other colours next to the sample. The encoder finds the weights by least
squares, in whole numbers too. An X-Trans mosaic (a pattern of 6 by 6) has six
columns for channels and a set of weights for each of the 36 places, but its
tables go by colour: red, blue, a green with a green beside it in its row, and
another green, 16 each. A place's 14 neighbours are the 6 nearest of its own
colour and the 4 nearest of each other colour (around a green, red then blue;
around a red or blue, green then the third), among the samples already coded
in its row and the two above it at most 6 columns away, nearest first by the
square of the distance, then row by row from the sample's own up, left to
right; where a colour has fewer, its last one found fills the rest. The
weights of each colour's neighbours add up to 1 for its own and to 0 for the
others. In the first row the samples two pixels and more to the left stand in
for the rows above, in the second the first row for the one two above. A
token's table is chosen from the tokens of the samples left, two left, above,
above left and above right.

The rest of this section is about the other stretches.

Everything is computed in whole numbers. What is predicted and coded is the
value of a sample, of *b* bits. For samples of one, two or three bytes it is
the sample: a number from 0 to 2^*b* − 1, or from −2^(*b*−1) to 2^(*b*−1) − 1
if signed, with *b* = 8, 16 or 24. For whole numbers of four bytes it is the
top three bytes, with *b* = 24; the last byte follows the value in the code,
through a tree of eight adaptive bits, the most significant first. For floats
it is a signed number of *b* = 26 bits, read from the float's bits (its sign,
its exponent field *e* of 8 bits and its fraction of 23 bits): with *e* from
104 to 128, the fraction with a 1 put in front of it, 24 bits, shifted right
by 127 − *e* (left by 1 for *e* = 128), negative if the sign is set, which is
the float in steps of 2^−23 rounded towards 0; the 127 − *e* bits shifted out
follow the value in the code: an adaptive bit that says whether any of them is
set, chosen by their number and by whether the sample before in the channel
had none set and was no special one, then, if so, the bits as they are. The
decoder finds 127 − *e* again as 24 less the bit length of the value's size.
Every other float has the value 0 and is a special one: an adaptive bit,
chosen by the same, says whether its 32 bits are all 0, and if not they
follow as they are. A value of 2^25 in size, or an odd one of 2^24 and more,
belongs to no float and makes the stream invalid. Where the stretch leaves
*s* low bits out, they are 0 in every value, the value is counted without
them and has *b* − *s* bits; all that follows speaks of that shorter value.
The code is one stream of the range coder of the context models for all
stretches, in order. Each of its adaptive bits is a pair of 16-bit counts that
start at 32768, a fast one and a slow one: the probability of a 1, in 4096ths,
is their sum divided by 32, kept from 1 to 4095; after a 1 the fast count
grows by a 16th and the slow one by a 128th of what it lacks to 65535, after a
0 they shrink by a 16th and a 128th of themselves (all rounded down). Plain
bits, up to 16 at once, are coded in one step: the coder's range is shifted
right by their number, and its low end grows by their value times that range.
A stretch with a code of its own has adaptive bits of its own too, all at
their start, unless it follows another: then its adaptive bits, and per
channel the weights of both sums, the scores and the mean of the misses,
start as that stretch left them after its last sample; its samples so far and
its misses so far are empty all the same. Such stretches depend on no other
(or only on the one they follow), so a decoder may take them side by side.
The stretches without a code of their own share one code and one set of
adaptive bits, in order; everything else below starts afresh with each of
them.

*Predictions.* Per channel the coder keeps the samples so far, the step of
each frame (its sample less the sample of the frame before, the first frame's
step counting as 0 wherever steps are read) and, per prediction, a score that
starts at 512. With *a*, *b* and *d* the samples one, two and three frames
back in the channel (0 before the start), the twelve predictions of a sample
are: 0: *a*; 1: 2*a* − *b*; 2: 3*a* − 3*b* + *d*; 8: *a* plus the first
weighted sum; 10: that plus the second weighted sum; 11: 0. In a stretch with
a row of *r* frames, from frame *r* + 1 on (the first frame being frame 0),
with *n* the sample a row back and *w* the one a frame before that: 3: *n*; 4: the plane *a* + *n* −
*w*; 5: the median, which is the smaller of *a* and *n* if *w* is at least
both, the larger if *w* is at most both, else the plane; 6: (*a* + *n*) / 2,
rounded towards 0; 7: the median, plus, in every channel but the first, the
sample of the channel before at this frame less that channel's own median
there (kept inside the sample's range); 9: in every channel but the first,
the sample of the channel before at this frame plus *a* less that channel's
sample a frame back, else *a*. Elsewhere: 3: (*a* + *b*) / 2, rounded towards
0; 4, 5, 6 and 9: *a*; 7: *a* plus the step the channel before took at this
frame, in the first channel and at the first frame 2*a* − *b*. Each prediction is kept inside the sample's range, and
the one with the lowest score is used, the first of them if several share it.

*Weighted sums.* The first sum has up to 52 inputs, in this order: the steps
of the channel one frame back, two frames back and so on, 32 of them, or 8 in
a stretch with a row; if the stretch has more than one channel, 8 steps of the
neighbouring channel: the channel before, at this frame and the 7 frames
before it, or for the first channel the last channel, at the 8 frames before
this one; and in a stretch with a row of *r* frames, from frame *r* + 1 on,
the 11 steps of the channel from 5 frames before the frame a row back
to 5 frames after it, then *a* less the sample a row and a frame back. The
second sum has 16 inputs: what the first sum missed at the last 16 frames of
the channel. A sum is its inputs times their weights, added up, divided by
65536 and rounded down, kept within 4·2^*b* either side of 0. The weights are
whole numbers and start at 0, but the first weight of the first sum at 65536.
After a sample, with *e* the sample less *a*, less the first sum (within
4·2^*b* either side of 0), every weight of the first sum grows by *e* times
its input divided by 2^*k* and rounded down, where *k* is the bit length of 1
plus the sum of the squares of its inputs, less 12 (for a negative *k*, times
2^−*k*), and is kept within 2^22 either side of 0; *e* is what the first sum
missed at this frame. The weights of the second sum move the same way by *e*
less the second sum.

*The miss.* The miss is the sample less the prediction used, brought around
the circle of 2^*b* values into −2^(*b*−1) to 2^(*b*−1) − 1; the decoder adds
it to the prediction and brings the sum around the circle into the sample's
range. Its size is its bit length, 0 to *b*, coded through a tree of five
adaptive bits, the most significant first, in a context of three numbers: the
misses around, as the smaller of 53 and their half logarithm (0 for 0, 1 for
1, and for larger numbers twice the bit length less 2, plus the bit under the
leading one); the smaller of 25 and the bit length of the size of the miss a
frame back; and the smaller of 7 and half the bit length (rounded down) of the
size of the miss of the channel before at this frame (0 in the first channel).
The misses around are, in a stretch with a row of *r* frames and from frame
*r* + 1 on, twice the size of the miss a frame back, plus twice
that of the miss a row back, plus those of the misses a frame before and a
frame after that one, the whole times 8 and divided by 3 (rounded down);
elsewhere the channel's mean, which starts at 0 and after every sample loses
a 16th of itself (rounded down) and gains the size of the miss. A size of 1
or more is followed by the sign (1 for a negative miss), an adaptive bit
chosen by the sign of the miss coded before in the channel and by that of the
miss of the channel before at this frame (each positive, negative or 0); then
by the bits under the leading one, from the top: the first an adaptive bit
chosen by the size, the second one chosen by the size and the first, the rest
plain. A size above *b* makes the stream invalid. After the sample, every
score loses an 8th of itself (rounded down) and gains 8 times the bit length
of the size of what its prediction missed, brought around the circle.

*The encoder's choices.* Where the stretches lie is the encoder's choice
alone. It judges the input in blocks of 16384 bytes, each by its first 4096
bytes. A block is priced as bytes, at 7/8 of their entropy and at most 7 bits
each, and as samples of each of nineteen kinds: 1 to 4 bytes wide, either
byte order, and each remainder that the place of a sample leaves when divided
by the width. The price of a kind is, for the best of 1 to 4 channels, per
channel the cheapest of three plain predictions (the value before in the
channel, the line through the two before, the curve through the three before)
at the sizes of its misses plus the entropy of those sizes, counted without
the low bits that are 0 in every value of the block, with a 64th more for
each byte a sample is narrower than four. Samples of four bytes are priced as
whole numbers (their values, and the last byte at its entropy) and as floats
(their values, the bits left out where those are not all 0, and 33 bits for
each special one other than 0, unless more than an eighth are special), the
cheaper of the two, and only where the byte that leads a sample has a bit
less entropy than another of its four. The cheapest way through the blocks,
where changing the kind costs two bits per byte of a block, gives the runs of
one kind; a run of four blocks or more is a candidate, and its two ends are
looked for 512 bytes at a time around its first and last block, against the
bytes beside it or against the run that follows at once. Its samples are
signed if they jump by more than a quarter of their range less often read
that way. Its stride is the distance, up to 131072 samples, at which samples
are nearest to each other again, if that is within a bit of the nearest
samples. A part of 256 to 512 KiB from the middle of the run is then coded
each way and the smallest code decides: with 1 to 4 channels, and with the
row that the stride gives for that number of channels and without it; for the
two smallest of those with two channels or more, with frames that start at
each sample of the part after the first, as the part need not start with a
frame; samples of four bytes both as whole numbers and, unless more than an
eighth of the part's are special, as floats; and for samples of one or two
bytes, by the picture coder, for the two ways with a row whose codes are the
smallest, from each sample of a pixel on, as that coder takes the second
sample of a pixel of three or four for the green one. The low bits that are 0
in every value of the part are left out, and the stretch then reaches as far
as they are 0 before and after the part, if that is seven eighths of the run
or more; else they stay in. Meanwhile the same part is packed by the coding asked for, as an input of its
own, and the run is taken only if its code is at most 15/16 of that, and of a
rough size of the part as bytes (three bytes for every repeat of four bytes or
more, the entropy of the bytes between), which spares the packing where the
samples clearly lose. Of the runs of each width the four longest are judged
first, and the others only if one of those is taken. A part shows nothing of
bytes that come again far away in the input, which a general coder names by
where they stood before at next to no cost. The encoder therefore looks up
about one window of 48 bytes in 1024 as it walks the input, and says that
what a stretch holds comes again when four or more of its windows, and at
least one in 32, stand again 64 KiB or more away. Nothing is taken where the
stretches are expected (from their parts) to save less than a fiftieth of
the input, or less than a twentieth while what one of them holds comes again;
and where they are expected to save less than a twentieth, or what one holds
comes again, the input is packed as it is too, on a thread of its own, and
the smaller stream is kept. Every array taken is cut into pieces of about 1
MiB, of whole frames and whole rows, each a stretch with a code of its own,
the pieces after the first following the first; a picture is cut into
pictures of whole rows. The pieces are coded, and unpacked, on all threads:
a 16-bit photograph of 18.5 MB unpacks in 0.22 s instead of 0.93 s, for a
code 0.4% larger. Nothing
is taken from an input, or from a joined file, in which machine code or
sensor data is found: those have codings of their own that read the file's
headers. The entropies are computed in whole numbers too, from a logarithm to
base 2 in 65536ths found by squaring, so that the same input gives the same
stretches on every machine. The classic coding never takes arrays out, and no
coding does in an input whose H.264 video it takes (kind 19).

The encoder takes the regions from the input's own headers: the sections that
hold instructions in 64-bit Mach-O images (also inside universal binaries), the
executable sections of ELF files and the code sections of PE files, for 64-bit
Arm and for x86 (32 and 64 bits), and the unwind and exception tables of ELF
files for any machine. Sensor regions come from TIFF-based raw files (Sony ARW,
Nikon NEF, Pentax PEF, DNG and others, whose headers start II*\0 or MM\0*): a
directory (the first, those chained after it, or their SubIFDs) that describes
an uncompressed colour filter array image of 9 to 16 bits per sample, one
sample per pixel, stored two bytes per sample in the file's byte order in
strips that follow each other, 64 KiB or more, with a pattern of red, green and
blue of 2 to 8 samples a side (or none given: Bayer); and from Fujifilm RAF
files, through the container of the sensor data that the header points to,
the X-Trans pattern taken from the Fuji tag 0x0131. Data packed in the bits per
sample the container gives (12 or 14 in Fujifilm's cameras up to about 2018:
X-M1, X10, X20, XQ1, XQ2, XF10, the EXR compacts) is a region of packed data
(raw_codecs.hpp). The oldest cameras (FinePix S-series, the GX680 back) write no
container: the data the header points to is the samples themselves, two bytes
each, as many as the Fuji tag 0x0100 gives (height, width), in the byte order
whose rows look smoother, since it differs from camera to camera. On 34
Fujifilm files of CC0 terms this finds the sensor data in all of them, where 9
were found before: -r packs them 9.9% smaller, the default 3.8% and -x -m4
3.5%, and two kinds of file pack larger, since their samples suit the context
models better than the sensor model: the S5500, whose samples use a fifth of
their range (17.7% larger with -x -m4), and the GX680 back, whose samples are a
sixth saturated (3.2%). Sensor data of a RAF file
that starts with the header of Fujifilm's lossless compression is a region as
far as its block sizes reach, its samples placed by the tag read backwards
(Bayer: red, green, green, blue); the encoder leaves it in the main stream
when its samples do not encode back into exactly its bytes, or when its code
would not save a 128th of them, since the main stream's models hardly shrink
such data. Files describe their
patterns in more than one way, so the encoder chooses the layout from the data:
of the pattern's shifts and its half turn (for Bayer, of the two diagonals),
the one under which the samples differ least from their nearest neighbours of
the same colour in every 16th row. A region whose code would not save a
sixteenth of its bytes is left in the main stream. JPEG regions come from raw
files and from any other input without code regions: each start of image
marker (FF D8 FF) whose marker segments describe an image of the kind above
and whose scan ends at an end of image marker, of 4 KiB or more, outside the
sensor regions; the application segments of such an image are searched too
(thumbnails sit there), the image's own data is not. The encoder leaves an
image in the main stream when its coefficients do not encode back into exactly
its bytes, or when its code would not save a sixteenth of them. PNG regions
come from the same inputs: the IDAT chunks of each file of the kind above
that a PNG signature starts, outside the sensor regions, when they hold 512
bytes or more; JPEG images are not searched inside them, though they are in
the file's other chunks. The encoder leaves the chunks in the main stream
when their data does not come back exactly, or when their code would not save
a 32nd of their bytes. x86 code gets field streams (kinds 10 and 11) when the
input holds 2 KiB of it or more, else kinds 3 and 4; with byte codes, field
streams of up to 4 KiB also try context models, the smaller kept. A table
region starts where its section starts (a table that overlaps the region
before is left out); a kind 5 region ends after the last record the walk
takes, a kind 8 region after its last whole entry; kinds 6 and 7 come only
with a kind 5 region, kind 9 only with a kind 8 region.
Classic streams never carry the table, so FLZ 1.0 reads them as before. The
transforms are defined by [src/code_filter.hpp](src/code_filter.hpp) and
[src/unwind_filter.hpp](src/unwind_filter.hpp), the XML transform by
[src/xml_filter.hpp](src/xml_filter.hpp), the source text transform by
[src/source_filter.hpp](src/source_filter.hpp), and the sensor regions by
[src/raw_filter.hpp](src/raw_filter.hpp),
[src/sensor_coding.hpp](src/sensor_coding.hpp) and
[src/fuji_coding.hpp](src/fuji_coding.hpp), the JPEG regions by
[src/jpeg_coding.hpp](src/jpeg_coding.hpp), and the PNG regions by
[src/png_coding.hpp](src/png_coding.hpp),
[src/deflate_coding.hpp](src/deflate_coding.hpp) and
[src/image_coding.hpp](src/image_coding.hpp), the PDF streams by
[src/pdf_coding.hpp](src/pdf_coding.hpp), the ZIP and gzip members by
[src/zip_coding.hpp](src/zip_coding.hpp), the numerals of kind 21 by
[src/number_coding.hpp](src/number_coding.hpp), the programs of kinds 26 to 28
by [src/program_coding.hpp](src/program_coding.hpp),
[src/field_model.hpp](src/field_model.hpp),
[src/instruction_coding.hpp](src/instruction_coding.hpp),
[src/code_hints.hpp](src/code_hints.hpp),
[src/x86_coding.hpp](src/x86_coding.hpp),
[src/address_coding.hpp](src/address_coding.hpp),
[src/name_tables.hpp](src/name_tables.hpp),
[src/relocation_coding.hpp](src/relocation_coding.hpp) and
[src/object_coding.hpp](src/object_coding.hpp), the pictures of GIF files by
[src/gif_coding.hpp](src/gif_coding.hpp) and
[src/palette_coding.hpp](src/palette_coding.hpp), the databases of kind 34 by
[src/database_coding.hpp](src/database_coding.hpp), the records of kind 29 by
[src/record_coding.hpp](src/record_coding.hpp), the tables of numbers of kind 36
by [src/number_table_coding.hpp](src/number_table_coding.hpp) and
[src/number_tables.hpp](src/number_tables.hpp), the split of kind 30 by
[src/text_split.hpp](src/text_split.hpp), the molecules of kind 31 by
[src/molecule_coding.hpp](src/molecule_coding.hpp), the pictures of kind 33 by
[src/bitmap_coding.hpp](src/bitmap_coding.hpp), the numbers of kind 32 by
[src/rule_coding.hpp](src/rule_coding.hpp) and
[src/soft_double.hpp](src/soft_double.hpp), the strings of kind 35 by
[src/generated_coding.hpp](src/generated_coding.hpp), and the words of kind 23 by
[src/word_coding.hpp](src/word_coding.hpp),
[src/word_primer.hpp](src/word_primer.hpp),
[src/word_primer_first.hpp](src/word_primer_first.hpp),
[src/word_list.hpp](src/word_list.hpp) and
[src/text_mixing.hpp](src/text_mixing.hpp). What the models that decide bit by
bit have in common stands in
[src/decision_coding.hpp](src/decision_coding.hpp). The pictures and mosaics of
the quick coder are defined by [src/quick_picture.hpp](src/quick_picture.hpp),
pictures with trained filters by
[src/trained_picture.hpp](src/trained_picture.hpp).

## Notes

* The three context parses of classic FLZ run in parallel, so peak memory
  holds three match finders at once. The optimal parses of `-x` and `-y` take
  their matches from a binary tree of up to 8 MiB of positions at levels up
  to 2 and 16 MiB from level 3 on (about 8 bytes per position), searched ahead
  of the parse on up to six threads: positions whose first three bytes hash
  differently never meet in the search, so each thread takes a share of the
  hashes, and the matches are those that one thread would find
  ([src/tree_search.hpp](src/tree_search.hpp)). The candidate parses of `-x`
  share one such tree and run side by side. With
  `-y`, the blocks are coded and the literal prices worked out on up to four
  threads.
* Repeats of 273 bytes or more that lie beyond that window (as in model files
  that store their weights more than once) are found before the parse: a
  rolling hash of 32 bytes picks about one position in 32 by content, and a
  table of these, 4 bytes per entry and up to 64 MB, finds the earlier copy,
  which is then checked and extended both ways. The parse takes such a repeat
  at once, and the tree skips its positions. `-y` reaches back up to 4 GiB,
  `-x` up to 2 GiB.
* Before those parses, on inputs of 1 MiB or more, a quick pass estimates
  what short matches would save in each 64 KiB of the input: it looks up
  the four bytes at each position in a table of the latest position with
  the same hash and prices a match there at the bit count of its distance
  plus 12 bits. Where the savings come to less than 1/128 of what the bytes
  cost as literals, as in the weights of neural network models and in
  compressed data, no match finder looks at those positions: the parse
  takes repeats found as above, now at any distance, plus runs and the
  recent distances. Text, machine code and tables of records save far more
  and are searched as before. On model files `-y` compresses about nine
  times as fast so, and `-x` about twice as fast, within 0.2% of the size.
* The greedy parse that prices the candidate parses of `-x` searches as
  level 1 does on inputs of 1 MiB or more, and never deeper than level 3 on
  shorter ones. A deeper search moves the output by a few bytes, but on short
  inputs whose three-byte keys keep repeating, such as tables of numbers, it
  walks thousands of earlier positions at every byte: at `-x -m4` a 0.9 MB
  colour lookup table took 61 s that way and takes 5 s now.
* Token cells need about 25 MB of tables for inputs of 512 KiB and more
  (37 MB at level 4; less below), 4 bytes for each of the last 4 million tokens and about 25
  bytes per distinct token, in both directions. The encoder holds a second
  set of tables to price the tokens, on a thread of its own, and 9 bytes per
  token.
* Words with classes (kind 23) take tables of about 700 MB to unpack a text
  of 10 MB, 90 MB of them the network's (less for shorter texts; about 11 GB
  for one of 1 GB, whose tables are scaled; 49 MiB at scale −6, which a
  memory limit asks for: see below), most of them buckets of
  predictions that cost nothing until they are used. The encoder holds the
  words of the text as well, and codes it with the context models at the same
  time, so `-x -m4` takes 0.9 to 1.8 GB to pack such a text, and 2.3 GB for a
  table of numbers of 33 MB, which is also coded with its numerals taken out.
* A `.flz` file never claims more than 16,384 times its packed size, so that
  a damaged header cannot ask for an absurd amount of memory. `-x`, `-y`,
  `-z`, `-s` and `-r` can pack very repetitive input tighter than that;
  such input is stored with the classic coding instead, one with databases
  first with these left closed.
* Inputs larger than 4 GiB − 1 bytes are refused: the container stores 32-bit sizes.
* Damaged input raises `flz::Error`; the decoder checks every read and copy.
* The context model needs up to about 53 MB of model tables in both directions
  (69 MB with word or text contexts, 101 MB with rich text contexts; less for inputs
  under 1 MiB), and the encoder one
  more byte per input byte. While choosing the literal contexts the encoder
  codes up to three candidates at once, with tables for each.
