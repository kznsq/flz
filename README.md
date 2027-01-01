# FLZ

A universal lossless compressor and C++20 library built for maximum
compression, by Andrii Frolov aka kznsq.

FLZ packs any file or folder. It looks at what it is packing and codes each
kind of data with a model made for it: text as words, source code with its
indents predicted, executables as instructions, XML as markup, the numbers of
tables, logs and colour tables as numbers, uncompressed sound and pictures as
samples. It even
shrinks files that are already compressed: ZIP and gzip files (and the Office
documents, Java and Android packages built on ZIP) and PDF documents through
what their compressed parts hold, H.264 videos through the decisions of their
arithmetic coder, JPEG images through their coefficients, PNG images through
their pixels and raw photographs through their sensor samples. Every file
comes back byte for byte.

On 45 real files (551 MB of text, XML, executables, neural network models,
pictures, sound, documents and raw photographs), `flz` with no option packs to
46.6% of the original size, where `xz -9e` packs to 54.3% and `zstd -22` to
58.4%. FLZ's output is 14% smaller than xz's; FLZ packs 1.2 times as fast as xz
and unpacks about as fast. Where time does not matter, `flz -smax` packs them to
44.3%, and the twelve files of the Silesia corpus, on which compressors are
usually compared, to 25,285,713 bytes. On
[the public list](https://mattmahoney.net/dc/silesia.html) of 28 December 2026 FLZ
is second, after silpack, which is written for these twelve files and has
19,508,675; the next program has 25,578,391. [SILESIA.md](SILESIA.md) has the
numbers of every file, and how to repeat them.

## What it can do

**An automatic choice, and three modes to ask for.** With no option, FLZ
picks for each file the coding that gives the smallest output for the time
it takes. An option asks for one coding instead. The next section explains
each of them from the start.

| option | in short | size and speed |
|---|---|---|
| none | automatic: text as whole words, each predicted from the words before it; everything else with byte codes (below); XML documents both ways, keeping the smaller | the best size for the time: 14% smaller than xz over 45 files, packed 1.2 times as fast as xz and unpacked about as fast |
| `-y` | byte codes for everything: finds repeats and codes the rest with Huffman codes, which give frequent bytes short codes | unpacks text several times as fast as with no option, but text packs a tenth to a half larger, and so do databases, for their texts; other files come out the same |
| `-x` | finds repeats, then predicts every bit from what came before it and spends bits by how sure the prediction was | the smallest output, 1% smaller than with no option, but slow to unpack (3 to 16 MB/s on text, executables and network models) |
| `-s` | byte codes, and in the time they leave over the quickest coders that know the data: uncompressed pictures, sound, raw photographs | unpacks no slower than xz on four cores or more, and packs uncompressed pictures, sound and raw photographs far smaller than xz does |
| `-sN` | as `-s`, with N times as much time to unpack as xz would need: more of the coders that know the data, then for whole streams token cells, context models and the word code, as far as the time reaches | one setting from xz's unpacking time up to the smallest output: on the Silesia corpus 43.5 MB unpacked in 0.8 s with `-s`, 37.6 MB in 12 s with `-s16`, 28.5 MB in 116 s with `-s128`, 25.4 MB in ten minutes with `-s1000` (xz: 48.1 MB in 1.9 s) |
| `-smax` | no limit on the time: every slow coder there is, each stream coded as with `-x -m4` too, the smaller kept | the smallest output: on the Silesia corpus 25.29 MB, 5% smaller than `-x -m4` (26.55 MB). Texts gain most, 3% to 13%. Packs 3.1 times as long as `-x -m4` on 12 cores, unpacks 3.8 times as long, and a file of 51 MB took 13.6 GB of memory to pack and 5.8 GB to unpack |
| `-n` | with `-smax`: text is coded with two memories of it that learn as it is coded, one voting where the word coder is unsure, the other on every byte | on the Silesia corpus 0.6% smaller than `-smax` alone (the dictionary 2.1%, the novels of Dickens 1.1%, the source code of Samba 0.4%), in about twice the time to pack and three quarters more to unpack |
| `-MN` | with `-s`, `-sN` or `-smax`: unpacking takes at most N MiB of memory besides the data itself (a MiB, mebibyte, is 1,048,576 bytes; an MB, megabyte, 1,000,000); coders that would take more are left out, and the word code and token cells take smaller tables | with about xz's memory, smaller and as fast: on the Silesia corpus 42.0 MB unpacked in 1.7 s with `-s16 -M64`, with at most 54 MiB besides the data (xz: 48.1 MB in 1.9 s, with its 64 MiB window); 31.7 MB with `-s1000 -M256`. The packed and unpacked data are still held whole, which xz streams |
| `-r` | as `-s`, but the sensor data of every raw photograph by the quick coder, what the camera compressed undone first and done again when unpacking | raw photographs unpack at hundreds of megabytes a second, packed only a few percent larger than with the slow coders |
| `-1` | the format of FLZ 1.0, the first version: repeats and bytes written in plain bit fields, with no statistics | the fastest to unpack (249 MB/s), but the largest output; for programs that read only FLZ 1.0 |

`-z` means the same as no option. Levels run from `-m0` (fastest) to `-m4`
(smallest); the default is 3.

**Models for each kind of data**: executables and their instructions, tables
of records, SQLite databases, XML,
program source, raw photographs, JPEG and PNG images, PDF documents, H.264 videos, ZIP and gzip
files, text that is largely numbers, uncompressed sound and pictures, and
strings that a generator of random numbers wrote,
described
[below](#models-for-each-kind-of-data).

**Archives of directories**: `flz dir` packs a whole directory into one file.

## How the modes work

### The common start: repeats

Most data repeats itself: a text uses the same words again and again, and a
program calls the same functions from many places. Like zip, xz and most other
compressors, FLZ (except where it codes text as words) replaces a stretch of
bytes that occurred before by a short reference to the earlier copy, such as
"go back 1,250 bytes and copy 17". Such a reference is called a match, and the
bytes that are not part of any match are called literals. The method was
published by Jacob Ziv and Abraham Lempel in 1977 and is known as LZ77.

For example, `the cat and the hat` becomes the literals `the cat and `, the
match "go back 12 bytes, copy 4" (for the second `the `), and the literals
`hat`.

The modes differ in two ways: how the encoder chooses among the many possible
matches, and how it turns literals and matches into bits. The second makes
most of the difference in size and speed.

### `-1`: the FLZ 1.0 format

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
  stored with the output. A literal is written as its place in that list, in as
  few bits as a stretch of the input needs: where a stretch uses only the 16
  most frequent values, each literal takes 4 bits instead of 8.
- **Short cuts**: a byte repeated many times is written as one count, a match
  whose distance is close to that of the previous match gets a shorter code,
  and in a run of matches the flag bits are left out.

Unpacking only reads fields and copies bytes, so it is fast: 249 MB/s over
the 45 files. But fields of fixed shape cost more than codes fitted to the
data: the 45 files pack to 80% of their size, where `-y` reaches 47%, and data
with few repeats can grow (the network models came to 110% of their size).
Packing needs much memory, because the three contexts are worked through at
once (1,762 MiB for one network model file of 83 MB).

Byte codes and context models, below, write the same kinds of matches and
literals, in formats that FLZ 1.0 cannot read.

### Byte codes (`-y`): Huffman codes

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

### Context models (`-x`): predictions and a range coder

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

A match may also name its source by what the source starts with. An offset
costs about the same however expected the copied text is, yet the bytes
before a match often say how it will start: after "of " it very likely
starts with "th". So `-x` may send the first two bytes of a match through the
model that codes literals, cheap when they are expected, and then only which
of the earlier places that start with those two bytes holds the source,
counted from the nearest. It prices both ways for every match that needs a
new offset and keeps the cheaper. On source code this makes `-x` about 6%
smaller, on web pages 4%, on logs 16% and on prose and executables 0.4 to 2%;
unpacking takes up to a quarter longer. Where heads do not pay, as in network
weights, FLZ writes the stream without them, exactly as before.

### Words with classes (`-x -m4`)

At level 4, `-x` also codes text as whole words, on a thread of its own, and
keeps whichever output is smaller. A coder that reads text byte by byte
learns each word slowly: what it knows of "walked" tells it nothing of
"talked". This coder works with words, and before it codes anything it reads
the whole text and sorts the words into 128 to 512 classes, the more the more
common words the text has, by how they are used:
words that stand in the same places, such as "walked" and "talked", or
"Monday" and "Friday", share a class. A prediction then goes through the
class of a word, which has been seen thousands of times, where the word
itself may have been seen twice.

- **A word is a path.** The classes are the leaves of a tree in which classes
  used alike stand side by side. A word is coded as the path to its class,
  then its place among the words of that class, numbered as they first came.
  The first time, it is spelled. So the unpacker learns the class of every
  word from the code of the word itself, and is told only the tree, a few
  hundred bytes.
- **Predictions.** Each step of the path is predicted from the one, two and
  three words before it, the classes of the words before, the punctuation
  between them, the word above in the line before, the word that followed the
  same words last time, and how long ago each branch was taken. The
  predictions are mixed, as with `-x`.
- **A small network.** Sixteen things before the word (classes, words, pairs
  of words, the word that followed the same word last time) each pick a row
  of 32 numbers; the rows are added into 32 hidden values, which vote on
  every step of the path and of the place. The network learns while it
  codes, the same way when unpacking, in whole numbers, and makes the code
  1.3% to 4.5% smaller for about a third more time.
- **Recall (attention).** The coder remembers the last 256 words, each with
  the network's 32 hidden values from just before it. Before a word, it
  compares the hidden values now with each remembered set: the words that
  came after contexts like this one, and recent words more than old ones,
  vote on every step of the path and of the place. This is the attention
  of the large language models, small and in whole numbers. It makes the
  code 0.2% (prose) to 0.9% (source code) smaller, 0.56% over eleven text
  files, for about 28% more time; `-smax` lets the punctuation and spaces
  between the words recall theirs too, a little smaller again.
- **Renamed repeats.** Text often repeats a piece with some names swapped:
  the same loop over `j` in place of `i`, a table row, a log line or a record
  with other values. An ordinary repeat stops at the first word that differs;
  this one keeps going, remembers each swap (`i` becomes `j`), and guesses
  the renamed word from then on. It finds such pieces by their shape, with the
  words replaced by where they stood before (parameterized matching, from the
  search for copied program code). Logs and C headers pack 2% smaller, XML,
  source code and web pages about 1%, prose hardly at all; 0.51% over eleven
  text files, for about 5% more time.
- **A primer for short texts.** What the coder learns of a language, a short
  text has to pay for word by word. So for text of 512 bytes to 8 MiB, both
  sides first read the same built-in text of 100 KB (prose, technical writing,
  markup, data, program source, and a little of seven other languages) and
  start with what they learned from it. As words, 28 text files of 2 to 130 KB from
  a Mac's system folders pack 29% smaller with it on average, pieces of books and
  reports of 60 to 100 KB 10% (longer texts gain less, and a Polish novel nothing).
  Unpacking takes about 0.15 seconds longer, once per archive.
- **A list of English words for short texts.** A word costs most the first time,
  when it is spelled. After the primer, both coders can ask a built-in list of
  72,000 English words (101 KB in the program), counted from texts in the public
  domain, which letters may come next: a word that has come is struck off, so the
  list always says what is still new.
  English prose of 50 KB packs 9% to 10% smaller, of 250 KB 6% to 7%, of 1 MB 4%,
  manuals 3%, everyday system files (source, manuals, web pages) 2%, a Polish
  novel no smaller, for less than a tenth of a second more to unpack.
- **Two coders at once (`-smax`, and `-sN` where the time allows).** A second
  coder spells the same words byte by byte and learns with the first. Each word
  is written by one of the two, and a trick called bits back makes it cost as
  little as if both had voted on it. Novels pack 2% smaller, a web encyclopedia
  6%, source code 11% than with `-x -m4`. It takes four to six times as long to
  unpack, about 5 seconds for each megabyte, and about 2 GB of memory for a text
  of 10 MB, so it is for archives that are read rarely.
- **Numbers that follow from other numbers** (with the two coders). A program
  that writes a text from a table repeats its arithmetic in every row: an area
  in two units, shares that add up to a hundred, a total. FLZ finds such rules
  by itself as it reads, for every place that comes again, and expects the
  digits they give; nothing about them is stored. Rows made for a test pack a
  third smaller, an XML file 1.6%, a log and a result table 0.6% to 0.7%, most
  other text no smaller.
- **A table of English (`-smax`, and `-sN` where the time allows for a file by
  itself or the last part of an archive).** Before a text has said much, what
  English is like still tells what comes next. A frozen table of how often words
  follow one word and two words, counted once from about a thousand million
  bytes of books in the public domain (2.5 MB in the program), is a third coder
  beside the two above, chosen word by word in the same way. The word code of
  novels of 2 MB gets 6% to 7% smaller, of a dictionary 5%, Wikipedia 1.6% to
  2.9%, manuals, web pages and source code 0.1% to 0.9%, short English files
  0.3% to 12%; the packer writes the code without the table in the same pass and
  keeps the smaller, so text in other languages, programs and logs keep their
  size. The program is 2.7 MB larger (8.3 MB). Unpacking reads the table first,
  in about 0.4 seconds, then takes up to a tenth more time and about 100 MB more
  memory.
- **Structure.** The coder follows the open tags of markup, the open brackets,
  strings and comments of source code, and the columns of tables (the word
  that stood in the same column of the line above), and predicts from them
  too: source code packs 3% smaller with them, XML 2.4%, tables 1.4%.
- **Capitals and lines.** "The", "the" and "THE" are one word with a mark for
  its form. In text broken into lines of a fixed width, a line break that
  only stands for a space costs about a third of a bit: by the time it is
  coded, the column and the length of the next word are known. Program
  identifiers are cut at underscores and capitals, where that packs smaller.

On eleven text files of 5 to 41 MB this makes `-x -m4` 13% to 34% smaller.
The five text files of the Silesia corpus (a standard set) pack to 8.31 MB,
where the context models make 11.55 MB, PPMd (in 7-Zip, at its strongest)
12.12 MB and zpaq (at its strongest, as published) 10.29 MB. About 0.6 MB of
the gain comes from the model of molecules (below), which serves one of the five.
Unpacking runs at about 0.9 to 2.8 MB/s, about a quarter of the speed of the
context models on prose and source code, and takes about 700 MB of memory for a
text of 10 MB. A new word is spelled with the help of the words spelled before it,
so even a list of words, where every word is new, packs 27% smaller. Short
texts and other data keep the output they had.
Texts of up to 1 GiB are coded this way, with larger tables above 128 MiB:
enwik9 (1 GB of Wikipedia) packs to 138.2 MB, where `-x -m4` packed it to
186.6 MB and PPMd J to 184.0 MB; it takes about 10 GB of memory to pack and
12 GB to unpack.

### Words for text ("token cells")

This coding does not look for repeated bytes. It cuts text into tokens (words,
and the runs of spaces and punctuation between them) and codes each token by
how well the tokens before it predict it:

- **Followers.** For each context (the one, two, three or four tokens before,
  and the words before with the punctuation between them skipped), FLZ
  remembers the last 14 tokens that came after it.
- **Cells.** The coder divides 1,024 cells among those remembered followers,
  giving more cells to the contexts that guessed right in similar places
  before, and keeps some for "none of these". The coder's state names one
  cell, and the token that owns it is the next token. The more cells a token
  owns, the fewer bits it costs; a common word after a common phrase costs a
  fraction of a byte. The coder is an asymmetric numeral system, a fast
  relative of the range coder.
- **Tokens no context predicted** are looked up among the tokens used lately,
  then by their rank among all tokens seen, and only failing both are spelled
  out byte by byte.
- **Repeats**: a run of tokens that stood in the same order earlier is copied
  as one repeat.

On text the output is within 2% of `-x` in size, packed 2.3 times and
unpacked 1.5 times as fast as with `-x`. The tables of words need text of
256 KiB or more to pay.

### No option: the automatic choice

Without `-y`, `-x` or `-1`, FLZ looks at each input and picks the coding that
gives the smallest output for the time it takes:

- **Text of 256 KiB or more whose words mostly repeat** is coded as words. On
  the six such text files measured below, words pack 9–35% smaller than byte
  codes, and 1.1 to 3.8 times as fast. They unpack 7 to 16 times more slowly,
  at 17 to 34 MB/s, but packing and unpacking together take about half the time
  or less on five of the six files. On the sixth, a system log, they take 6%
  longer and pack it a third smaller.
- **XML documents of that size** are coded both ways at once, on two threads,
  and the smaller result is kept. Byte codes win on documents full of
  attributes, whose values they move into streams of their own (24% smaller
  on a theme file); words win on documents of text and numbers (21% smaller
  on a scripting dictionary). So are PDF documents whose pages are plain text,
  and files that are text only in part, such as a database of records with
  text fields, which byte codes pack a sixth smaller.
- **SQLite databases** are opened (below), and what texts they hold together are
  coded as text.
- **Everything else**, such as executables, raw photographs, network models
  and shorter text, is coded with byte codes, with the model for its kind of
  data. For these files no option and `-y` give the same output.

Context models are never chosen: over the 45 files they pack only 1% smaller
than the automatic choice, but unpack 7 times more slowly. The FLZ 1.0
format is never chosen either: byte codes pack smaller (47% of the input
against 80%), faster and in less memory.

### Levels

`-m0` to `-m4` set how many earlier positions the encoder examines for each
match, and so how long packing takes. At level 4, context models and words
also use more contexts for text (smaller output, slower unpacking), context
models also code text of 512 bytes or more as words with classes (above), and
the automatic choice codes all text of 4 KiB or more both ways, keeping the
smaller.

## Models for each kind of data

Before coding, FLZ looks at what the data is. For the kinds below it changes
the data into a form the coders above pack better, or codes it with a model of
its own, and undoes the change exactly when unpacking. This happens in every
mode but `-1`, with no further option.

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
- **Instructions of programs for 64-bit Arm and for 32-bit and 64-bit x86**,
  with `-x -m4`, `-smax` and, where the time allows, `-sN`. A model reads the
  code as the processor does: it takes each instruction apart and follows the
  registers, that is, it keeps for each of them how the value in it came to be.
  Where a program loads a field of an object, the model knows where the pointer
  to the object came from, and so which fields are likely; it follows the
  values that functions keep on the stack too. Which register or which place of
  the stack comes next it asks of each of them in turn: was it just written and
  not read yet, was it read twice already, who used it last? It finds a piece of
  code again that was there before with other registers, tells where a branch
  leads only when the code gets there, knows that the end of a function undoes its start,
  and reads from the program's own tables where its functions and its strings
  start, and where the code goes on when a C++ exception is thrown. It starts
  with what other programs taught it about which signs to trust, so that small
  programs gain as well. This *register origin prediction* is described, with
  what each part of the model saves, in
  [docs/machine-code.md](docs/machine-code.md). Code of 16 KB and more, in
  whatever file, archive or disk image it lies. Ten Mac programs of 1.5 to 4.5
  MB pack 36% smaller than without it for Arm and 38% for x86. Unpacking takes
  about 9 µs for each Arm instruction (4 bytes) and 3 µs for each byte of x86
  code. `-smax`, and `-sN` where the time allows, give the model more to look at:
  the code gets up to 0.7% smaller again, in up to one and a half times the time.
- **Addresses of functions in the data of these programs** (not of Windows
  programs), in the same modes. Tables of virtual functions, of commands and of
  the functions that a library gives to others hold such addresses. FLZ knows
  where the functions start, so it stores which function it is, and mostly that
  follows from the table before. The libraries it was tried on get 1% to 6%
  smaller.
- **Tables that find a function by its name**, in the same modes. A library
  names what it gives to others, and the linker adds a table in which the
  system looks a name up: hashes in Linux and Android libraries, a tree of the
  names in those for the Mac. All of it follows from the names, so FLZ leaves it
  out and makes it again. And where each name begins, which every symbol states,
  is mostly right behind the name before. Where a library kept its names in the
  tree alone, the tree stays, but which place leads where follows from its order.
  Most libraries get 3% to 16% smaller, some Swift libraries a third. Programs
  have fewer names: 142 of macOS get 1.8% smaller together, single ones up to
  12%.
- **Relocation tables of Windows programs**. The table lists every place in the
  program that holds an address. FLZ finds the places again in the unpacked
  program, and stores only the few it cannot tell: a table of 222 KB takes 164
  bytes. In every mode but `-1`.
- **Checksums in signed Mac programs**. The signature of a Mac program holds a
  checksum of every 4 KB (or 16 KB) of it, 20 or 32 bytes that nothing can
  predict. FLZ leaves them out and computes them again when unpacking, in
  every mode but `-1`. On its own this makes Mac programs 2.9% smaller with
  `-y`.
- **Programs for Alpha processors** (the ECOFF files of Tru64 UNIX, as in
  Mozilla's tar file in the Silesia corpus). Their sections are sorted by
  kind, so that the symbol tables of all files stand together, and the tables
  that find a function by its name are left out and built again from the names.
  With `-x -m4`, `-smax` and `-sN` the instructions are coded by a model like
  Arm's, which knows a load through the table of addresses by the name it
  stands for, and what each function does at its start and end. The tables of
  symbols, addresses, relocations and classes are then foreseen from each
  other, by the rules by which the compiler and the linker made them. Mozilla's
  tar file packs to 4.29 MB with `-x -m4`, where `xz -9e` makes 13.38 MB, and to
  11.16 MB with `-y`.
- **Tables of records, databases and other binary data**, with `-x -m4`,
  `-smax` and, where the time allows, `-sN`. Rows of a table line up when
  written under each other, and then the byte above often says more than the
  byte before. FLZ finds by itself how long the rows are, or after which bytes
  each row starts, and learns for every column what foretells it: a column of
  sorted numbers, one of names and one of random bytes each go their own way.
  On the Silesia corpus the star catalogue packs 12.4% smaller for it and the
  database 12.3%; of five databases and word tables of macOS, four pack 17% to
  48% smaller and one comes out the same.
  Where a byte is as good as certain, as in rows that repeat, one decision
  settles it instead of eight. Unpacking takes 0.9 to 2 µs for each byte, less
  the more the rows repeat; with `-smax`, which looks at more, 1.4 to 2.6 µs.
  `-smax` also looks for parts of a file that have rows of another length, which
  makes a database 0.8% smaller, and most other files not at all.
- **Tables of numbers that follow from each other**, in the same modes. A program
  that turns the characters of one set into those of another has a table for
  it, and mostly a second one for the way back, which says nothing new. FLZ
  finds such pairs in any data and foresees the one from the other: the modules
  of Python for East Asian character sets take half of what they took before,
  libiconv 16% less. Beside that, each stretch of the data gets rows of
  a length of its own, which makes fonts and time zone data 3% to 12% smaller.
  Unpacking takes about 3 µs for each byte.
- **Text among other data**, in the same modes. In an archive of programs and
  their manuals, or a disk image, the text is packed apart, so that the words
  of all documents help each other. Only where the other data repeats little of
  the text, as FLZ checks first. Small files, such as a program with its
  messages, are packed both ways and the smaller is kept.
- **XML documents** coded with byte codes or context models (XML is text that
  marks its parts with tags such as `<name>` and `</name>`). A closing tag
  repeats the name of the tag it closes, so FLZ writes it as one byte.
  Attribute values (as in `width="40"`) move to streams of their own, one per
  attribute name, so that all widths sit together and all colours together. Up
  to a quarter smaller.
- **Program source** (C, C++, Swift and languages written like them). The
  spaces at the start of each line are predicted from the brackets open at
  that point and from how the line starts; a line indented as predicted keeps
  no spaces at all. 0.3–5.5% smaller.
- **Raw photographs.** A camera sensor records one colour at each pixel (red,
  green or blue, in a fixed pattern), and a raw file keeps these readings, the
  samples, before any processing. FLZ predicts each sample from the samples of
  the same colour around it and the greens beside it, and codes only how far the
  prediction missed. Small neural networks trained on public-domain raw
  photographs judge how far that will be, in integers only, as for PNG images
  below: one pair for the usual Bayer pattern, one for Fujifilm's X-Trans. It reads TIFF-based raw files (Sony ARW, Nikon NEF,
  Canon CR2, DNG and others) and Fujifilm RAF files. Many cameras compress the
  samples themselves; FLZ undoes that compression, codes the samples with its
  model, and when unpacking compresses them again exactly as the camera did, so
  the file comes back byte for byte. This covers Fujifilm's lossless
  compression, lossless JPEG (Canon CR2, most compressed DNG files, Sony's
  lossless ARW), the compressions of Nikon, Sony, Olympus, Panasonic and Phase
  One, and samples packed in fewer than 16 bits. Data that no model takes (Canon
  CR3, for example) is stored as it is, so such a file still packs in seconds.
- **JPEG images**, the previews inside raw files among them. JPEG describes
  each block of 8×8 pixels by 64 numbers, its DCT (discrete cosine transform)
  coefficients, and then packs those numbers with Huffman codes. FLZ undoes
  that last step and codes the coefficients with a model of its own, which
  predicts each one from the same coefficient in the neighbouring blocks and
  expects the edge of a block to continue the blocks above it and to its left.
  When unpacking, it packs them with JPEG's Huffman codes again, byte for byte.
  Progressive JPEG images, which store the picture in several passes from
  coarse to fine, are taken too: FLZ codes their final coefficients and writes
  every pass again when unpacking.
- **PNG images**. PNG stores pixels compressed with deflate, the method of zip
  and gzip, which finds repeats in the bytes but knows nothing of pictures.
  FLZ decompresses them and codes the pixels with a model of its own, which
  predicts each one from its neighbours, green first and the other colours
  from how green changed. For 8-bit images, small neural networks trained
  on public-domain photographs add their own prediction of each colour; they
  compute in integers only, so every machine gets the same numbers and
  unpacks the same bytes. When unpacking, it has to compress the pixels again
  exactly as the program that wrote the file did, and programs differ in the
  repeats they choose. So FLZ replays the encoder of zlib, the library most
  programs use, along the file's own data, and stores only the choices where
  the file differs from the replay: almost nothing for files that zlib or
  macOS wrote, 7–15% of the compressed size for files from other libraries.
  It takes grey, grey and alpha, RGB and RGBA images of 8 or 16 bits per
  sample; other PNG files, palette and interlaced images among them, are
  packed like any other data. Only the image data is coded this way: the
  file's other parts, such as colour profiles, text and editing metadata,
  are packed with the rest of the data, where repeats across files in an
  archive are found too.
- **PDF documents**. A PDF file keeps most of what it holds (the text and
  drawing commands of its pages, its fonts, many of its pictures)
  compressed with deflate, as PNG does, which leaves little for any other
  compressor to find. FLZ decompresses each of these parts where it stands,
  so that the rest of its coding sees the text, fonts and pixels themselves;
  JPEG images inside a PDF file are coded through their coefficients as
  anywhere else. When unpacking, it compresses each part again exactly as
  the file had it, with the same replay of zlib's encoder as for PNG, on all
  cores at once. The parts of one document mostly come from the same
  encoder, so the settings found on its longest parts are tried first on
  the others. Parts that deflate shrank to less than an eighth of their size,
  such as pictures with large flat areas, are left as they are, except with
  `-x`: decompressed, they pack smaller, but in many times the time.
  The text of the pages then leaves its drawing commands: a typesetter cuts
  words into pieces with small moves between letters and writes letters
  beyond ASCII as escapes, and FLZ puts the words together again in a text of
  their own, which the text coders see whole, while the moves are coded by a
  model that knows the letters on both sides and the font. Where TeX set the
  document, most of the moves need not be stored at all: they follow from the
  widths of the letters, which the document holds, the kerns between them and
  where the lines end, and FLZ computes them again. The Polish novel of the
  Silesia corpus, a PDF file set by TeX, packs 39% smaller with `-x -m4` than
  with its text left in place (580 KB, where paq8px makes 675 KB) and unpacks
  faster.
- **GIF images**. A GIF picture's pixels are compressed with LZW, which packs
  them far less well than FLZ's own coders do. FLZ decompresses the picture
  data where it stands, codes the pixels with the rest of the input, and
  when unpacking writes the LZW data again exactly as the file had it. With
  `-x -m4`, `-smax` and `-sN` where the time allows, a model of pictures codes
  each pixel from the 20 around it, by its colour rather than by its number in
  the file's colour table: seven animated diagrams of 60 KB or
  more pack 23% to 33% smaller for it, ten small ones 0 to 23%. In plain areas
  and patterns that repeat, a small model settles a pixel before the large one
  is asked, which takes up to half off the time of unpacking. The tar file of
  Samba's source in the Silesia corpus, which holds 102 GIF files, packs 11%
  smaller with `-s` for having its pictures decompressed, and 13% smaller with
  `-x -m4` for the model. Pictures from encoders that optimise their strings
  are taken too: the few places where they chose a shorter string are kept.
- **Black-and-white pictures**. A scanned page, a fax or a mask holds one bit a
  pixel. With `-x -m4`, `-smax` and `-sN` where the time allows, FLZ finds such
  pictures in any file, uncompressed or among the decompressed parts of a PDF
  document, and codes them pixel by pixel: from the pixels around, from where
  the rows above change, and from earlier places of the page that look the same,
  as the letters of a text do. On 21 pictures from documents of all kinds that
  took 59% off what `-x -m4` made of them before. Pages that a PDF document or a
  TIFF file holds in the fax code of ITU-T T.6 ("Group 4"), as most scanners
  write them, are opened first, and the fax code is written again when
  unpacking: five scanned documents of 26 to 47 pages pack 69% to 74% smaller
  than before.
- **SQLite databases**, which most programs of phones and desktops keep their
  data in. A database stores its rows one after the other, so that a name stands
  beside a date and a price, and for every index it stores the indexed columns
  once more, sorted. FLZ opens the file and packs all names together, all dates
  together and so on, and leaves out the indexes, which it sorts again when
  unpacking; the file comes back byte for byte, with what deleted rows left
  behind. It finds databases inside other files too, those of ZIP and TAR
  archives among them. A database that SQLite wrote in another way than FLZ
  knows, or a damaged one, is packed like any other data. Unpacking holds one
  table of it at a time in memory: about the size of the file for most, up to 4
  times that for some.
- **H.264 videos**. Most video (screen recordings, phone and camera video,
  much of the web) is H.264, and its last step is an arithmetic coder, CABAC,
  whose output no general compressor can shrink. FLZ follows the video's
  syntax to read the yes-or-no decisions that coder made and codes them again
  with a model that sees more than CABAC does: the decisions before, the same
  place in the frame before, and long runs of decisions seen earlier. When
  unpacking, it writes every slice again with the standard's coder, byte for
  byte. Screen recordings gain the most: much of the screen stays the same
  from frame to frame, and each key frame repeats the one before almost
  exactly, but CABAC's state changes at every decision, so a repeated part of
  the picture comes out as different bytes and only the decisions show the
  repeat. Four whole macOS screen recordings of 41 MB to 2.5 GB pack to
  57–86% of their size (without this model 88–99%), pieces of them to as
  little as 29%, and phone and camera video shrinks by 2–4%.
  It takes MP4 and QuickTime files and plain H.264 streams with CABAC on
  progressive frames; interlaced and CAVLC video and HEVC are packed like any
  other data. Video packs and unpacks at about 1.5–2.5 MB/s per core; long
  videos are cut into parts of 1 to 4 MiB coded on up to six cores at once (the
  2.5 GB recording packs in 5 minutes and unpacks in 3.5, ten times slower
  than without the model, in up to 5 GB of memory).
- **ZIP and gzip files**. A ZIP file holds its members compressed with
  deflate, and so do the many formats built on ZIP: Office and OpenDocument
  files, Java and Android packages, EPUB books, Python wheels, browser
  extensions. A gzip file is a deflate stream too, often of a tar file. FLZ
  finds the compressed data of each member by its header, wherever it is: in
  a ZIP file joined to a program, inside a tar file, or inside another ZIP
  file that stores it. It decompresses each member where it stands, and what
  the members hold is then coded like any other data: text as text, programs
  as instructions, JPEG images through their coefficients, and a PDF document
  inside a ZIP file has its own compressed parts decompressed too. Members
  inside members, such as a ZIP file packed inside another or the Java
  package inside an Android library, are decompressed as well, up to three
  levels deep. With no option, the text of the decompressed members is coded
  both as words and with byte codes, and the smaller is kept, since they mix
  XML, text and other data. When unpacking, FLZ compresses each member again
  exactly as the file had it, with the same replay of zlib's encoder as for
  PNG and PDF, on all cores at once. Every member is taken, however much
  deflate shrank it; encrypted members, members that deflate only stored as
  they were, and members written by an encoder so unlike zlib that the
  corrections would not pay are left as they are.
- **Numbers in text**. Tables (CSV files and the like), logs, colour tables
  and 3D models written as text are mostly numbers. Every compressor takes a
  number digit by digit, as if it were a word, though such numbers follow
  each other by arithmetic: the next time stamp is the last one plus a step,
  and a value of a colour table lies on the plane through its neighbours. FLZ
  takes every number out of such a text and codes it as a number. It lines
  the numbers up by itself, by their place in a line and the text in front of
  them, whatever the format. It predicts each one from the number above it,
  from that number plus the last step, from the numbers just before it, or,
  in a table or a grid, from the plane through its neighbours, and codes only
  how far the number is from the best prediction. A number that simply
  repeats an earlier one is named by a short guess. Values on a hidden coarse
  grid, such as the 16-bit steps of a colour table saved as decimals, are
  counted in steps of that grid. The text without its numbers is packed as
  any other text. Hashes, base64 data and other digits that are no numbers
  stay in the text. FLZ packs such a text both ways at once, with and
  without its numbers taken out, and keeps the smaller, so no file packs
  larger than before.
- **Tables with a rule behind the numbers** (`-x -m4`, `-smax`, and `-sN` where
  the time allows). Prices, positions and measurements are mostly whole numbers
  of some unit: cents, millionths of a degree, tenths of a kelvin. Saved as
  binary numbers with a point they look random. FLZ finds the unit by itself, as
  the greatest common divisor of the numbers, and stores how many units each
  number is; the exact bits come back by the same steps that made them. Angles
  that were once hours, minutes and seconds are recognised too. In the rows of
  a database, a column of keys in random order is a shuffled list: FLZ stores
  the list once and then only its order. The star catalogue of the Silesia
  corpus packs to half of what it did, 1.87 MB instead of 3.73 MB, and its
  database 12% smaller.
- **Chemical files** (the same modes). A database of molecules is mostly tables
  of atoms, with their places in a drawing, and of the bonds between them. FLZ
  reads the bonds first and draws each atom where the bonds let it expect it:
  most atoms lie at the usual length and an even angle, and cost next to
  nothing. The file nci of the Silesia corpus packs to 0.34 MB instead of
  0.94 MB with `-smax` and unpacks in 9 seconds; with `-x -m4` it packs to
  0.35 MB and unpacks in 1.6 seconds.
- **Strings that a generator of random numbers wrote** (all settings but the FLZ 1.0 format). Test
  tables and the data of benchmarks fill columns with "random" letters, and
  the programs that write them mostly take a classic generator. Where FLZ finds
  strings that the "minimal standard" generator of Park and Miller (the
  multiplier 16807 or 48271, as in C++'s `std::minstd_rand`) wrote from a seed,
  six bits a letter, it stores the seed instead of the string, 4 bytes for ten
  letters or more, and the seeds only by their order where they are a list,
  such as row numbers. It finds the table of letters by itself. The database of
  the Silesia corpus packs 30% smaller for it (1.27 MB instead of 1.81 MB with
  `-x -m4`); files without such strings come out as before, with a search of a
  few milliseconds.
- **Uncompressed sound, pictures and other arrays of numbers**. A WAV or AIFF
  sound, a BMP, TIFF or PPM picture, an array saved by a program: each is
  mostly one long run of binary numbers of a fixed width. Every general
  compressor takes such numbers byte by byte, though they follow each other:
  a sample of a sound lies near the line through the samples before it, a
  pixel near the pixels beside and above it. FLZ finds these runs by itself,
  in any file and inside the members of ZIP files, without reading a format:
  it prices each part of the file as bytes and as numbers of 1 to 4 bytes in
  either byte order, and follows the cheapest reading through the file. It
  works out the number of channels, where a frame starts and the length of a
  picture's row by trying, then predicts every number from its neighbours
  (the ones before, the one above, the other channels, and two weighted sums
  that learn as they go) and codes only how far the number is from the best
  prediction. Numbers of four bytes are taken as whole numbers or as floats,
  whichever packs smaller: a float is taken apart by its bits into a whole
  number of small steps and the few bits those steps leave out. Low bits
  that are 0 in every number (a 16-bit sound stored in 24 bits, or turned
  into floats) are left out. A run of 8-bit or 16-bit numbers in rows is
  also tried as a picture, with the model that codes the pixels of PNG
  files, and the smaller code is kept. With `-x -m4`, `-smax` and `-sN` where the
  time allows, a picture also gets filters trained on it: FLZ sorts its pixels
  into twelve groups by what is around them, finds for each group the best way
  to foretell a pixel from sixty others, and stores these filters with the
  picture. Grey photographs pack 2% to 8% smaller for it and unpack up to ten
  times as fast as with the older model; a magnetic resonance scan of the
  Silesia corpus packs 24% smaller. A run is taken only where its code,
  tried on a part of it, is clearly smaller than what the coding asked for
  makes of the same part, so other files pack as before. All of it is
  computed in whole numbers, so every machine writes the same archive.

## Archives of directories

`flz dir` packs a whole directory into `dir.flza`. Files are sorted by kind
(machine code, text, compressed media, raw photographs, large and small binary
data), and each kind is packed as one stream, so a repeat between two files is
found as easily as a repeat within one file, while every executable, raw
photograph, JPEG and PNG image, PDF document, SQLite database, H.264 video and
ZIP or gzip file still gets its own model, and the numbers of text files are coded as numbers
where a tenth or more of a file is digits. Binary files that have little in
common, such as a scanned page beside a table, are packed apart where that is
smaller.
Neural network weights shipped twice, once as 32-bit numbers and once rounded
to 16 bits, are found by their content, and for the 32-bit copy only the bits
that the rounding dropped are coded. Unpacking decodes several pieces at once
and writes each file as soon as its piece is decoded; `-l` unpacks in half the
memory.

## Safe and predictable

The decoder checks every read and copy, and damaged input raises an error
instead of reading or writing out of bounds. Archives refuse paths that would
leave the target directory and carry a 64-bit checksum for every piece. Only
integer arithmetic decides the packed bytes (a test looks for floating point in
every source that could), and work is divided the same way whatever the number
of threads. So the same input with the same options packs to the same bytes on
every machine that has the memory for it. Where memory runs out in the middle,
FLZ may choose a coding that needs less, which unpacks to the same data.

There are no dependencies: a C++20 compiler and CMake build the library, the
command-line tool and the tests.

## How it compares

### Size, by kind of data

The packed size as a share of the original; lower is better. The smallest
result in each column is in bold. The last column holds eight more files: two
tables of numbers, two JPEG images, a PNG image, a PDF document, a ZIP archive
and a video.

| compressor | text<br>54.1 MB | XML<br>9.3 MB | executables<br>75.5 MB | network models<br>215.7 MB | pictures, sound<br>47.9 MB | raw photographs<br>128.8 MB | all 45 files<br>550.8 MB |
|---|--:|--:|--:|--:|--:|--:|--:|
| FLZ `-smax` | **8.8%** | **3.8%** | **12.3%** | **62.4%** | **25.1%** | **55.9%** | **44.3%** |
| FLZ `-x -m4` | 9.7% | 4.1% | 12.9% | 62.8% | 25.3% | **55.9%** | 44.7% |
| FLZ `-x` | 12.4% | 5.0% | 16.7% | 63.7% | 28.2% | **55.9%** | 46.2% |
| FLZ, no option | 13.1% | 5.2% | 18.1% | 64.1% | 28.2% | 56.0% | 46.6% |
| FLZ `-y` | 14.5% | 5.3% | 18.1% | 64.1% | 28.2% | 56.0% | 46.8% |
| FLZ `-s16` | 13.2% | 5.1% | 17.9% | 64.1% | 26.5% | 59.6% | 47.5% |
| FLZ `-s` | 14.7% | 5.5% | 18.1% | 64.1% | 28.2% | 62.9% | 48.7% |
| FLZ `-1` (1.0 format) | 19.1% | 7.9% | 34.5% | 109.5% | 75.8% | 90.8% | 80.4% |
| xz `-9e` | 14.6% | 5.8% | 20.6% | 67.1% | 52.9% | 70.7% | 54.3% |
| 7-Zip `-mx9` (LZMA2) | 14.8% | 6.3% | 21.0% | 67.1% | 51.7% | 70.5% | 54.3% |
| lzma `-9e` | 14.6% | 5.8% | 24.1% | 67.1% | 52.9% | 70.9% | 54.9% |
| Zstandard `-22` | 15.0% | 6.1% | 27.1% | 68.0% | 63.4% | 78.6% | 58.4% |
| 7-Zip PPMd | 13.1% | 5.4% | 23.9% | 90.5% | 50.8% | 71.5% | 63.9% |
| Brotli `-q11` | 14.6% | 5.7% | 24.8% | 89.3% | 56.7% | 73.4% | 64.6% |

### Speed and memory, all 45 files

Speeds are millions of bytes of original per second, over the summed
wall-clock times. Memory is the largest peak on any one file, in MiB.

| compressor | size | packs | unpacks | memory to pack | memory to unpack |
|---|--:|--:|--:|--:|--:|
| FLZ `-smax` | 44.3% | 0.48 MB/s | 0.52 MB/s | 8,117 | 3,233 |
| FLZ `-x -m4` | 44.7% | 0.89 MB/s | 1.8 MB/s | 2,723 | 1,530 |
| FLZ `-x` | 46.2% | 3.2 MB/s | 7.0 MB/s | 770 | 341 |
| FLZ, no option | 46.6% | 6.5 MB/s | 52 MB/s | 680 | 272 |
| FLZ `-y` | 46.8% | 5.9 MB/s | 61 MB/s | 676 | 272 |
| FLZ `-s16` | 47.5% | 2.8 MB/s | 35 MB/s | 2,294 | 1,082 |
| FLZ `-s` | 48.7% | 5.3 MB/s | 240 MB/s | 862 | 140 |
| FLZ `-1` (1.0 format) | 80.4% | 3.3 MB/s | 248 MB/s | 1,762 | 167 |
| xz `-9e` | 54.3% | 5.3 MB/s | 59 MB/s | 657 | 66 |
| 7-Zip `-mx9` (LZMA2) | 54.3% | 4.9 MB/s | 82 MB/s | 726 | 108 |
| lzma `-9e` | 54.9% | 5.3 MB/s | 53 MB/s | 656 | 66 |
| Zstandard `-22` | 58.4% | 4.9 MB/s | 225 MB/s | 757 | 84 |
| 7-Zip PPMd | 63.9% | 3.9 MB/s | 3.8 MB/s | 283 | 264 |
| Brotli `-q11` | 64.6% | 0.59 MB/s | 112 MB/s | 599 | 33 |

### What the tables show

On executables, network models and raw photographs, no option and `-y` give
nearly the same output.

- **Text**: `-smax` is 32% smaller than 7-Zip PPMd, the best of the others, and
  `-x -m4` 26%. With no option FLZ codes text as words: 10% smaller than xz,
  packed 1.2 times as fast (5.0 MB/s against 4.1), and unpacked at 28 MB/s,
  twice as fast as PPMd but a fifth of xz's speed. `-y` is 1% smaller than xz on
  text and unpacks 1.2 times as fast (167 MB/s against 140).
- **XML**: `-smax` is 30% smaller than PPMd and `-x -m4` 24%. No option is 10%
  smaller than xz, `-y` 8%.
- **Executables**: `-smax` is 40% smaller than xz, although xz was given its x86
  or Arm filter for each file, and `-x -m4` 37%. `-y` is 12% smaller and unpacks
  twice as fast (214 MB/s against 104).
- **Network models**: `-y` is 4% smaller than xz and unpacks 5.7 times as fast
  (246 MB/s against 43). The slow settings win only 2% to 3% more.
- **Pictures and sound**, uncompressed: `-smax` and `-x -m4` make half of what
  7-Zip PPMd, the best of the others, does. `-s` is 44% smaller than PPMd and
  unpacks at 185 MB/s.
- **Raw photographs**: `-y` is 21% smaller than 7-Zip, the best of the
  others, and packs the four files in 5.6 seconds against 7-Zip's 33. On the
  Canon CR2, whose data the camera compressed, every other compressor keeps
  96% or more; FLZ packs it to 76.8%.
- **What it costs**: FLZ needs more memory to unpack than the LZ77-family
  tools: up to 272 MiB with no option or `-y` (for the Canon CR2), where xz
  needs 66. `-x -m4` unpacks a program or a text at about 1 MB/s. `-smax` is for
  archives that are read rarely: it packs and unpacks at half a megabyte per
  second (texts at a quarter of one), takes up to 8.5 GB of memory to pack these
  files and up to 3.4 GB to unpack them. `-s`, `-sN` and `-MN` hold unpacking to a
  time and a memory you choose.

### Against tools made for photographs

Measured on other files (details in [DESIGN.md](DESIGN.md)):

- The sensor data of six uncompressed 24-megapixel Sony ARW files packs 8–11%
  smaller than with JPEG XL's lossless mode, and Fujifilm X-T1 files pack 7–14%
  smaller than with JPEG XL.
- 41 JPEG previews from the raw files of eight makers pack to 75.8% of their
  size, where JPEG XL's lossless JPEG recompression reaches 79.9%. FLZ packs
  them more than twice as fast (16.6 MB/s against 7.2) and unpacks them half
  again as fast (19.0 MB/s against 12.9).
- On 4,152 photographs (35 GB of JPEG files and raw files in 21 formats from
  about 40 makers), every file unpacked byte for byte. Its 2,729 JPEG files
  pack to 76.7% of their size, where JPEG XL's lossless JPEG recompression
  reaches 81.2%; the 14 progressive ones among them pack to 85.0%, where JPEG
  XL reaches 89.1%.
- On 784 PNG files (1.27 GB of icons, screenshots, masks, renders and
  photographs), every file unpacked byte for byte. With `-x` they pack to
  58.2% of their size (62.4% without the pixel networks), where FLZ packed
  them to 95.9% before it coded their pixels. JPEG XL's lossless mode reaches
  53.3%, but it keeps only the pixels, not the file.
- On 530 PDF files (240 MB, a sample of the 2,822 PDF files on one Mac,
  written by Adobe, Apple, TeX, Microsoft Word, Chrome and many other
  programs), every file unpacked byte for byte. With no option they pack to
  67.1% of their size, where FLZ packed them to 77.1% before decompressing
  their parts and xz `-9e` packs them to 77.4%; with `-x`, to 62.7%. Packing
  takes about twice as long as before and unpacking 1.6 times as long (one
  program start for each file counted). 15 files pack larger than before, by
  9 KB in all. On the three files over 10 MB, xz is still a little smaller
  (64.4% against 65.9%): one scanned document holds JPEG images that share
  long runs of data, and FLZ codes each JPEG image on its own.
- On 1,690 ZIP and gzip files (1.27 GB from one Mac: Office documents and
  EPUB books, Java archives, Python wheels, browser extensions, ZIP
  archives, gzip files and two Android packages), every file unpacked byte
  for byte. With no option they pack to 59.0% of their size, where FLZ packed
  them to 80.7% before decompressing their members and xz `-9e` packs them to
  80.9%. Against FLZ before: gzip files 40% smaller, Python wheels 35%, Java
  archives 33%, ZIP archives 24%, browser extensions 19%, Office documents
  and books 13%; the Android packages store most of their data, and gain 1%.
  Packing takes 3.3 times as long as before and unpacking 2.8 times as long
  (one program start for each file counted): the decompressed members are
  several times the bytes, coded as text, programs and pictures, and each
  member's deflate data is written again. 4 files pack larger than before,
  by 3 KB in all.
- On 22 files that are largely numbers (55 MB: colour tables, tables such as
  CSV files, a system log, 3D models written as text, a package index), every
  file unpacked byte for byte, and none packs larger than before. With no
  option they pack to 6.7% of their size, where FLZ packed them to 10.0%
  before taking their numbers out and xz `-9e` packs them to 9.3%. Against
  FLZ before: colour tables 54% smaller, the log 41%, 3D models 40%, tables
  28%; text whose numbers follow no arithmetic (sizes, hashes, long random
  values) packs as before. With `-x` they pack to 6.7% against 9.3% before.
  Packing takes 1.1 to 1.3 times as long and unpacking 1.3 to 1.4 times as
  long. A folder of 290 colour tables (274 MB of text) packs to 24.2 MB,
  where it took 51.8 MB before, and unpacks in half the time, though in 1.7
  times the memory, since each piece of an archive has its own number model.

### How it was measured

- **Files**: real data only. Text: 10 MB of English Wikipedia, source code,
  manual pages, C headers, HTML help, a system log and a word list. XML: a
  property list, an SVG drawing, a COLLADA 3D scene and two application
  files. Executables: eight for 64-bit Arm and for 32-bit and 64-bit x86, on
  macOS, Linux and Windows. Network models: Core ML, ONNX and PyTorch files
  with 32-bit, 16-bit and 8-bit weights. Pictures and sound: two photographs
  and a drawing without compression, and two recordings. Raw photographs: a Sony
  A7C, a Fujifilm X-T1, a Fujifilm X-T2 (compressed in camera) and a Canon 7D
  (lossless JPEG), from the RawNIND dataset of UCLouvain.
- **Machine**: Apple M3 Pro (6 performance and 6 efficiency cores), macOS
  26.2, December 2026, with other programs running, so single times vary by
  about 10%.
- **Times** are wall-clock times of the whole program; the fastest of three
  unpackings counts (one, where it takes a minute or more). Every unpacked file
  was compared byte for byte with the original.
- **Threads**: xz, 7-Zip and Zstandard were limited to one thread; Brotli and
  LZMA use one. FLZ packs on several threads (`-y` codes its blocks on up to
  four). It unpacks on one thread, except for the sensor data of raw
  photographs, JPEG and PNG images and pictures with trained filters, which it
  decodes in bands on all cores,
  and the compressed parts of PDF documents and of ZIP and gzip files, which
  it writes again on all cores.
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

Needs CMake 3.20 and a C++20 compiler; there are no other dependencies. FLZ
builds for 64-bit targets only: on macOS, on Linux, and on Windows with
MinGW-w64 and GCC or Clang (as in MSYS2 or llvm-mingw). On Apple silicon an
Intel CMake running under Rosetta is detected and the build still targets
`arm64`.

## Command line

```bash
flz file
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

`file` packs to `file.flz` with the automatic choice, and `file.flz` unpacks
to `file`. The directory `photos` packs to the archive `photos.flza`, which
unpacks to a new directory `photos`; archives choose by kind in the same way
(byte codes, words for text), or use context models under `-x`.

```
Usage: flz [options] <input> [output]
  Compresses <input> to <input>.flz, or decompresses <input>.flz to <input>.
  Unless -y, -x, -s or -1 asks for another coding, each input gets the coding that
  packs it best for the time it takes: text of 256 KiB or more as whole
  words, through tables of what followed the same words before; all else
  with byte codes, whole bytes through Huffman tables; XML documents both
  ways, keeping the smaller.
  A directory <input> is packed into the archive <input>.flza, and
  <input>.flza unpacks to the directory <input>, which must not exist:
  its files are sorted into machine code, text, large and small binary
  data, compressed media and raw photographs, and each kind is packed as
  one stream (byte codes, words for text; with -x, context models for
  code, text and small files; the sensor model for the sensor data of raw
  photographs). 32-bit network weights whose 16-bit copy is in the
  directory are packed against that copy. Folders, links, permissions
  and times are kept.
  In a terminal a bar shows how far the work is, and a line at the end the
  number of files, their size before and after, and the time spent.

Options:
  -m0 .. -m4  compression level: 0 fastest .. 4 best (default 3)
  -y          byte codes for all input, text included: text decompresses
              7 to 16 times as fast as in the automatic coding, but packs a
              tenth to a half larger and up to four times as slowly
  -x          code every symbol through context models: smallest, slower
              to compress, much slower to decompress; with -m4, text is
              smaller still and decompresses over twice as slowly
  -s          unpacks no slower than xz does, on four cores or more, and
              packs as small as that allows: byte codes, with quick or
              slower coders for pictures, sound, raw photographs, numbers,
              JPEG and PNG images, PDF and ZIP files and videos as far as
              the time reaches that xz would need
  -sN         as -s, but unpacking may take N times as long as xz's
              (N from 1 to 100000, such as -s4 or -s2.5): more of the
              coders above, then for whole streams token cells for text
              (from about -s6), context models (about -s20) and the word
              code for text (about -s100), as far as the time reaches
  -smax       the smallest output, however long unpacking takes: as -sN
              without a limit, and each stream coded as with -x -m4 too,
              the smaller kept (packs both at once: twice the memory and
              more than twice the processor time of -x -m4)
  -n          with -smax: text is coded with two memories of it that learn
              as it is coded, one votes where the word coder is unsure, the
              other on every byte: text 0.3% to 2.1% smaller, in about twice
              the time to pack and three quarters more to unpack
  -MN         with -s, -sN or -smax: unpacking takes at most N MiB of memory
              besides the packed and the unpacked data (such as -M64):
              coders that would take more are left out, and the word
              code and token cells take smaller tables (byte codes take
              about 4 MiB and are always left)
  -r          as -s, but raw photographs unpack as fast as their sizes
              allow: their sensor data always by the quick coder, what
              the camera compressed undone and done again when unpacking
  -1          write the FLZ 1.0 format, which FLZ 1.0 can read: fastest
              to decompress, but far larger, slower to compress and in
              much more memory; not for archives
  -z          the automatic coding (the default)
              (in every coding but -1, the machine code and the unwind
              tables of an executable are transformed first: calls to one
              function look alike, and table pointers become short
              distances; in XML documents coded with byte codes or context
              models, closing tags shrink and attribute values move to
              streams of their own; in source text, indents are predicted
              from the brackets around each line; the sensor data of raw
              photographs is coded by a model of its own, also when the
              camera packed or compressed it (Canon CR2, DNG, Fujifilm,
              Nikon, Olympus, Panasonic, Phase One, Sony), and camera data
              no model takes that hardly shrinks (Canon CR3 among it) is
              kept as it is; JPEG images, sequential and progressive, the
              previews of raw files among them, are coded through their
              coefficients; PNG images through their pixels, their
              compressed data written again byte for byte; the compressed
              streams of PDF documents are decompressed in place and
              written again byte for byte too, without those that
              decompress into 8 times their size or more, which only -x
              takes; and so are the compressed members of ZIP files (zip,
              jar, docx, xlsx, apk, whl, epub and the like) and of gzip
              files, all of them; in H.264 videos (MP4, QuickTime and plain
              streams), the decisions of the arithmetic coder of every
              CABAC slice are coded by a model and written back byte for
              byte; in text of which a tenth or more is digits (tables,
              logs, colour tables), the numbers are taken out and each
              is coded by how far it is from what the numbers around it
              predict, when that packs smaller; uncompressed sound and
              pictures and other arrays of binary numbers of 1 to 4 bytes
              and of 32-bit floats (WAV, AIFF, BMP, TIFF, PPM and the
              like) are found in any file and coded number by number, by
              how far each is from what its neighbours predict, pictures
              of 8 and 16 bits as those of PNG files are, where that
              packs smaller)
  -d          decompress (the default when <input> ends with .flz)
  -c          compress (the default otherwise)
  -t          test: decompress <input> and report, without writing a file
  -l          unpack or test an archive in less memory, one piece at a time:
              about half the memory and twice the time
  -f          overwrite an existing output file
  -v          print sizes, timings, the files of an archive and how
              each file or piece was coded
  --version   print the version
```

Archives keep folders, symbolic links, permissions and modification times (to
the nanosecond); owners, hard links and extended attributes are not kept.
Unpacking never writes into an existing directory, writes no file through a
link and refuses paths that would leave the target directory.

On Windows an archive keeps what Windows keeps: modification times in steps of
100 nanoseconds and, of the permissions, whether a file is read-only (a file
packs as 0444 or 0644, a folder as 0755). Junctions are skipped. Windows makes
symbolic links only in Developer Mode or for an administrator. An archive
holding a name that Windows cannot make as it is (with a `\` or a `:`, a
device name such as `CON` or `NUL`, or a name that ends in a dot or a space)
is refused before anything is written.

In a terminal, `flz` shows how far it is while it packs or unpacks, and what it
did at the end:

```
Packing [########################----------------]  61%  71 of 88 files  3.1 s
Packed 88 files: 17,490,571 -> 4,600,065 bytes (26.3%) in 5.1 s
```

How far the packing is can only be an estimate, as several coders often work
side by side and each file takes its own time. Unpacking a single file shows
the time and a moving block instead. Both lines go to the standard error
stream, and only where that is a terminal, so scripts see nothing of them; `-v`
prints the last line of an archive in either case.

## Library

```cpp
#include <flz/flz.hpp>

std::vector<std::uint8_t> packed = flz::compress(data, {.token_cells = true});  // the automatic choice
std::vector<std::uint8_t> quick = flz::compress(data, {.byte_codes = true});
std::vector<std::uint8_t> smaller = flz::compress(data, {.level = 4, .context_model = true});
std::vector<std::uint8_t> classic = flz::compress(data);  // the FLZ 1.0 format
std::vector<std::uint8_t> back = flz::decompress(packed);  // throws flz::Error on damaged input
```

`.token_cells = true` gives the automatic choice of the command line. With no
coding asked for, `compress` writes the FLZ 1.0 format, so that programs
written for FLZ 1.0 keep getting output that FLZ 1.0 can read.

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
needs. [docs/machine-code.md](docs/machine-code.md) explains how the code of
programs is predicted.

## License

MIT, see [LICENSE](LICENSE). Copyright (c) 2003-2026 Andrii Frolov aka kznsq.
