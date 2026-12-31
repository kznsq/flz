# Register origin prediction: machine code coded by where its values come from

This page describes how FLZ codes the machine code of programs, what each part
of that saves, and the part that we have not found described for a compressor
before: predicting the numbers in an instruction from the *origin* of the value
in its register. The exact format is in [DESIGN.md](../DESIGN.md) (kind 28); the
code is in [src/instruction_coding.hpp](../src/instruction_coding.hpp) for
64-bit Arm and Alpha and in [src/x86_coding.hpp](../src/x86_coding.hpp) for
32-bit and 64-bit x86.

## The idea

To a compressor of bytes, `x8` is a number: register 8. But a register's
number says little about what comes next, as a compiler gives the same register
to a different value every few instructions. What says much is what the value
*is*. Take three instructions of Arm code:

```
bl   _get_table        ; x0 = what _get_table returned
ldr  x8, [x0, #24]     ; x8 = the field at 24 of that
ldr  w9, [x8, #16]     ; which field of *that* is read?
```

The offset 16 in the last line is hard to foresee from the bytes before it, and
from the register x8 as well. It is easier for a model that knows that x8 holds
"the field at 24 of what `_get_table` returned": other places in the program
that hold the same thing, in whatever register, read the same few fields.

So the model keeps the **origin** of the value in every register, a hash of how
it was made:

* the *last step*: the instruction that wrote the register, with its number;
* the *chain*: that instruction together with the origins of the registers it
  read, one step back for Arm and Alpha, and for x86 as far back as it goes. The
  chains start anew after the return at the end of a function. A call ends
  those of the general registers that it may change; the register with its
  result starts from the function called.

Both are contexts for the numbers that go with the register: the offset of a
load or a store, a constant that is added. The function that a call goes to is
foreseen from the origins of its first arguments, and which registers come next
from the chain of the register written last. The decoder keeps the same books on the
instructions it has decoded, so it knows every origin too, and nothing about
them is stored.

The origin also follows a value through memory: one that is stored
at a place of the stack and read again keeps its origin. A copy from one
register to another keeps it as well. In Alpha code, a value loaded
through the table of addresses is known by the name of its symbol, which is the
same in every library.

Nothing is executed or proved. Where branches join, the origin is that of the
code that stands before, which may be wrong. A wrong origin is only a poor
context: it costs some bits, never the right output.

## The model around it

The origin is one source of prediction among several. For every bit of every
field, a mixer that learns as it codes joins:

* **contexts** of the field: the origins, the instructions before with and
  without their numbers, the offsets last used with the register, the arguments
  set since the last call, the last function called, the registers written and
  not read yet;
* **expected values**, up to six, each with a class of trust. What followed the
  last places like this one, a place followed for long being kept over single
  differences; the nearest place that a branch with a known end leads to; what
  was called after the same calls; on Arm, the low half of an address whose
  page is in the register. The model learns for every class how often it comes
  true.

A call is coded as the place it leads to and not as a distance, so all calls of
one function are the same number.

* **the candidates**: for registers, places of the stack and the like, how likely
  each one is, which the next section explains.

**What to trust is known from the start**, for Arm and x86. A mixer begins with
equal weights and has to find out which contexts are worth listening to, which
costs the most where there is little code to learn from. That knowledge differs
little from program to program, so FLZ carries the weights that the model had
learned after coding other programs, all free software compiled for this. They
hold no piece of those programs: only how far to trust each context, in each
field. The same weights serve 32-bit and 64-bit x86 code.

## Which register, by what was done with it

The origin tells what goes with a register. Which register an instruction names
is a question of its own, and in code whose operations are known it is the
largest one: the names of registers take a third of the packed code. A
model that learns which *numbers* follow which learns little here. The compiler
chose the number by what was free, and in the next function the same value lies
elsewhere:

```
ldr  x8, [x0, #24]
ldr  w9, [x0, #32]
add  x?, x?, x?     ; which three?
```

Asked by what was done with them, the registers are easy to tell apart: `x8` and
`w9` were written and nobody has read them yet, so they are what the sum is for;
`x0` has been read twice already. So FLZ does not ask "which number comes after
these?", but about each register in turn "is it this one?". What it knows of one
is a list of facts: how the value in it came to be, how long ago it was
written, how often it was read since and by what, which place it had when this
operation chose last. For every fact it has learned how often a register of which
that is true was the one. All facts together give each of the 32 registers its
share of the chance, and these shares go to the mixer, bit by bit, beside all else
that it hears.

The same question works wherever a number is a name:

| the number | the candidates | what is known of each |
|---|---|---|
| a register | all of its bank | what made its value, who read it, and when |
| a place of the stack | those that the function used, and the ones next to them | what lies there, who put it there or took it, and when |
| a distance from another pointer | those that came with pointers of the same origin | after which contexts it came, and how lately |
| a function, a page, a constant, an address | those that came after the same contexts before | who named it, how long ago, and what was named before it |
| an operation | all of Alpha's 64; for Arm, those that came after the same contexts | what the values that wait to be read were for the last time |
| an entry of the table of addresses (Alpha) | the last ones, those after the same contexts in any program, and the first not used yet | its name, the kind of its value, and when it was used |

What code names is thus known by its history and not by its number, as people do
who read code: "the pointer that was just loaded", "the string after the last
one".

This page measured each of the parts below when it was built; the ranking came
after all of them. The code alone, by the narrow models of `-x -m4` and by the
wide ones of `-smax`, without the ranking and with it, and with the tables that
hold several times as many contexts in the same memory:

| code | bytes | `-x -m4` without | with | | `-smax` without | with | |
|---|--:|--:|--:|--:|--:|--:|--:|
| Arm, 14 programs | 10,984,232 | 1,944,654 | 1,659,170 | -14.7% | 1,909,203 | 1,650,207 | -13.6% |
| x86, 20 programs | 38,688,141 | 6,566,365 | 5,863,469 | -10.7% | 6,462,353 | 5,845,064 | -9.6% |
| Alpha, 134 programs | 24,230,128 | 2,471,887 | 1,919,448 | -22.3% | 2,270,907 | 1,909,517 | -15.9% |

The programs were not chosen for this: 14 for Arm in C, C++, Objective-C, Swift,
Go and Rust (the first million bytes of code of each), 20 for x86 from Mac, Linux
and Windows, whole. About two thirds of them were used to choose facts and
contexts by trial, the others were not looked at until the end; those gained
about a tenth less. For Alpha there is only one collection of programs at
hand, the 134 in Mozilla's tar file, and parts of it served for the choice.

It costs time: unpacking takes 1.6 to 1.9 times as long as without it, about 9 µs
for an Arm instruction, 8 µs for an Alpha instruction and 3 µs for a byte of x86.
So with `-sN`, which limits the time, FLZ may code a program without it.

## What else foresees code

These things are known of 64-bit Arm code and of x86 code of 32 and 64 bits, and
the first three of Alpha code as well. Most of them follow what the code does,
and some ask the program itself.

* **The same with other registers.** A compiler writes the same piece of code
  many times and gives it other registers each time. The model looks for the last
  place where the same was done as in the last two or five instructions, whatever
  the registers were, and learns on the way which register here stands for which
  one there. It then expects the next instruction there, translated. The places
  on the stack are translated as well: in another function they lie a few bytes
  higher or lower, all by the same distance.
* **The part a register plays.** Which register comes next is easier to say as
  "the one used last" or "the one used before that" than by its number. The model
  remembers which it was when the same was done the last time.
* **Where branches end.** A branch holds the distance to the place that it leads
  to, and at the branch there is little that says how far that is. At the place
  itself there is much: the code before it has just returned or jumped, or has
  done what it does wherever such a piece of code ends. So a branch that leads
  forward says only that it does. Before each instruction after it, the model
  asks whether a branch ends there, and which one if several are open. Nearly
  always the answer is a plain no, which costs next to nothing. The decoder fills
  the distance in when the place is reached.
* **What a branch knows.** After a return or a jump, the code goes on from the
  branch that leads there. What the registers held at that branch is what they
  hold now, and not what the code above left in them.
* **The next string.** Compilers lay out strings in the order in which the code
  names them. So the string that the code names next for the first time is often
  the one after the last such string.
* **Where functions start.** Most programs hold a table of their functions, for
  debuggers or for exceptions. Almost everything that code calls is in it. A call
  is therefore coded as the number of a function among a few thousand, and not as
  a place among millions of bytes, and the model knows where each function
  begins and ends. It knows their lengths as well: a long function saves more
  registers at its start than a short one.
* **Where the code goes on after an exception.** When a function called from C++
  code throws an exception, the code goes on at a *landing pad*, which frees what
  the function holds. No branch leads there, but the program has a table for it:
  which calls may throw, and where the pad of each is. So the model knows where
  these calls begin and end and where the next pad comes, and at a pad it takes
  the registers to hold what they held at the call. In 64-bit Windows programs
  built by Visual C++ the table has another form. It names the places where what
  is to be freed changes, most of them right before a call.
* **How a function ends.** The end undoes the start, in reverse order:

  ```
  push rbp          ; undone last,  by  pop rbp
  push r14          ;                   pop r14
  push rbx          ;                   pop rbx
  sub  rsp, 32      ; undone first, by  add rsp, 32
  ...
  add  rsp, 32      ; from here on every instruction is known, up to the return
  pop  rbx
  pop  r14
  pop  rbp
  ret
  ```

  The model keeps what would undo each step of the start, and expects it. What
  remains to be told is where the end begins.
* **Even steps and gaps** (x86 only). A row of fields is written at even
  distances; and the gap between two functions is filled up to a round address.

For the strings and the tables, the rest of the program is unpacked before its
code.

## What programs for Alpha processors say of their code

The programs of Tru64 UNIX have tables of their own kind, and these say more
than most:

* **What every function does with the stack.** So that an exception can leave a
  function, the program has a record of 8 bytes for it: how much room it makes on
  the stack and with which of its instructions, where it saves the return
  address, which other registers it saves behind that, and with which instruction
  this is done. With that the start of a function is all but known, as the
  record leaves open only what the compiler moved in between; and so is its end,
  which loads the same registers again in the same order. FLZ expects these
  steps one after the other.
* **Where a call leads.** Calls go through a register, which was loaded from a
  table of addresses. The instruction also holds a hint, 14 bits that tell the
  processor early where the call will probably lead. The linker made these from
  the address in the table, so FLZ makes them again. Where the linker could not
  know, as for a pointer to a function, it took the next multiple of 16 bytes,
  and that is as easy to foresee.
* **What a load is for.** The same table holds the addresses of data. FLZ codes
  a load through it by the name of the symbol, which is the same in every library.

## The tables that a linker made

Beside its code, a library of Tru64 UNIX is mostly tables: names, symbols,
addresses, relocations, descriptions of classes. The linker and the compiler
made them from each other, by rules. Whoever knows the rules can make most of them
again, and has to store only what the rules leave open:

* **The order of the relocations** looks like noise. But the linker first wrote
  them down in the order of the object files, and then sorted them by symbol,
  with the quicksort of Version 7 Unix from 1979. This sort does not keep the
  order of equal entries. It leaves them in an order that looks random and is
  not: from the same list it always makes the same table. So FLZ makes the list
  and sorts it with the same sort. To find that list when packing is a
  puzzle, which FLZ solves by trying.
* **Which words are relocated** is seen from the words: those that hold an
  address.
* **Tables of virtual functions** repeat the table of the base class, but with
  functions of the new class where it has its own. The names say which: for
  `Draw` of the class `Shape` stands `Draw` of the class `Circle`.
* **The value of a symbol** is mostly the start of the next function or the next
  address in its section. A symbol of another library has the address that this
  library, unpacked before, gives it.
* **The table of functions** says where each function starts, which is where the one
  before it ends.

What this saves on the 134 programs in Mozilla's tar file, in bytes:

| Table | Unpacked | As bytes | From the rules |
|---|---:|---:|---:|
| names of the symbols | 3,915,136 | 273,747 | 218,834 |
| functions, and what they do with the stack | 1,275,136 | 118,962 | 86,946 |
| symbols and addresses | 2,992,624 | 156,161 | 24,535 |
| data: classes, pointers, numbers | 4,059,744 | 495,264 | 318,347 |
| relocations | 3,843,728 | 340,393 | 7,859 |
| second table of symbols | 384,392 | 7,678 | 0 |

## Tables of numbers that say the same thing twice

What is left of the data is mostly numbers, and of these the largest part are
tables that turn the characters of one set into those of another, say from a
Japanese or Korean set to Unicode. They look like noise, but they are related:

* **There and back.** Where a program can turn *a* into *b*, it mostly has a second
  table that turns *b* into *a*. The first says that place 1,000 holds the number
  21,335; so in the second, place 21,335 holds 1,000. FLZ finds such a pair by
  itself, and foresees the second table from the first.
* **Two tables with the same order.** Two sets of characters often list the same
  characters in nearly the same order. What stands next to each other in one table
  stands next to each other in the other.
* **Lists of ranges.** To save room, a table leaves out what it has nothing for, and
  a list says which characters it does have: from here to there, then from here
  to there. Each range says where the next one begins in the table, and the
  other table of the pair says which characters to expect.
* **Every number once.** In such a table no number comes twice. The more of them
  are gone, the fewer are left for the next place.

The rest are records, and each stretch of the data has records of its own length:
here pairs of numbers, there rows of 28 bytes. FLZ finds out where one stretch ends
and the next begins. And it codes the highest byte of a number first, although Intel,
Arm and Alpha processors store the lowest first: from the high part the
low part is easier to foresee, not the other way round.

None of this is about Alpha programs alone. The same tables are in the C library,
in Python and in browsers, and data of other kinds, such as fonts, gains from the
stretches alone. FLZ looks for both in all data that is packed with `-x -m4`,
`-smax` or a high enough `-sN`.

## The other way round: function addresses in the data

What is known of the code also helps with the data. A C++ class has a table of
its virtual functions, a tool a table of its commands, a library a list of the
functions it gives to others. To a compressor of bytes each entry is a number
like any other. But where the functions start is known, so FLZ takes these
addresses out of the data and codes the number of the function instead.

Which function comes next is mostly foreseeable. The table of a derived class
repeats that of its base, but for a few functions of its own. New functions
come in the order in which the code has them. And a symbol states the size of
its function beside the address: often only one function has that size.

## What the names foretell

A library names the functions that it gives to others, and carries a table in
which the system finds a name quickly: hashes in Linux and Android libraries, a
tree of the letters that names share in Mac libraries. A compressor of bytes sees
noise in the hashes, and in the tree numbers that lead from place to place. But
the linker made all of it from the names and the addresses beside them, so FLZ
makes it again and stores one byte that tells how. It does this only where the
result is the same byte for byte: linkers put the nodes of a tree in different
orders, and FLZ knows four. Of all programs and libraries on one Mac, 15,325
trees, 88% of the bytes follow so.

Another 11% stay, but for what leads from node to node. A library that lost its
table of symbols has its names in the tree and nowhere else, and some programs
carry a small new tree over the start of an old one. In both, every node stands
behind its children, so where the children are is known without being told.

Where each name begins is stated by every symbol. Mostly that is right behind
the name before, so FLZ writes how far it is from there, and that is 0. Where
the symbols are sorted by their hashes and not by their names, it knows from the
hashes which few names can come next, and writes which one of them it is.

## One decision for a whole value

A model that mixes decides bit by bit, and for each bit looks up all its
contexts. That is where the time of unpacking goes. But about half of all fields
have an expected value that is right more than 99 times in 100, and to confirm
each of its bits is a waste. So the model asks first: does the field have this
value? With a yes, it is done. With a no, which is rare, it goes bit by bit and
knows one value that it is not.

That takes up to a third off the time of unpacking the code, and about 14% off
that of 41 whole programs and libraries, whose data takes time as well. It also
makes the code a little smaller, as this one question has contexts of its own.

## What each part saves

Ten programs that come with macOS (airportd, dasd, dig, kmutil, mDNSResponder,
secd, slapd, spindump, sqlite3, vim), each cut into its Arm and its x86 half,
packed one by one with `-x -m4`. The sizes are of the whole packed programs,
their data included.

The Arm halves, 22.9 MB, take 6,753,176 bytes with `xz -9e`, 4,985,899 with FLZ
without a model of instructions, and 4,546,201 with one that has none of the
parts below: it takes instructions apart and predicts each field from the
instructions before. With all parts they take 3,466,946, and 3,364,271 with the
wide model of `-smax`.

The parts were measured in three ways: added alone to that model, taken out of
the whole one, and added one after another. The starting weights were learned
again for every row. The last seven rows came later. The first of them has the
ends of functions, their lengths, the places of the stack translated, the
second search without any numbers, the distance to the nearest place that a
branch leads to, pointers beside strings, and landing pads. The rows above were
measured without these.

| part | alone | taken out | added in this order | size then |
|---|---|---|---|---|
| none | | | | 4,546,201 |
| calls and pages as places, not distances | −501,162 | +37,998 | −501,162 | 4,045,039 |
| what followed the last places like this one | −28,603 | +6,191 | −28,575 | 4,016,464 |
| other expected values: near branches, calls after calls, low halves | −40,055 | +26,120 | −40,016 | 3,976,448 |
| origins of values | −44,402 | +44,230 | −37,887 | 3,938,561 |
| the same with other registers | −91,655 | +45,731 | −60,893 | 3,877,668 |
| the parts registers play | −35,984 | +21,452 | −21,584 | 3,856,084 |
| what a branch knows | −3,608 | +23,332 | −5,618 | 3,850,466 |
| the next string | −22,163 | +19,386 | −19,220 | 3,831,246 |
| where functions start | −546,440 | +99,442 | −99,114 | 3,732,132 |
| starting weights | −23,279 | +25,485 | −25,485 | 3,706,647 |
| ends of functions, landing pads and more | | | −72,243 | 3,634,404 |
| function addresses in the data as numbers | | | −32,129 | 3,602,275 |
| one decision for a whole value | | | −12,526 | 3,589,749 |
| the same for tables in the data (kind 29) | | | −12,475 | 3,577,274 |
| branches told where they end | | | −77,629 | 3,499,645 |
| tables of names left out | | | −18,782 | 3,480,863 |
| trees of more linkers, and what is left of old ones | | | −13,917 | **3,466,946** |
| sum without the last seven | −1,337,351 | +349,367 | −839,554 | |

**They add up only in part.** Without the last seven rows: alone, the parts would save
1,337,351 bytes, and together they save 839,554, 63% of that. Most of the
difference is one pair: the number of a function does the work of its place, so
the two together save little more than either. The repeats with other registers
find most of what the plain repeats find, and which part a register plays is
often known from them as well. The origins, the strings and the starting
weights know things that nothing else does, and save about the same with the
others as without. What is known where branches lead is worth more with the
others than alone.

The x86 halves, 23.2 MB:

| | x86 |
|---|---|
| without a model of instructions | 5,486,684 |
| the model without origins and expected values | 4,346,284 |
| with the origins alone | 4,330,554 |
| with the expected values alone | 4,280,641 |
| with both | 4,265,021 |
| with everything that foresees code | 3,950,126 |
| and function addresses in the data as numbers | 3,907,261 |
| and one decision for a whole value | 3,899,203 |
| and the same for tables in the data | 3,884,278 |
| and branches told where they end | 3,796,344 |
| and tables of names left out | 3,778,223 |
| **and trees of more linkers, as FLZ codes them** | **3,765,353** |
| the same with the wide model of `-smax` | 3,661,685 |

What each part is worth beside all others was measured on the code alone of 20
x86 programs and libraries for Mac, Linux and Windows, 32.0 MB of it, 5,334,271 bytes
packed. The weights were not learned again here, so these numbers are a little
too high:

| taken out | the code grows by |
|---|---|
| the same with other registers | 2.5% |
| where functions start, and calls as their numbers | 2.4% |
| the nearest place that a branch leads to | 1.6% |
| the second search, without any numbers | 0.8% |
| the parts registers play | 0.7% |
| what was known where a branch leads | 0.5% |
| how a function ends | 0.4% |
| the next string | 0.4% |
| places of the stack translated | 0.3% |
| even steps | 0.2% |
| gaps between functions | 0.1% |
| the length of the function | 0.1% |

Landing pads came after that. Few of the programs above use C++ exceptions
much. These libraries and this program do; whole files with `-x -m4`:

| | without | with landing pads | |
|---|---|---|---|
| ONNX Runtime for Arm, 18.2 MB | 2,095,171 | 2,076,151 | −0.91% |
| ONNX Runtime for x86-64, 21.9 MB | 2,332,401 | 2,305,374 | −1.16% |
| CMake for Windows, 9.0 MB | 1,457,304 | 1,450,261 | −0.48% |
| the C++ library of GCC for x86-64, 2.6 MB | 426,032 | 424,964 | −0.25% |

Function addresses in the data came after those. The Mac programs have few,
libraries more:

| | bytes instead | numbers of functions | |
|---|---|---|---|
| ONNX Runtime for Arm, 18.2 MB | 2,076,151 | 2,025,099 | −2.46% |
| ONNX Runtime for x86-64, 21.9 MB | 2,305,374 | 2,264,113 | −1.79% |
| ONNX Runtime for x86, 21.5 MB | 2,549,780 | 2,524,573 | −0.99% |
| the C++ library of GCC for x86-64, 2.6 MB | 424,964 | 420,157 | −1.13% |

Branches told where they end came next. Whole files again:

| | as distances | where they end | |
|---|---|---|---|
| ONNX Runtime for Arm, 18.2 MB | 2,017,435 | 1,949,706 | −3.36% |
| ONNX Runtime for x86-64, 21.9 MB | 2,249,318 | 2,139,484 | −4.88% |
| ONNX Runtime for x86, 21.5 MB | 2,512,910 | 2,406,767 | −4.22% |
| CMake for Windows, 9.0 MB | 1,440,561 | 1,390,953 | −3.44% |
| the C++ library of GCC for x86-64, 2.6 MB | 418,144 | 410,695 | −1.78% |
| LLVM for x86-64, 144 MB | 14,884,032 | 14,429,318 | −3.06% |

In the code of 14 Arm programs the distances of branches take 56,412 bytes
instead of 333,234. The questions asked instead take 159,074: 18,237 for whether
a branch leads forward, 80,802 for whether one ends here and 60,035 for which
one. The operations take 27,704 more, as the model no longer knows before a
place that a branch leads there.

Tables of names came last. Libraries have many names; a library that exports a
single function, as ONNX Runtime does, gains nothing. Of 142 programs of macOS,
half Arm and half x86, 72.1 MB, `-x -m4` makes 8,559,994 bytes instead of
8,718,245, 1.82% less, of single ones up to 12% less.

| | names and their tables | tables left out | |
|---|---|---|---|
| ONNX Runtime for Java, Arm, 0.1 MB | 14,306 | 12,077 | −15.58% |
| Qt Core for x86-64 Macs, 3.0 MB | 229,866 | 201,917 | −12.16% |
| RenderScript support, Arm, 1.2 MB | 176,199 | 156,786 | −11.02% |
| the C++ library of GCC for x86-64, 2.6 MB | 410,695 | 368,586 | −10.25% |
| the C library of Android, Arm, 1.1 MB | 201,032 | 191,209 | −4.89% |
| the GNU C library for x86-64, 2.1 MB | 445,480 | 425,736 | −4.43% |
| OpenSSL for x86-64, 5.3 MB | 919,242 | 880,719 | −4.19% |
| LLVM for x86-64, 144 MB | 14,429,318 | 14,014,416 | −2.88% |

The trees of more linkers came after that: of LLVM's, of Apple's older one where
several names share an address, those with variables of a thread or with names of
other libraries, and those that stay with their places told by the order. Eighty
programs and libraries whose trees did not follow before, 60 KB to 1.5 MB, take
2.20% less with it:

| | before | now | |
|---|---|---|---|
| Swift's library for vectors | 37,645 | 29,236 | −22.34% |
| the C++ library of LLVM | 158,105 | 141,712 | −10.37% |
| Swift's library for networks | 51,318 | 46,960 | −8.49% |
| SentencePiece | 138,744 | 129,284 | −6.82% |
| dig, Arm | 322,104 | 317,116 | −1.55% |
| slapd, Arm | 530,077 | 522,746 | −1.38% |

On 11,919 programs and libraries of macOS, Linux, Android and Windows, 36.6 GB,
49 of 54 hash tables of the newer kind (`.gnu.hash`) and 20 of 23 of the older
one (`.hash`) followed from the names. Of the 15,325 trees, 593 MB, 0.3% of the
bytes are left as they are. The names of the import tables of Windows programs
would give 0.05% to 0.3% and were left as they are.

The names themselves are 2% to 19% of the packed library. Decorated C++ names
state the length of each of their parts; written without the lengths, the names
of five libraries packed between 3% smaller and 8% larger, so they stay as they
are.

The model as a whole makes the ten Mac programs 30% (Arm) and 31% (x86)
smaller. The starting weights alone save 0.7% and 0.5% here, and more on small
programs: 1% to 4% on Arm programs of 0.1 to 1.5 MB.

**Tried and left out**, as it saved 0.03% or less: what was called last on the
object that a call is given, to foresee C++ destructors at the end of a scope,
in reverse order of their constructors; the kinds of all arguments of a call,
with a look at the string among them, to foresee which function it is; sections
of `float` and `double` constants; whether a landing pad catches something or
only frees. Which function is called takes 1.5% to 6% of the packed code of x86
once functions have numbers, and the arguments say little about it that the
calls before do not. Copies of one C++ template often have the same length; a
search that starts each function at the last one just as long saved 0.07%, as
the search for the same code with other registers finds the copies after a few
instructions.

Locks, atomic operations, autorelease pools, reference counts and one-time
initialisation follow fixed patterns, and the model knows them already: a call
that takes a lock costs about 2 bits where a program takes many, and all calls
of these kinds together take less than 1% of the packed code.

Virtual calls know their tables as well: loading the table, the entry and the
call together take 0.3% of the packed code of ONNX Runtime for x86-64, 0.6% of
the C++ library of GCC and 2.2% of Qt Core.

The type of the value in each register (a pointer, a place on the stack, a
number of 1, 4 or 8 bytes, `float`, `double`) made the code larger: the
instructions say it already, and the origin says more.

**Threads.** The code for each processor is unpacked by a thread of its own. The
code for one processor is one sequence, in which everything helps to foresee what
comes later. Cut into two parts for two threads, the code of three programs, for
Arm and for x86, takes 3% to 6% more; into four parts, 7% to 15% more.

The last step carries most of what an origin has to say. This was measured before
the later parts of both models:

| origin | Arm | x86 |
|---|---|---|
| none: the register's number alone | 3,750,877 | 4,280,641 |
| the last step alone | 3,708,196 | 4,268,848 |
| two steps | **3,706,647** | 4,264,419 |
| the whole chain and the last step | 3,706,763 | **4,265,021** |
| as FLZ does (in bold), not followed through the stack | 3,707,885 | 4,269,117 |
| as FLZ does, not followed through copies | 3,717,476 | |

On x86 the chain helps by 0.1%, and only when values are followed through the
stack; two steps do as well as all of it. On Arm the chain and the stack make
less than 0.05% of difference, too little to tell from chance; following copies
is worth 0.3%. Nothing here shows a gain from looking further back than two
steps.

## What is new and what is not

Known before:

* taking instructions apart into fields and streams: the split streams of
  Fabian Giesen's [kkrunchy](https://github.com/farbrausch/fr_public), and code
  compressors before it;
* predicting a field from the instructions before with statistical models:
  [Fraser, 1999](https://cwf.github.io/pro/Fraser.%20Automatic%20inference%20of%20models%20for%20statistical%20code%20compression.pdf),
  and the program model of [paq8px](https://github.com/hxim/paq8px);
* using the instruction that last wrote a register to compress code:
  [Lin, Shann and Chung, 2004](https://doi.org/10.1016/S0164-1212(03)00214-0),
  who leave out registers that repeat;
* following the chain of instructions behind a register to predict something:
  [Chen, Dropsho and Albonesi, 2003](https://patents.google.com/patent/US7571302),
  for the branches of a running processor.

Not found in the papers, patents and open sources we searched in December 2026:

* a compressor that uses the origin of a register's value, the instruction that
  made it and the chain behind it, as a context for the offsets, constants and
  call targets that go with the register;
* the same carried through the places of the stack.

That is a statement about a search, not a proof. If you know of earlier work,
please open an issue. The parts under "What else foresees code" were not looked
for, and we do not claim that they are new.
