# Register origin prediction: machine code coded by where its values come from

This page describes how FLZ codes the machine code of programs, and the part
of it that we have not found described for a compressor before: predicting
the numbers in an instruction from the *origin* of the value in its register.
The exact format is in [DESIGN.md](../DESIGN.md) (kind 28); the code is in
[src/instruction_coding.hpp](../src/instruction_coding.hpp) for 64-bit Arm and
Alpha and in [src/x86_coding.hpp](../src/x86_coding.hpp) for 32-bit and 64-bit
x86.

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
  read, one step back for Arm, and for x86 and Alpha as far back as it goes. The
  chains start anew after the return at the end of a function. A call ends
  those of the general registers that it may change; the register with its
  result starts from the function called.

Both are contexts for the numbers that go with the register: the offset of a
load or a store, a constant that is added. The function that a call goes to is
foreseen from the origins of its first arguments, and which registers come next
from the chain of the register written last. The decoder keeps the same books on the
instructions it has decoded, so it knows every origin too, and nothing about
them is stored.

On x86 and Arm the origin also follows a value through memory: one that is stored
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
  differences; the nearest place that a branch leads to; what was called after
  the same calls; on Arm, the low half of an address whose page is in the
  register. The model learns for every class how often it comes true.

A call is coded as the place it leads to and not as a distance, so all calls of
one function are the same number.

**What to trust is known from the start**, for Arm and x86. A mixer begins with
equal weights and has to find out which contexts are worth listening to, which
costs the most where there is little code to learn from. That knowledge differs
little from program to program, so FLZ carries the weights that the model had
learned after coding other programs, all free software compiled for this. They
hold no piece of those programs: only how far to trust each context, in each
field. The same weights serve 32-bit and 64-bit x86 code.

## What each part saves

Ten programs that come with macOS (airportd, dasd, dig, kmutil, mDNSResponder,
secd, slapd, spindump, sqlite3, vim), each cut into its Arm and its x86 half,
packed one by one with `-x -m4`. The sizes are of the whole packed programs,
their data included; a part is measured by taking it out and packing again.

| | Arm (22.9 MB) | x86 (23.2 MB) |
|---|---|---|
| without a model of instructions | 4,988,552 | 5,489,169 |
| the model without origins and expected values | 4,026,851 | 4,348,777 |
| with the origins alone | 3,977,542 | 4,333,047 |
| with the expected values alone | 3,956,994 | 4,283,134 |
| **with both, as FLZ codes them** | **3,917,820** | **4,267,514** |
| with both, starting from equal weights | 3,941,185 | 4,289,406 |

The model as a whole makes these programs 21% (Arm) and 22% (x86) smaller. Most
of that comes from taking instructions apart and predicting each field from the
instructions before. The expected values save another 1.5% of what is left, and
the origins 1.0% (Arm) and 0.4% (x86). The starting weights were learned again
for every row. They save 0.6% and 0.5% here, and more on small programs: 1% to
3% on Arm programs of 0.1 to 0.8 MB.

The last step carries most of what an origin has to say:

| origin | Arm | x86 |
|---|---|---|
| none: the register's number alone | 3,956,994 | 4,283,134 |
| the last step alone | 3,919,300 | 4,271,341 |
| two steps | **3,917,820** | 4,266,912 |
| the whole chain and the last step | 3,918,077 | **4,267,514** |
| as FLZ does (in bold), not followed through the stack | 3,918,489 | 4,271,610 |
| as FLZ does, not followed through copies | 3,925,153 | |

On x86 the chain helps by 0.1%, and only when values are followed through the
stack; two steps do as well as all of it. On Arm the chain and the stack make
less than 0.05% of difference, too little to tell from chance; following copies
is worth 0.2%. Nothing here shows a gain from looking further back than two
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
please open an issue.
