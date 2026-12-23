# FPU

In development. The library has no FPU yet: line F opcodes take the line F exception. This file describes the parts that
exist as internal code, and the decisions behind them.

The model is the MC68881/MC68882. The sources are the MC68881/MC68882 User's Manual, first edition, 1987 (UM), and the
M68000 Family Programmer's Reference Manual (PRM).

## Arithmetic

`src/fpu_arith.h` and `src/fpu_arith.cpp` compute in extended precision with integers only: no host floating point, no
heap, no libc. They are not in `yac68k.cmake` or `yac68k.mk`. Every platform gives the same results.

- Conversion of byte, word, long, single, double and extended, with rounding (four modes, three precisions)
- Add, subtract, multiply, compare
- Divide, square root, FREM and FMOD with the quotient byte

What differs from x87 and from most IEEE 754 libraries:

- Exponent 0 of extended precision has the same bias (16383) as the other exponents. The smallest normalized number is
  2^-16383, and denormalized numbers go down to 2^-16446.
- UNFL is set for every result that is too small for a normalized number, also for an exact one. The check comes before
  rounding. The accrued bit needs INEX2 as well.
- INEX2 means that rounding lost something. An overflow alone does not set it.
- Single and double rounding precision limit the exponent range too, not only the mantissa.
- When both operands are NANs, the result is the one in the destination.

## Where the manuals contradict each other or say nothing

These choices hold until results from real hardware show otherwise. Each has its own test in `testChoices()` in
`tests/fpu_arith_test.cpp`.

| Subject | The manuals | Chosen |
| --- | --- | --- |
| Smallest extended precision numbers | PRM Table 1-6 and UM Table 3-3 print different approximate values | the formula of the same tables: 2^-16383 normalized, 2^-16446 denormalized |
| Rounding precision 11 | undefined | extended |
| Integer bit of a NAN loaded from single or double precision | not stated | 1 |
| Sign of the NAN that an operand error creates | not stated | positive |
| INEX2 when an integer is too large for the destination | not stated | set if a fraction was lost |
| N after FCMP of two equal negative numbers | the table (UM 4-30) sets N for -0 and -infinity, and leaves the other numbers open | set |
| N after FCMP with a NAN | not stated | the sign of the NAN that an arithmetic instruction would return |
| INEX2 after FREM | UM 4-85 says cleared; the note on 4-84 says that an inexact result is possible | set if rounding to single or double precision lost something |
| OVFL after FREM and FMOD | UM 4-60 and 4-84 say cleared, and the note for FMOD says that an overflow is possible | set if the result exceeds the selected precision |
| Quotient byte when FREM or FMOD has an operand error or a NAN | not stated | not changed |

## Tests

`fpu_arith_test` and `fpu_oracle_test`, see [testing.md](testing.md).
