# FPU

The library has the MC68881 and MC68882 as a peripheral of a 68000 or 68010 and as the coprocessor of a 68020 or 68030
(`yac68k/mc68881.h`), and
[the FPU of the MC68040](#the-fpu-of-the-mc68040) for `Model::M68040` (`yac68k/m68040_fpu.h`). This file describes both
and the decisions behind them.

The model is the MC68881/MC68882. The sources are the MC68881/MC68882 User's Manual, first edition, 1987 (UM), and the
M68000 Family Programmer's Reference Manual (PRM).

## Arithmetic

`src/fpu_arith.h`, `src/fpu_arith.cpp`, `src/fpu_decimal.cpp` and `src/fpu_functions.cpp` compute in extended precision
with integers only: no host floating point, no heap, no libc. Every platform gives the same results.

- Conversion of byte, word, long, single, double and extended, with rounding (four modes, three precisions)
- Add, subtract, multiply, compare
- Divide, square root, FREM and FMOD with the quotient byte
- FABS, FNEG, FINT, FINTRZ, FGETEXP, FGETMAN, FSCALE, FSGLMUL, FSGLDIV
- FTST, the condition codes, the 32 conditions with BSUN, and FMOVECR
- Conversion from and to packed decimal, with the k-factor
- FETOX, FETOXM1, FTWOTOX, FTENTOX, FSINH, FCOSH, FTANH, FLOGN, FLOGNP1, FLOG2, FLOG10, FATANH, FATAN, FASIN, FACOS,
  FSIN, FCOS, FTAN, FSINCOS (`src/fpu_functions.cpp`)

What differs from x87 and from most IEEE 754 libraries:

- Exponent 0 of extended precision has the same bias (16383) as the other exponents. The smallest normalized number is
  2^-16383, and denormalized numbers go down to 2^-16446.
- UNFL is set for every result that is too small for a normalized number, also for an exact one. The check comes before
  rounding. The accrued bit needs INEX2 as well.
- INEX2 means that rounding lost something. An overflow alone does not set it, but it causes the inexact exception if
  that is enabled and the overflow exception is not (UM 6-17).
- Single and double rounding precision limit the exponent range too, not only the mantissa.
- When both operands are NANs, the result is the one in the destination.

Deliberate differences from the chip, where the results here are more accurate:

- FSIN, FCOS, FTAN and FSINCOS are accurate for every operand. The chip loses accuracy with large angles, and all of it
  above about 10^20 (UM 4-32).
- The other transcendental functions differ from the chip in the last bits, see
  [Transcendental functions](#transcendental-functions).
- Packed decimal can differ in the last digit, see the next paragraph.

Packed decimal is correctly rounded in both directions, in every rounding mode and over the whole range. The manual
promises less: 0.97 units in the last digit to nearest and 1.47 in the other modes, and only in the range of double
precision (UM 4-7). The last digit can therefore differ from that of a real chip. The conversions multiply by a power of
five of 192 bits; `tests/fpu_decimal_proof.py` prints the table of powers and proves that this is enough.

Stack use on a Cortex-M3, measured by `tests/baremetal` with generated operands: up to 600 bytes for the arithmetic and
1150 bytes for the transcendental functions, depending on the compiler (GCC and Clang with `-O2`, GCC with `-Os`). This
is a measurement, not a proven limit. The test fails above 2048 bytes.

A program that does not use the FPU does not pay for it: the FPU is a library of its own, and no code or table of
the FPU gets into the program. CI checks this with the map file (`make -C tests/baremetal check-without-fpu`).

## The FPU of the MC68040

`yac68k/detail/fpu_040.h` (internal) has the FPU on the chip of the MC68040, with the same registers and the same
arithmetic. It executes only FMOVE, FABS, FNEG, FADD, FSUB, FMUL, FDIV, FSQRT, FSGLMUL, FSGLDIV, FCMP and
FTST, and the forms that round to single or double precision (FSADD, FDADD and so on). For the other instructions of
the MC68881, for denormalized and packed operands, and for every overflow and underflow it causes an exception. It
keeps the operands or the exact result for the software that finishes the instruction (M68040 User's Manual, section 9).
`saveFrame()` and `restoreFrame()` have the NULL, IDLE, UNIMP and BUSY frames of FSAVE and FRESTORE
(`src/fpu_040_frame.cpp`).

Choices where that manual ("UM40") is open. They hold until results from real hardware show otherwise. Those that
concern the CPU are [below](#in-the-cpu).

| Case | Manual | Here |
|---|---|---|
| FSGLMUL, FSGLDIV | in the hardware by UM40 9-36, Table 9-10 and PRM Table 5-1; software in UM40 Table 9-11 and PRM A-4 | in the hardware |
| Unassigned operation codes | the MC68881 treats those below $40 as redundant; UM40 9-20 says line F for what is no instruction | line F |
| Denormalized operand together with a signaling NAN | not stated | vector 55 |
| Extended operand with a mantissa of 0 and an exponent other than 0 | not stated | unnormalized, so vector 55 |
| When vector 55 comes for a result in an FP register | "pre-instruction", but also "identical" to an unimplemented instruction, which comes at once (UM40 9-23) | before the next FP instruction |
| Which instructions report a pending exception | "any other floating-point instruction" (UM40 9-39) | all except FSAVE and FRESTORE, so also FMOVEM and moves of control registers |
| Exception of a result in an FP register that the next instruction stores | can come after the store, with frame $3 (UM40 9-32) | always before the next instruction, with frame $0 |
| FPSR when an instruction traps | not stated when EXC is cleared | every operation clears EXC at its start, also one that traps with vector 11 or 55 |
| Condition codes when an instruction traps | "set at the end of all arithmetic instructions" (UM40 9-4); nothing on a trap | SNAN, OPERR, DZ and inexact: from the result without the trap, also if it is not stored. OVFL and UNFL: unchanged, because the software for these exceptions makes the result (UM40 9-31 ff.). Vectors 11 and 55: unchanged, nothing was calculated |
| FMOVE to memory with OVFL or UNFL | "an undefined result is stored" (UM40 9-31 ff.) | the result of the MC68881 |
| FMOVE to a byte, word or long word with SNAN or OPERR | not stated; "undefined" in Table C-2 of the M68060 User's Manual | the destination stays unchanged. The handler has to store the result in either case |
| FMOVE of the largest negative integer, or of a number that rounds to it | traps with vector 52 (UM40 9-30), without a word on FPSR; the accrued byte combines the exception bits of each instruction (UM40 9-6) | OPERR and the accrued IOP are set. The handler can take OPERR back, but not IOP: nothing in the frames tells whether it was set before. So a program can find IOP set where an MC68881 leaves it clear. A test on a chip would settle it |
| FSAVE: E1 after an unimplemented instruction | always 1 (UM40 Table 9-16); set for a packed source (9-42) | set for a packed source only |
| FSAVE: E3 | FADD, FSUB, FMUL, FDIV and FSQRT (UM40 9-42) | also their FS and FD forms, FSGLMUL and FSGLDIV |
| FSAVE: rounded integer after OPERR of FMOVE to memory | in WBTEMP (UM40 Table 9-16), which the UNIMP frame does not have | not in the frame |
| FSAVE: signaling NAN | stored "with its SNAN bit set" (UM40 9-28), which can mean either value | stored as it was |
| FSAVE: CU_SAVEPC and FPIARCU | addresses in the pipeline | 0, and the value of FPIAR |
| FSAVE: tag of a packed source, reserved fields | undefined | 0 |
| FRESTORE: vector of an exception in the frame | not stated | by the same rule as when it was detected, with FPSR and FPCR at that time, so a change of tasks makes no difference |
| FRESTORE of a frame with T set, then an FP instruction before RTE | not stated | reported before that instruction, with frame $0 |

A program gives a `Cpu` this FPU as an `M68040Fpu` ([README](../README.md#mc68040)). The core calls it through
pointers that its constructor sets, so a 68040 build of the core does not need the library `yac68k::fpu_040` to link.
The MC68LC040 and MC68EC040 have no FPU: their FP instructions are left to software
([README](../README.md#mc68040)).

A program that uses only this FPU does not link the transcendental functions, packed decimal or the constants of
FMOVECR.

### In the CPU

`M68040Fpu::getRegisters()` and `setRegisters()` reach the registers as `m68k::M68040FpuRegisters`; `setRegisters()`
returns false and changes nothing for a bit that does not exist. `Cpu::reset()` and a change to the 68040 reset the FPU.
"UM40" is the M68040 User's Manual. The order of an instruction (`src/m68040_fp.inc`):

1. A command word or an addressing mode that does not exist is a line F exception with frame $0, before anything else.
   (A reserved format of an indexed mode's extension word is an illegal instruction, as elsewhere.)
2. An exception of an earlier instruction comes next, with frame $0 and the address of this instruction. FSAVE and
   FRESTORE do not report it.
3. Extension words and operands are read. After a bus error in them, or in a write of the operand, An, the registers
   and the state for FSAVE are as before the instruction, which runs again after RTE. FMOVEM reads all of memory before
   it changes a register. The fetch of the words after the instruction comes last, when it is complete, as for the
   integer instructions.
4. BSUN is taken before the conditional instruction does anything, also before FScc reads a pointer of its addressing
   mode: frame $0 with the address of this instruction (UM40 9-26).
5. Another exception of the instruction itself has the address of the next one: frame $2 with vector 11 for an
   instruction that the chip leaves to software (UM40 9-21), $3 for FMOVE to memory or a data register (UM40 8-23). No
   trace exception follows.

Where the manual leaves something open:

| Point | Manual | Here |
|---|---|---|
| Addressing mode bits of an instruction without an operand | not stated | ignored |
| Bits 15 to 5 of the word with the condition, bit 5 for FBcc | not stated | ignored |
| Address in the frames $2 and $3 without an operand in memory | "calculated effective address" (UM40 9-21, 8-23) | 0; for an immediate operand that of its first extension word |
| Odd target of an FBcc or FDBcc that does not branch | an address error for "a conditional branch instruction" (UM40 8-8) | an address error for both, for FDBcc after the count |
| Order of the writes of FSAVE | not stated | from the lowest address up |
| RTE from a frame $3 with another post-instruction exception pending | taken at once (UM40 8-23), without the address in its frame | the address in the old frame |
| Bus error in a write | the PC depends on the pipeline (UM40 8-7) | every FP instruction runs again, FScc and FSAVE too; the write is also in the frame $7 |
| T1 T0 = 01 | traces FMOVEM, FSAVE, FRESTORE, FDBcc and FBcc if it branches (UM40 8-10) | a move of two or three control registers counts as FMOVEM, of one it does not; FNOP is not traced |

### Its times

`Fpu040::clocks()` (`src/fpu_040.cpp`) has the times of UM40 10.7.3: the sum of the conversion, execution and
normalization stage of the last instruction, rounded up to a whole clock. For a stage that is busy longer than its
result takes ("2(3)"), the time in parentheses counts only for the last one. The core lets the next FP instruction wait
for the end; the stages of two instructions do not overlap. Choices where the table has no row:

| Case | Here |
|---|---|
| FTST | as FMOVE with extended precision |
| FSGLMUL, FSGLDIV | as FMUL, FDIV |
| An operation on an integer operand | as FMOVE of the integer, then the operation on registers |
| An operand of a type that the chip does not support | as a NAN; a packed decimal one with extended precision |

## The FPU of the MC68060

`yac68k/detail/fpu_060.h` (internal) is the same for the MC68060. It has FINT and FINTRZ in
addition, but no FScc, FDBcc and FTRAPcc, and some addressing modes trap as well. It is the chip alone, without
Motorola's software package. So with an enabled INEX exception, the result of an instruction with an operand in memory
does not get into the FP register (M68060 User's Manual, C-19; 6-34 says that it does), and FMUL takes the UNFL
exception for a normalized result with the exponent 0 (6-31).

`saveFrame()` and `restoreFrame()` have the NULL, IDLE and EXCP frames of FSAVE and FRESTORE. FRESTORE of an EXCP frame
makes the exception in the frame pending, whatever FPSR and FPCR contain.

Choices where that manual is open. They hold until results from real hardware show otherwise.

| Case | Manual | Here |
| --- | --- | --- |
| FSGLDIV, FSGLMUL | unimplemented by Table 6-12 and page D-3; execution times in Table 10-25 | in the hardware |
| Packed operand | vector 55 with frame `$2` (6-21); the time is not clear: "pre-instruction" is said of every result in a register | at once, for both directions. A source in memory is not read, and a destination is not written |
| Denormalized or unnormalized operand, result in an FP register | vector 55 as a "pre-instruction exception" (6-21); Table 8-3 (8-17) has it "before instruction is executed" | before the next FP instruction |
| EXC after vector 11 or 55 | not stated | cleared, as by every instruction that starts |
| An exception is pending and the next instruction has vector 60 | the pending one comes first for an unimplemented instruction (6-20); not stated for vector 60 | the pending one first |
| INEX traps, source and destination are FP registers | the result is written (6-34); not stored "for opclass two", with a source in memory or Dn (C-19) | the result is stored (`storesInexact()` in `src/fpu_060.cpp`) |
| FMOVE to memory or Dn with an arithmetic exception | an undefined result is stored (6-28 and 6-31 for OVFL and UNFL, Table C-2); the default result is not stored (C-18, C-19) | the result of the MC68881 is stored |
| UNFL for a result with the exponent 0 | "a floating-point multiply" (6-31) | also for FSGLMUL; the exponent after rounding counts |
| Operand in the state frame of an exception | the source operand (C-18, C-19), but not correct for some operands in memory; not valid if INEX is the only exception (6-34); not provided for OVFL and UNFL | the correct source operand in extended precision, and 0 for BSUN and a packed source (`frameOperand()`) |
| End of the NULL state | an "implemented" instruction except FSAVE (6-36) | every instruction except FSAVE and those with vector 60. Unimplemented ones change FPIAR, so an operating system has to save the registers |
| Operand in NULL and IDLE frames | not described | 0 |

A program gives a `Cpu` this FPU as an `M68060Fpu`, in the library `yac68k::fpu_060`, which the core calls through
pointers as for the 68040.

### In the CPU of the MC68060

`M68060Fpu::getRegisters()` and `setRegisters()` reach the registers as `m68k::M68060FpuRegisters`; `setRegisters()`
returns false and changes nothing for a bit that does not exist, and leaves a pending exception pending. `Cpu::reset()`
and a change to the 68060 reset the FPU (UM60 8-15). "UM60" is the M68060 User's Manual. The order of an instruction
(`src/m68060_fp.inc`):

1. A command word or an addressing mode that does not exist is a line F exception with frame $0, before anything else.
2. With PCR.DFP = 1 the FPU is disabled (UM60 3-5, 8-9), and the MC68LC060 and MC68EC060 have none (UM60 1-3): vector 11
   with frame $4, the address of the next instruction, the address of the operand at +$08 and that of the FP instruction
   at +$0C. The FPU does not see the instruction: FPIAR and a pending exception stay. The extension words are read, and
   a memory indirect mode reads its pointer; the operand is not read and An does not change.
3. An exception of an earlier instruction, with frame $0 and the address of this instruction (UM60 6-20). FSAVE and
   FRESTORE do not report it; it stays pending until FSAVE, FRESTORE or a reset, also after its handler has been
   entered.
4. An addressing mode that the chip leaves to software (UM60 8-8): vector 60, frame $0 with the address of this
   instruction; nothing else happens, FPIAR stays.
5. Extension words and operands are read, the FPU operates, and the result is written. An changes after the last
   access. After a bus error in the write of FMOVE to memory, in an access of FMOVE or FMOVEM of control or FP
   registers, or in the exception of the instruction itself (step 6 and BSUN; its frame, vector and handler), the FPU is
   as before the instruction, so a NULL state stays NULL (UM60 6-36, 8-17, D-17). FMOVEM reads all of
   memory before it changes a register. BSUN of FBcc is taken before the branch: frame $0 with the address of this
   instruction, which FPIAR gets too.
6. An exception of the instruction itself has the address of the next one. Frame $2 for an instruction that the chip
   leaves to software (vector 11; FScc, FDBcc and FTRAPcc too, UM60 6-20) and for a packed operand (vector 55): the
   operand is not read or written, and An does not change. Frame $3 for FMOVE to memory or a data register (UM60
   8-20); the exceptions of an instruction with an FP register as destination wait for the next FP instruction (frame
   $0, step 3). No trace exception follows.

RTE from a frame $3 while a post-instruction exception is pending takes it at once with the SR and PC of the frame (UM60
8-20). An exception that waits for the next FP instruction goes on waiting: that of an instruction with an FP register
as destination, BSUN and divide by zero (6-19, Table 6-10).

Where the manual leaves something open:

| Point | Manual | Here |
|---|---|---|
| FPU disabled: FSAVE and FRESTORE | "any attempt to execute a floating-point instruction" (3-5); "an MC68881 instruction" (8-9); the MC68LC060 and MC68EC060 take the same exception (A-1, B-1). Against it in user mode: 8-10 gives FSAVE and FRESTORE the privilege violation without a condition, and so do D-13 and D-16 | vector 11, frame $4, in both modes (in user mode a choice) |
| Address field of frame $2 for an immediate operand | "the calculated <ea>" (8-20) | the address of its first extension word (FSIN.S #1); 0 in frame $4, which is "valid only if the floating-point instruction references a memory operand" (8-9) |
| FScc, FDBcc and FTRAPcc with a condition that would set BSUN | not stated; the chip does not have them (6-20) | vector 11, frame $2: the condition is not evaluated, FPSR does not change, BSUN is for the handler. A pending exception comes first |
| FPU disabled: address for -(An) | An - 4 for extended precision (8-9), nothing on packed decimal | as the manual, also for FMOVEM of FP registers; the address of the operand, An - size, for the other sizes (An - 12 for packed decimal), FMOVEM of control registers, FSAVE and FRESTORE; 0 for an immediate operand |
| Frame $2: address and An for (An)+ and -(An) | "the calculated <ea>" (8-20) | the address of the operand, An - 12 for -(An) in extended precision; An does not change |
| Frame $2 of FScc, FDBcc and FTRAPcc | not stated | the address of the operand of FScc in memory, which is not written, 0 otherwise. The extension words are read; Dn of FDBcc does not change |
| Conditions 32 to 63 of FBcc | the PRM defines 0 to 31 | bit 5 is ignored, as on the 68040 |
| Order of disabled FPU, pending exception and vector 60 | not stated | disabled, then pending, then vector 60 |
| Order of the writes of FSAVE | not stated | from the lowest address up |
| RTE from a frame $3 after FRESTORE of an exception | a "post-instruction exception" is taken at once (8-20), but the frame of FSAVE does not have the difference (Figure 6-11, 6-36) | any exception except BSUN and divide by zero is taken at once |
| RTE from a frame $3 with a post-instruction exception pending | nothing more (8-20) | the new frame has the address of the old one. A handler that returns without FSAVE comes back to itself. Not with PCR.DFP = 1: the exception waits until the FPU is enabled |
| Condition codes when an instruction traps | "set at the end of all arithmetic instructions" (6-5); nothing on a trap | as on the MC68040 |
| FPIAR after BSUN | loaded by the instructions "that generate exception traps" (6-7); FBcc generates BSUN in hardware and is "MC68881-compatible" in this (6-24). Not stated: FBcc without BSUN | the address of the FBcc, only if BSUN is taken, as the MC68881 does it (UM 7-10, 7-38). The MC68040 leaves it to software (UM40 9-26) |

## Registers and command words

`yac68k/detail/fpu.h` (internal) has the FPU without a CPU: the registers, and the command words, the second word of an
FPU instruction. `decode()` says what a command needs from the caller: the length of the operand, the allowed addressing
modes, a data register, the instruction address. `execute()` then does the whole operation. Between the two the FPU
keeps no state, so a bus error while the caller reads an operand leaves it unchanged, and the caller can start again.
Only FMOVEM of FP registers goes register by register: those already written stay.

`condition()` evaluates the condition of FBcc, FScc, FDBcc and FTRAPcc. An exception that is enabled in FPCR stays
pending after a result in an FP register, and the next instruction returns its vector; after a store it is returned at
once. FPSR and FPCR decide at the time of the report which vector that is, so software can change it (UM 6-33). Moves
of control registers and FMOVEM do not report a pending exception, and writing FPCR or FPSR does not create one
(UM 4-68). One that is already pending stays.

`exceptionalOperand()` has the value that the chip keeps for the handler (UM 6-8 to 6-13): the source operand, or after
an overflow or underflow the result before it was made to fit. If the destination is an FP register, the exponent is
wrapped as in IEEE 754. The exception frames of the CPU do not exist yet; for FSAVE and FRESTORE see the next section.

## Execution times

`clocks()` of the FPU class (`Fpu`) has the time that an MC68881 needs for the last instruction: conversion of the
operand, calculation and rounding, from the detailed tables of UM 8.5.2. They depend on the format, on the type of the
operands (normalized or not, zero, infinity, NAN), on the precision, and on overflow and underflow. Transfers over the
bus are not included, because they depend on the CPU. The manual calls these times "reasonably accurate" (UM 8-1), not
exact. The peripheral uses them only after `setTiming(true)`, see [below](#timing).

The manual has only a typical value for packed decimal numbers, FMOD and FREM, although the time depends on the
operands. The typical value is used for all of them. For packed decimal it also has the longest times, which are not
used.

**Values that are not in the manual directly.** For an operation on two normalized numbers, Table 8-14 only refers to
footnotes, and the first edition does not have them. The calculation times below are derived instead: the typical
total of Table 8-2 for a source in an FP register, less 11 clocks for the start, 14 for the conversion of the operand
and, except for FCMP, 6 for rounding. If you have an edition with the footnotes, compare them with this table, and
please report any difference. The values are in `kNumbers`, `kFrem` and `kCmp` in
[src/fpu_clocks.cpp](../src/fpu_clocks.cpp).

| Instruction | Total (Table 8-2) | Calculation, derived |
|---|---|---|
| FADD, FSUB | 51 | 20 |
| FCMP, same signs (6 for opposite signs is in Table 8-14) | 33 | 8 |
| FDIV | 103 | 72 |
| FMOD | 70 | 39 |
| FMUL | 71 | 40 |
| FREM | 100 | 69 |
| FSCALE | 41 | 10 |
| FSGLDIV | 69 | 38 |
| FSGLMUL | 59 | 28 |

## As a peripheral of a 68000 or 68010

`yac68k/mc68881.h` has the MC68881 on a 16-bit bus (UM 11.2.1), for a CPU without a coprocessor interface: software
writes a command word, reads the response register, and does what the response asks for (UM section 7). `read16()` and
`write16()` access the register that address bits 4-1 select. The dialogs follow UM 7.5, the responses UM Table 7-7. By
default an instruction is executed at once, so the FPU is never busy, but the responses still come in the order of the
manual. A driver has to poll as the manual describes, because the FPU can also take its time ([below](#timing)).
[examples/mc68881.cpp](../examples/mc68881.cpp) is a small 68000 program with such a driver.

The chip sees only address bits 4-1 on this bus, so every byte access is an access to the whole word:

```cpp
uint8_t read8(uint32_t a) { return (uint8_t)(a & 1 ? fpu.read16(a) : fpu.read16(a) >> 8); }
void write8(uint32_t a, uint8_t v) { fpu.write16(a, (uint16_t)(v * 0x0101)); } // the 68000 puts it on both halves
```

Each read of a byte of the response register moves the dialog on, at $00 as well as at $01. A driver that reads $00 and
then $01 gets the upper byte of one response and the lower byte of the next one. It has to read the word. Byte accesses
are right for the control register, where any write counts, and for operands of one byte. Such an operand is in the
upper half of the word, so it has to be read at $10; with a read at $11 it is lost.

FSAVE and FRESTORE use the save and restore registers and the frames of UM 6.4. The format word tells the size, then the
frame goes through the operand register: from its last long word to the first for FSAVE, and the other way for FRESTORE.

| Frame | Format word | When | Contents |
|---|---|---|---|
| null | $0000 | nothing was executed since the reset | none. FRESTORE resets the FPU |
| idle | $1F18 | between instructions, or before the first response to one | as in UM Figure 6-4: command or condition, exceptional operand, operand register, BIU flags. Handlers may read it and change bit 27 of the BIU flags (UM 5.2, 6-33) |
| busy | $1FB4 | in the middle of a dialog | own layout, only for FRESTORE |

FSAVE ends the instruction and clears a pending exception; FRESTORE brings both back. The FP and control registers are
not in the frames, so a context switch also needs FMOVEM (UM Figure 6-7). A frame comes from memory that any program can
change, so a busy frame is checked like the state for `loadState()`. A frame that is rejected leaves no instruction in
progress; one that is damaged but valid continues with another instruction or operand.

`Mc68881(FpuModel::MC68882)` is the MC68882. These things differ:

- The idle and busy frames ($1F38 and $1FD4) are 32 bytes longer. These bytes follow the first long word after the
  format word. They belong to a unit that is not modelled. The first long word tells whether the
  address of the instruction is still missing (see below), the others are written as zero and ignored.
- A write to the control register does not clear a floating-point exception (vectors 48 to 54). The response register
  keeps it, and every instruction except FSAVE and FRESTORE gets the same response again, also FMOVEM (UM 7-30). The
  handler has to clear it: FSAVE, set bit 27 of the BIU flags, FRESTORE (UM 5.2.2). A driver for the MC68881 that waits
  for the null response after the write would wait forever. An illegal command and a protocol violation end with the
  write.
- If a response asks for the address of the instruction (the PC bit), the driver has to write it before it accesses
  the command, condition, operand or register select register, and must not write it otherwise. Both are protocol
  violations (UM 6-20, 7-7). The MC68881 does not mind.
- The requests for S, D and X operands have no CA bit ($1504 instead of $9504): the driver does not read the response
  register again after the transfer. FMOVE to memory still has the bit if the number is a
  NAN, denormalized or unnormalized, and for S and D also after an overflow or underflow or with INEX2 enabled
  (UM 7-24).

### Timing

After `setTiming(true)`, an instruction takes the time of the section [Execution times](#execution-times). An operand
from the CPU first needs 3 clocks to get to the inside of the FPU, or 5 for D (UM 8-24, for the MC68881); the k-factor
from a data register adds nothing. The class has no clock. Tell it with `addCycles()` how much time has passed, in
clocks of the FPU, before each access to it, for example:

```cpp
void syncFpu() { // the CPU runs at 8 MHz, the FPU at 16 MHz. now(): clocks of the CPU since the start
    fpu.addCycles((uint32_t)(2 * (now() - last)));
    last = now();
}
```

Without these calls the time does not pass, and a program that waits for the FPU never ends. While the FPU is busy:

- After the operand, or after the command if there is none, the response is $0900 until the instruction is complete,
  then $0802. The CPU does not have to wait for that. The first read gets $0900 even if the instruction is complete
  already. It is part of the dialog, except after S, D and X operands on the MC68882. As a response to a command, $0900
  and $8900 can also have the PC bit ($4900, $C900).
- On the MC68881, a command or condition that comes earlier waits, with the response $8900 (come again). That includes
  FMOVEM and the moves of control registers. An exception of the earlier instruction is reported after that time, as
  the response to the command that waits, except to FMOVEM and moves of control registers.
- FMOVE to memory answers $8900 during the conversion, then asks for the transfer.
- FSAVE gets the format word $0100 (come again) until the instruction is complete, or for FMOVE to memory until the
  conversion is.
- An abort (a write to the control register) ends the instruction on the MC68881. The MC68882 only aborts an
  instruction for which the driver still has accesses to make, such as the read of the response after an operand or
  the write of the instruction address. After that the effect is undefined (UM 7-4); here the instruction completes. A
  protocol violation, FRESTORE and a reset end it on both.

Commands that move registers or control registers, and conditions, take no time of their own. The time that is left is
in `Mc68881State`; whether there are execution times is not, so call `setTiming()` before `loadState()`.

The MC68882 has a conversion unit besides its arithmetic unit, so it can begin an instruction while it is busy with
another one (UM 5.1.1.2). What the second instruction does while the first one is in the arithmetic unit:

| Second instruction | |
|---|---|
| FMOVE.S, .D or .X to an FP register or to memory, FMOVE from one FP register to another one | runs to its end in the conversion unit. If the first instruction writes a register that it uses, it waits for that result |
| the same with a NAN, a denormalized or unnormalized number, or, to an FP register, with the precision single or double in FPCR; to memory also with an overflow or underflow | needs the arithmetic unit, so it waits for that before its last part |
| other arithmetic with an S, D or X operand or an FP register | gets its operand converted, then waits for the arithmetic unit. The CPU can go on |
| arithmetic and FMOVE with an L, W or B operand | gets its operand, then waits for the arithmetic unit, and the CPU with it (response $8900) |
| P operands, FMOVE.L, .W, .B or .P to memory, FMOVECR, FMOVEM, moves of control registers, conditions, FSAVE | waits until the FPU has finished everything |

A third instruction waits until the conversion unit is free. The results are always those of one instruction after the
other. **With an exception enabled in FPCR, nothing overlaps.** The chip would overlap there too, and report the
exceptions one after the other (UM 5-6). Here the instructions only take longer; the exceptions are the same.

The manual has no detailed tables for the MC68882. The times come from the difference between the overall times of the
two chips (Tables 8-2 and 8-3) and from the head times in Table 8-3:

| Part of an instruction on the MC68882 | Clocks |
|---|---|
| S, D or X operand, from its last write to the arithmetic unit | 5 |
| FP register, from the first response to the arithmetic unit | 6 |
| arithmetic unit, operand S, D, X or FP register | as on the MC68881 without the conversion, plus 11 with one operand, plus 13 with two |
| arithmetic unit, operand L, W or B | as on the MC68881, plus 6 with one operand, plus 14 with two; FMOVE minus 12 |
| arithmetic unit, operand P | as on the MC68881, plus 21 |
| FMOVE.S, .D or .X to an FP register, from the last write | 9; if it waits for a result, 6 after that, but at least 9 |
| FMOVE from one FP register to another one, from the first response | 10 |
| FMOVE.S, .D or .X to memory, from the first response to the request | 8; if it needs the arithmetic unit, as on the MC68881 |
| other FMOVE to memory | as on the MC68881, plus 10 (L, W, B) or 4 (P) |
| FMOVECR | as on the MC68881, plus 3 |

With the bus times of an MC68020 this gives the totals of Table 8-3 for typical operands, and the 331 clocks of the
example in Table 8-5. That table has 593 clocks for the MC68881, but its column adds up to 626 (590 + 36, not
557 + 36).

## On the bus of a 68020

A 68020 does the dialog by itself, with accesses in CPU space (function code 7). `cpuSpaceRead()` and `cpuSpaceWrite()`
are the MC68881 on its 32-bit bus. A `Bus` forwards to them:

```cpp
bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override { return fpu.cpuSpaceRead(a, size, v); }
bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override { return fpu.cpuSpaceWrite(a, size, v); }
```

The 68020 of this library (`YAC68K_WITH_68020`, [README](../README.md#mc68020)) then runs FPU instructions with it.
On a 68010 use `read16()` and `write16()`, because it has a 16-bit bus and splits a long word into two accesses.

- They answer addresses with CPU space type 2 (A19-A16) and the ID of the coprocessor (A15-A13), 1 unless the last
  argument says otherwise. For others they return false, which the CPU takes as a bus error: no coprocessor. A read that
  returns false leaves the value as it was. A31-A20 and A12-A5 are ignored; they are 0 for coprocessor instructions.
- $00 to $0F is a 16-bit port, $10 to $1F a 32-bit port (UM Table 9-3). One bus cycle of any size at the operand
  register transfers one long word of the operand. If only 1 or 2 bytes are left, they are in the upper part of the
  register.
- The chip always takes the whole register. If a write has fewer bytes, the others are what the 68020 puts on its bus
  then (MC68020 User's Manual, Table 5-5): a byte is on all of it, an aligned word on both halves.
- An access that goes over the end of a register is several bus cycles, each with its own effect. If it leaves the
  addresses of the coprocessor, the result is false, but the cycles before that have taken effect.
- With `setTiming(true)`, call `addCycles()` with the time that has passed before each access, as on a 16-bit bus.
  `Cpu::cycles()` goes on during the dialog, by the clocks that the manual gives for the CPU's part
  ([README](../README.md#time-of-a-coprocessor-instruction)).

## Transcendental functions

They are more accurate than the chip, not bit-exact. The manual promises an error of at most 4096 units in the last
place of extended precision and names 64 units as typical (UM 4-7), without telling which bits the chip returns.

Each function computes 128 bits with a relative error below 2^-110 and rounds once. The error of the result is therefore
below 0.5 + 2^-46 units in the last place to nearest, and below 1 + 2^-46 in the other modes. The derivation of the
bound is in the comments of the code. Correct rounding is not proved. It fails only if the exact value is within 2^-46
units of a rounding boundary, for random operands about once in 10^13. In the comparison with MPFR every case was equal.

- Exponential functions: x is split into a multiple of ln 2 / 32 and a rest below 0.011. A table has the powers of
  2^(1/32), and a Taylor series of 14 terms gives e^rest - 1.
- FSINH, FCOSH and FTANH come from e^x - 1 or e^x. Below 2^-40 two terms of their own series are enough.
- Logarithms: x = 2^e * m, with m next to a multiple f of 1/32. A table has ln f, and a series of 11 terms gives
  ln(m / f) = 2 atanh((m - f) / (m + f)). FATANH comes from ln(1 + x).
- FATAN: 1/x for x of 1 and more, then a table of atan(i / 32) and a series of 12 terms. FASIN and FACOS use FATAN and
  a square root, in forms without cancellation.
- FSIN, FCOS and FTAN: the angle is multiplied by those of 16608 bits of 2/pi that matter for its exponent, which gives
  the distance from the nearest quarter turn. The series have 16 terms. This is accurate for every operand;
  `tests/fpu_reduction_proof.py` shows how close an operand can be to a multiple of pi/2.
- Measured by `fpu_accuracy_test` before rounding (10 million operands): 2^-113.6 for FTENTOX, 2^-113.7 for FETOX,
  FETOXM1, FSINH and FCOSH, 2^-121.0 for FATANH, 2^-122.9 for FTANH, 2^-124.5 for FTAN, less for the others.
- The constants and tables are in `src/fpu_tables.inc`, computed by `tests/fpu_constants_gen.cpp` with MPFR.

## Speed

`tests/bench/fpu_bench.cpp` (`yac68k_fpu_bench`, built with the tests, not run by ctest) measures the time on the host;
CI prints its output for each platform in the job summary. One run, in ns (CI machines, so only a rough comparison):

| | Linux amd64, GCC | Linux arm64, GCC | macOS arm64, Apple Clang | Windows x64, MSVC |
|---|---:|---:|---:|---:|
| FADD | 47 | 37 | 75 | 68 |
| FMUL | 54 | 44 | 66 | 54 |
| FDIV | 108 | 101 | 210 | 103 |
| FSQRT | 249 | 96 | 266 | 154 |
| FETOX | 719 | 676 | 886 | 837 |
| FSIN | 983 | 918 | 1,179 | 952 |
| FLOGN | 1,515 | 1,031 | 1,274 | 1,495 |
| FATAN | 2,138 | 1,465 | 1,920 | 2,149 |
| FASIN | 7,434 | 5,269 | 7,151 | 7,986 |
| FMOVE.P to memory, 17 digits | 244 | 234 | 363 | 173 |
| FMOVE.X from memory, all accesses to the peripheral | 98 | 85 | 113 | 108 |

The operands are extended precision numbers in FP registers, with magnitudes between 1/8 and 8 and either sign, but only
positive for FSQRT and FLOGN, and between 1/2 and 1 for FASIN. The time to load the registers is subtracted, except for
FMOVE.P, where it is a small part. The last row has the 9 accesses of one instruction (the command, two reads of the
response, six words), without the CPU that makes them. For comparison: an MC68881 at 16 MHz needs about 3,200 ns for
FADD (51 clocks in UM Table 8-2).

## Where the manuals contradict each other or say nothing

These choices hold until results from real hardware show otherwise. Each has its own test, in `testChoices()` in
`tests/fpu_arith_test.cpp`, in `tests/fpu_test.cpp`, or, for the peripheral, in `tests/mc68881_test.cpp`. The constants
of FMOVECR and their exceptions are no choices any more: they were measured on an MC68882, and `testMeasuredConstants()`
in `tests/fpu_arith_test.cpp` has the 50 results that do not follow from the manuals. FATANH of 1 and -1 is none either:
`testMeasuredPoles()` in `tests/fpu_test.cpp` has the measured results.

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
| INEX2 after FABS, FNEG, FGETMAN and FSCALE | the instruction pages say cleared; the note for FSCALE (UM 4-90) says that an inexact result is possible, and UM 4-14 rounds every result | set if rounding to single or double precision lost something |
| OVFL after FABS, FNEG, FINT and FINTRZ | the instruction pages say cleared; UM 4-15 and 6-9 check every result against the selected precision | set if the result exceeds the selected precision |
| FINT and FINTRZ of an integer with more bits than the selected precision | the instruction pages describe only the rounding to an integer; UM 4-14 rounds every result | a second rounding to the selected precision, in the mode of FPCR also for FINTRZ; it sets INEX2 |
| FGETEXP and FGETMAN of a denormalized number | not stated | as if it were normalized: 2^-16446 gives -16446 and 1 |
| INEX2 when FSCALE drops the fraction of the source | cleared (UM 4-90), but not mentioned with the truncation | not set |
| FSCALE by 2^14 or more | "an overflow or underflow always results" (UM 4-90), but some products would be in range | treated like an infinite power of two: overflow, or underflow to zero or the smallest number |
| Operands of FSGLMUL and FSGLDIV with more than 24 bits | UM 4-15 and PRM 5-112, 5-115 truncate them; PRM 5-112 also says that they do not affect the accuracy of FSGLDIV | truncated to the 24 most significant bits, not counting the leading zeros of a denormalized number |
| Results of FSGLMUL and FSGLDIV below the normalized numbers | UM 4-15: extended precision mantissa; UM 6-11: rounded to the selected precision | rounded as extended precision |
| Largest number after an overflow of FSGLMUL or FSGLDIV | "largest magnitude number", with an extended precision exponent (UM 6-9) | that of extended precision, with a mantissa of 64 ones |
| Equation of the condition UGE | UM 4-10 and PRM Table 3-23 print "NAN or Z or N", which is ULE; the equation of NLT has "not N" | NAN or Z or not N |
| Bits of the FMOVECR constants, and INEX2 | the contents of the ROM are not stated | as measured on an MC68882: the exact constant, rounded once with the selected mode and precision, INEX2 if that is inexact, also in extended precision; but $0B (log10(2)) and $0C (e) are rounded down to nearest in extended precision, and $0E (log10(e)) is exact there |
| OVFL after FMOVECR | UM 4-70 says cleared; 10^64 and more exceed single precision, 10^512 and more double precision | cleared; the mantissa is rounded to the precision, the exponent stays (measured on an MC68882) |
| Undefined offsets of FMOVECR | reserved, "may be different on various mask sets" (UM 4-71); PRM 5-84: 0.0 in the software for the MC68040 | 0.0 (the measured MC68882 gives other values) |
| k-factor up to 0 that asks for more than 17 digits | not stated | 17 digits, OPERR not set |
| k-factor up to 0, and the number is smaller than the last digit asked for | not stated | rounded there as well, to 0 or 1 unit |
| k-factor above 17 for zero, infinity or a NAN | "set if the k-factor > +17" (UM 4-65), no exception named | OPERR set |
| Packed decimal input with the exponent $FFF, but not both SE and the YY bits set | not stated | a number (or zero) with digits above 9, which count with their value |
| Packed decimal NAN with only the most significant bit of the fraction set | a NAN (UM Table 3-4), but that bit does not matter in the extended precision mantissa, to which it is moved | moved, which gives an infinity |
| Integer digit when an infinity or a NAN is stored as packed decimal | don't care | 0 |
| Exponent when zero is stored as packed decimal | $000 to $999 | +000 |
| INEX2 after a transcendental function with an exact result, such as 10^2 | may be set (UM 4-7) | not set |
| FSIN, FCOS and FTAN of large angles | "may lose accuracy", and "lose all accuracy" above about 10^20 (UM 4-32) | accurate for every operand |
| FATANH of 1 and -1 | minus infinity for 1 and plus infinity for -1 (UM 4-26 and 6-13, PRM 5-20, M68060UM 6-33), the opposite of the limits of the function; the errata of the PRM do not mention it | as measured on an MC68882: an infinity with the sign of the operand, plus for 1 and minus for -1, with DZ (measured with DZ not enabled) |
| Move of control registers with an empty list | as FPIAR, but reserved (UM 4-127) | as FPIAR |
| FMOVEM from memory to FP registers with the list of -(An) | not useful, transferred in the order FP7 to FP0 (UM 4-128) | as stated |
| FMOVEM to memory with the list type of the other direction: that of (An) for -(An), or the reverse | not stated | the list type gives the order of the registers, the addressing mode that of the addresses |
| Bits of the command word that should be zero in FMOVE to memory and in FMOVEM | ignored for FMOVE and control registers (UM 4-125, 4-126), not stated for FMOVEM of FP registers | ignored |
| Operation codes $05, $07, $0B, $13, $17, $1B, $29 to $2F, $39 and $3B to $3F | "redundant with valid instructions", without telling which (UM 4-123) | a guess: the next lower valid code, such as FSQRT for $05 |
| Conditions 32 to 63 | redundant with 0 to 31 (UM 4-130) | bit 5 is ignored |
| BSUN after a conditional instruction that does not set it | "set if ..." (UM 4-28), not whether it is cleared otherwise | not changed |
| Condition codes after an enabled SNAN, OPERR or DZ, which leaves the destination register unchanged | not named; the general rule sets them from the result at the end of every operation (UM 2.3.1, 4.5.5.1), and Motorola's `ftest` for the MC68060 expects the same | set from the result that the instruction would have without the trap, also for FCMP and FTST |
| Exceptional operand if the inexact exception is the only one | not defined (UM 6-17) | the source operand, as after a signaling NAN, an operand error or a divide by zero; for FMOVECR the constant |
| Exceptional operand of FMOVE to memory after an overflow or underflow, if its exponent does not fit in 15 bits | "normal" bias, 15 bits (UM 6-10, 6-12) | the lower 15 bits, so 2^-16384 (denormalized in the register) has the exponent $7FFF |
| Exceptional operand of FMOVE to memory after a signaling NAN or an operand error | not stated | the number in the FP register |
| Exceptional operand of FSCALE by 2^14 or more | the exponent is 0 if the intermediate result is outside of -$9FFE to $A000 (UM 6-10, 6-13), and always an overflow or underflow (UM 4-90) | exponent 0 |
| A pending exception that is not enabled any more when the next instruction starts | not stated | not reported, and gone |
| Peripheral: response to an illegal command | UM 7-16: the PC bit is one; Table 7-7: $1C0B, where it is zero. The table also has "PC=0" next to $5C30, where the bit is one | $5C0B |
| Peripheral: how long the response of an exception stays | returned "only once", and discarded by the acknowledge (UM 7-15) | until the write to the control register |
| Peripheral: a new command after an exception without an acknowledge | not stated | accepted, and a pending exception is reported again. After a protocol violation it is ignored |
| Peripheral: abort of FMOVE to memory after the conversion | "no other user visible registers are disturbed" (UM 7-4) | FPSR as before the instruction, until the operand was read |
| Peripheral: order of the halves of the operand register | not stated | the half with the last byte of the operand completes the transfer: the upper one for 1 or 2 bytes, else the lower one |
| Peripheral: the operand register, read when it is not expected | "inconsistent data" (UM 6-20) | ones |
| Peripheral: version number in the format word | depends on the mask, $1F in the example (UM 6-28) | $1F is written, and only $1F accepted |
| Peripheral: operand register of an idle frame, and the internal bits 16 to 19, 24 and 25 of the BIU flags | valid if bits 20 to 23 are set; not described | all 0 |
| Peripheral: BIU flags 30 to 28 with a combination that UM Table 6-4 does not use for a pending command or condition | "should not be modified" | no instruction is pending |
| Peripheral: exception of an illegal command in an idle frame | not stated | not in the frame: it belongs to the instruction, not to the FPU |
| Peripheral: contents of a busy frame | internal registers (UM 6-28) | an own layout. After FRESTORE of a rejected one no instruction is in progress and no exception is pending |
| Peripheral: FSAVE when the response with an exception after FMOVE to memory, or the last response of an instruction ($0900), was not read yet | an idle frame (UM 6-31), which has no bit for it | after FRESTORE the next instruction reports the exception ($1Cxx instead of $1Dxx), and the response is $0802 |
| Peripheral, MC68882: a response with the PC bit that is read again | the bit is in "only one" response of a dialog (UM 7-7) | it can only be the response with an exception. It asks for the address again |
| Peripheral, MC68882: the response register read while the address is missing | always valid (UM 6-20), without a value | the next response of the dialog; the address is still required, and accepted, before the operand |
| Peripheral, MC68882: the instruction address written without a request while an operand to the FPU is expected | the list of UM 6-20 names the write for the other phases, and here a read, which "always" returns ones | a write is a protocol violation in every phase, a read is not |
| Peripheral, MC68882: the operand register read before FMOVE or FMOVEM to memory asks for the transfer | ignored, until the bus error of a watchdog timer (UM 6-20) | a protocol violation, as in the other cases |
| Peripheral, MC68882: which half of the instruction address completes it | not stated | the lower one |
| Peripheral, MC68882: $3104, $3208 and $320C | "PC=1" in UM Table 7-7, but the bit is zero, and Figure 7-21 has PC=0 | without the PC bit |
| Peripheral, MC68882: FRESTORE while the response with an exception stays | the null frame ends it (UM 7-30); others are not mentioned, but FRESTORE aborts any operation (UM 6-37) | every FRESTORE ends it, also one with an invalid format word |
| Peripheral, MC68882: acknowledge of an illegal command | the response stays until FSAVE (UM 7-15), but handlers for line F need no FSAVE (UM 5-10) | it ends the exception |
| Peripheral: response register during the transfer of a frame | not stated | $8900, come again |
| Peripheral: FSAVE if only the instruction address was written since the reset | null if no instruction was executed (UM 6-31) | null, so FPIAR is not kept |
| Peripheral: abort during the transfer of a frame | not stated | no instruction is in progress and no exception is pending |
| Time of FADD, FCMP, FDIV, FMOD, FMUL, FREM, FSCALE, FSGLDIV, FSGLMUL and FSUB with two normalized numbers | Table 8-14 refers to footnotes that are not in the first edition | from the typical total (Table 8-2), less the other parts, see [Execution times](#execution-times) |
| Time of an operand error, or of an operation with a NAN in the destination, with an unnormalized source | longer for a denormalized source (Table 8-19), which UM 3.2.2 distinguishes from an unnormalized one | as with a normalized source, unless the number becomes denormalized with the conversion of the operand. FMOVE.X to memory makes the same distinction |
| Timing: an abort, protocol violation or FRESTORE that ends an instruction before its time is over | the destination register is undefined after an abort, and no other registers are disturbed (UM 7-4) | it has the new result, if the instruction has one. FPSR is as before the last instruction, unless that was complete already (MC68882). The exceptional operand of an idle frame can be the new one |
| Timing: FSAVE while the FPU is busy | transcendental functions, FMOD, FREM and packed decimal stop at checkpoints and give a busy frame, others end first (UM 6-36) | every instruction ends first, so FSAVE waits longer |
| Timing, MC68882: an exception is enabled | instructions overlap, and exceptions are reported one after the other (UM 5-6) | no overlap, so a program can take longer than on the chip |
| Timing, MC68882: FMOVE with the precision single or double | from one FP register to another one, no concurrency (UM 8-32); Table 5-5 has partial concurrency | Table 5-5 |
| Timing, MC68882: FMOVE.S or .D to memory | no overlap (UM 8-32); fully concurrent in Table 5-5, with a head time in Table 8-3 | Tables 5-5 and 8-3 |
| Timing, MC68882: FMOVE from an FP register that the first instruction writes | the conversion unit waits for the register (UM 5-3, 5-4); no time is given | the time of the instruction begins with that result |
| Time of FSINCOS with a round overflow | not stated for two results | added once if one of them has it |
| Time of an operand error or division by zero that depends on the value, such as FASIN of 2 or FATANH of 1 | not stated | the calculation time, then rounding, as for other numbers |
| Time of FINT and FINTRZ of infinity | 60 clocks (Table 8-15), ten times that of zero; possibly a misprint | 60, as printed |
| Time of FSGLDIV and FSGLMUL in single or double precision | not stated | the rounding time for extended precision |
| Time of an overflow with a "round overflow not caused by rounding" | 2 clocks more (Table 8-18), without an explanation | as without a round overflow |
| Time of FSIN, FCOS, FSINCOS and FTAN outside of -9 to 9 | "the appropriate REM calculation time" is added (UM 8-30) | 69 clocks more |
| FLOGNP1 of -1 | UM 4-58: DZ and a NAN; UM 6-13: DZ and minus infinity | minus infinity |

The constants of FMOVECR are in `src/fpu_constants.inc`, which `tests/fpu_constants_gen.cpp` computes with GNU MPFR.

## Tests

[testing.md](testing.md#unit-tests) describes the tests. What the results rest on:

| Area | Checked against |
|---|---|
| Arithmetic, conversions, packed decimal, transcendental functions, INEX2 | GNU MPFR, 5 million generated operands per run and 20 million in one CI job; x87 hardware where it does the same |
| Correct rounding of packed decimal, reduction of angles | a proof by computer for all operands (`tests/fpu_decimal_proof.py`, `tests/fpu_reduction_proof.py`) |
| Command words, responses, dialogs, frames, exceptions, condition codes | tables written from the manuals |
| Execution times | the tables of UM section 8 and the example of Table 8-5 |
| The common operations, operand types and exceptions together with a 68020 or 68030 | Motorola's `ftest` for the MC68060, with a list of the results that differ |
| FMOVECR with the offsets that the manual defines | results of a real MC68882, in every rounding mode and precision |
| FATANH of 1 and -1 | results of a real MC68882 with DZ not enabled, in extended precision and every rounding mode |
| The other choices in the table above | nothing but the manuals: tests only keep them as they are |

Nothing but FMOVECR and FATANH of 1 and -1 was compared with a real MC68881 or MC68882. All lines and branches of the FPU are
covered by the unit tests, and every operation is executed with every format and every register as its source.
