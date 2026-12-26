# TRAPVFC: the function code of TRAPV's prefetch on a real MC68000

When TRAPV traps from user mode, it first makes one prefetch. SingleStepTests/m68000 gives that prefetch the supervisor
program function code (6), this library the user one (2): the only difference left in the bus accesses
([docs/accuracy.md](../../../docs/accuracy.md#bus-accesses)). This program asks a real MC68000. It runs on an X68000
under Human68k.

With 12 MB of main memory, the graphics memory follows it at $C00000. The X68000 answers there in supervisor mode only; a
user access is a bus error. TRAPV lies in the last long word of the main memory, so that its prefetch reads the graphics
memory: a bus error means that the bus had function code 2, and the trap that it had 6. With less memory, the prefetch
is a bus error in any case, and only the frame can be seen.

The function code *in the bus error frame* is not the answer: the result below shows that it can differ from the one on
the bus. (Version 1.0 of the program printed the frame's as its result.)

| Case | Runs | Expected |
| --- | --- | --- |
| 1 | TRAPV, V = 1, user mode | the question: a bus error (2) or a trap (6) |
| 2 | TRAPV, V = 0, user mode | a bus error, FC 2 |
| 3 | NOP, user mode | a bus error, FC 2 |
| 4 | TRAPV, V = 1, supervisor mode | the trap (with less than 12 MB: a bus error, FC 6) |

The program gives a result only if the cases 2 to 4 are as expected. It masks interrupts for the cases, and restores the
vectors and the four bytes at the end of the memory. It ends with a message on a later CPU than the MC68000.

Build with [elf2x68k](https://github.com/yunkya2/elf2x68k):

```sh
m68k-xelf-as -m68000 -o trapvfc.o trapvfc.s
m68k-xelf-ld.x -z max-page-size=4 -z common-page-size=4 -o TRAPVFC.X trapvfc.o
```

## Result

X68000 Compact XVI, 68000 at 24 MHz, 12 MB, Human68k 3.02, 2026-12-24 (one run, version 1.0):

```
end of the main memory: $00C00000
1 TRAPV V=1 user       : bus error, FC=6  frame 4E76 00C0 0000 4E76 2702 00BF FFFE
2 TRAPV V=0 user       : bus error, FC=2  frame 4E72 00C0 0000 4E71 0700 00C0 0000
3 NOP       user       : bus error, FC=2  frame 4E72 00C0 0000 4E71 0702 00C0 0000
4 TRAPV V=1 supervisor : trap (no bus error)
```

- Case 1 is a bus error where case 4, the same read in supervisor mode, is none. So the X68000 took the prefetch for a
  user access: function code 2 on the bus, as this library has it, not 6 as the data. This is what the address decoder
  saw; the FC pins themselves were not measured.
- The frame of case 1 says 6, with S already set in the stacked SR (2702) and the PC that the trap would stack
  ($BFFFFE). So the chip had already begun the exception when the bus error ended the cycle.
- In case 2 the stacked instruction register is already the next instruction (4E71), not TRAPV.
