# TRAPVFC: the function code of TRAPV's prefetch on a real MC68000

When TRAPV traps from user mode, it first makes one prefetch. SingleStepTests/m68000 gives that prefetch the supervisor
program function code (6), this library the user one (2): the only difference left in the bus accesses
([docs/accuracy.md](../../../docs/accuracy.md#bus-accesses)). This program asks a real MC68000. It runs on an X68000
under Human68k.

TRAPV lies in the last long word of the main memory, so that only its prefetch, just after the memory, is a bus error.
The bus error frame of the MC68000 holds the function code of the access. With 12 MB of main memory the graphics memory
follows, which only the supervisor may read: then a bus error means 2, and a trap means 6.

| Case | Runs | Expected |
| --- | --- | --- |
| 1 | TRAPV, V = 1, user mode | the question |
| 2 | TRAPV, V = 0, user mode | FC 2 |
| 3 | NOP, user mode | FC 2 |
| 4 | TRAPV, V = 1, supervisor mode | FC 6 (with 12 MB: a trap) |

The program gives a result only if the cases 2 to 4 are as expected. It masks interrupts for the cases, and restores the
vectors and the four bytes at the end of the memory. It ends with a message on a later CPU than the MC68000.

Build with [elf2x68k](https://github.com/yunkya2/elf2x68k):

```sh
m68k-xelf-as -m68000 -o trapvfc.o trapvfc.s
m68k-xelf-ld.x -z max-page-size=4 -z common-page-size=4 -o TRAPVFC.X trapvfc.o
```

Results on real hardware: none yet.
