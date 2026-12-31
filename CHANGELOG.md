# Changelog

Changes that users of the library can see. The version rules are in [docs/compatibility.md](docs/compatibility.md);
how a version is released is in [docs/release.md](docs/release.md). From 1.0 on, each change of the emulated
behaviour (cycles, flags, the order or timing of bus accesses) gets its own line under "Emulated behaviour".

The version number changes only at a release. A build of `main` between releases reports the last release, and has
the changes listed under "Unreleased".

## Unreleased

## 1.6.0 (2026-12-31)

The 68030 with block memory gets faster in programs that use ADDX and SUBX on registers, bit fields on registers, or
multiplication and division of long words: with 1.5.0, loops of these could be slower with the memory than without. For
a gain in every such loop, give `run()` at least 128 clocks. A shorter one works as before, but some loops then take more
host instructions than with 1.5.0: up to 36 % for one instruction. On the 68020 and the 68030 the clocks of coprocessor
instructions are now based on the MC68881's manual, so programs with an FPU mostly take longer. The layout of `Cpu` has
changed: compile all code that uses this library again.

- 68030 with `Cpu::setBlockMemory()`: a loop that fits into one block (16 instructions) is one now if BRA or JMP to a
  fixed address closes it too, not only Bcc or DBcc. It could be two before, depending on where in the loop
  the program was when the first blocks were made. A short loop took more than four times as many host instructions then.
  With a `run()` of less than 64 clocks a loop of 8 to 15 instructions can take more than before: up to 36 % for one
  instruction, 23 % for 16 clocks, 11 % for 32 (#356).
- 68030 with `Cpu::setBlockMemory()`: blocks execute ADDX and SUBX of registers. With a long `run()`, a loop
  of ADDX and a BRA takes 81 to 93 % fewer host instructions than in 1.5.0, and 66 to 85 % fewer than without the memory; a
  `run()` of one instruction gains nothing. The form with memory, -(An),-(An), goes through the core as before. Nothing that
  the program or the Bus sees changes ([README](README.md#speed-of-the-68030), #356).
- 68030 with `Cpu::setBlockMemory()`: blocks execute the bit field instructions on a data register (BFTST, BFEXTU,
  BFEXTS, BFFFO, BFCHG, BFCLR, BFSET, BFINS), with the offset and the width in the instruction or in registers. With a long
  `run()`, a loop of them and a BRA takes 80 to 92 % fewer host instructions than in 1.5.0, and 66 to 88 % fewer than
  without the memory. Bit fields in memory go through the core as before. Nothing that the program or the Bus sees changes
  ([README](README.md#speed-of-the-68030), #356).
- 68030 with `Cpu::setBlockMemory()`: blocks execute MULU.L and MULS.L with the operand in a data register, in the
  instruction or in memory, and DIVU.L, DIVS.L, DIVUL.L and DIVSL.L by a data register or a constant, with results or
  dividends of 32 and 64 bits. With a long `run()` and operands in registers, the instruction or fast pages, a loop of
  them and a BRA takes 80 to 94 % fewer host instructions than in 1.5.0, and 68 to 90 % fewer than without the memory.
  Division by an operand in memory, or by 0, goes through the core as before. Nothing that the program or the Bus sees
  changes ([README](README.md#speed-of-the-68030), #356).
- 68030 with `Cpu::setBlockMemory()`: several instructions in a row that blocks do not execute (ABCD, bit fields in
  memory, division by a long word in memory ...) go through the core together, not one at a time. A loop of 32 ABCD takes
  41 to 45 % fewer host instructions, one of 32 BFSET on memory 17 to 24 % fewer; a single such instruction between others
  takes what it did. Nothing that the program or the Bus sees changes. The README says which programs are still slower
  with the memory than without ([README](README.md#speed-of-the-68030), #356).
- Fixed: `M68040Fpu::saveState()` and `Mc68881::saveState()` wrote into the unused bytes of their structs, on the
  68040 with what was on the stack, so that two saved states of the same FPU could differ by bytes, and what was on the
  stack could get into a file. With the compilers in CI no save function writes these bytes now. C++ does not promise it
  ([README](README.md#saving-and-restoring-state), #362).
- Documentation: `setRegisters()` and `setModel()` are not for a Bus callback either
  ([README](README.md#callbacks)).

### Emulated behaviour

- 68020 and 68030: a coprocessor instruction takes the clocks that the MC68881/MC68882 User's Manual gives for the
  CPU's part (start, dialog, operands, effective address, conditions, FSAVE and FRESTORE, exceptions, interrupts
  inside it), and they pass during the dialog. Before, it took 3 clocks (68020) or 2 (68030) for each bus cycle, all
  at its end. Programs with an FPU mostly take longer: on a 68030 with an MC68882 and `setTiming(true)`, FMOVE.X
  FP0,FP1 one after the other takes 18 clocks, not 10; 18 is also what was measured for FMOVE.X (its form is not
  known) on a real MC68030. With `Mc68881::setTiming(true)` the number of reads of the response register while the FPU
  is busy changes too. For the 68030 the numbers are an inference
  ([README](README.md#time-of-a-coprocessor-instruction), #354).

## 1.5.0 (2026-12-30)

The 68030 with block memory gets faster in loops that poll a device and, built with GCC, in loops with branches. A Bus
callback can leave the CPU for good, with `longjmp()`, and the CPU can be used again after that. The blocks of the 68060
have a limit for the stack that they take, and a linker can leave them out of a program that does not use them. On the
68030 most reads of an operand on two long words that are both in the data cache take 1 clock more, after a measurement on
a real chip. The members of `Cpu` have other places, and `sizeof(Cpu)` can be a little smaller: compile a program that uses
this library again.

- 68030 with `Cpu::setBlockMemory()`: in `run()`, the instructions that blocks execute with operands on the Bus
  ([README](README.md#speed-of-the-68030)) do less work before each call for bytes and aligned words in a page that is not
  fast, below 16 MB, whose bus class has a port width that takes them in one bus cycle (reads with the data cache on only
  with `cacheInhibit` 2; not with about 250 wait states or more). The calls, their order and the clocks at each call are
  the same. On a Cortex-A76 a loop that polls bytes in such a page runs 35 to 54% faster. Built with GCC, a DBcc loop in
  fast pages runs 26% faster in long runs with the caches off and 31% with both on: branches inside a block no longer use
  more and more of the stack. The call that takes the memory back or replaces it, also with `nullptr`, now reads and
  writes the old memory: free that after the call, not before. The code is 18 KB larger on an ARM Cortex-M3 (GCC, `-O2`)
  (#345).
- Fixed: when a Bus callback had left `step()`, `run()`, `reset()` or a snoop function for good (`longjmp()` or a C++
  exception of the program), a later bus error could crash the host program, halt the CPU, or be taken for another access,
  and on the 68060 later accesses could go to wrong addresses. The next `step()`, `run()` or `reset()` now begins with
  nothing in progress, and calls `busLock(false)` first if the callback left a locked access (TAS, CAS, a table search);
  one that a 68060 program holds with BUSCR goes on, except in `reset()`. `reset()` also ends an `endRun()` that came
  after such a `run()`: before, `step()` still executed nothing after it, until the next `run()`. The README says what a
  program can expect after leaving a callback ([Leaving a callback](README.md#leaving-a-callback)), and where a C++
  exception can do it: not on macOS, for example, unless the library is built with `-funwind-tables`. `step()` and
  `run(1)` take up to about 2% more host instructions for this, depending on the model; in long runs it costs nothing
  (#352, #359).
- 68060 with `M68060Unit::setBlockMemory()`: the stack that `run()` takes has a limit, about 64 KB more than without that
  memory in 64-bit builds and 8 KB in 32-bit ones, with any optimization. Before, it depended on the compiler and its
  options: with GCC on 64-bit ARM 22 KB with `-O2`, 94 KB with `-O1`, 1 MB with `-O0`. Optimized builds with GCC can take
  more than before, about 44 KB on 64-bit ARM, and up to 0.8% more time, 1.6% in a short loop with `run(256)`. Builds with
  Clang on x86-64 and 64-bit ARM are the same as before ([README](README.md#speed-of-the-68060), #341).
- 68060: a program that does not call `M68060Unit::setBlockMemory()` is linked without the code for it, about 1 MB on an
  ARM Cortex-M3, if its linker removes unused sections ([Memory](docs/platforms.md#memory), #340).
- 68060 with that memory: with GCC 14.2 and `-fsanitize=undefined` it no longer crashes (a fault of the compiler, #349).

### Emulated behaviour

- 68030: an operand on two long words that are both in the data cache takes 1 clock more, for the second look-up, as measured on
  a real MC68030 with MOVE.L (d16,An),Dn. The manual gives no time for it. The same clock for most other reads is an
  inference; RTE, vectors and bit fields in 5 bytes take none. Operands of the FPU take it for each of their long words, but
  it does not show where the CPU waits for the FPU ([README](README.md#the-68030-beside-a-real-one), #353).

## 1.4.0 (2026-12-29)

The 68030 gets faster, most of all with memory that the program gives it, and some
results of FMOVECR, FATANH and CMP2 are now those measured on real chips. `sizeof(Cpu)` grows by 16 bytes on a 64-bit host: compile a program that uses
this library again.

- New: `Cpu::setBlockMemory(void* memory, size_t size)` and `Cpu::MIN_BLOCK_MEMORY`, for the 68030 and 68EC030. With this memory
  `run()` keeps decoded instructions and goes through them, with the caches on or off. The bus cycles, the clocks and the
  saved states are the same with it and without it. The mixed loop of the benchmark in fast pages takes a fifth of the host
  instructions with the caches off, and a quarter with them on. With the memory `run()` can take more stack: about 64 KB in
  64-bit builds (about 1 KB in optimized builds with Clang on x86-64 and ARM64) and 8 KB in 32-bit ones. Without the call
  nothing changes but the size: `libyac68k.a` with all models is 0.6 MB larger on macOS arm64, and a program too, by 0.4 MB, if its linker does
  not remove unused sections ([README](README.md#speed-of-the-68030), #335).
- 68020 and 68030 with an extension block (`Cpu::setExtension()`): a bus cycle in a fast page of the first 16 MB takes a
  shorter way if its bus class is a 32-bit port or has no port width. Data cache hits and the fills of both caches of the
  68030 take one too, also without the block. While TC.E is set only data cache hits do. The bus cycles and the clocks
  are the same. On a Cortex-A76 three programs on the 68030 run 8 to 33% faster (#328).
- 68020 and 68030 with an extension block: an aligned long word in a fast page with a 16-bit port takes a shorter way too, still
  as two bus cycles; not while TC.E is set. On the 68030 with the data cache on these take one as well, while TC.E is clear
  and neither TT0 nor TT1 is enabled: writes to fast pages with a 16-bit or 8-bit port in the first 16 MB, and, if the cache
  is not frozen, misses in fast pages with a 16-bit port and all misses in fast pages with `cacheInhibit` 2. The bus cycles
  and the clocks are the same. On a Cortex-A76 loops on the 68030 that write, read or copy long words in pages with a
  16-bit port run 15 to 66% faster (#334).
- The same without a fast page, for a page whose class has a 16-bit port: aligned words, and while TC.E is clear aligned long
  words, call `read16()` or `write16()` with less work before each call. The second word of a long word is called directly in
  the first 16 MB; above, it takes the shorter way of an aligned word. On the 68030 with the data cache on, under the
  conditions above and for an operand inside one aligned long word, writes in the first 16 MB to pages that are not fast and
  misses with `cacheInhibit` 2 in such pages take the shorter way too, whatever the port. The calls, their order
  and the clocks at each call are the same. On a Cortex-A76 loops on the 68030 that write, read or copy long words in such a
  page with `cacheInhibit` 2 run 34 to 74% faster with the data cache on (#337).

### Emulated behaviour

- 68030: CMP2 sets N and V as measured on a real MC68030 (6336 results). CHK2 follows the same rule, which was not measured.
  Before, both left N and V unchanged. The manual calls them undefined, and the 68020 and 68040 still leave them (#332).
- MC68881 and MC68882, FMOVECR as measured on a real MC68882: 10^64 and larger constants in single precision, and 10^512 and
  larger in double precision, keep their exponent with the mantissa rounded, and set INEX2 but not OVFL. In extended
  precision, log10(2) and e rounded to nearest are one unit in the last place lower, and log10(e) is exact, without INEX2 (#330).
- MC68881 and MC68882: FATANH of 1 gives plus infinity and FATANH of -1 minus infinity, as measured on a real MC68882; before,
  the signs were the opposite, as in the manuals. DZ is set as before (#342).

## 1.3.0 (2026-12-28)

The 68060 gets faster, most of all with memory that the program gives it, and its branches take other clocks.
`sizeof(Cpu)` stays. On a 64-bit host `sizeof(M68060Unit)` grows from 22,984 to 24,136 bytes and `sizeof(M68040Unit)` from
12,688 to 12,776, so compile a program that uses the 68040 or the 68060 with this library again.

- New: `M68060Unit::setBlockMemory(void* memory, size_t size)` and `M68060Unit::MIN_BLOCK_MEMORY`. With this memory `run()`
  keeps decoded instructions and goes through them while the instruction cache is on. The bus cycles, the clocks and the
  saved states are the same with it and without it; the README has two exceptions for Bus callbacks. Without the call nothing changes
  but the size: `libyac68k.a` with the 68060 is 1.5 MB larger on macOS arm64 ([README](README.md#speed-of-the-68060), #313, #316).
- New: `BusClass::burstRead` and `burstWrite`, the wait states of the second to fourth cycle of a burst (68030, 68040,
  68060), apart from those of the first. The default `BusClass::SAME_WAITS` keeps the clocks as they were.
  `Cpu::extensionSize()` grows by 32 bytes ([README](README.md#mc68020), #322).
- 68060: what an opcode says about the time and the registers of its instruction is computed once, when the opcode table
  is built, and no longer at the end of every instruction. On a Cortex-A76 the mixed loop of `yac68k_bench` takes 24 to
  36% fewer host cycles with the caches on and 25 to 40% fewer with them off. A build with `YAC68K_WITH_68060` takes 205
  KB more RAM (`.bss`) for these tables, and the first 68060 of a program takes longer to construct: 4.3 ms instead of
  1.2 ms there ([Platforms](docs/platforms.md#bare-metal), #313).
- `run()` passes the time of a stopped or halted CPU at once, on every model, and no longer 4 clocks at a time. The clocks
  are the same (#325).
- `Cache060State` has the branch cache of the 68060 (`branches`), and its `VERSION` is 2. `loadCache060State()` also accepts
  a state of version 1, and the branch cache is empty then; 1.2 does not load one of version 2. A
  `static_assert(m68k::Cache060State::VERSION == 1)` stops the build: write the new fields too (#320).

Emulated behaviour:

- 68060 clocks: with EBC in the CACR, a branch cache of 256 entries decides whether a branch was predicted, in place of
  its direction alone: without an entry a branch takes the time "not predicted", with one the time that the entry gives. A
  branch gets its entry when it is taken. CABC, CINV and CPUSH of the instruction cache, `loadState()` and a change to a
  68060 with `setModel()` clear the cache, CUBC its entries of user mode. What the manual leaves open is in the [README](README.md#time-of-the-68060) (#320).
- 68060 clocks: a branch of 0 clocks goes with one or two instructions before it (UM60 10-8). Until now it took 1 clock
  after an instruction that had taken 0. A loop of ADDQ, TST and BNE takes 1 clock per pass, as measured on a 68060, not
  2. A 68060 state that 1.2 saved with `CpuState::overlap` 1 can take one clock more, once, after it is loaded (#320).

## 1.2.1 (2026-12-26)

Only the speed changes: the API, `sizeof(Cpu)`, the saved states and the emulated behaviour are those of 1.2.0.

- `run()` takes fewer host instructions than in 1.2.0 for the mixed loop of `yac68k_bench` (Apple Clang, arm64): 5 to
  9% fewer on the 68000 and 68010, 5 to 15% on the 68020 and 68030, 13 to 18% on the 68030 with its MMU on, 3 to 14% on
  the 68040 and 68060. `step()` gains less. The code of `m68k.cpp.o` is 6 to 7% larger with this compiler, and about 1%
  smaller with GCC on arm64 ([numbers](docs/platforms.md#size-and-speed-of-the-models), #310, #311).

## 1.2.0 (2026-12-26)

The MC68020 and MC68EC020, the MC68030 and MC68EC030, the MC68040, MC68LC040 and MC68EC040, and the MC68060, MC68LC060
and MC68EC060 are complete: the rules of [docs/compatibility.md](docs/compatibility.md) hold for them and for the API
that only they use. Each is in the library only when that is built with its option (`YAC68K_WITH_68020`, `_68030`,
`_68040`, `_68060`, all off by default). The 68040 and 68060 need two objects from the program (`set68040()`,
`set68060()`), their LC and EC forms only the first, as they have no FPU; the FPU is a library of its own
(`yac68k::fpu_040`, `yac68k::fpu_060`). `CpuState` version 6 is fixed with this release; `loadState()` also accepts 4
and 5. The states of the caches, MMUs and FPUs of these models start with `VERSION` 1.

A program for 1.1 that uses none of them builds as before, but has to be compiled with this library again: `sizeof(Cpu)`
grows from 9,656 to 10,672 bytes on a 64-bit host. The 68000 and the 68010 make the same bus cycles and take the same
clocks, the 68000 with 3 to 7% fewer host instructions, the 68010 with up to 3% fewer
([docs/platforms.md](docs/platforms.md#size-and-speed-of-the-models)). The MC68881 and MC68882 give other condition
codes after an enabled SNAN, OPERR or DZ ("Emulated behaviour" below). A `static_assert(m68k::CpuState::VERSION == 5)`
next to the code that stores states stops the build, as it should: version 6 adds fields that only the 68020 and later
use, so write them too (they are 0 on the 68000 and 68010). A state saved by 1.1 loads; one saved by 1.2 does not load
into 1.1.

- 68020 and 68030: a bus error in the dialog of a coprocessor instruction (any access after its first one) stacks $B of
  a new kind (7 in bits 2-0 of +$08) whose RTE goes on in the dialog where it was: the accesses that were complete are
  not made again, the one that failed is made again with the frame's data, or not when the handler cleared DF. Its RTE
  was a format error before. A failed write to an interface register has its data in the data output buffer.
  `sizeof(Cpu)` grows by 40 bytes on a 64-bit host ([README](README.md#mc68020), #222).
- 68020 and 68030: a bus error on the frame or the vector of an exception that a coprocessor instruction takes (line F
  when no coprocessor answers, or one that the coprocessor asks for) in user mode no longer can write the supervisor
  SP into the USP, and its $B frame has the SR and the SP change of the instruction's start (#181).
- The README has a section for the 68060 ([MC68060](README.md#mc68060)): how to switch it on, its `Bus`, what is exact
  and what approximate, access errors, and all choices in one table. `examples/m68060.cpp` shows the MMU with a page on
  demand, a copyback page and the snoop functions (#201).
- The 68030's bus errors: $B has a version of its own (2), so the 68020 and the 68030 refuse each other's frame with the
  format error; a failed opcode at 4n + 2 takes $B, whose stage C address is that of the opcode; FB is set with FC when
  both stages are in the long word that failed; RTE makes an access of MOVES again in the space that the frame has; the
  prefetch of the long word after that of a bus error handler's first word no longer halts; PMOVE, PFLUSH, PLOAD and
  PTEST are not run twice when their last prefetch fails. `sizeof(Cpu)` does not change
  ([README](README.md#mc68030), #140).
- 68020 and 68030: a data write that RTE of a $B frame makes again (DF set) sends the frame's data output buffer (+$18),
  not the value that the instruction has in that run, so a register that the bus error handler has changed does not
  change it; nor does one with the offset or width of a bit field. TAS, CAS and CAS2 run again whole, as before
  ([README](README.md#mc68020), #222).
- 68060: PULSE ($4ACC) does nothing, in both modes, and HALT ($4AC8) is a privilege violation in user mode and the
  illegal instruction exception in supervisor mode, as there is no debug port (a choice; README). Both were illegal
  instructions before. The 68LC060 and 68EC060 do the same; the other models are unchanged.
- 68060 timing (UM60 section 10): the times of the tables of 10.4 to 10.16 in place of those of the 68020, with what
  10.3 adds for misses in the ATCs and caches, the bus beside the instructions for buffered writes and pushes,
  misaligned operands, the pipeline synchronization, two instructions at once with ESS in the PCR (dispatch tests 2 to
  6 of 10.1), the change/use stalls of 10.2, the branch columns by EBC in the CACR (an estimate without the branch
  cache's state), and the FPU beside the integer unit (10-8). `sizeof(M68060Unit)` grows by 88 bytes, `sizeof(Cpu)`
  does not change ([README](README.md#mc68060), #200). What an instruction leaves for the next (the pair, the
  changed registers, the busy bus and FPU) is cleared by `loadState()`, `setRegisters()`, `reset()`, a halt, a change
  of model and every exception, and saved in `Cache060State`, whose load puts it back (#295).
- 68060 BUSCR: L locks the bus with `Bus::busLock()` from the next operand access to the end of the write after LE is
  set, or until a MOVEC clears L; the locked operands go past the data cache and the store buffer. Every exception
  copies L and LE to SL and SLE and ends the lock before its frame, and a change of model and `loadState()` end it
  too; an operand's access error under L has LK in the fault status long word. On every model, `reset()`,
  `loadState()` and a change of model end a bus lock that a callback left by leaving `step()` with `longjmp` inside
  TAS, CAS, CAS2 or a table search. `Mmu060State` gets `lock`, the state of LOCK, which `loadMmu060State()` restores
  with a call of `busLock()` if it changes. `sizeof(M68060Unit)` grows by 4 or 8 bytes (by the
  padding of the target), `sizeof(Cpu)` does not change
  ([README](README.md#mc68060), #195).
- 68060 caches: 8 Kbytes each for instructions and data, with one dirty bit for a line, the bits of the CACR (NAD, NAI,
  DPI, FOC, FIC), CINV, CPUSH and MOVE16. A bus error on a push or on a write through the store buffer (ESB) is an
  access error after the instruction, with PBE or SBE. `Cpu::hasDirtyCacheLines()`, `cacheSnoopRead()`,
  `cacheSnoopWrite()` and `setCacheDisabled()` cover the 68060, and `loadState()` empties its caches.
  `sizeof(M68060Unit)` grows to about 22 KB; `sizeof(Cpu)` does not change ([README](README.md#mc68060), #194).
- 68060 store buffer: with ESB in the CACR, a bus error on a write to a write-through or a cache-inhibited imprecise page
  comes after the instruction, with SBE in the fault status long word ([README](README.md#mc68060), #193).
- 68060 address translation: the transparent translation registers, both ATCs (NAD, NAI, FOTC, FITC), the default
  attributes of TC, the table search on the bus, PFLUSH, PLPAR and PLPAW. A page fault or a bus error is an access
  error with frame $4 and the fault status long word, and the instruction starts again after RTE.
  `setMmu060Registers()` flushes both ATCs. `sizeof(M68060Unit)` grows to about 1,150 bytes, `sizeof(M68040Unit)`
  by 8 bytes on a 64-bit host; `sizeof(Cpu)` does not change ([README](README.md#mc68060), #192).
- `examples/m68020_fpu.cpp` and a README section show the 68020 with an MC68881 or MC68882 on its Bus. `ftest`, the FPU
  test of Motorola's M68060 Software Package, runs on the 68020 and the 68030 with both chips; the CMake option is
  `YAC68K_FTEST_SA` ([README](README.md#an-fpu-for-the-68020), #89).
- The other response primitives of the coprocessor interface, on the 68020 and the 68030: busy, supervisor check,
  transfer operation word, transfer from instruction stream, evaluate and transfer effective address, write to
  previously evaluated effective address, take address and transfer data, transfer to/from top of stack, transfer
  main processor control register, transfer multiple main processor registers, and transfer status register and
  scanPC. They were protocol violations before. A cpGEN with T0 set is now traced after transfer status register and
  scanPC with DR = 1, also after a wait between two steps; `CpuState::copInternal` has a bit for that (8)
  ([README](README.md#mc68020), #236).
- The 68EC030 (`Model::M68EC030`), in the builds with `YAC68K_WITH_68030`: the 68030 with the access control registers
  AC0 and AC1 and with ACUSR, their PMOVE and PTEST, and no paged translation. They are `tt0`, `tt1` and `mmusr` of
  `MmuRegisters`. `sizeof(Cpu)` does not change ([README](README.md#mc68030), #148).
- `yac68k_bench` also takes the 68030 and the 68040 as its last argument, with `c` for the caches and `m` for the MMU
  (`68040`, `68040c`, `68040m`, `68040cm`) (#149, #175). It ends with an error if the program halts.
  With `68020` and `68030` it also measures the cost of a bus error, as with the 68000 and 68010.
- `yac68k_bench` also takes the 68060: `68060`, with `c` for the caches, `m` for the MMU, or `cm` (#201).
- The core runs fewer host instructions: about 7% fewer on the 68000 with short `run()` calls and long words in fast
  pages, 2 to 4% in a mixed loop, 1 to 3% on the 68010, and about 1% on the 68020 and later (GCC 14, 64-bit Arm). The
  emulated behaviour is the same. `yac68k_bench fixed short` measures that loop, with `run()` calls of 256 cycles (#130).
- The 68020 and the 68030 run 14 to 29% fewer host instructions than before this change (Apple Clang, 64-bit Arm), the
  68030 with its MMU on 5 to 13% fewer; a build with the 68010 and the 68020 is 20 to 26% below 1.1.0 on the 68020
  ([numbers](docs/platforms.md#size-and-speed-of-the-models)). The emulated behaviour is the same, except that the
  internal long word at +$30 of a $B frame no longer has old values in the bytes of the operand that had not been read.
  `sizeof(Cpu)` shrinks by 24 bytes on a 64-bit host (#294).
- The first part of the 68060 (`Model::M68060`), with `YAC68K_WITH_68060` (off by default): it runs as the 68040
  without MMU, caches and FPU, with one supervisor stack, the 68060's MOVEC registers (BUSCR and PCR included), frames
  $0, $2, $3 and $4, no interrupt before the first instruction of a handler, and its line F map. The program supplies
  two objects with `Cpu::set68060()` (`yac68k/m68060.h`, `yac68k/m68060_fpu.h`); the MMU registers are in
  `m68k::Mmu060Registers`, BUSCR and PCR in `m68k::Control060Registers`. `CpuState` version 6 gets `interruptHeld`.
  `sizeof(Cpu)` grows by 16 bytes. The other parts are in the entries of this release ([README](README.md#mc68060), #186).
- The same fast path for the 68060 as for the 68040 (below), also with the store buffer on. `M68060Unit` grows by 1,184
  bytes with 64-bit pointers and 672 with 32-bit ones, to about 22,900 bytes; the other sizes stay (#196).
- A fast path for translated accesses of the 68040, as on the 68030: straight to the host memory of a fast page while the
  cache of the access is off. Clocks, faults, replacement counters and Bus calls stay as they were. `M68040Unit` grows
  by 1,184 bytes with 64-bit pointers and 672 with 32-bit ones, to about 12,600 bytes; `sizeof(Cpu)` stays
  ([README](README.md#mc68040), #169).
- The README has a section for the 68040 ([MC68040](README.md#mc68040)) in the same form as that of the 68030.
  `examples/m68040.cpp` shows the MMU, a copyback page, `Cpu::cacheSnoopRead()` and `cacheSnoopWrite()`, and the FPU
  (#175).
- The README has a section for the 68030 ([MC68030](README.md#mc68030)): how to switch it on, its `Bus`, what is exact
  and what approximate, all choices in one table. `examples/m68030.cpp` shows the MMU, the caches, a page that a bus
  error handler maps, and `Cpu::translate()` (#149).
- The 68030's MMU registers and ATC in `m68k::MmuState` (`Cpu::saveMmuState()`, `loadMmuState()`) and its caches in
  `m68k::Cache030State` (`saveCache030State()`, `loadCache030State()`): loaded after `loadState()`, the CPU continues
  exactly as it would have ([README](README.md#saving-and-restoring-state), #146).
- `Cpu::translate()` for debuggers: the physical address of an access, or why it would fail, without a bus cycle and
  without a change, on every model (on the 68060 with #197, below). `Bus::peek32()`, with a default, reads the
  translation tables for it where there is no fast page
  ([README](README.md#translating-addresses-for-a-debugger), #146, #170).
- The same for the 68040, 68LC040 and 68EC040: `m68k::Mmu040State` (`Cpu::saveMmu040State()`, `loadMmu040State()`),
  `m68k::Cache040State` with the dirty lines (`saveCache040State()`, `loadCache040State()`) and `m68k::Fpu040State`
  (`M68040Fpu::saveState()`, `loadState()`). They don't change `sizeof(Cpu)` or `M68040Unit` (#170).
- The same for the 68060, 68LC060 and 68EC060: `m68k::Mmu060State` (`Cpu::saveMmu060State()`, `loadMmu060State()`) with
  the MMU registers, BUSCR, PCR, the ATCs and the reason of a failed instruction fetch, `m68k::Cache060State`
  (`Cpu::saveCache060State()`, `loadCache060State()`) with the dirty lines and what one instruction leaves for the
  clocks of the next (`VERSION` 1: no release had it before), and `m68k::Fpu060State` (`M68060Fpu::saveState()`,
  `loadState()`). `Cpu::translate()` works on
  them. `sizeof(Cpu)` and `M68060Unit` do not change ([README](README.md#saving-and-restoring-state), #197, #295).
- Burst fills of the 68030's caches (CACR's IBE and DBE, CBREQ / CBACK): a line in wrap order, as `read32()` calls,
  from pages whose bus class has the new `BusClass::termination` 2 (synchronous with burst; 1 is synchronous). CIIN and
  bus errors in a burst as in UM30 6-18 and 6-19. Without such a class every fill stays a single long word, with the
  same calls (a bus error in the first cycle of a fill with IBE / DBE set invalidates the whole line, UM30 6-19). `setBusClass()` refuses a termination other than 0 without `portWidth` 32. `sizeof(BusClass)` grows by
  one byte; `sizeof(Cpu)` and `extensionSize()` stay ([README](README.md#mc68030), #145).
- The 68LC040 and 68EC040 (`Model::M68LC040`, `Model::M68EC040`), in the builds with `YAC68K_WITH_68040`: the 68040
  without its FPU, the 68EC040 also without paged translation and with access control registers. FP instructions take
  vector 11 with frame $4. They need only the `M68040Unit`, `set68040(&unit, nullptr)`, and no library of the FPU.
  `sizeof(Cpu)` does not change ([README](README.md#mc68040), #171).
- The 68030's own times, from MC68030 User's Manual section 11 (heads, tails, the cache and no-cache cases, the data
  cache and wait state rules, the table search formula), in place of the 68020's. An asynchronous bus cycle (a bus
  class with `termination` 0, the default) takes 1 clock more than a synchronous one. `sizeof(Cpu)` grows by 16
  bytes ([README](README.md#time-of-the-68030), #147).
- A fast path for translated accesses of the 68030: an access to a page that an ATC entry has translated before usually
  needs one compare instead of a search of the 22 entries. It goes straight to the host memory of a fast page with a
  32-bit port (a write only if the page's `read` and `write` pointers are the same). Clocks, faults,
  history bits and Bus calls stay as they were. `sizeof(Cpu)` grows by 280 bytes with 64-bit pointers and 192 with
  32-bit ones, in every build ([README](README.md#mc68030), #141).
- The 68030's data cache: 16 lines of 4 long words with logical tags (FC2-FC0), write-through, CACR's ED, FD, CED, CD
  and WA, the read-modify-write rules, and single entry fills, which read the whole long word in cycles of the
  device's port width (UM30 figures 6-5 to 6-10). CIIN for both caches, with `BusClass::cacheInhibit` and
  `Bus::cacheInhibit()` of the 68040. `loadState()` empties both caches of the 68030, as on the 68040; the 68020's
  keeps its entries. `sizeof(Cpu)` grows by 136 bytes, measured on a 64-bit and a 32-bit host (both caches share the
  storage of the 68020's instruction cache, in every build) ([README](README.md#mc68030), #143).
- 68060: MOVEP, CHK2, CMP2, CAS2, the 64-bit MULU.L, MULS.L, DIVU.L and DIVS.L, and misaligned CAS.W and CAS.L take
  the unimplemented integer instruction exception (vector 61), as on the chip; LPSTOP, with its broadcast cycle through
  `Bus::cpuSpaceWrite()` ([README](README.md#mc68060), #187).
- 68060: the FP instructions, FSAVE and FRESTORE, with the FPU of the chip in `M68060Fpu` and the new library
  `yac68k::fpu_060` (`YAC68K_FPU_060_SOURCES`, `YAC68K_FPU_060_SRCS`), which a program that uses the 68060 links. What
  the chip leaves to software takes vector 11 with frame $2 or vector 60 with frame $0; PCR.DFP turns the FPU off
  (vector 11, frame $4). RTE from a frame $3 takes a pending FP exception of a store at once
  ([README](README.md#mc68060), [docs/fpu.md](docs/fpu.md#the-fpu-of-the-mc68060), #190).
- The 68LC060 and 68EC060 (`Model::M68LC060`, `Model::M68EC060`), in the builds with `YAC68K_WITH_68060`: the 68060
  without its FPU, the 68EC060 also without paged translation. Every FP instruction takes
  vector 11 with frame $4, as on a 68060 with PCR.DFP set; bits 31-16 of the PCR read $0431. They need only the `M68060Unit`,
  `set68060(&unit, nullptr)`, and no library of the FPU. `sizeof(Cpu)` does not change ([README](README.md#mc68060),
  #198).
- The 68030's instruction cache: 16 lines of 4 long words with logical tags, CACR's EI, FI, CEI and CI, CDIS
  (`setCacheDisabled()` now also on the 68030), CIOUT from TTx and the ATC. Fills are single long words (bursts: see above).
  The cache shares the storage of the 68020's; `sizeof(Cpu)` grows by 8 bytes ([README](README.md#mc68030), #142).
- The 68030's PMMU instructions: PMOVE (and PMOVEFD) to and from TC, CRP, SRP, TT0, TT1 and MMUSR, PFLUSHA and
  PFLUSH, PLOADR and PLOADW, PTESTR and PTESTW with levels 0 to 7 and an address register, and the MMU configuration
  exception (vector 56, frame $2). The other line F words with coprocessor ID 0 take the line F exception in
  supervisor mode. `sizeof(Cpu)` does not change ([README](README.md#mc68030), #139).
- 68030 address translation: TT0 and TT1, the table search on the bus (FC 5, `busLock`, U and M written back,
  function code lookup, limits, early termination, indirect descriptors) and the 22-entry address translation cache,
  for every bus cycle except CPU space. A fault is a bus error at the logical address. `setMmuRegisters()` flushes the
  cache. `sizeof(Cpu)` grows by 184 bytes ([README](README.md#mc68030), #138).
- The first part of the 68030 (`Model::M68030`), with `YAC68K_WITH_68030` (off by default): it runs as the 68020,
  except that CALLM and RTM are illegal, coprocessor ID 0 is its MMU (its instructions take a privilege violation in
  user mode) and CACR keeps the 68030's bits. Its MMU registers are in the new `m68k::MmuRegisters`, with
  `Cpu::getMmuRegisters()` and `Cpu::setMmuRegisters()`.
  `sizeof(Cpu)` grows by 32 bytes. The other parts are in the entries of this release ([README](README.md#mc68030), #136).
- The first part of the 68040 (`Model::M68040`), with `YAC68K_WITH_68040` (off by default): it runs as the 68020, with
  the 68040's MOVEC registers, bus operands, address errors, trace and privileged line F instructions. The program
  supplies the storage of its MMUs, caches and FPU with `Cpu::set68040()` (`yac68k/m68040.h`, `yac68k/m68040_fpu.h`);
  `setModel()` returns false without it. `Cpu::getMmu040Registers()` and `setMmu040Registers()` reach its MMU registers.
  `sizeof(Cpu)` grows by two pointers. The other parts are in the entries of this release ([README](README.md#mc68040), #158).
- Address translation of the 68040: transparent translation, table search and both ATCs; page faults in frame $7. The
  ATCs are in `M68040Unit` (#163).
- PFLUSH and PTEST of the 68040 (#164).
- The instruction and the data cache of the 68040, with write-through, copyback and noncachable pages, and CINV, CPUSH
  and MOVE16 (#167). The caches are not in `CpuState`: a state saved with dirty lines loses data, and `loadState()`
  empties the caches without a write to memory. New: `BusClass::cacheInhibit` and `Bus::cacheInhibit()`, with defaults,
  `Cpu::hasDirtyCacheLines()`, and `Cpu::cacheSnoopRead()` and `cacheSnoopWrite()` for devices that use the memory
  directly (#168); `Cpu::setCacheDisabled()` works on the 68040 too. `M68040Unit` grows to about 11,500 bytes;
  `sizeof(Cpu)` stays. `extensionSize()` grows by 16 bytes (#166).
- Bus errors of the 68040: the access error with frame $7 and its RTE ([README](README.md#mc68040)). `sizeof(Cpu)`
  grows by 8 bytes (#165).
- `CpuState` version 6, for what the models after 1.1 add: `failedFetch` (#165) and `failedFetchAtc` (#163). `loadState()`
  also accepts versions 4 and 5.
- The clocks of the 68040, from the tables of its manual: the two integer stages and their overlap, the FPU beside
  them, the bus, exceptions and table searches ([README](README.md#time-of-the-68040), #172). Until now it had the clocks of
  the 68020. The bus cycles do not change. `sizeof(Cpu)` stays; `M68040Unit` grows by 16 bytes.
- The FP instructions of the 68040, with its exceptions and the frames $2 and $3. `m68k::M68040Fpu` is in a library of
  its own, `yac68k::fpu_040` (`YAC68K_FPU_040_SOURCES`, `YAC68K_FPU_040_SRCS`) (#159, #161, #162).
- The 68020's bus and address errors: the $A and $B frames, RTE of them continuing the instruction without making a
  completed bus access again, bus errors on instruction fetches taken only when the word is used, and the address
  error of an odd branch target at the end of the instruction. The 68030 takes the same frames;
  the 68040 keeps the 68000's frame until its access error frame. The internal words of $B are the library's own,
  with a version. `sizeof(Cpu)` grows by 296 bytes on a 64-bit host ([README](README.md#cpu-model), #40).
- 68020 and 68030: the exception processing that ends in a double fault takes time, 3 clocks for each of its bus
  cycles on the 68020 and 2 on the 68030, plus wait states. It took no clocks but the wait states (README,
  [68020](README.md#time-of-the-68020) and [68030](README.md#time-of-the-68030)).
- `CpuState` version 6 also adds `failedFetchNext` and `failedFetchLow`, and `failedFetch` holds the first failed fetch
  of the 68020 and 68030 as well (#40).
- The README has a section on the 68020 ([MC68020](README.md#mc68020)): how to switch it on, how it calls the Bus,
  what is exact and what is approximate, and a list of its choices. `examples/m68020.cpp` runs a program with the
  instruction cache off and on; `yac68k_bench` takes a model (`68010`, `68020`, `68020c`) as its last argument (#45).
- The 68020's overlap after a write (`CpuState::overlap`) is cleared by `setRegisters()` and by a change of model,
  also between the 68020 and the 68EC020; `loadState()` takes the state's value (#45).

### Emulated behaviour

- The 68020: a bus error while a long word is read for the instruction cache marks its entry invalid (UM 5-56), as on
  the 68030. Before, the entry kept the long word of another address, which still hit. With F = 1, E = 0 or CDIS the
  entry stays as it was ([README](README.md#mc68020)).
- MC68881 and MC68882: the condition codes of FPSR after an enabled SNAN, OPERR or DZ with an FP register as
  destination are now those of the result without the trap. The register stays unchanged, as before; until now the
  condition codes did too. FCMP and FTST change in the same way. The MC68040 and MC68060 do the same, the MC68060 also
  after an inexact result that is not stored
  ([docs/fpu.md](docs/fpu.md#where-the-manuals-contradict-each-other-or-say-nothing), #280).

## 1.1.0 (2026-12-24)

The MC68010 (in a build with `YAC68K_WITH_68010`, off by default) and the MC68881 / MC68882 as a memory-mapped
peripheral. The 68020 and 68EC020 are in progress: they, and the API that only they use, are outside the rules of
[docs/compatibility.md](docs/compatibility.md) until a release declares them complete (see "In progress" there).
`CpuState` version 5 is fixed with this release; `loadState()` also accepts version 4.

- The 68010: in the library only when that is built with `YAC68K_WITH_68010` (off by default). The vector base
  register, SFC and DFC, exception frames with a format word, all new instructions (MOVEC, MOVES, RTD, BKPT, MOVE from
  CCR), MOVE from SR as a privileged instruction, the timing of UM section 9, the frame of bus and address errors, RTE of
  that frame continuing the instruction, and loop mode ([docs/m68010.md](docs/m68010.md), #81, #98, #105, #108, #110,
  #125, #212). The 68010 runs slower than the 68000 for the same number of emulated cycles (`yac68k_bench fixed <mode> 2000 68010`
  against `68000`, instructions retired): +35 % through the bus, +42 % with fast pages, +35 % with `step()`; per guest
  instruction about +31 %, +37 % and +30 %. The 68000 is unchanged.
- `docs/m68010.md` (the 68010, and what this library chose where the manuals are open) and
  `examples/m68010_paging.cpp` (demand paging with RTE continuing the instruction) (#79).
- `Bus::cpuSpaceRead()` and `Bus::cpuSpaceWrite()`, for the CPU space cycles of the 68010 and later models. They have
  defaults, so a class derived from `Bus` needs no change (#105).
- An MC68881 or MC68882 as a memory-mapped peripheral: `m68k::Mc68881` in `yac68k/mc68881.h`, with FSAVE, FRESTORE,
  exceptions and, if you want them, execution times. It is a library of its own: the CMake target `yac68k::mc68881`,
  `YAC68K_MC68881_SOURCES` in `yac68k.cmake`, `YAC68K_MC68881_SRCS` in `yac68k.mk`. Nothing changes for programs that do
  not use it, except that a build of all of `src/*.cpp` now compiles these files too; use `YAC68K_SOURCES` /
  `YAC68K_SRCS` to leave them out. `Mc68881State::VERSION` and `FpuState::VERSION` start at 1 (#96).
- `Cpu::pc()`: the program counter without copying all registers, the same value as `Registers::pc` after
  `getRegisters()` (#129).
- The first part of the 68020 and 68EC020 (`Model::M68020`, `Model::M68EC020`), with `YAC68K_WITH_68020` (off by
  default): 32 address bits on the 68020, the T0 and M bits of SR with the master and interrupt stack pointers, and
  CACR, CAAR, MSP and ISP in `ControlRegisters` and for MOVEC. Not complete yet ([README](README.md#mc68020), #33).
- The 68020's bus cycles: `Bus::read32`, `Bus::write32` and `Bus::portWidth`, with defaults, called only by the 68020.
  Operands are split into bus cycles by port width and address, and data at odd addresses is no error (#34). The new
  virtual functions change the vtable of `Bus`: recompile code that derives from `Bus` against the new header (a
  library and a program built from different headers do not fit, as for any change of the header).
- The 68020's extension block, in memory from the user: `Cpu::extensionSize()`, `setExtension()`, bus classes
  (`BusClass`, `WaitStates`, `setBusClass()`, `setPageClass()`) with port width and wait states per 64 KB page, and
  `setFastPage32()` for fast pages above 16 MB. `sizeof(Cpu)` grows by one pointer (#34).
- The 68020's addressing modes: scaled index, base and outer displacements, memory indirect. Reserved full extension
  words are an illegal instruction exception. `sizeof(Cpu)` grows by 4 bytes plus padding (8 on Cortex-M3)
  (the address of the current instruction) (#35).
- The 68020's integer instructions: MULU.L, MULS.L, DIVU.L, DIVS.L, DIVUL.L, DIVSL.L, CHK.L, CHK2, CMP2, LINK.L,
  EXTB.L, TRAPcc, PACK, UNPK, and Bcc / BRA / BSR with a 32-bit displacement; CMPI, TST and MOVEM as on the 68020.
  MOVES makes the 68020's bus cycles, and in CPU space one `cpuSpaceRead` / `cpuSpaceWrite` call per operand (size
  up to 4). BKPT executes the instruction that the breakpoint acknowledge cycle returns (#36).
- The 68020's bit field instructions: BFTST, BFEXTU, BFEXTS, BFFFO, BFCHG, BFCLR, BFSET and BFINS, on a data register
  or in memory, where only the bytes that hold the field are read and written (#37).
- The 68020's CAS and CAS2, and `Bus::busLock()`, the bus lock (RMC) around their accesses and those of TAS on
  memory. It has a default that does
  nothing; as with `read32`, the new virtual function changes the vtable of `Bus`, so recompile code that derives from
  `Bus` (#38).
- The 68020's instruction cache and cache holding register: instructions are fetched as aligned long words, the
  cache is used while CACR.E is set, CACR.C and CE clear it (also through `setControlRegisters()`), and
  `Cpu::setCacheDisabled()` is the CDIS input. `CpuState` version 5 adds `holdAddr`, `holdData`, `holdValid` and
  `cacheDisabled`; the entries are saved with `Cpu::saveCacheState()` / `loadCacheState()` and `m68k::CacheState`
  (`VERSION` 1). `sizeof(Cpu)` grows by 536 bytes on a 64-bit host (#41).
- The 68020's CALLM and RTM, with module descriptors of type $00 and $01; type $01 uses CPU space type 1 through
  `Bus::cpuSpaceRead()` / `cpuSpaceWrite()`; a format error of either is traced, as that of RTE (#43).
- The 68020's timing, from the tables of UM section 8: the cache-case time of each instruction and effective
  address, more for code fetched from the Bus and for extra bus cycles, less the overlap after a write. It replaces
  the 2-clock minimum and the 4 clocks per bus cycle. `cycles()` never goes back. `CpuState` version 5 adds
  `overlap` (#42).
- The 68020's timing costs less, with the same results: the usual instructions find their time without the row's
  lookup. Its own cost per `step()` falls from about 94 to about 54 host instructions; `yac68k_bench fixed` on the
  68020 retires 8 % to 13 % fewer instructions. The 68000 is unchanged (#208).
- The 68020's exceptions: frames $0, $1 (throwaway, for an interrupt with M = 1) and $2, written as ascending long
  words, RTE of these frames with the format error for others, and the trace of a change of flow (T0).
  `sizeof(Cpu)` grows by 8 bytes (#39).
- `CpuState` version 5 adds `t0flag`, `mflag`, `otherSsp`, `cacr`, `caar`, and for the 68010's loop mode `loopActive`,
  `loopOp` and `loopStart`. `loadState()` also accepts version 4,
  with these fields 0 (#33).
- `Mc68881::cpuSpaceRead()` and `Mc68881::cpuSpaceWrite()`: its registers on the 32-bit bus of a 68020, as preparation
  for the coprocessor instructions of that CPU (#89).
- The 68020's coprocessor interface: the line F instructions of a coprocessor (cpGEN, cpBcc, cpScc, cpDBcc, cpTRAPcc,
  cpSAVE, cpRESTORE) speak its protocol through `Bus::cpuSpaceRead()` / `cpuSpaceWrite()`, with seven response
  primitives, frame $9 and its RTE. Without an answer to the first access they stay the line F exception. A busy
  coprocessor makes `step()` return between two reads of its response. `CpuState` version 5 adds `copState`,
  `copInterrupts`, `copOp`, `copIrc`, `copInternal`, `copFormat`, `copPc` and `copEa` for that; the 68020 is not complete, so
  these fields may still change, in a later `VERSION`. `sizeof(Cpu)` grows by 16 bytes (#44).
- `docs/compatibility.md` has a section "In progress": the 68020 and 68EC020, and what only they use.

### Emulated behaviour

- The 68000: no change against 1.0.0. SingleStepTests/m68000 passes in full, with the same baselines as 1.0.0.
- The other models are new in this version.

## 1.0.0 (2026-12-24)

The first stable version: the API follows [docs/compatibility.md](docs/compatibility.md) from here on, and
`find_package` accepts the same major version. The MC68000 only; the 68010 and the FPU come in later versions. The
emulated behaviour does not change from 0.1.0.

- A `Cpu` can no longer be copied or moved. To snapshot or duplicate a CPU, use `saveState()` and `loadState()`
  (#62).
- The internal members that were public in `Cpu` (data members whose names end in `_`, the bus access, addressing and
  instruction functions, the opcode table) are no longer part of `Cpu`. They are in `m68k::detail`, which is internal
  (#62, #83).
- CPU models: `m68k::Model`, `Cpu::setModel()`, `Cpu::modelAvailable()` and `Cpu::model()`. `Cpu(Bus*)` is still a
  68000, and the 68000 is the only model available so far (#65).
- `m68k::ControlRegisters` (VBR, SFC, DFC) with `Cpu::getControlRegisters()` and `Cpu::setControlRegisters()`. On the
  68000 they read 0, and `setControlRegisters()` returns false (#83).
- `CpuState` version 3 adds `model`; version 4 adds `vbr`, `sfc` and `dfc` (#65, #83). See [below](#cpustate-versions).
- `setModel()`, `setControlRegisters()` and `loadState()` give a compiler warning when their result is ignored, with
  GCC and Clang, and with MSVC from C++17 (`YAC68K_NODISCARD`; define it to override) (#65, #83).
- `Cpu::endRun()`: a Bus callback can end `run()` after the current instruction (#83).
- Several threads can construct the first `Cpu` at the same time. Bare-metal programs that link without a C++
  runtime now need `__cxa_guard_acquire` / `__cxa_guard_release`, or must build the core with
  `-fno-threadsafe-statics`. With `-fno-threadsafe-statics`, construct the first `Cpu` before other threads construct
  one ([docs/platforms.md](docs/platforms.md#bare-metal), #66).
- A program does not link with a library that was compiled with another `jmp_buf`, or with another size of the CPU state
  for another reason ([docs/compatibility.md](docs/compatibility.md), #101).
- `YAC68K_LAUNDER(p)` can be defined, for a compiler without `__has_builtin` that claims GCC 7 or later but has no
  `__builtin_launder` ([docs/platforms.md](docs/platforms.md#compilers), #62).
- The unused public member `Cpu::traceAtStart_` is removed (#65).
- The comments in `src/` are in English (#50).
- Internal code for a future MC68881/MC68882 FPU ([docs/fpu.md](docs/fpu.md)). It is not used yet: line F opcodes
  still take the line F exception (#51, #63, #64, #70, #82, #88, #92, #95, #99).

## 0.1.0 (not tagged)

The first version: `main` up to commit `e231ac9` (#46). It was never tagged. Programs that used an earlier commit
may see other cycle counts for interrupts with a vector number, STOP and address errors, and other results where
earlier commits were wrong (for example LINK A7, CHK and bus error frames).

- A cycle-counting MC68000 core: the whole instruction set with the cycles of each instruction and the prefetch,
  bus and address errors, double fault, trace, interrupts (autovectored, vectored, spurious, level 7 edge), STOP,
  RESET, and the other exceptions.
- Every bus access is a call to a `m68k::Bus` method, except for memory mapped as a fast page.
- `saveState()` / `loadState()` with `m68k::CpuState`.
- All 317,500 tests of SingleStepTests/m68000 pass. Where the core differs from the manual, the README lists it.
- No C++ exceptions, RTTI or heap. C++11. Replaceable `setjmp` / `longjmp` for targets without a libc.
- Ways to add it: `add_subdirectory`, `FetchContent`, `find_package` after `cmake --install`, `yac68k.cmake`,
  `yac68k.mk`, or the source files. While the version is 0.x, `find_package` accepts only the same minor version.
- CI: GCC and Clang on Linux (amd64, arm64), Apple Clang on macOS (arm64), MSVC and clang-cl on Windows, and a
  bare-metal build for ARM Cortex-M3 run on QEMU.

## `CpuState` versions

`CpuState::VERSION` counts changes of `CpuState`. It is not the library version. `loadState()` accepts the current
value and every value from 4 (1.0.0) on; convert an older state as below, then set `version` to 4.

| | Version 1 | Version 2 (since #11) |
|---|---|---|
| `pc` while stopped | the instruction after STOP | the same |
| `ird`, `irc` while stopped | the two words at `pc` | the STOP opcode (`0x4E72`) and its immediate, the two words at `pc - 4` |

- Version 1 to 2: when the CPU is not stopped, nothing changed. If `stopped` is set, load `ird` / `irc` from the
  words at `pc - 4` and `pc - 2`. This reads the memory saved with the state, so the STOP instruction must still be
  there.
- Version 2 to 3 (#65): set `model` to `m68k::Model::M68000`.
- Version 3 to 4 (#83): set `vbr`, `sfc` and `dfc` to 0.
- Version 4 to 5 (#33, 1.1.0): `loadState()` does it. The fields that version 5 adds (`t0flag`, `mflag`, `otherSsp`,
  `cacr`, `caar`, the cache holding register, the coprocessor and the loop mode fields) are 0, as for a 68000 or
  68010; a version 4 state of another model does not exist.
- Version 5 to 6 (#165, #40, 1.2.0): `loadState()` does it. The fields that version 6 adds (`failedFetch`,
  `failedFetchNext`, `failedFetchAtc`, `interruptHeld`, `failedFetchLow`) are 0; a version 5 state of a 68030, 68040 or
  68060 does not exist.
