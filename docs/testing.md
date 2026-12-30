# Testing and development

## Unit tests

```sh
cmake -S . -B build && cmake --build build
cd build && ctest
```

- `cpu_test`: exceptions, interrupts, STOP, trace, RESET, bus errors, state save/load, `run()` edge cases.
- `cpu_divbcd_test`: DIVU / DIVS cycle counts and ABCD / SBCD / NBCD results and flags. Most expected values are
  register-direct cases taken from [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) (MIT, see
  [THIRD_PARTY.md](../THIRD_PARTY.md)).
- `opcode_test`: the opcode map. Each of the 65,536 opcodes is compared with a table of the 68000 instructions and
  their addressing modes written from the M68000 Family Programmer's Reference Manual, independently of the decoder.
  45,815 are instructions. The 19,721 others (with `ILLEGAL`, 4AFC) are executed, and must take the illegal
  instruction, line A or line F exception.
- `instruction_test`: executes the instruction opcodes (all but the BRA / BSR opcodes with an odd 8-bit displacement),
  each with 8 sets (256 for an instruction with a single opcode) of random registers, memory, flags and extension
  words, in user and supervisor mode. Registers, SR, PC, prefetch, memory writes and cycles are compared with a model
  written from the programmer's reference manual and the timing tables of the MC68000 User's Manual; where the core
  follows SingleStepTests instead (a few cycle counts, LINK A7 and UNLK A7, marked `[SST]` in the source), the model
  does too. Not checked: undefined flags, address errors, the order, timing and function codes of bus accesses,
  execution with T set, BCD instructions on values that are not BCD; the cycles of DIVU / DIVS are only checked
  against a range.
- `address_error_test`: 51 instructions with an odd operand address or branch target, in user and supervisor mode (RTE
  only in supervisor mode), with T clear and set. Registers, frame, memory and cycles are compared with the rules under
  [Address errors](accuracy.md#address-errors). The same for all 256 BRA / BSR opcodes with an odd 8-bit displacement.
  Also an odd exception vector, and an odd PC set by the caller (without the stacked PC, which nothing defines).
- `table_thread_test`: eight threads construct the first `Cpu` of the process at the same time; they must all run the
  same program to the same result, and the opcode table must match the decoder for every opcode. Without the one-time
  guard it fails in most runs, and ThreadSanitizer reports data races; with it, ThreadSanitizer reports none.
- `m68010_test` (with `YAC68K_WITH_68010`): changing the model keeps the state (registers, cycles, interrupt level, fast
  pages), `loadState()` changes the model and a rejected state does not, VBR / SFC / DFC, reset, the format $0 frame of
  TRAP, ILLEGAL and an interrupt, RTE with format $0 and the format error for other formats; MOVEC with each control
  register to and from each register, and with other codes (illegal instruction) or in user mode (privilege violation);
  RTD; MOVE from CCR and MOVE from SR (privileged) to a register and to memory in each mode, with their cycles and bus
  cycles from UM Tables 9-1 and 9-18 and without a read of the operand; MOVES in each size, direction, function code (7:
  the CPU space functions) and general register, with fast pages that must not be used, in each addressing mode with the
  cycles and bus cycles of UM Table 9-16 and the order of the words of a long word, `MOVES An,(An)+ / -(An)`, and its
  faults (user mode, odd addresses, CPU space cycles refused at the first or second word); BKPT with each number and
  each end of its CPU space cycle (answered, refused, the default of `Bus`, `Cpu::busError()`); CLR to an odd address
  (an address error on the write); the format $8 frame of a bus error on writes, reads, fetches, MOVEP bytes (HB) and
  TAS (RM), with its buffers, version, internal words and the five-word limit of the stacked PC, and the 126 cycles of
  the bus and address errors; RTE of that frame after a fault while an interrupt or a trace is stacked, of frames it
  cannot continue (the format error), of frames with less logged data than they need, and of MOVE.L to an odd address
  repaired word by word. Only the documented results: the order of the frame accesses is not given by the manuals.
- `m68010_random_frame_test` (with `YAC68K_WITH_68010`): RTE of format $8 frames that a program has changed. First
  frames with random contents (any field, often a valid version word with the rest random, fault addresses at the end
  of a fast page or in the Bus); then runs of real faults (an instruction of each group that reads or writes memory,
  its address registers around the end of the page, odd or even, in the bus error area or with the high byte set),
  whose handlers change one or two fields of each frame (most often RR) before RTE. Arguments: the number of each
  (300000). The results do not matter; each `step()` has to end, and no access may leave the memory: the page is on
  the heap, so AddressSanitizer finds it (a CI step on Linux, with UndefinedBehaviorSanitizer), and without the
  sanitizer guard bytes after it are checked after each run.
- `m68010_continuation_test` (with `YAC68K_WITH_68010`): every opcode in the supervisor and the user mode, MOVEM to
  registers with masks that hold A7 and MOVES in both directions, run on the 68010 once without a fault, then once for
  each of its bus cycles with that cycle failed, and again with each later cycle failed a second time after the first
  RTE. The handler is an RTE, with RR clear, or after doing the cycle itself with RR set. The registers after the RTE,
  the bus cycles from the faulted one on, and the memory that the instruction writes must be those of the run without a
  fault, and the log must fit the frame. Left out: the opcodes whose run without a fault halts, takes an address error
  or leaves SSP odd or low, and the runs where the frame covers data below SP that the instruction has not pushed with
  -(A7) and that it wrote before the fault or reads after it (docs/m68010.md: the frame overwrites it, as an
  interrupt's would; 16 runs). Its -(A7) operands are compared: the frame goes below them.
- `m68010_push_fault_test` (with `YAC68K_WITH_68010`): a push to -(A7) (MOVE, PEA, JSR, BSR, LINK) with SSP at $8000,
  0, $01000000 and 4, each write of the push failed in turn and done by the handler (RR set), and a later bus cycle
  of the instruction failed again: the registers and the pushed bytes are as without the faults.
- `address_boundary_test`: MOVE and MOVEM with (An)+ and -(An), on A0 and A7, at addresses around $01000000,
  $00000000 and $00FFF000; on the 68000 without faults, and with the 68010 each data cycle failed once in turn. The
  expected values come from the address arithmetic.
- `m68010_exception_test`, `m68010_fault_test`, `m68010_loop_test`, `m68010_timing_test`,
  `m68010_timing_tables_test` (with `YAC68K_WITH_68010`, in `tests/m68010/`): tests of the 68010 written from the
  manuals alone, apart from the core. Each runs in named groups (`--all`, a list of groups, `--no-clocks`); without
  arguments it leaves out the groups listed in `tests/m68010/pending.h`, the features the core does not have yet.
  Whoever adds a feature removes its lines there.
- `opcode_test` also checks the 68010's table in a build with it: the 68000's instructions plus MOVE from CCR, RTD,
  MOVEC, MOVES and BKPT (46,002 opcodes), and the 4-word frame and 38 cycles (UM Table 9-19) for the others. In a build
  with the 68020, 68030, 68040 or 68060 it compares their tables with `kLaterForms` in `tests/opcode_map.h`: what each
  model adds or does not have, written from the PRM and the User's Manuals with the page of each form (50,003, 49,663,
  47,978 and 47,980 instructions). An instruction must not have the illegal instruction, line A or line F handler,
  every other opcode must have the one of its line. A form the core does not have yet is marked `PENDING` there (line
  F until it comes); whoever adds it removes the mark. The
  68030's words of coprocessor ID 0 that are no PMMU instruction, and the 68060's HALT, are `PRIVILEGED`: a privilege
  violation in user mode.
- `sweep_test` (with the 68010 to 68060): every opcode of the 68000's forms (`tests/opcode_map.h`) on each of
  these models in the build, with four sets of operands (three in supervisor mode, one in user mode), compared with a
  68000 in the same build: registers, SR, PC, `stopped()`, `halted()` and the bytes written. The differences that the
  manuals name are written out at the top of the file, with their pages: MOVE from SR in user mode, exception frames
  (their format, the stack pointer after them, and but for the address error the stacked SR and PC), RTE's format
  word, flags left undefined, MOVEM to -(An) with An in the list, the 32-bit displacement of Bcc on the 68020 and later,
  the address error of Bcc to an odd address on the 68040 and 68060 also when it does not branch, and on the 68060
  MOVEP (vector 61) and SR without T0 and with an M that selects no stack. Each opcode has to run to its end on each
  model in at least one set (MOVEP on the 68060: to vector 61), but those Bcc on the 68040 and 68060 (1,778 opcodes
  each, counted apart).
- `m68020_registers_test` (with `YAC68K_WITH_68020`; `tests/m68020/registers_test.cpp`): SR with T0 and M, USP, ISP and
  MSP, the control registers, reset, 32 and 24 address bits, and saving and restoring the state. Written from the
  manuals. Random programs that switch S and M are compared with a small model. `--all` also runs the parts that wait
  for a later step of the 68020; without it they are listed as `pending`.
- `m68030_mmu_model_test` (in every build; `tests/m68030/`): the reference model of the MC68030's MMU
  (`mmu_model.h`) checked against the example trees, flowcharts and access counts of the User's Manual, and against
  40,000 random trees with a bus error at each access. The model was written from the manual, has no code of the library,
  and does not test it: the tests of the 68030 will compare the core with it. Its `Options` list what the manual leaves
  open.
- `m68030_timing_tables_test` (in every build; `tests/m68030/`): the copy of the MC68030's instruction timing tables for
  the tests (`timing_tables.h`, every row of sections 11.6 and 11.7 of the User's Manual) checked against itself, the
  worked examples and the times of table searches. It has no code of the library and does not test it. The rows that
  look like misprints of the manual are listed in the test.
- `m68040_mmu_model_test` (in every build; `tests/m68040/`): the reference model of the MC68040's MMU
  (`mmu_model.h`) checked against the example trees and flowcharts of the User's Manual, all rows of its Table 3-1, and
  40,000 random trees with a bus error at each access. The model was written from the manual, has no code of the library,
  and does not test it: the tests of the 68040 will compare the core with it. Its `Options` and the
  comment at its top list the choices where the manual is open, and what must not be compared.
- `m68060_mmu_model_test` (in every build; `tests/m68040/`): the MC68060 mode of the same model, against section 4 of its
  User's Manual: Table 4-1, failed searches and the FSLW, the bits of TC, PLPA, and 40,000 random trees.
- `m68060_mmu_test` (with `YAC68K_WITH_68060`): the 68060 core against that model: 200,000 random instructions, with the
  accesses of the table searches, the physical addresses of the operands, and the frame of each access error. Every
  opcode below line F on write-protected pages, for RW of the fault status long word. Random programs whose pages come
  and go, against a `Cpu` without translation. Arguments: the number of instructions and the seed.
- `m68060_access_error_test` (with `YAC68K_WITH_68060`): a bus error at each bus access of the opcodes below line F
  (four of the eight registers in bits 2-0, all of them for MOVEM), in user and in supervisor mode, with three kinds of
  extension words: the frame, RTE, and the result of a run without the error. The same with the store buffer, where the
  write is lost, and both again with the caches on. The fault status long word of single instructions, among them the
  operands of the FPU, and the test for a device of UM 8-21, with literal values.
- `m68060_cache_random_test` (with `YAC68K_WITH_68060`): random programs on two `Cpu`s, one with the caches off, the other
  with cache modes and CACR bits that change while it runs, with bus errors, also on pushes and buffered writes, and
  with a device beside it (the snoop functions). The reference is the same core without caches, so it tests the caches,
  not the instructions. Arguments: the number of programs and the first one.
- `m68060_fast_clocks_test` (with `YAC68K_WITH_68060`): random programs on two `Cpu`s, one with fast pages, the other with
  every access on the Bus: the same registers, memory and clocks. With translation, cache modes, wait states, the lock of
  BUSCR, bus errors, interrupts and trace. It says nothing about whether the clocks are right. Arguments: the number of programs and the
  first one.
- `m68060_facts_test` (with `YAC68K_WITH_68060`): what the core keeps about each opcode of the 68060 for the time of its
  instruction (`Fact060` in `src/m68k_core.h`). The table against the function that fills it, for every opcode that runs
  here to the next instruction (45,126), with room left in the table; that no branch has a flag of the other
  instructions whose time varies; and the length of an instruction from its opcode and first extension word against the
  PC after it.
- `m68060_timing_test` (with `YAC68K_WITH_68060`): the clocks of the 68060 by its author: rows and footnotes of the
  tables with hits, the misses of 10.3, misaligned operands, pairs and stalls, the bus and the FPU beside the
  instructions, branches with EBC off and on, exceptions, reset, and that nothing an instruction leaves for the next
  survives `loadState()`, `setRegisters()`, a change of model or `reset()`, while `setCycles()` moves it.
- `m68060_timing_tables_test` (in every build; `tests/m68060/`): the copy of the MC68060's instruction timing for the
  tests (`timing_tables.h`, every row of Table 10-1 to 10-26 of its User's Manual, the stalls and the misses) checked
  against itself, the manual's examples and the exception frames. It has no code of the library and does not test it.
  The rows that look like misprints of the manual are listed in the test.
- `m68060_timing_rules_test` (with `YAC68K_WITH_68060`): the clocks of the 68060 core against these tables and the
  rules of section 10, written without reading the core: each row and addressing mode with hits, the misses of 10.3 with
  0 to 3 wait states, misaligned operands, exceptions, all operation words (with the time of their kind, or a bound;
  those with a memory operand also during a line fill; all after ADDQ to each
  address register, and before TST.L with the registers that they change), buffered writes,
  double faults, synchronizing and FP instructions while the FPU or the bus is busy, caches, translation and fast pages
  on and off,
  the FPU beside the integer unit, stalls together with waits for the bus, the store buffer, a line fill and the FPU
  (examples and random programs against a model of the time line), and random programs with ESS on and off (pairs and stalls), also with `saveState()`,
  `loadState()`, `setRegisters()` and `setCycles()` between two instructions. The choices that it takes from the README
  are in its first lines. Arguments: the number of programs and the first one, and 0 if a stall
  that counts is not to move the instruction's own bus cycles (default 1).
- `m68020_ea_test` (with `YAC68K_WITH_68020`): the addressing modes of the 68020, compared with a simple model written
  from the manual (`tests/m68020/model.h`). Every defined and every reserved extension word in LEA, and random modes in
  MOVE and nine other instructions: registers, memory, and which bytes are read and written with which function code
- `m68020_instruction_test` (with `YAC68K_WITH_68020`): the integer instructions that the 68020 adds or extends, MOVES and
  BKPT, with random operands and addressing modes, compared with the same model. Results that the manual leaves
  undefined are not compared
- `m68020_cpu_space_test` (with `YAC68K_WITH_68020`): the cycles of MOVES and BKPT in CPU space get no wait states from
  the bus classes
- `m68020_coprocessor_test` and `m68020_coprocessor_dialog_test` (with `YAC68K_WITH_68020`): the coprocessor interface,
  written from the manual with a scripted coprocessor on the Bus (`tests/m68020/coprocessor_bus.h`). The first access
  of all 4,096 line F words, with and without a coprocessor; then the dialog of each response primitive, the
  conditional instructions, cpSAVE and cpRESTORE, frames $0, $2 and $9 with RTE, trace, interrupts while the
  coprocessor is busy, bus errors and saving the state in the middle of a dialog. All accesses to the coprocessor are
  compared in their order. `m68030_coprocessor_dialog_test` (with `YAC68K_WITH_68030` as well) runs the dialogs on the
  68030
- `m68020_coprocessor_clocks_test` (with `YAC68K_WITH_68020`; the 68030 too with `YAC68K_WITH_68030`): the clocks of
  coprocessor instructions beside the sums of the tables in UM81 8.5, and the clock at which the coprocessor sees an access; an interrupt inside one;
  with `step()`, `run()` and block memory
- `m68020_coprocessor_fault_test` and `m68020_fpu_fault_test` (with `YAC68K_WITH_68020`; with `YAC68K_WITH_68030` as
  well also as `m68030_...`): each access of a coprocessor instruction fails in turn, and after the handler's RTE the
  registers, the memory and the coprocessor have to be as without the fault. The first one has a scripted coprocessor
  that compares every access, frames, handlers that do the cycle themselves, second faults, failed fetches and damaged
  frames; the second one the MC68881 and the MC68882, a task switch with FSAVE and FRESTORE in the handler, handlers
  that leave the instruction, and on the 68030 operands in absent pages. The same comparison with interrupts instead of
  bus errors is the control
- `m68020_coprocessor_model_change_test` (with `YAC68K_WITH_68020`): a change of model while a coprocessor instruction
  waits, between every pair of models: the instruction is given up and runs again from its first word; `setModel()` to
  the same model changes nothing; `loadState()` into a `Cpu` of any model takes the dialog, or none, from the state
- `m68030_fault_recovery_test` (with `YAC68K_WITH_68030`): short programs across page boundaries, once without a fault
  and again with an invalid page, a write-protected page, a page outside the limit, and a bus error on each bus call,
  table searches included. The bus error handler repairs what its frame names, or does the access itself; registers,
  memory, the MMU registers, other exceptions and data cycles have to be those of the first run, also when a new `Cpu`
  takes over the state after each step. Then single frames, and which faults halt. `--full` runs eight times as many (3
  minutes)
- `m68030_state_test` (with `YAC68K_WITH_68030`): rules that the other tests do not reach: `loadState()` refuses a
  68030 state in which an instruction of coprocessor 0 waits and accepts CDIS on the 68EC020, and `setMmuRegisters()`
  takes a TC whose four index fields are all used
- `m68030_saved_state_test` (with `YAC68K_WITH_68030`): random programs with the MMU and both caches on, more pages than
  the ATC has entries, and faults: one CPU runs on, the other one is saved after each step and loaded into another `Cpu`
  (`CpuState`, `MmuState`, `Cache030State`). Clocks, calls of the `Bus` and all fields of the states are the same after
  every step. Then the states that the load functions refuse
- `m68030_translate_test` (with `YAC68K_WITH_68030`): `Cpu::translate()` on random trees before each access: the answer
  is what the core then does, and what the reference model says about the fault, WP, S and CIOUT; nothing changes, also
  when it is called in the callbacks of the access. Each field in directed cases, fast pages, `Bus::peek32()`, a stopped
  and a halted CPU, the other models
- `m68040_saved_state_test` (with `YAC68K_WITH_68040`): the same as `m68030_saved_state_test` for the MC68040, each time
  into a `Cpu` with an `M68040Unit` and an `M68040Fpu` of its own: copyback pages, the tables among them, MOVE16, CPUSH,
  CINV, PFLUSH, PTEST, FP instructions with exceptions, FSAVE and FRESTORE; fewer steps on the 68LC040 and 68EC040
- `m68040_translate_test` (with `YAC68K_WITH_68040`): `Cpu::translate()` before each access or PTEST on random trees, as
  in `m68030_translate_test`; then with descriptors in the data cache, dirty ones and ones that differ from memory,
  where the access of the core itself is the reference; the random trees also on the 68LC040 and 68EC040
- `m68020_bitfield_test` (with `YAC68K_WITH_68020`): the bit field instructions, compared with the same model: every
  offset and width in a data register and in memory, offsets of all 32 bits, and that only the bytes of the field are
  read and written (BFINS may leave out the read of a byte that it replaces completely)
- `m68030_translation_test` (with `YAC68K_WITH_68030`): the 68030's address translation (TTx, the table search, the
  ATC, TAS / CAS / CAS2), each case against a list of Bus calls computed by hand from the User's Manual
- `m68030_model_comparison_test` (with `YAC68K_WITH_68030`): the same against the reference model, on 20,000 random
  trees with 12 reads and writes each, some with a bus error in the search: the accesses of the search with their
  values between the lock calls, the bus error or the physical address. The model's options are set to the core's
  choices; the runs that its other defaults would change are counted, not checked
- `m68030_model_access_test` (with `YAC68K_WITH_68030`): the same comparison for the accesses that one does not
  make: bytes, words, misaligned operands and operands across a page, PS 8 to 15, random TT0 / TT1, MOVES with
  random SFC / DFC, and TAS, CAS and CAS2 in their bus lock; the bus calls come from the same instruction on a 68030
  with translation off
- `m68030_icache_test` (with `YAC68K_WITH_68030`): the 68030's instruction cache, from the User's Manual: fills and
  hits by the code reads of a loop, the line of four long words under one tag (another tag replaces it, the same tag
  fills one long word), FC2 in the tag, EI, FI, CEI at any index without a tag compare, CI, CDIS, reset, a change of
  model to and from the 68020, stale code after a data write, a bus error in a fill, hits without a table search, CIOUT
  from a page descriptor, from TT0 and TT1 (ORed when both match), and the choice for an ATC entry with B
- `m68030_dcache_test` (with `YAC68K_WITH_68030`): the 68030's data cache and cache inhibit, from the User's Manual:
  the bus cycles of single entry fills for each port width (figures 6-5 to 6-10), hits and misses per long word, FC
  in the tag, MOVES and PC-relative operands, the write examples of figure 6-4 with WA = 0 and 1, FD, CD, CED, reset,
  a change of model, stale data, bus errors in the operand, in the rest of a fill and in a write, TAS and CAS, CIOUT
  from a page and from TT0 (also a write hit under CI), a fault of a write, table searches, CIIN from the bus
  class, a fast page and `Bus::cacheInhibit()` for both caches, and bursts of both caches: `BusClass::termination`,
  the wrap order, when CBREQ is asserted, operands inside and across lines, a fast page, CIIN on the first part of an
  operand and on each later cycle of a burst, a bus error on each cycle, and nothing invalidated without a bus cycle
- `m68030_fault_test` (with `YAC68K_WITH_68030`): the 68030's bus and address errors, from the User's Manual: the
  fields of the frames $A and $B, with logical addresses; what the handler supplies in the input buffer and the stage
  images; skipped and used prefetch faults; which faults halt the processor and which are ordinary bus errors in another
  exception; RTE's checks of the frame; failed table searches; a paging handler as a program; bursts.
  Also both caches in the handler and after RTE: which long words of a burst are valid, and which are read again.
- `m68030_continuation_test` (with `YAC68K_WITH_68030`): each Bus call of 45 programs fails in turn, on every port width
  and alignment, with and without the MMU and the caches, and after RTE (the CPU runs the cycle again, or the handler
  did it) registers, memory and the later bus cycles are those of the run without the fault. Then all pages of the
  program are absent or write-protected, and a handler finds them by the frame alone.
- `m68030_fast_path_test` (with `YAC68K_WITH_68030`): random programs with and without the fast path of translated
  accesses: after each instruction the same registers, clocks, ATC entries, history bits and Bus calls, and the
  same memory at the end. The programs change TC, TT0, TT1 and the root pointers
  with and without FD, flush and load the ATC, use more pages than it holds, switch the caches, reset, and change the
  fast pages, bus classes and extension block, also in a Bus callback. A quarter of them also runs without fast pages
- `m68030_cmp2_test` (with `YAC68K_WITH_68030`): N, Z, V and C after CMP2 against 6336 results of a real MC68030
  (`tests/m68030/cmp2_measured.h`), and CHK2 with the same flags, also in the SR that its exception stacks. The
  68020 and the 68040 leave N and V
- `m68030_host_cycle_test` (with `YAC68K_WITH_68030`): random programs with bus classes on three machines: with fast
  pages, through the Bus, and a reference through the Bus that no short way serves (the port widths come from
  `portWidth()`, and TT1 is enabled). After each short `run()` the same registers and clocks, without fast pages also
  the same reads and writes of the Bus at the same clocks, then the same saved state and caches, at the end the same
  memory. At least three of the eight classes are 16-bit ports, one for each value of `cacheInhibit`. On the 68030
  (with and without translation), 68EC030, 68020 and 68EC020. Also single long words in a page with a 16-bit port: one
  whose translation ends between its two words, and ones where the callback of the first word sets a fast page (for
  both privilege levels or one), adds clocks or reads the registers; and writes that TT0 translates with CI, which
  leave the data cache alone
- `m68030_blocks_test` (with `YAC68K_WITH_68030`): `Cpu::setBlockMemory()`. Two CPUs run the same random programs, one with
  the memory and one without it. Compared are each call of the Bus with the clock, `pc()` and the registers in it, and
  after each `run()` the saved states of the CPU, the MMU, both caches and the FPU, at the end the memory. The programs have loops, calls, exceptions,
  instructions of an MC68882 with and without its time (also in loops a little longer than the instruction cache),
  writes into their own code, and every value of CACR; the Bus fails, adds cycles, asks for interrupts, ends the run, changes
  fast pages and writes into the code. Between two runs long words of the instruction cache are lost, which no
  program can do. Also operands on ports of each width, with what a callback may do in them, and a callback that leaves
  `run()` in each kind of them, every
  instruction word in a loop and at the end of a page, FPU instructions that a block fetches from the Bus, more code than the memory has room for,
  and the stack that a long `run()` needs. `m68030_blocks_test COUNT FIRST CLOCKS` runs other programs, with at
  most so many clocks in a `run()`
- `m68030_blocks_*_test`: other tests of the 68030 again, where each `Cpu` has this memory (`tests/m68030/with_blocks.h`)
- `m68030_pmmu_test` (with `YAC68K_WITH_68030`): the PMMU instructions, from the User's Manual and the PRM: every
  command word with a control and a non-control address mode against the PRM's formats (line F or not, the exact number
  of instructions), privilege violations, PMOVE of each register both ways with its masks and flush, the MMU
  configuration exception and its frame, PFLUSH by function code, mask and address, PLOAD with and without
  translation, PTEST at level 0 and down the tables (MMUSR, N, the address register, bus errors, limits, S, WP, M,
  indirect descriptors, FC lookup), and searches with TC values that PMOVE cannot enable
- `m68020_module_test` (with `YAC68K_WITH_68020`): CALLM and RTM, compared with the same model: every option, type,
  register, number of arguments and access status, the module frame, and the accesses to the access level hardware;
  also with the descriptor at (A7)
- `m68020_coprocessor_forms_test` (with `YAC68K_WITH_68020` or `YAC68K_WITH_68030`): every coprocessor instruction
  word of IDs 1 to 7 on the 68020 and the 68030 in the build, run to its end with the condition true and false, with
  only the coprocessor of the word's ID present: cpScc and cpDBcc against ST / SF and DBT / DBF on a 68000, the
  effective address of cpSAVE and cpRESTORE against LEA (the format word written or read there), the branches and
  traps from the PRM (cpTRAPcc's frame $2 whole)
- `m68020_timing_test` (with `YAC68K_WITH_68020`): the clocks of the instructions, exceptions, interrupts and traces
  against a copy of the tables in the User's Manual: in the cache, without it, after a write and with wait states; the
  worked examples; RTE of every frame, also behind throwaway frames; instructions of a scripted coprocessor, and line F
  without one; the overlap in `CpuState`; and that `Cpu::cycles()` never goes back, also with faults, STOP and a halted
  CPU
- `m68030_ec_test` (with `YAC68K_WITH_68030`): the MC68EC030, from the Programmer's Reference Manual: every command word
  of coprocessor ID 0 and every operation word in both modes, PMOVE of its three registers with each bit, 100,000 PTEST
  against a match written from the manual, cache inhibit, no translation, `setModel()` and `loadState()`,
  its caches and registers in `Cache030State` and `MmuState`, and `translate()`
- `m68030_timing_test` (with `YAC68K_WITH_68030`): the clocks of the 68030 against the copy of the tables in the User's
  Manual (`timing_tables.h`): every instruction row with every address row, in the cache, after an instruction with a
  tail, with wait states and asynchronous cycles, with data cache hits and without the caches, and the tail that each
  instruction leaves; the table searches of its section 11.7, also with early termination and indirect descriptors; the
  worked examples; operands that are not aligned, narrow ports and bursts; and the tail in the saved state
- `m68030_measured_clocks_test` (with `YAC68K_WITH_68030`): short sequences in a loop, all in the caches, beside the clocks
  measured on an X68030, a real MC68030 with an MC68882. Where the core, the manual and the measurement agree, all three
  have to be the same. FCMP, FADD, FSUB and FMUL have to be as the manual says, and the rest as the
  [README](../README.md#the-68030-beside-a-real-one) says that the core is. By `step()` and `run()`, through the Bus, in
  fast pages and with `setBlockMemory()`; the sequences without the FPU with bus cycles of 2, 3, 4, 5 and 12 clocks
- `m68040_fast_path_test` (with `YAC68K_WITH_68040`): the same as `m68030_fast_path_test` for the 68040, on the same
  machine (`tests/m68030/fast_path_machine.h`): pages of 4 and 8 KB, the four TTRs, PFLUSH, PTEST, CINV, CPUSH, MOVE16
  and both caches. It compares both ATCs, the replacement counters, the tags of the
  caches and, after each 50 instructions, their data
- `m68040_model_test` (with `YAC68K_WITH_68040`): the MC68040 as a model: every first word against the 68030 (in builds
  that have it) and with T1 and T0, but for the instructions that have no function yet; MOVEC with every code and bit,
  reset, `set68040()` and `setModel()`, the MMU registers, exception frames, address errors, RTE, interrupts, the split
  of misaligned operands, CAS, CAS2, MOVES and BKPT
- `m68060_state_test` (with `YAC68K_WITH_68060` and `_68040`): a fetch that failed on the 68040 and fails again on
  the 68060 after `setModel()` or `loadState()` (frame $4 with the PC of that instruction), and `CpuState::cacheDisabled`,
  which `loadState()` keeps on the 68040 and 68060 and refuses on the 68000, as `setCacheDisabled()` does.
- `m68060_lc_ec_test` (with `YAC68K_WITH_68060`): the MC68LC060 and MC68EC060, in a program without the library of the
  FPU: setModel(), the registers, the PCR and the saved state, frame `$4` of every kind of FP instruction in both modes,
  RTE, a bus error on the pointer of an operand, and reset. `m68060_lc_ec_compare_test`: the two against a 68060 with
  PCR.DFP set, for every line F word (the FP instructions with 527 second words): the same registers, bus cycles and
  clocks.
- `m68060_registers_test` and `m68060_exceptions_test` (with `YAC68K_WITH_68060`): the MC68060 as a model, written from
  the M68060 User's Manual by an author who did not know the code. The first: MOVEC with every code in both modes and
  with every bit, every value of the SR by each way to write it, the one supervisor stack pointer, reset, the PCR's
  revision, `set68060()` and `setModel()`, the get and set functions and the saved state. The second: the frames `$0`
  and `$2` of every exception, RTE of all 16 formats, address errors, every first word with trace, interrupts (none
  before the first instruction of a handler), the order of exceptions, the line F words, every other first word against
  the 68040 (in builds that have it), BKPT, CAS, MOVES and the split of misaligned operands. Both list their choices,
  and what they leave out because the manual does not say it or because it comes later: frames `$3` and `$4` are only
  read, by RTE.
- `m68060_fp_software_test` (with `YAC68K_WITH_68060` and `YAC68K_WITH_68020`): programs on the MC68060 with a small
  floating-point support package (`tests/m68060/fp_software.h`), written only from the manuals. It does what the chip
  leaves to software (vectors 11, 55 and 60) and gives the results after an overflow, an underflow and an enabled
  exception (vectors 49 and 51 to 54). The same program runs on an MC68020 with the library's MC68881: results, FPSR,
  and what the user's handlers see must be the same. Literal cases, and 15,000 random programs with trace, and with
  changes of tasks between any two instructions, also of the handlers: those of `m68040_fp_software_test`, and what only
  the MC68060 leaves to software. FMUL with a normalized result and the exponent 0 is the exception: the accrued UNFL
  bit of FPSR cannot be corrected. Motorola's package is not used.
- `m68060_unimplemented_test` (with `YAC68K_WITH_68060`): what the MC68060 leaves to software, written from its User's
  Manual in the same way. Every form that takes vector 61 changes nothing and reads no operand (MOVEP, CHK2, CMP2,
  CAS2, MULx.L and DIVx.L with 64 bits, misaligned CAS), and the forms beside them run or are illegal. LPSTOP: the
  broadcast cycle, SR, privilege, trace, interrupts, reset and the saved state.
- `m68060_integer_software_test` (with `YAC68K_WITH_68060`): programs on the MC68060 with software for the integer
  instructions that it does not have. The handler of vector 61, `tests/m68060/integer_software.h`, is written from the
  manuals: MC68060 code saves the registers and makes each operand access with MOVES, for CAS2 and misaligned CAS
  between writes to BUSCR; the calculation is C++. Random programs with interrupts and trace have to give the same
  registers, flags, memory and exceptions as on the MC68020 and MC68040 of the build, and literal cases the results of
  the PRM. The test fails if it has not compared every program; in a build without the other two models, only the
  literal cases have expected results.
- `m68060_saved_state_test` (with `YAC68K_WITH_68060`): random programs on two MC68060. One runs on, the other one is
  saved after each step and loaded into another `Cpu`; clocks, calls of the `Bus` and registers stay the same, also
  with STOP, LPSTOP, trace, interrupts, bus errors, BUSCR and FP instructions. An instruction fetch that fails, for each
  cause in the fault status long word. States that are damaged, impossible, of an older version or of another model. The
  states of the MMU, the caches and the FPU are saved and loaded with them.
- `m68060_saved_state_fields_test` (with `YAC68K_WITH_68060`): `Mmu060State`, `Cache060State` and `Fpu060State`
  field by field: which values are accepted and refused, that a refused state changes nothing, and that a load alone
  brings back BUSCR, PCR, the MMU registers, the ATCs and dirty lines. Programs of pairs, stalls and traps, saved and
  loaded after each step, take the same clocks. The first two also on the MC68LC060 and MC68EC060;
  the latter refuses each ATC entry.
- `m68060_translate_test` (with `YAC68K_WITH_68060`): `Cpu::translate()` for reads and writes with each function code on
  random trees with random bits in TC, against the reference model of the MMU, and against the accesses of MOVES and
  PLPA in the core. Then every field after the faults that end a search early, and descriptors that cannot be read, also
  on the MC68LC060; and the MC68EC060, which has no table search.
- `m68040_access_error_test` (with `YAC68K_WITH_68040`): bus errors of the 68040, written from the M68040 User's Manual
  by an author who did not know the code. Each data access of every opcode (several extension words, both modes, traced
  too), of the FPU's instructions and of tables of cases with known accesses fails in turn; a handler does the
  write-backs with nothing but frame `$7` and returns with RTE, and registers and memory have to be those of a run
  without the fault. The whole frame, the registers in the handler and the bus calls are compared too. Failed
  instruction fetches (used and unused words), RTE of frames made by hand (CP, CU, CT, CM), double bus faults. The
  choices of yac68k are listed at the top of the file.
- `m68040_mmu_test` (with `YAC68K_WITH_68040`): the address translation, PFLUSH and PTEST of the 68040, written from
  the M68040 User's Manual and the Programmer's Reference Manual by an author who did not know the code; the choices of
  yac68k are marked in the file. Literal cases; 300,000 random instructions on random
  tables next to the reference model `tests/m68040/mmu_model.h`, compared in table accesses, physical addresses,
  registers, memory and frame `$7`, with bus errors in table searches; and 1,500 random user programs in pages that
  become invalid or protected between two instructions, which have to end as without translation.
- `run_control_test`: `endRun()` from each kind of callback (reads, writes, TAS, `interruptAck()`,
  `resetDevices()`, followed by `busError()`, with a trace exception) and outside `run()`, compared with the same
  program run by `step()`; and when interrupts are taken: a level raised or lowered inside an instruction, level 7
  edges, the mask lowered by MOVE / ANDI / EORI to SR and RTE or raised by ORI to SR, a higher level during the
  processing of an interrupt, STOP, and `loadState()` with an interrupt to take or the halted state.
- `trace_test`: the trace exception after executed instructions and after those that force an exception, none after
  illegal, privilege-violating or aborted ones, its order relative to interrupts, STOP, changes of T, single-stepping
  with RTE.
- `bus_order_test`: order and timing of the bus accesses for the 43 combinations of instruction, size and addressing
  modes (of 1,406) that SingleStepTests do not run to the end
  ([Combinations](#combinations-of-instruction-and-addressing-mode)).
- `cpu_api_test`: fast pages, `waitingInStop()`, the halted state, spurious and autovectored interrupts,
  bus error frames, `run()` across a bus error, `loadState()` checks, `pc()`.
- `saved_state_bytes_test`: every save function writes all fields of its struct, and no byte between them or
  after the last one. Every field has to be in the lists of the test.
- `leave_callback_test`: programs of which each call to the Bus once leaves `step()`, `run()`, `reset()` or a snoop
  function for good, by `longjmp()` or a C++ exception; then a bus error in an operand, a fetch, an acknowledge cycle or the
  frame of an interrupt, which has to be taken as usual. On every model, with caches, table searches, a coprocessor, the
  MC68881, CALLM, RESET, loop mode, bus errors before it, and block memory. With `all` it runs every combination (a minute
  or more). The exceptions only run where the library has unwind tables by default; elsewhere, for example on macOS, build
  it with `-funwind-tables` and the test with `-DCAN_THROW=1`.
- `fpu_arith_test`: the arithmetic of the MC68881/MC68882 (`src/fpu_*.cpp`, see
  [fpu.md](fpu.md)): cases from its User's Manual, and a checksum over 20,000 generated cases.
- `fpu_test`: the registers and command words of the same FPU (`src/fpu.cpp`): all 65,536 command words against a table
  written from the manual, control registers, FMOVEM, reset and saved state, every operation
  against a direct call of the arithmetic, exceptions, conditions, and a checksum over a generated sequence of commands.
- `fpu_clocks_test`: the execution times (`src/fpu_clocks.cpp`) against the detailed tables of the manual, for all formats
  and types of operands, and against its table of typical times.
- `mc68881_test`: the MC68881 as a peripheral (`src/mc68881.cpp`): the first responses to all 65,536 command words
  against a table written from the manual, 100,000 generated instructions through a driver against the FPU used
  directly (every operation with every format and register as the source, and every kind of move, runs to its end at
  least once), every access in every phase of the dialogs, exceptions, saved state in the middle of dialogs, the
  frames of FSAVE and FRESTORE, with another program between any two accesses and with damaged frames, the MC68882,
  and a checksum.
- `fpu_040_test`: the FPU of the MC68040 without a CPU (`src/fpu_040.cpp`), written from the M68040 User's Manual by an
  author who did not know the code. `tests/fpu_040_model.h` is a model of the whole unit with an exact arithmetic of its
  own; where the manual is open, the choice is marked. All 65,536 command words, every operation with every pair of
  operand types and every FMOVE to memory with exceptions off and on, tables of literal cases with all fields that FSAVE
  stores (among them bits far below the 67 bits of the intermediate result), pending exceptions, conditions, and
  1.5 million generated steps on one FPU. State frames (`src/fpu_040_frame.cpp`): all format words, literal frames,
  random frames, and in the generated steps a change of tasks at any point that the program must not notice.
- `m68040_fpu_core_test` (with `YAC68K_WITH_68040`): the FP instructions in the core, against a model of the whole
  instruction (`tests/m68040/fpu_core_model.h`) written from the manuals by an author who did not know the code. Literal
  cases for each exception with its frame, then 600,000 random instructions on one FPU: random command words, addressing
  modes, conditions, FSAVE, FRESTORE, RTE and trace, many with a bus error at any byte that the instruction uses, and
  with a change of tasks in between that the program must not notice. At the end every line F word, and the command
  words with every addressing mode (one for all that differ only in the FP register or in bits without a function), on
  an MC68LC040 next to the MC68040: which words are FP instructions, and the addresses in frame `$4`. Saved states
  between the MC68040 and the two models without an FPU
- `m68040_lc_ec_test` (with `YAC68K_WITH_68040`): the MC68LC040 and MC68EC040, in a program without the library of the
  FPU. Frame `$4` of every kind of FP instruction and its RTE, faults and resets without an FPU, the access control
  registers, and what the MC68EC040 does not do: table searches, 8 Kbyte pages, PFLUSH, PTEST
- `m68040_fp_software_test` (with `YAC68K_WITH_68040` and `YAC68K_WITH_68020`): programs on the MC68040 with a small
  floating-point support package (`tests/m68040/fp_software.h`), written only from the manuals. It finishes
  unimplemented instructions, unsupported operands, overflow, underflow and FMOVE to an integer from the stack frame,
  what FSAVE stores and FPIAR, and calls the user's handler and the trace handler. The same program runs on an MC68020
  with the library's MC68881 on its coprocessor bus: results, FPSR, and what the user's handlers see must be the same,
  except where the chips differ (listed at the top of `tests/fp_software_programs.h`, which has the programs and the
  comparison for this test and that of the MC68060). In one case, marked `statusBefore`, the package gets
  FPSR from before the instruction, which a real handler does not have ([fpu.md](fpu.md#the-fpu-of-the-mc68040)).
  The comparison cannot see: the arithmetic of the emulated instructions, which both sides take from the same code; EXC
  in FPSR as the hardware leaves it with vectors 11 and 55; the time; and fields of the state frame that the package
  does not read, such as DTAG, CU_SAVEPC and FPIARCU. `fpu_040_test` and `m68040_fpu_core_test` check these, except the
  time.
  Literal cases, and 15,000 random programs, half of them with changes of tasks between any two instructions, also of
  the handlers. Motorola's package is not used
- `m68040_cache_test` (with `YAC68K_WITH_68040`): the caches of the MC68040, from section 4 of its User's Manual by an
  author who did not know the code. Tables 4-3 and 4-4 row by row, line fills, pushes and their order on the bus,
  exceptions, locked accesses, table searches, cache inhibit, and bus errors in each long word of a fill or push with the
  frame. 48,000 random accesses against a model of the data cache (`tests/m68040/cache_model.h`), and random programs in
  all cache modes, half of them with bus errors, that must end as the same program without caches
- `m68040_timing_test` (with `YAC68K_WITH_68040`): the clocks of the 68040. The tables of its User's Manual, section 10,
  are in `tests/m68040/timing_tables.h`, typed from the pages by themselves and not from the core. Every row and
  addressing mode runs from the caches after an empty and after a full pipeline, and what it leaves to the next
  instruction is measured. Then the examples of the manual's figures, the bus (misses, lines, writes, pushes, table
  searches), the FPU's times and its work beside the integer unit, exceptions, and a run of all first words
- `m68040_cache_ops_test` (with `YAC68K_WITH_68040`): CINV, CPUSH and MOVE16 of the MC68040, from the manuals in the
  same way. Every scope and cache with clean and dirty lines, MOVE16 with every state of both lines and in every cache
  mode, each form with A7 and a bus error in each long word, page faults, and random operations, half of them with bus
  errors, against a memory without caches
- `m68040_snoop_test` (with `YAC68K_WITH_68040`): `cacheSnoopRead()`, `cacheSnoopWrite()` and `setCacheDisabled()` on
  the MC68040, from its User's Manual and the description of the functions: ranges over lines with every mix of dirty
  long words, a bus error in each write, calls inside a Bus callback, and a random program with a device beside it
- `fpu_060_test`: the same for the FPU of the MC68060 (`src/fpu_060.cpp`), written from the M68060 User's Manual.
  `tests/fpu_060_model.h` uses the arithmetic of the other model; the two choices that a test on a chip may change are
  one function each there. State frames and changes of tasks are included.
- `m68060_fpu_core_test` (with `YAC68K_WITH_68060`): the same as `m68040_fpu_core_test` for the MC68060, against
  `tests/m68060/fpu_core_model.h`: also vector 60, the FPU disabled by PCR.DFP (frame $4) and the state frames of three
  long words. `tests/m68040/fpu_core_tools.h` has the bus and the random operands for both.
- `fpu_oracle_test`: the same arithmetic, 5 million generated cases against [GNU MPFR](https://www.mpfr.org/) and, on
  x86-64, those that are comparable also against the x87 FPU. Added only with `-DYAC68K_FPU_ORACLE=ON`; needs MPFR 4.1
  (LGPL), which nothing else uses. Many operands are next to the hard places: table entries and the midpoints between
  them, multiples of pi/4, 1 for the logarithms, the ends of the range, denormalized numbers. Every result must be equal
  to MPFR's; for the constants of FMOVECR that are not the rounded exact number on a real MC68882 (`$0B`, `$0C` and
  `$0E` in extended precision), to MPFR's rounded as the chip has them. If a transcendental function
  ever differs because the exact value is too close to a rounding boundary (see
  [fpu.md](fpu.md#transcendental-functions)), that operand is recorded as a known case with its reason; the comparison
  is not loosened. There is none so far. The forms of the MC68040 that round to single or double precision
  whatever FPCR says are compared too. The x87 part needs a real x86-64 processor: an emulated x87 may round wrongly.
- `fpu_accuracy_test`: measures the error of the transcendental functions before the final rounding, also against MPFR and
  with the same option.
- `tests/fpu_decimal_proof.py` (not a ctest test; Python 3, runs in CI): proves that the conversions from and to packed
  decimal round correctly for every operand. `tests/fpu_reduction_proof.py` does the same for the reduction of angles.
- `hello`, `board`, `mc68881`, `fastpages_savestate`, `m68020_example`, `m68030_example`,
  `m68040_example`, `m68060_example`, and with the 68010 `m68010_paging`: the examples.
- `yac68k_bench` (not a ctest test): run speed (`run()` through the bus and with fast pages, `step()` per instruction)
  and the cost of a bus error ([Compilers](platforms.md#compilers)). `yac68k_bench fixed bus|fast|step|slices|short|game|through
  [M cycles] [model]` runs a fixed amount of work instead (`run()` through the bus, `run()` with fast pages, `step()`
  with fast pages, `run()` calls of 2560 cycles with fast pages, a loop of long words with fast pages and `run()`
  calls of 256 cycles, or a compiled program, `tests/bench/game.c`, with fast pages and `run()` calls of 2560 cycles, in
  copyback pages or, with `through`, in write-through pages and with its stack at 4n + 2), to
  compare two builds or two models by the instructions retired (`/usr/bin/time -l` on macOS, `perf stat` on Linux),
  which a busy machine disturbs less than the time. The model is 68000 (the default), 68010, 68020, 68030, 68040 or 68060.
  `68020c`, `68030c`, `68040c` and `68060c` have the caches on, `68030m`, `68040m` and `68060m` the MMU, `68030cm`,
  `68040cm` and `68060cm` both. `68060cs` and `68060cms` have the store buffer, the branch cache and superscalar
  dispatch on too. Do not compare the forms of one model with each other by `fixed`: their cycles per
  instruction differ. The 68030 and the 68060 get 2 Mbytes for decoded instructions (`setBlockMemory()`), and none with
  `NO_BLOCKS=1` in the environment.
- `yac68k_fpu_bench` (not a ctest test): the speed of the FPU, single instructions and whole dialogs of the peripheral
  ([Speed](fpu.md#speed)).
- `yac68k_mmu_bench` (with `YAC68K_WITH_68030` or `YAC68K_WITH_68040`; not a ctest test): the speed of these models with
  the MMU off and on, and on without the fast path of translated accesses, each through the Bus and with fast pages, the
  caches off and on.
- `sst`: the [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) comparison below. Added only when
  the test data is given with `YAC68K_SST_DIR`.
- `itest`: `itest` of Motorola's M68060 Software Package on the 68020 (64-bit multiply and divide, CMP2 / CHK2,
  MOVEP, addressing modes, CAS, CAS2; [THIRD_PARTY.md](../THIRD_PARTY.md)). `tests/itest/fetch.sh` downloads the image
  at a pinned commit and checksum; the test is added only when it is given with `-DYAC68K_ITEST_SA=FILE` (with
  `YAC68K_WITH_68020`). It was written for the 68060's emulation package, so it is a cross-check of the 68020, not a
  reference: the main tests of each 68020 instruction are the models written from the manuals.
- `m68020_fpu_context_test` (with `YAC68K_WITH_68020`): two programs of FPU instructions on the 68020 with the library's
  MC68881 and MC68882 and with execution times. An interrupt before each step, also while the CPU waits for the FPU,
  whose handler saves the FPU (FSAVE, FMOVEM), uses it for itself and restores it: the results stay the same, and a
  pending exception comes once. After each step a second machine loads the saved states and ends with the same results
  in the same clock.
- `ftest`: the FPU test of the same package on the 68020 and the 68030, those in the build, with the library's MC68881
  and MC68882, without and with execution times: FMUL, FABS, FADD, FDIV, FSIN, FTAN, FMOVECR, FScc, FDBcc, FTRAPcc,
  FMOVEM, immediate, packed, denormalized and unnormalized operands, and the six arithmetic exceptions. The script above
  downloads it too; the test is added with `-DYAC68K_FTEST_SA=FILE`. Two kinds of results are not as the MC68060
  has them; the runner lists each with its reason, and fails if one is missing or another one comes: FPIAR while all
  exceptions are disabled, and FSIN of pi. `ftest` enables the exceptions, but never lets one be taken; `m68020_fpu_test`
  and `m68020_fpu_context_test` do.

What the expected values rest on, where SingleStepTests/m68000 has no data:

| Area | Basis |
| --- | --- |
| Trace: when, stacked SR and PC, order with other exceptions, 34 cycles | User's Manual 6.2.3, 6.3.8, Table 8-14 |
| Trace and STOP | Programmer's Reference Manual (STOP); that the stacked SR is the operand and the stacked PC the next instruction follows from the general rule |
| Order of the bus accesses of the trace exception | analogy with TRAP and the other exceptions in the data |
| Interrupts: frame, mask, 44 cycles | User's Manual 6.3.2, Table 8-14 |
| Order of the bus accesses of an interrupt | Figure 5-11 for the acknowledge cycle, the rest by analogy; idle cycles approximate |
| 4 more cycles for an autovectored interrupt | approximation |
| Bus errors: frame, status bits, access address, IR (the first word of the instruction) | User's Manual 6.3.9 |
| Bus errors: exact stacked PC (the manual generally gives a range), IR for MOVE to -(An), cycles | analogy with the address errors in the data |
| Address errors: odd exception vector, odd stack pointer | inferred ([Address errors](accuracy.md#address-errors)) |
| Bus accesses of the 43 combinations in `bus_order_test` | inferred from the same operands in other combinations; totals from section 8 |

`-DYAC68K_CHECK_ATTENTION` (a debug option for hosted builds) checks, before each instruction, that the flag the core
tests there (`attention_`: halted, stopped, an interrupt to sample or take, `endRun()`) matches the state it is
computed from, and aborts if it does not. CI runs the unit tests and SingleStepTests with it in one job
(`sst (ubuntu-latest, gcc-check-attention)`).

## Sanitizers

CI runs the unit tests, SingleStepTests/m68000 (see below) and the examples with AddressSanitizer and
UndefinedBehaviorSanitizer (Clang 18 on Linux, where AddressSanitizer also finds memory leaks). Locally:

```sh
cmake -S . -B build-san -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Debug \
  "-DCMAKE_CXX_FLAGS=-O1 -fsanitize=address,undefined,local-bounds -fno-sanitize-recover=all -fno-omit-frame-pointer"
cmake --build build-san && cd build-san && ctest --output-on-failure
```

With `-DYAC68K_SST_DIR=DIR` for SingleStepTests/m68000.

## Coverage

`tests/coverage/run.sh SST_DIR` measures the line and branch coverage of `src/` and `include/` with Clang and llvm-cov,
and which of the instruction opcodes of each model (68000, 68010, 68020, 68030, 68040; `opcode_test --list MODEL`) were
executed (what an MC68LC040 or MC68EC040 runs does not count for the 68040, nor what an MC68LC060 or MC68EC060 runs for
the 68060); a coprocessor form counts once, whatever its ID. For the FPU, `mc68881_test` checks itself that every kind
of command ran, not every command word. Once for the unit tests alone (without `hello`) and once for the unit tests and
SingleStepTests/m68000 together. The report goes to `build-coverage/report`: `summary.md`, the annotated source as HTML
and text, and `gaps-*.txt` with every line, branch outcome (of the lines that were executed) and opcode that was not
reached.

```sh
tests/sst/fetch.sh
tests/coverage/run.sh build-sst/m68000
```

`tests/coverage/gaps.txt` lists what is not covered, with the reason for each gap. CI fails when something is not
covered that the file does not list, and also when a listed gap is covered or gone; the summary shows what to add or
remove. For a pull request into another branch than main the job is named `coverage (gaps allowed)` and only warns: the
branch above may close the gap. main requires the check `coverage`, and a change of the base to main starts no new run: push
again then. The result depends on the LLVM version: the list is for LLVM 18 (`clang-18` and
`llvm-18` of Ubuntu 24.04).

- Lines and branches of a template are counted once, as covered if any instantiation covers them. The opcode count
  shows whether each size and addressing mode was used. Templates that nothing instantiates do not appear at all.
- An opcode counts as executed when the instruction ran to its end, not when it ended in a bus error, an address error
  or a privilege violation (on the 68040, in any exception but trace). The instructions whose purpose is an exception
  count when they take it: BKPT on every model, and TRAP, TRAPcc and CHK on the 68040. The BRA and BSR
  opcodes with an odd 8-bit displacement (256; 254 on the 68020 and later, where $FF is the 32-bit displacement) always
  end in an address error; they count when they start with an even stack pointer. So do those of Bcc on the 68040 and
  68060 (1,778), which take the address error also when they do not branch.
  `opcode_test` does not execute valid opcodes, so that it does not hide missing tests. The opcodes are recorded in
  every test that links the core, except `opcode_test` and `table_thread_test`
  (`tests/coverage/opcode_recorder.cpp`).
- The counters are not atomic, which would make the tests 5 to 28 times slower on the machines of CI. Only
  `table_thread_test`, the one test with threads, has a core with atomic counters (`yac68k_atomic_counters` in
  CMakeLists.txt). Another test with threads has to use it too, or its counts come out wrong at random; `run.sh` stops
  if another program refers to one of the usual functions that start a thread.
- Coverage counts what was executed, also by SingleStepTests that fail and are accepted by `tests/sst/baseline.txt`.

### Combinations of instruction and addressing mode

After `tests/coverage/run.sh`, `tests/coverage/combinations.py` lists the combinations of instruction, size and
addressing mode (for MOVE both modes, for Bcc the condition and the kind of displacement, for register shifts the kind
of count) that were not executed to the end: by SingleStepTests/m68000, by the unit tests, and by neither of them. Run
it by hand after changing the pinned commit of the test data: `bus_order_test` tests the 43 combinations that
SingleStepTests do not have. That test has no other check that the list is still right.

## Mutation check

`tests/mutation/run.py` checks the tests: it makes one deliberate error at a time in a copy of the core, builds it, and
runs the unit tests with it, except those that need MPFR, until one notices the error. An error that no test notices is a gap in the tests. Coverage
does not show such gaps, because it only counts what was executed, not what was compared. SingleStepTests are not used.

```sh
tests/mutation/run.py                 # all; some hours on one machine
tests/mutation/run.py --only MOVEM    # those with MOVEM in the name
tests/mutation/run.py --check         # no mutation, only the unchanged core
tests/mutation/run.py --changed main  # those that the changes since the branch left main concern
tests/mutation/run.py --all-tests     # the same with every test: lists all those that notice an entry
tests/mutation/run.py --shard 3/16    # every 16th entry, from the 3rd: one part of a run on 16 machines
```

The workflow "Mutations" (`.github/workflows/mutation.yml`) runs all entries on 16 machines, each with `--shard I/16`,
in 15 to 30 minutes a machine. It runs for a push to a branch `mutation-*`, or by hand ("Run workflow" on the Actions page, or
`gh workflow run mutation.yml --ref <branch>`); a push to a branch with another name, and a pull request, do not start
it. `mutations-ok` passes when every part ends with `PASS`; its summary lists the problems of all parts (`SURVIVED`,
`NOT ...`, `DOES NOT ...`) and adds up the entries noticed.

The test that an entry names runs first, and the others only if it does not notice the error. For an entry without one
all tests run, the shortest first, until one notices it, and for an entry marked as equivalent all of them. So the check
has the same result as with `--all-tests`, with one exception: an error in a header can keep one test from compiling and
be noticed by another one, and only `--all-tests` surely reports the first (`DOES NOT BUILD`). With `--all-tests` it takes
about eight times as long (some three hours on the 16 machines); run it before moving a test or taking one out, as its output says which entries have no other.
In the workflow it is an option of "Run workflow".

With a change, a test that runs longer than 5 minutes, or 5 times as long as with the unchanged core if that is more,
counts as noticing it, with `(timeout)` in the output. With the unchanged core the limit is 30 minutes.

It needs Python 3.8 and a C++ compiler (`--cxx`; default `$CXX`, or `c++`). Run it by hand after a change of the
structure of the core or of the tests, and for a new CPU model. CI runs `--check`: the unchanged core must pass, so
that the script keeps working. Entries that no longer fit the source, or name a test that does not run, fail it too, so
that a change of the core that moves an entry's text corrects the entry in the same pull request. The entries are in
`tests/mutation/mutations.txt`.

For a pull request CI also runs `--changed`, on at most 8 machines (`mutation-select` and `mutation-changed`; nothing if
neither `src/`, `include/` nor `mutations.txt` changes). It selects these entries, and says why for each one (`--list`
says only that):

1. those that are new or changed;
2. those in a function with changed code. Comments and spaces do not count;
3. those whose old text names a member (`name_`, or `name_.field`), or a function that ends or clears state
   (`clear...`, `reset...`, `left...`, `leave...`, `end...`, `flush...`, `forget...`, `drop...`, `finish...`), that is in
   a changed line: another function may do now what the entry's line does, and then no test notices the entry any more
   (#365). In a function with `T& x = member_;`, `x.field` counts as `member_.field` on both sides (#368);
4. those in a function that a changed line calls: the call may be gone, or be made only in some cases;
5. those in a function that uses a macro, a member, a constant, a type or a table whose declaration has changed.

For 3 and 4 names that `src/` and `include/` have more than 60 times are left out; the members among them are listed.

Where it cannot tell what a change belongs to, it takes the whole file. After 25 minutes a machine starts no more
entries. The job then gives a warning, with their names in its summary, and does not fail for them: start the workflow
"Mutations" for such a pull request. A machine that could not run any of its entries fails.

The selection is a heuristic. A change of a test alone selects nothing, nor does a new function or constant that hides
another one, a condition on another line than the call that it guards, or a field written through a pointer or another
reference than in 3, such as a parameter. A change of `run.py` or `changed.py` alone runs only their self-test and
`--check`. So the selection does not replace the full run before a release, which is best started as soon as the last
change of `src/` is in `main` ([release.md](release.md#checklist)).
`tests/mutation/changed_selftest.py` checks the selection.

An entry looks like this:

```
[CHK: exception for a value equal to the bound]
- if (v > bound) {
+ if (v >= bound) {
```

To add one, write a name for what is then wrong, the lines to replace (`-`) and their replacement (`+`; none to delete
the lines). The old text has to be in `src/` and `include/` exactly once: add a line before or after it if it is not.
The C++ tokens are compared, without comments: line breaks and spaces make no difference, and the file is not named, so
code can move without a change here. Check in the output that the place it was found at is the one you mean. Good
errors are small and plausible: a wrong limit, a missing step, two steps exchanged. For a new CPU model, add some for
each rule that differs from the other models. Code that the models share is also run by the tests of the older ones, so
"noticed" alone does not show that the new model has a test: name the test that has to notice the error in a line `@
m68010/timing_test` (the path below `tests/`).

The check fails, with status 1, for each of these:

- `SURVIVED`: no test notices the error. Add a test. If the change makes no difference at all, mark the entry with a line
  `= equivalent: reason`.
- `NOT EQUIVALENT`: a test notices an entry with that mark. The reverse can't be checked: read these entries again when
  the code around them changes.
- `NOT BY ...`: other tests notice the error, but not the one that the entry names.
- `DOES NOT APPLY`: the old text is not in the sources, or more than once. The code was rewritten: adapt the entry to
  the new code, or remove it if the rule is gone.
- `DOES NOT BUILD`: the changed core does not compile.
- `NOT COMPILED`: the core and the tests compile to the same code with and without the change. The text is in code that is
  not used, such as an old file or template: move the entry to the code that is used. Or the new text means the same as
  the old one: write a real error, or remove the entry. `= equivalent` is only for a change that gives other code.

It also stops if the unchanged core does not pass the tests, if two copies of it compile to different code (then
`NOT COMPILED` could not be found), or if a test includes a file of `src/` or `include/` by an absolute path.

## Two versions of the 68060

`tests/equiv060/run.sh` shows whether the 68060 of a source tree does exactly what that of 1.4.0 does, or of another
version (`BASE=...`): for a change that has to leave the behaviour as it is, such as one for speed. It builds the same
program with each library and runs random programs in both: with the caches, the MMU and the FPU in many settings,
exceptions, bus errors, interrupts, code that changes, `run()` with slices of all lengths, and saved states that go on in
another `Cpu`. It compares every Bus call with its `Cpu::cycles()`, what `step()` and `run()` return, the registers, all
saved states and the memory. After a difference it shows the first one. It does not compare what a Bus callback reads from
the `Cpu` except `cycles()`; with `PC=1` also `pc()`, and with `REGS=1` the registers and `translate()`, whose moment of
change inside an instruction is not promised.

```sh
tests/equiv060/run.sh .                    # this tree, 2000 programs; some seconds
FIRST=2000 tests/equiv060/run.sh . 100000  # others, and more of them
PC=1 tests/equiv060/run.sh .               # Cpu::pc() inside the Bus calls too
REGS=1 tests/equiv060/run.sh .             # getRegisters() and translate() inside the Bus calls too
tests/equiv060/run.sh stats                # what the programs do: instructions, vectors, hits, pairs, stalls
tests/equiv060/mutate.py                   # does it find errors? Makes those of mutations.txt, one at a time
```

`m68060_blocks_test` (with `YAC68K_WITH_68060`) compares the 68060 with memory for decoded instructions
(`M68060Unit::setBlockMemory()`) with that without it, both of this library: every opcode in a loop, random loops with
wait states, bus errors, `endRun()` and snoops in the Bus calls, memory of 256 KB to 34 MB that gets full, code in two
pages, a CPU that halts. It also looks at the stack that a long `run()` needs, in its calls of the Bus; the bare metal
test (`tests/baremetal`) sees all of it, each loop with empty caches. It fails without the checks of the stack at the end
of a block (any optimization), after each instruction and after one in the core (`-O0`), and after one with an operand
that is not near (`-O2`). It does not notice if `again()` or `onward()` do not look at the stack, as in 32-bit builds the
other checks come often enough. `m68060_blocks_test` does, built with GCC and `-O1` for a 64-bit processor (not with `-O0`
or `-O2`, and CI has no such build). `m68060_blocks_stack` is the same test with a limit of one byte, where `run()` must
still go on. The programs of `equiv060` have the memory too, in three of four seeds, in both libraries if they have it;
`BASE=v1.2.1` compares with a version that has none. `m68060_blocks_test COUNT FIRST` runs other random loops.

`make -C tests/baremetal check-without-blocks MODELS=-DYAC68K_WITH_68060` (or `_68030`) links a small program with and
without the call of `setBlockMemory()`, with `--gc-sections`, and fails if the one without has code of the blocks.

`m68060_equiv_test` (with `YAC68K_WITH_68060`) runs 1200 of the programs and compares one hash of everything with that of
1.3.0, which is in `CMakeLists.txt`. A change that is meant to change the 68060 changes the hash too: put the new one
there, after `run.sh` has shown that only what was meant is different.

## SingleStepTests/m68000

The test data is not part of this repository. `tests/sst/fetch.sh` fetches it with git at the pinned commit
(into `build-sst/m68000` by default, ignored by git); CI caches it. `yac68k_sst_runner` (`tests/sst/sst_runner.cpp`)
reads the `v1/*.json.bin` files directly (no conversion to JSON) and prints the pass counts per file and in total.
Its last line says whether the final state of every test and of every run with the trace exception was right:
`ALL PASS (final state): ...` or `NOT ALL PASS (final state): ...: <n>`. It does not include the bus order and timing
columns of the table, and it does not change the exit code, which only reflects the baselines (below).

```sh
tests/sst/fetch.sh
cmake -S . -B build -DYAC68K_SST_DIR="$PWD/build-sst/m68000" && cmake --build build
(cd build && ctest)                                       # includes the sst test
build/yac68k_sst_runner build-sst/m68000/v1               # the table only
build/yac68k_sst_runner --fails 5 build-sst/m68000/v1/UNLINK.json.bin # with the differences of failed tests
build/yac68k_sst_runner --bus-fails 5 build-sst/m68000/v1/JSR.json.bin # with the bus accesses of tests where they differ
```

`tests/sst/baseline.txt` holds the pass counts of each file (all tests, the tests with an address error, and the runs
with the trace exception described in [Accuracy](accuracy.md#results-against-singlesteptestsm68000)). The `sst` test
(and CI, with GCC and Clang) fails when a file passes fewer tests with or without an address error, or fewer runs with
the trace exception, than the baseline, or compares a different number of them. A file that passes more is reported as
`IMPROVED` but does not fail. Only counts are compared, so a change that fixes some tests of a file and breaks as many
others of the same kind is not detected. When a change fixes tests (or intentionally changes the counts), regenerate the
baseline and commit it with the change:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt build-sst/m68000/v1
```

`--write-baseline` needs the whole `v1` directory and refuses to replace a baseline that lists other files; after
changing the pinned commit in `tests/sst/fetch.sh`, delete the old baselines first.

The [bus access](accuracy.md#bus-accesses) counts have their own baselines in the same format,
`tests/sst/bus_order_baseline.txt` and `tests/sst/bus_timing_baseline.txt`, checked by the same `sst` test. The options
are `--order-baseline`, `--timing-baseline`, `--write-order-baseline` and `--write-timing-baseline`. The counts in
`baseline.txt` do not depend on the bus accesses, and the bus counts do not depend on the final state. To regenerate all
three:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt --write-order-baseline tests/sst/bus_order_baseline.txt \
  --write-timing-baseline tests/sst/bus_timing_baseline.txt build-sst/m68000/v1
```
