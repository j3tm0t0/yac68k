# yac68k

A cycle-counting MC68000 CPU core in C++, made to be embedded in emulators.

Status: 0.x. The API described here may still change between 0.x versions.

- Runs the 68000 instruction set and counts cycles per instruction, with the prefetch (IRD/IRC) and the bus
  accesses of each instruction modelled. The tests in this repository cover exceptions, interrupts, STOP, trace,
  RESET, bus errors, state save/load, `run()` edge cases, DIV / BCD, and the results and cycles of the
  instruction opcodes (exceptions under [Tests](#tests)). The order and timing of the individual bus accesses are
  compared with SingleStepTests; the known differences are listed [below](#bus-accesses).
- Group 0 exceptions (bus error, address error) with the 7-word frame, double fault (halt), trace, interrupts
  (autovector, vectored, spurious, NMI edge on level 7), STOP, RESET, privilege violation, line A / line F.
- No exceptions, no RTTI, no heap, no iostream in the core, so it can be built for bare-metal targets without a libc
  (see [setjmp](#setjmp-without-a-libc); CI builds and runs one for ARM Cortex-M3, see [Bare metal](#bare-metal)).
- Optional direct-access page table ("fast pages") so plain RAM and ROM reads and writes skip the bus callbacks.

Not supported: 68010 and later CPUs (68020/030/040/060 instructions, VBR, MOVEC), FPU, MMU, bus arbitration (BR/BG).
The 68000 E-clock / VPA synchronisation of autovectored interrupts is an approximation (a fixed number of cycles:
an autovectored interrupt takes 48 cycles, 4 more than the manual's 44, which assumes a 4-cycle IACK).

Choices where test data or references disagree: ADDQ.L / SUBQ.L #,An take 8 cycles; DIVS that overflows although
the upper word of |dividend| is below |divisor| takes the cycles of the normal formula (as in SingleStepTests/m68000).
See also the known differences under [Tests](#tests).

Requires C++11 or later. Tested in CI with GCC and Clang (Linux amd64 / arm64, macOS arm64) and with MSVC and
clang-cl (Windows x64); see [Compilers](#compilers).

## Adding it to a project

Each way below is built and run in CI ([tests/consumer/run.sh](tests/consumer/run.sh)).

As a git submodule with CMake:

```sh
git submodule add https://github.com/j3tm0t0/yac68k.git external/yac68k
```

```cmake
add_subdirectory(external/yac68k)
target_link_libraries(your_emulator PRIVATE yac68k::yac68k)
```

With CMake's FetchContent (give a tag or a commit):

```cmake
include(FetchContent)
FetchContent_Declare(yac68k GIT_REPOSITORY https://github.com/j3tm0t0/yac68k.git GIT_TAG <tag or commit>)
FetchContent_MakeAvailable(yac68k)
target_link_libraries(your_emulator PRIVATE yac68k::yac68k)
```

Tests and examples are not built when yac68k is a subdirectory or fetched with FetchContent
(`YAC68K_BUILD_TESTS` / `YAC68K_BUILD_EXAMPLES`, both `ON` only for a top-level build).

Installed with `cmake --install` (CMake 3.15 or later; static library, headers and a CMake package config), then found with
`find_package`:

```sh
cmake -S yac68k -B build-yac68k -DYAC68K_BUILD_TESTS=OFF -DYAC68K_BUILD_EXAMPLES=OFF
cmake --build build-yac68k
cmake --install build-yac68k --prefix /path/to/prefix
```

```cmake
find_package(yac68k 0.1 REQUIRED)     # with -DCMAKE_PREFIX_PATH=/path/to/prefix if it is not a default location
target_link_libraries(your_emulator PRIVATE yac68k::yac68k)
```

While the version is 0.x, `find_package` accepts only the same minor version (0.1.x for 0.1), because a new minor
version may change the API. The install rules are added for a top-level build (`YAC68K_INSTALL`, `ON` only for a
top-level build). A `YAC68K_SETJMP_HEADER` given at build time is part of the installed target, so the header must
also be on the include path of the projects that use it.

Or compile the sources in `src/*.cpp` as part of your own target, with your own flags and `include/` on the include
path. `yac68k.cmake` (CMake variables `YAC68K_SOURCES`, `YAC68K_INCLUDE_DIRS`) and `yac68k.mk`
(Make variables `YAC68K_SRCS`, `YAC68K_INCLUDES`, `YAC68K_DEPS`) list them, for CMake, Make or the command line:

```cmake
include(external/yac68k/yac68k.cmake)
target_sources(your_emulator PRIVATE ${YAC68K_SOURCES})
target_include_directories(your_emulator PRIVATE ${YAC68K_INCLUDE_DIRS})
```

```make
YAC68K_DIR := external/yac68k
include $(YAC68K_DIR)/yac68k.mk
CXXFLAGS += $(YAC68K_INCLUDES)
```

```sh
c++ -O2 -fno-exceptions -fno-rtti -Iexternal/yac68k/include \
    external/yac68k/src/m68k.cpp external/yac68k/src/m68k_state.cpp your_code.cpp
```

The header is `yac68k/m68k.h`. `yac68k/m68k_internal.h` has small inline helpers (operand size masks, sign
extension) that other code may reuse. Everything is in namespace `m68k`.

The API is what this README describes. Everything else that is public in `m68k::Cpu` (data members whose names end
in `_`, the bus access, addressing and instruction functions) is internal and may change. Most of those functions are
defined inline in `src/m68k.cpp` and cannot be called from other files.

## Connecting memory and I/O

Derive from `m68k::Bus` and pass it to `m68k::Cpu`. Complete programs, built and run as tests (`ctest`):

- [examples/hello.cpp](examples/hello.cpp): the smallest one. 64 KB of RAM, a short program and an output port.
- [examples/board.cpp](examples/board.cpp): an invented board with ROM, RAM, a timer interrupt (level 6,
  autovectored), a console output, a switch input and bus errors for unmapped addresses. Shows the host loop that
  runs the CPU up to the next device event, updates the interrupt line, and skips ahead while the CPU waits in STOP.
- [examples/fastpages_savestate.cpp](examples/fastpages_savestate.cpp): the same program with and without fast
  pages (same result and cycle count, no bus calls for the mapped page), and a save state restored into a new
  `Cpu` that finishes with the same result and cycle count.

The shape of a `Bus` and the main calls:

```cpp
class Board : public m68k::Bus {
    uint8_t read8(uint32_t addr, int fc) override;
    uint16_t read16(uint32_t addr, int fc) override;   // addr is even
    void write8(uint32_t addr, uint8_t value, int fc) override;
    void write16(uint32_t addr, uint16_t value, int fc) override;
    // optional:
    uint8_t tasRead(uint32_t addr, int fc) override;    // TAS read-modify-write cycle
    void tasWrite(uint32_t addr, uint8_t value, int fc) override;
    int interruptAck(int level) override;               // vector number 0-255, -1 = autovector, -2 = spurious
    void resetDevices() override;                       // RESET instruction
};

Board board;
m68k::Cpu cpu(&board);
cpu.reset();            // reads SSP and PC from vectors 0 and 1
cpu.run(16000);         // runs at least this many cycles, returns the cycles used (0 if the argument is <= 0)
cpu.step();             // one instruction (or one exception), returns the cycles used
                        // (with the T flag set, also the trace exception that follows the instruction)
```

- Addresses passed to the bus are 24 bits. `fc` is the function code (`m68k::FC_USER_DATA`, `FC_USER_PROG`,
  `FC_SUPER_DATA`, `FC_SUPER_PROG`). `m68k::FC_IACK` is for the `fc` argument of `busError()` during `interruptAck()`.
- Each bus access adds 4 cycles. `cpu.cycles()` already includes the current access when a callback runs.
  Add wait states from a callback with `cpu.addCycles(n)` (n >= 0; `run()` stops correctly as long as one
  instruction, with its exception processing and all waits, takes less than 2^62 cycles; `step()` returns the
  cycles as an `int`).
- Bus error: call `cpu.busError(addr, write, fc)` from a callback. It does not return (it unwinds with `longjmp`
  to `step()` / `run()` / `reset()`), so do not hold locks or objects with destructors at that point (whether their
  destructors run depends on the compiler, see [Compilers](#compilers)), and do not call it outside a bus access made
  by the CPU. A bus error during `interruptAck()` becomes a spurious interrupt.
- Do not call `step()`, `run()` or `reset()` from a callback.
- Interrupts: `cpu.setIPL(level)` (0-7) whenever the interrupt lines change. Level 7 is edge-triggered and is sampled
  between instructions, so a 7 -> 0 change inside one instruction is missed.
- `halted()` is true after a double fault; `stopped()` while waiting in STOP. While stopped, `getRegisters()` gives the
  address of the STOP instruction as PC and the STOP and its immediate as the prefetch words (STOP fetches nothing);
  an interrupt or trace exception stacks the address of the next instruction. Passing those registers to
  `setRegisters()` leaves the stopped state, so the CPU executes the STOP again (an interrupt taken before that
  returns to the STOP; in user mode the STOP is a privilege violation; with T set by the STOP, the trace exception
  follows it). Use `saveState()` / `loadState()` to keep the
  stopped state. `waitingInStop()` is true while
  stopped and the current IPL would not wake the CPU, so a caller can skip ahead to the next device event.
- `getRegisters()` / `setRegisters()` read and write `m68k::Registers` (D0-D7, A0-A6, USP, SSP, SR, PC and the two
  prefetch words). `setRegisters()` also clears the halted and stopped states. `setCycles()` replaces the cycle counter.

### Fast pages

`cpu.setFastPage(supervisor, page, read, write)` maps a 64 KB page (address bits 23-16) to host memory
(big-endian, as on the 68000). The CPU then reads or writes that page directly without calling the bus.
Use it only for memory without side effects and without bus errors. `nullptr` means "call the bus" (the default).
User (FC 1, 2) and supervisor (FC 5, 6) accesses have separate tables. The table can be changed from a bus callback.
TAS does not use the table: it always calls `tasRead()` / `tasWrite()` (by default `read8()` / `write8()`), so the bus
must also handle memory that is mapped as a fast page if programs use TAS on it.

### Saving and restoring state

`cpu.saveState(m68k::CpuState&)` and `cpu.loadState(const m68k::CpuState&)` copy the whole CPU state, including the
internal state needed to continue exactly (pending NMI, STOP, cycle counter, and so on). Call them outside
`step()` / `run()` / `reset()`. The fast page tables and the bus pointer are not part of the state.
`saveState()` sets `version` to `m68k::CpuState::VERSION`. `loadState()` returns false and changes nothing if the
version differs or a value is out of range (flags other than 0 or 1, `imask`, `ipl` or `lastIpl` outside 0-7).
It always clears `inIack` and `inGroup0`, which are only true inside `step()` / `run()` / `reset()`.
The byte layout on disk is up to you; writing the struct as raw memory depends on the compiler.

### setjmp without a libc

The core uses `setjmp` / `longjmp` to abort an instruction on a bus or address error. On macOS and other Unix
systems it uses `_setjmp` / `_longjmp` (no signal mask save). Without a libc, give a header that declares `jmp_buf`,
`setjmp` and `longjmp`; the core then calls `setjmp` / `longjmp` (also on Unix systems, where `setjmp` may
save the signal mask with a system call). The header must be on the include path of the library and of your code:

```sh
cmake -DYAC68K_SETJMP_HEADER='<my_setjmp.h>' ...     # passed on to targets that link yac68k::yac68k
c++ -DYAC68K_SETJMP_HEADER='"my_setjmp.h"' ...       # without CMake
```

To use other functions, define both `YAC68K_SETJMP(buf)` and `YAC68K_LONGJMP(buf, value)`.
`jmp_buf` is a member of `m68k::Cpu`, so every file that includes `yac68k/m68k.h` (the library and your code) must be
compiled with the same definitions.

### Bare metal

CI builds the core for ARM Cortex-M3 with `-ffreestanding -nostdinc -nostdlib` (only the compiler's own `stdint.h` /
`stddef.h`, no libc, no libstdc++), with GCC (`arm-none-eabi-g++`) and with Clang (`--target=thumbv7m-none-eabi`), as
C++11 and C++17, and runs a test on QEMU (`mps2-an385`) with semihosting: a small 68000 program with DIVS that takes a
bus error (`longjmp` out of a bus callback) and an address error, once with `step()` and once with `run()`. See
[tests/baremetal](tests/baremetal) (`make -C tests/baremetal run`, `COMPILER=clang` for Clang). Every function of
the core is linked (no `--gc-sections`), also those the test does not call. What the build needed:

- `setjmp` / `longjmp` through `YAC68K_SETJMP_HEADER` (a few lines of assembly for ARMv7-M:
  [setjmp.S](tests/baremetal/setjmp.S), [baremetal_setjmp.h](tests/baremetal/baremetal_setjmp.h)).
- libgcc for 64-bit division (`__aeabi_ldivmod`, used by DIVS). Outside themselves, the core's objects may refer only
  to `setjmp` / `longjmp`, libgcc's integer division (`__aeabi_*div*`) and `memset` / `memcpy` (CI checks this with
  `nm`). With the GCC and Clang versions in CI at the time of writing, they referred to `setjmp`, `longjmp` and
  `__aeabi_ldivmod` only (CI prints the list).
- `operator delete`, because `m68k::Bus` has a virtual destructor (the deleting destructor of a `Bus` subclass refers
  to it; it is not called unless you delete a bus). As C++14 and later, the sized `operator delete(void*, size_t)`.
- Depending on the compiler and options, `__cxa_pure_virtual` and `memset` / `memcpy` (Clang may use
  `__aeabi_memcpy` / `__aeabi_memset` / `__aeabi_memclr` instead), which the build in CI did not refer to.
  [runtime.cpp](tests/baremetal/runtime.cpp) defines `__cxa_pure_virtual`, `memset` and `memcpy`.
- Only because the test has a global `Bus` subclass with a non-trivial destructor, depending on the compiler and
  options: `__cxa_atexit` (Clang) or `__aeabi_atexit` (GCC), and `__dso_handle`.

The opcode table is static and filled when the first `Cpu` is constructed, so it takes RAM (`.bss`): a 16-bit index
per opcode (128 KB) into an array of the distinct handlers (512 entries: 2 KB with 32-bit pointers, 4 KB with 64-bit
pointers), and a 2 KB hash used only while it is built (also static, so it stays allocated).

### Threads

The opcode table (static) is built when the first `Cpu` is constructed. Construct the first `Cpu` before starting
other threads that construct one: two constructors that build the table at the same time corrupt it. Separate `Cpu`
objects can then run on separate threads.

### Compilers

CI builds and tests the core with GCC and Clang on Linux (amd64, arm64), Apple Clang on macOS (arm64), and MSVC
(`cl`) and clang-cl on Windows x64 (Visual Studio generator). On Windows, the SingleStepTests runner (it needs
`<dirent.h>`) and the consumer tests in `tests/consumer` (shell scripts) are not run. The core is built with
`/W4 /EHs-c- /GR-` by MSVC and clang-cl, and with `-Wall -Wextra -fno-exceptions -fno-rtti` otherwise.

Bus errors and address errors on Windows: the core leaves the Bus callback and the instruction with `longjmp`, and
`longjmp` of the Microsoft C runtime (used by MSVC and clang-cl) unwinds the stack like a C++ exception.

- The core's own frames have nothing to destroy, so unwinding through them is safe.
- In your Bus callback, the destructors of local objects run when the callback was compiled with `/EHsc` (CMake's
  default), and do not run with `/EHs-c-`. With GCC and Clang on Linux and macOS (`_longjmp`) they never run. Do not
  rely on either: keep objects with destructors out of the scope that calls `busError()`.
- The unwinding makes a bus or address error slow: about 1.0 to 1.4 µs each in CI, against 40 to 50 ns on Linux and
  macOS. This matters only for programs that take very many bus errors (e.g. probing memory in a loop).

`tests/bench/bench.cpp` (`yac68k_bench`, built with the tests, not run by ctest) measures this; CI prints its output
for each platform in the job summary. In one run (CI machines, so only a rough comparison):

| Platform | Mixed loop, emulated cycles/s | Bus error |
| --- | ---: | ---: |
| Linux amd64, GCC | 944 M | 39 ns |
| Linux arm64, GCC | 970 M | 49 ns |
| macOS arm64, Apple Clang | 561 M | 51 ns |
| Windows x64, MSVC | 836 M | 1,374 ns |
| Windows x64, clang-cl | 871 M | 1,153 ns |

## Tests

```sh
cmake -S . -B build && cmake --build build
cd build && ctest
```

- `cpu_test`: exceptions, interrupts, STOP, trace, RESET, bus errors, state save/load, `run()` edge cases.
- `cpu_divbcd_test`: DIVU / DIVS cycle counts and ABCD / SBCD / NBCD results and flags. Most expected values are
  register-direct cases taken from [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) (MIT, see
  [THIRD_PARTY.md](THIRD_PARTY.md)).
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
  only in supervisor mode), with T clear and set. Registers, frame, memory and cycles are compared with the rules
  under [Address errors](#address-errors). The same for all 256 BRA / BSR opcodes with an odd 8-bit displacement. Also
  an odd exception vector, and an odd PC set by the caller (without the
  stacked PC, which nothing defines).
- `trace_test`: the trace exception after executed instructions and after those that force an exception, none after
  illegal, privileged or aborted ones, its order relative to interrupts, STOP, changes of T, single-stepping with RTE.
- `bus_order_test`: order and timing of the bus accesses for the 43 combinations of instruction, size and addressing
  modes (of 1,457) that SingleStepTests do not run to the end.
- `cpu_api_test`: fast pages, `waitingInStop()`, the halted state, spurious and autovectored interrupts,
  bus error frames, `run()` across a bus error, `loadState()` checks.
- `hello`, `board`, `fastpages_savestate`: the examples.
- `yac68k_bench` (not a ctest test): run speed (`run()` through the bus and with fast pages, `step()` per
  instruction) and the cost of a bus error ([Compilers](#compilers)). `yac68k_bench fixed bus|fast|step [M cycles]`
  runs a fixed amount of work instead (`run()` through the bus, `run()` with fast pages, or `step()` with fast
  pages), to compare two builds by the instructions retired (`/usr/bin/time -l` on macOS, `perf stat` on Linux),
  which a busy machine disturbs less than the time.
- `sst`: the [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) comparison below. Added only when
  the test data is given with `YAC68K_SST_DIR`.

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
| Bus errors: exact stacked PC (the manual gives only a range), IR for MOVE to -(An), cycles | analogy with the address errors in the data |
| Address errors: odd exception vector, odd stack pointer | inferred ([Address errors](#address-errors)) |
| Bus accesses of the 43 combinations in `bus_order_test` | inferred from the same operands in other combinations; totals from section 8 |

### Coverage

`tests/coverage/run.sh SST_DIR` measures the line and branch coverage of `src/` and `include/` with Clang and llvm-cov,
and which of the instruction opcodes were executed: once for the unit tests alone (without `hello`) and once for
the unit tests and SingleStepTests/m68000 together. The report goes to `build-coverage/report`: `summary.md`, the
annotated source as HTML and text, and `gaps-*.txt` with every line, branch outcome (of the lines that were executed)
and opcode that was not reached.

```sh
tests/sst/fetch.sh
tests/coverage/run.sh build-sst/m68000
```

`tests/coverage/gaps.txt` lists what is not covered, with the reason for each gap. CI fails when something is not
covered that the file does not list, and also when a listed gap is covered or gone; the summary shows what to add or
remove. The result depends on the LLVM version: the list is for LLVM 18 (`clang-18` and
`llvm-18` of Ubuntu 24.04).

- Lines and branches of a template are counted once, as covered if any instantiation covers them. The opcode count
  shows whether each size and addressing mode was used. Templates that nothing instantiates do not appear at all.
- An opcode counts as executed when the instruction ran to its end, not when it ended in a bus error, an address error
  or a privilege violation. The 256 BRA and BSR opcodes with an odd 8-bit displacement always end in an address error;
  they count when they start with an even stack pointer. `opcode_test` does not execute valid opcodes, so that it does
  not hide missing tests.
- Coverage counts what was executed, also by SingleStepTests that fail and are accepted by `tests/sst/baseline.txt`.

### SingleStepTests/m68000

The test data is not part of this repository. `tests/sst/fetch.sh` fetches it with git at the pinned commit
(into `build-sst/m68000` by default, ignored by git); CI caches it. `yac68k_sst_runner` (`tests/sst/sst_runner.cpp`)
reads the `v1/*.json.bin` files directly (no conversion to JSON) and prints the pass counts per file and in total.

```sh
tests/sst/fetch.sh
cmake -S . -B build -DYAC68K_SST_DIR="$PWD/build-sst/m68000" && cmake --build build
(cd build && ctest)                                       # includes the sst test
build/yac68k_sst_runner build-sst/m68000/v1               # the table only
build/yac68k_sst_runner --fails 5 build-sst/m68000/v1/UNLINK.json.bin # with the differences of failed tests
build/yac68k_sst_runner --bus-fails 5 build-sst/m68000/v1/JSR.json.bin # with the bus accesses of tests where they differ
```

`tests/sst/baseline.txt` holds the pass counts of each file (all tests, the tests with an address error, and the runs
with the trace exception described below). The `sst` test (and CI, with GCC and Clang) fails when a file passes fewer
tests with or without an address error, or fewer runs with the trace exception, than the baseline, or compares a
different number of them. A file that passes more is reported as `IMPROVED` but does not
fail. Only counts are compared, so a change that fixes some tests of a file and breaks as many others of the same kind
is not detected. When a change fixes tests (or intentionally changes the counts), regenerate the baseline and commit it
with the change:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt build-sst/m68000/v1
```

`--write-baseline` needs the whole `v1` directory and refuses to replace a baseline that lists other files; after
changing the pinned commit in `tests/sst/fetch.sh`, delete the old baselines first.

The [bus access](#bus-accesses) counts have their own baselines in the same format, `tests/sst/bus_order_baseline.txt`
and `tests/sst/bus_timing_baseline.txt`, checked by the same `sst` test. The options are `--order-baseline`,
`--timing-baseline`, `--write-order-baseline` and `--write-timing-baseline`. The counts in `baseline.txt` do not
depend on the bus accesses, and the bus counts do not depend on the final state. To regenerate all three:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt --write-order-baseline tests/sst/bus_order_baseline.txt \
  --write-timing-baseline tests/sst/bus_timing_baseline.txt build-sst/m68000/v1
```

### Results against SingleStepTests/m68000

[SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) at commit
`64b253116a3de04aaac4346c43680960dc9b67e5` (`v1`, 127 files, 317,500 tests), compared on registers, prefetch words,
memory and the total cycle count of each test. A test also fails if the core writes to an address that is not in the
test's final memory. The bus accesses are counted separately, see [below](#bus-accesses).

The data of a test that starts with the T (trace) bit set stops right after the instruction, without the trace
exception that follows it. The runner runs these tests twice:

1. With T cleared, so that `step()` ends at the instruction boundary. The result is compared with the data's own final
   state and cycle count, and this decides whether the test passes. Only the places that hold T are adjusted: the final
   SR (ORI / EORI to SR from the immediate; unchanged for MOVE to SR, RTE and STOP, which replace the whole SR), the SR
   stacked by an exception that the instruction forces, and the result of MOVE from SR.
2. With T set. This is counted separately, because the expected values are a model of the trace exception, not
   independent data: the data's final state plus a 6-byte frame (the SR after the instruction and the address of the
   next instruction) on the supervisor stack, S set and T cleared, the PC and prefetch words from vector 9 (almost
   always 0, as the tests rarely hold that address in memory), and 34 more cycles (Table 8-14). After an instruction
   that forces an exception (TRAP, TRAPV, CHK, divide by zero) the trace exception follows that exception's processing
   (manual 6.3.8) and stacks its SR and PC (the start of the handler). When the SSP after the instruction is odd (686
   tests), stacking the trace frame takes an address error, whose own frame goes to the same odd SSP: a double fault.
   For these the runner checks that the CPU is halted and that D0-D7, A0-A6, USP and memory are as after the instruction,
   but not the SSP, SR, PC, prefetch words or cycles.

No trace exception follows an address error (the "re" / "we" bus cycles) or an instruction that is not executed: an
illegal instruction, line A / line F or a privilege violation (the last seven bus accesses of the data are the
processing of exception 4, 10, 11 or 8). These tests run once, with T set, and are compared with the data as it is.

| Tests | Count | Pass |
| --- | ---: | ---: |
| Compared (all tests) | 317,500 | 317,500 (100%) |
| - with an address error (the data has "re" / "we" bus cycles) | 55,606 | 55,606 (100%) |
| - without an address error | 261,894 | 261,894 (100%) |
| Run again with the trace exception | 122,838 | 122,838 (100%) |
| - of these, with an odd SSP (double fault) | 686 | 686 (100%) |

Every test passes. Three differences were resolved by following the data: address errors (see
[below](#address-errors)), `LINK A7` and `CHK`. None of them is confirmed by real hardware or by a primary source in
this repository: the only evidence is SingleStepTests/m68000, which was generated with MAME's 68000 core (built from
the microcode).

- `LINK A7` pushes the value of A7 before the decrement, as in the data. The manual's operation
  "SP - 4 -> SP; An -> (SP)" read literally pushes the decremented value (as the core did before, and as some
  emulators do), so the core differs from that reading of the manual.
- `CHK`: the condition codes that the manual leaves undefined follow the data: N is set if Dn < 0 and cleared
  otherwise (also when there is no trap), Z is set if Dn = 0, V and C are cleared. The manual gives 40(4/3)+ for
  the trap (Table 8-14). In the data a trap because Dn > bound takes 38; a trap because Dn < 0 takes 40, but 38
  when the 16-bit subtraction Dn - bound gives a positive result (it overflows: Dn is negative and the bound
  positive). The core follows the data in all of these; the 38-cycle cases and the N flag without a trap differ
  from the manual or are not given by it.

### Address errors

The data was generated with MAME's microcoded 68000, and the core follows it for address errors (all 55,606 tests
pass, 27,795 of them with the T bit set at the start: the exception clears T, so no trace exception follows). What the
core does:

- The access to the odd address takes a 4-cycle bus cycle without AS, then 8 internal cycles, the 7 writes of the
  frame, the vector and the 2 prefetches with 2 internal cycles between them: 58 cycles from the faulting access, not
  the manual's 50.
- The stacked PC is the start of the instruction + 2 + 2 per word fetched so far (extension words, and the next
  instruction for a MOVE to -(An), which prefetches before it writes), except: + 0 instead of the first + 2 for an
  access to a (d16, An), (d8, An, Xn), (d16, PC) or (d8, PC, Xn) operand itself (this does not carry over to an access
  to another operand: MOVE.W (d16, An),-(An) stacks + 6 for an odd -(An), extension word and prefetch); + 4 for a word
  -(An) operand, ADDX / SUBX -(An), CMPM, MOVEM (any mode), UNLK and a MOVE write to (An) or (An)+ (a MOVE write to
  another mode, -(An) included, uses + 2 whatever the source mode); DBcc stacks the start + 4, JSR its return address,
  BSR the (odd) branch target; other branches (Bcc, JMP, RTS, RTR, RTE) the start + 2.
- The I/N bit of the status word is 0, also for a branch to an odd address. A MOVE.W to -(An) stacks the next
  instruction (already prefetched) as IR and in the upper bits of the status word.
- An after a faulting (An)+ or -(An) operand: a word access has already changed An. A long (An)+ has not; a long
  -(An) has (An - 4), except that ADDX / SUBX -(An) and MOVE.L to -(An) leave An unchanged. A MOVE write to (An)+
  and MOVEM leave An unchanged. CMPM: a fault on Ay moves Ay by 2 (also for a long), a fault on Ax leaves Ax (Ay has
  moved by the size).
- A taken DBcc does not decrement Dn when the branch target is odd. The core does the same when the counter expires
  and the branch target (read once and discarded) is odd; the data has no such case.
- MOVE.L with a faulting write leaves the flags half set: with a register or immediate source, (An) and (An)+ do not
  change them, (d16, An) and (d8, An, Xn) set N and Z from the upper word and keep V and C, and the other modes set
  the flags as usual; with a memory source, N and Z come from the low word for (An), (An)+ and (xxx).l, from the high
  word for the other modes, and V and C are cleared.

Bus errors use the same exception processing (8 internal cycles and the same stacked PC and IR) after the faulting bus
cycle. A byte -(An) operand or MOVE.B to -(An) is treated like the word one there, and ABCD / SBCD -(An) like ADDX /
SUBX -(An). A bus error on either fetch at a branch target stacks what an odd branch target would (on the fetches of
an exception handler, the handler's address). A bus error on an access that has no address-error case of its own (a
byte access, an even address where only an odd one is in the data, or an instruction fetch) stacks the last value that
the rules above set up during the instruction so far, and the start + 2 + 2 per word fetched if none was set up. A
MOVE memory destination and the push of PEA start afresh (they are not accesses to the earlier operand). For example,
ADD.W D0,(d16,A0) stacks the start + 2 for a bus error on its write and ADD.W (d16,A0),D0 for one on its prefetch (the
value of the (d16, An) operand), and ADD.W D0,(A0) the start + 4 on its write (opcode and prefetch). The address
register and MOVE.L flag rules above are applied only for odd addresses, so after a bus error An and the flags can
differ from an address error at the same point. The data has no bus errors and no odd stack pointer (pushes by BSR,
JSR, PEA, LINK or exception processing), so these cases are not tested against it. An odd vector in exception
processing still stacks the vector - 4 with I/N = 1, as before (its cycles changed like every address error).

What BSR, JSR, PEA and LINK do with an odd stack pointer is inferred, not covered by the data. With an even stack
pointer, the data shows that they push the high word (at SP - 4) first, and which accesses come before the push: for
JSR the first word at the target, for PEA the prefetch, except that it comes after the push with an absolute address.
[YACHT](https://gist.github.com/cbmeeks/e759c7061d61ec4ac354a7df44a4a8f1), a cycle table that names Motorola's manuals
and US patent 4,325,121 as its basis, lists the same order. So the core reports the address error at SP - 4, after
those accesses. The rest is only what the core does: A7 already holds SP - 4 in the handler, and PEA stacks the
start + 2 + 2 per word fetched before the push (the push is not an access to the operand): + 4 for (An) (prefetch)
and (xxx).w (extension word), + 6 for (xxx).l (two extension words) and for the modes with a displacement or an index
(extension word and prefetch).

#### Bus accesses

The data lists the bus cycles of each test. The runner records every access of the core and compares them at two
levels, apart from the pass counts above:

- Order: the same accesses in the same order, each with the same direction, address, size, function code and data.
- Timing: also each access starts at the same cycle, and the total cycle count is the same.

The core never puts the access that causes an address error on the bus (on the 68000, AS is not asserted), so the
data's "re" / "we" cycles are left out of the order and count as 4 cycles without an access in the timing.

As above, a test that a trace exception follows runs with T cleared for this comparison (with the T bit cleared in the
SR that the data writes), and again with T set. For the second run the accesses of the trace exception are added in the
order that the other exceptions have in the data (a model); after a double fault there must be no further access, and
the total cycle count is not compared.

| Tests | Compared | Order | Timing |
| --- | ---: | ---: | ---: |
| Without an address error | 261,894 | 261,271 (99.8%) | 261,271 (99.8%) |
| With an address error | 55,606 | 55,606 (100%) | 55,606 (100%) |
| Run again with the trace exception | 122,838 | 122,521 (99.7%) | 122,521 (99.7%) |

Every test of 126 of the 127 files passes at both levels. The exception is `TRAPV`: when the trap is taken from user
mode (623 tests, and 317 of the runs with the trace exception), the data has the supervisor program function code (6)
on the prefetch before the exception, the core the user one (2). The core keeps the user function code, because that
prefetch belongs to the instruction as we read the manual, which sets the S bit during exception processing (6.1.3,
6.2). The README of SingleStepTests/m68000 says that its `TRAPV` tests are not verified and that something about them
seems to depend on the S bit.

SingleStepTests has no interrupts. The core stacks the low word of the PC, runs the interrupt acknowledge cycle, then
stacks the rest of the frame and reads the vector, as in Figure 5-11 of the manual. The order of the rest (SR, then the
high word of the PC) is that of the other exceptions in the data, and the positions of the idle cycles are an
approximation that gives the manual's total (44, Table 8-14).

## License

MIT. See [LICENSE](LICENSE). Test values from third parties: [THIRD_PARTY.md](THIRD_PARTY.md).
