# yac68k

A cycle-counting MC68000 CPU core in C++11, for use in emulators. MIT license.

Status: 1.6: the MC68000; in builds with their CMake options (off by default, [CPU model](#cpu-model)) the MC68010
([docs/m68010.md](docs/m68010.md)), the MC68020 and MC68EC020, the MC68030 and MC68EC030, the MC68040, MC68LC040 and
MC68EC040, and the MC68060, MC68LC060 and MC68EC060 ([MC68020](#mc68020) to [MC68060](#mc68060)); the MC68881 and
MC68882 as a memory-mapped peripheral ([docs/fpu.md](docs/fpu.md)). The API follows the rules in
[docs/compatibility.md](docs/compatibility.md). Changes are listed in [CHANGELOG.md](CHANGELOG.md).

- The 68000 instruction set, with the cycles of each instruction and the prefetch (IRD / IRC). Every bus access is
  a call to your code, unless you map the memory as a [fast page](#fast-pages).
- Exceptions: bus error and address error (with the 7-word frame; the 68010's format $8 frame), double fault (halt),
  trace, interrupts (autovectored, vectored, spurious, level 7 edge), STOP, RESET, privilege violation, line A /
  line F, TRAP, TRAPV, CHK, divide by zero.
- No C++ exceptions, RTTI, heap or iostream in the core. It builds for bare-metal targets without a libc
  ([Platforms](docs/platforms.md)).
- All 317,500 tests of [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) pass (registers, memory,
  cycles). See [Accuracy](#accuracy).
- An MC68881 or MC68882 as a memory-mapped peripheral, in a library of its own ([MC68881](#mc68881)): all instructions
  and data formats, exceptions, FSAVE and FRESTORE, and optional execution times.

Not supported: bus arbitration (BR / BG). The models after the 68000 are off by default (see [CPU model](#cpu-model)).
The 68020 and 68030 run FPU instructions through their coprocessor interface, with an FPU that your Bus answers in CPU
space (for example `Mc68881`); the 68040 and 68060 have their FPU on the chip, in a library of its own.

Requires C++11 or later. CI builds and tests it with GCC and Clang (Linux amd64 / arm64, macOS arm64) and with MSVC
and clang-cl (Windows x64).

## Quick start

With CMake's FetchContent (give a tag or a commit):

```cmake
include(FetchContent)
FetchContent_Declare(yac68k GIT_REPOSITORY https://github.com/j3tm0t0/yac68k.git GIT_TAG <tag or commit>)
FetchContent_MakeAvailable(yac68k)
target_link_libraries(your_emulator PRIVATE yac68k::yac68k)
```

Derive a class from `m68k::Bus`, give it to `m68k::Cpu`, reset and run:

```cpp
#include "yac68k/m68k.h"

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000] = {};   // 64 KB, mirrored over the 16 MB address space

    uint8_t read8(uint32_t addr, int) override { return ram[addr & 0xffff]; }
    uint16_t read16(uint32_t addr, int) override {
        addr &= 0xffff;
        return (uint16_t)((ram[addr] << 8) | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override { ram[addr & 0xffff] = value; }
    void write16(uint32_t addr, uint16_t value, int) override {
        addr &= 0xffff;
        ram[addr] = (uint8_t)(value >> 8);
        ram[addr + 1] = (uint8_t)value;
    }
};

int main() {
    static Board board;
    // ... put the initial SSP at address 0, the initial PC at 4 and a program in board.ram ...
    m68k::Cpu cpu(&board);
    cpu.reset();         // reads the initial SSP and PC
    cpu.run(100000);     // runs at least 100,000 cycles
}
```

Complete programs, built and run by `ctest`:

- [examples/hello.cpp](examples/hello.cpp): 64 KB of RAM, a short program and an output port.
- [examples/board.cpp](examples/board.cpp): an invented board with ROM, RAM, a timer interrupt (level 6,
  autovectored), console output, a switch input and bus errors for unmapped addresses. The host loop runs the CPU up
  to the next device event, updates the interrupt line, and skips ahead while the CPU waits in STOP.
- [examples/mc68881.cpp](examples/mc68881.cpp): a 68000 program that computes with a memory-mapped MC68881.
- [examples/fastpages_savestate.cpp](examples/fastpages_savestate.cpp): the same program with and without fast
  pages (same result and cycle count, no bus calls for the mapped page), and a saved state restored into a new `Cpu`
  that finishes with the same result and cycle count.
- [examples/m68020.cpp](examples/m68020.cpp): the MC68020 ([MC68020](#mc68020)) with a Bus of 32-bit cycles, a
  scaled index and a bit field instruction, run with the instruction cache off and on.
- [examples/m68020_fpu.cpp](examples/m68020_fpu.cpp): the MC68020 with an MC68881 ([FPU](#an-fpu-for-the-68020)), its
  execution times, and the line F exception when there is no FPU.
- [examples/m68030.cpp](examples/m68030.cpp): the MC68030 ([MC68030](#mc68030)) with its MMU and caches, a page
  that a bus error handler maps, and `Cpu::translate()`.
- [examples/m68040.cpp](examples/m68040.cpp): the MC68040 ([MC68040](#mc68040)) with its MMU, a copyback cache, a device
  that uses the memory directly, and the FPU.
- [examples/m68060.cpp](examples/m68060.cpp): the MC68060 ([MC68060](#mc68060)) with its MMU and caches on, a page
  that its access error handler supplies, and a device that asks for the data in the cache.
- [examples/m68010_paging.cpp](examples/m68010_paging.cpp): demand paging on the 68010. A page answers with a bus error
  until the handler has it mapped; RTE continues the instruction that faulted.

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

With FetchContent, as in the [quick start](#quick-start). By default, tests and examples are not built when yac68k is
a subdirectory or fetched with FetchContent (`YAC68K_BUILD_TESTS` / `YAC68K_BUILD_EXAMPLES` default to `ON` only in
a top-level build).

Installed with `cmake --install` (CMake 3.15 or later; static library, headers and a CMake package config), then found
with `find_package`:

```sh
cmake -S yac68k -B build-yac68k -DYAC68K_BUILD_TESTS=OFF -DYAC68K_BUILD_EXAMPLES=OFF
cmake --build build-yac68k
cmake --install build-yac68k --prefix /path/to/prefix
```

```cmake
find_package(yac68k 1.6 REQUIRED)     # with -DCMAKE_PREFIX_PATH=/path/to/prefix if it is not a default location
target_link_libraries(your_emulator PRIVATE yac68k::yac68k)
```

`find_package` accepts the same major version (1.x for 1.0), which keeps source compatibility
([docs/compatibility.md](docs/compatibility.md)). The install rules are added by default only in a top-level build
(`YAC68K_INSTALL` defaults to `ON` only there). A `YAC68K_SETJMP_HEADER` given at build time is part of the installed
target, so that header must also be on the include path of the projects that use it.

Build the library with the same compiler, the same C++ version and the same `YAC68K_*` definitions as your program
([docs/compatibility.md](docs/compatibility.md)).

Or compile the source files as part of your own target, with your own flags and `include/` on the include path.
`yac68k.cmake` (CMake variables `YAC68K_SOURCES`, `YAC68K_INCLUDE_DIRS`) and `yac68k.mk` (Make variables
`YAC68K_SRCS`, `YAC68K_INCLUDES`, `YAC68K_DEPS`) list those of the CPU. All of `src/*.cpp` works too, but it also
compiles the [MC68881](#mc68881).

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

## API

The header is `yac68k/m68k.h`; everything is in namespace `m68k`.

The API is what this section describes. `yac68k/m68k_internal.h` (helpers that the core uses) and `yac68k/detail/`
(with `m68k::fpu`) are installed, but they are internal and may change. `m68k::detail` (the state of the CPU in
`detail::CpuCore`) is internal and may change; the instruction code is in the class template `detail::Core` in
`src/m68k_core.h`, which is not installed.

### Memory map: the Bus

```cpp
class Board : public m68k::Bus {
    uint8_t read8(uint32_t addr, int fc) override;
    uint16_t read16(uint32_t addr, int fc) override;
    void write8(uint32_t addr, uint8_t value, int fc) override;
    void write16(uint32_t addr, uint16_t value, int fc) override;
    // Optional:
    uint8_t tasRead(uint32_t addr, int fc) override;   // TAS read-modify-write cycle (default: read8)
    void tasWrite(uint32_t addr, uint8_t value, int fc) override;  // (default: write8)
    int interruptAck(int level) override;              // see Interrupts (default: autovector)
    void resetDevices() override;                      // the RESET instruction (default: nothing)
    // 68010: MOVES with function code 7, and BKPT (default: false, a bus error)
    bool cpuSpaceRead(uint32_t addr, int size, uint32_t& value) override;
    bool cpuSpaceWrite(uint32_t addr, int size, uint32_t value) override;
};
```

- These rules are for the 68000 and 68010. The MC68020 has 32 address bits, bus cycles of 8, 16 or 32 bits, data at
  any address and a time of its own for each access: see [its Bus](#the-bus-of-the-68020).
- Addresses are 24 bits (A23-A0). `read16` and `write16` always get an even address: the core takes an address error
  before it calls them with an odd one.
- A long word is two word accesses, usually high word first. Some go low word first, as in the SingleStepTests
  data: the write-back of a read-modify-write instruction, MOVE.L and MOVEM.L to -(An), the reads of ADDX.L /
  SUBX.L -(An), and the exception frames. If the second access takes a bus error, the first one has been made.
- `fc` is the function code: `m68k::FC_USER_DATA` (1), `FC_USER_PROG` (2), `FC_SUPER_DATA` (5) or `FC_SUPER_PROG`
  (6). During `interruptAck()` there is no memory access; `m68k::FC_IACK` (7) is for the `fc` argument of
  `busError()` there. On the 68010, MOVES gives the function code of SFC or DFC, which can be any of 0 to 6 here.
- CPU space (function code 7) on the 68010: MOVES with SFC or DFC = 7 calls `cpuSpaceRead()` / `cpuSpaceWrite()`
  instead, once per bus cycle. `size` is in bytes (1 or 2) and the value is in the low bits; a long word is two
  calls of size 2, in the same order as MOVE.L. Return false to end the cycle with a bus error, as the default
  does; then there is no second call. Splitting a long word into two calls of size 2 is this library's choice:
  the 68010 has a 16-bit data bus, and the manuals do not describe MOVES in CPU space. BKPT calls
  `cpuSpaceRead(0, 2, value)` once for its breakpoint acknowledge cycle (all address lines low on the 68010) and
  ignores the value and the result: the illegal instruction exception follows in any case. Size 2 is also a choice:
  the processor neither accepts nor sends data in that cycle.
- Each access takes 4 cycles (68000, 68010). To add wait states, call `cpu.addCycles(n)` (n >= 0) from the callback.
  `cpu.cycles()` already includes the current access when the callback runs. It is not yet the cycle count at the end
  of the instruction, which may make more accesses after this one: take that after `step()` or `run()` returns.
- The callbacks get no `Cpu` argument. To call `busError()`, `addCycles()`, `setIPL()` or `endRun()` from them, give
  your Bus a pointer to its `Cpu` after you construct the `Cpu` (see [A host loop](#a-host-loop)).

### CPU model

`Cpu cpu(&bus)` is an MC68000. `m68k::Model` lists the models; `Cpu::modelAvailable(model)` tells whether the build
has one, and `cpu.setModel(model)` switches to it, keeping the registers and the rest of the state. `setModel()`
returns false and changes nothing if the build does not have the model, so check its result (GCC and Clang, and MSVC
from C++17, warn when it is ignored). A switch to a model clears the registers it does not have: VBR, SFC and DFC for
the 68000; the T0 and M bits of SR, CACR, CAAR and the supervisor stack pointer that M did not select for the 68000 and
68010. A7 keeps its value. A change of model, also between the 68020 and the 68EC020, empties the instruction cache and
ends the overlap that a write leaves to the next instruction (`CpuState::overlap`).

The MC68010 (`Model::M68010`) is in the build when the core's sources are compiled with `YAC68K_WITH_68010` defined
(CMake: `-DYAC68K_WITH_68010=ON`; the plain source lists or your own build: `-DYAC68K_WITH_68010` in the flags of the
core's sources). It is off by default. [docs/m68010.md](docs/m68010.md) describes it: the new registers and
instructions, the format $0 and $8 frames, RTE continuing an instruction after a bus or address error, loop mode, the
timing, and what this library chose where the manuals are open.

The MC68020 (`Model::M68020`) and the MC68EC020 (`Model::M68EC020`, the same CPU with 24 address bits) are in the
build with `YAC68K_WITH_68020`, in the same ways (`-DYAC68K_WITH_68020=ON` in CMake). It is independent of
`YAC68K_WITH_68010`. Both share one opcode table. The MC68030 (`Model::M68030`) is in the build with
`YAC68K_WITH_68030` (`-DYAC68K_WITH_68030=ON`), the MC68040 (`Model::M68040`) with `YAC68K_WITH_68040`
(`-DYAC68K_WITH_68040=ON`), and the MC68060 (`Model::M68060`) with `YAC68K_WITH_68060` (`-DYAC68K_WITH_68060=ON`),
independent of the others. The 68040 and the 68060 also need two objects from the program. The MC68LC040
(`Model::M68LC040`) and MC68EC040 (`Model::M68EC040`) are in the builds with the 68040, share its opcode table, and
need one of the two objects; the same for the MC68LC060 (`Model::M68LC060`) and MC68EC060 (`Model::M68EC060`) with the
68060. The MC68EC030 (`Model::M68EC030`) is in the builds with the 68030 and shares its table.
[MC68020](#mc68020), [MC68030](#mc68030), [MC68040](#mc68040) and [MC68060](#mc68060) describe the later models.

Each model adds its code and a 128 KB opcode table, the 68060 another 205 KB ([Platforms](docs/platforms.md)). In a build with more than one
model, `step()` checks the model each time: with the 68000, `step()` takes 2-3% more instructions than in a build
with the 68000 only (`run()` checks once per call and is unchanged).

### MC68020

The 68020 and the 68EC020 are in the build with `YAC68K_WITH_68020` ([CPU model](#cpu-model)). They are complete since
1.2: the rules of [docs/compatibility.md](docs/compatibility.md) hold for them. Choose the model before `reset()`, and
check the result:

```cpp
m68k::Cpu cpu(&board);
if (!cpu.setModel(m68k::Model::M68020)) return 1; // the build has no 68020
cpu.reset();     // the ISP from vector 0, the PC from vector 1; CACR = 0, so the cache is off
m68k::ControlRegisters c;
cpu.getControlRegisters(c);
c.cacr = 1;      // CACR.E: the instruction cache on, as a boot program does with MOVEC
if (!cpu.setControlRegisters(c)) return 1;
cpu.run(100000); // at least 100,000 clocks of the 68020
```

[examples/m68020.cpp](examples/m68020.cpp) is a complete program. "UM" below is the MC68020 User's Manual (MC68020UM),
"PRM" the M68000 Family Programmer's Reference Manual.

#### The Bus of the 68020

A `Bus` written for the 68000 works, but the 68020 calls it in other ways:

- 32 address bits (24 on the 68EC020). `setFastPage()` covers the first 16 MB; above, the 68020 has
  `setFastPage32()` with an extension block (below).
- Words and longs may be at any address: only an instruction fetch from an odd address is an address error. Every long
  is written in ascending address order (the 68000 writes some low word first).
- Bus cycles as on the chip (UM 5-5 to 5-21, Table 5-6): each operand is split into bus cycles by the port width of the
  device, which `Bus::portWidth(addr, fc)` returns (8, 16 or 32; default 32; a fast page counts as 32), and by the
  address. A cycle moves the bytes up to the next boundary of the port, in ascending address order. It is one call of
  `read8`, `read16` or the new `read32` (and the writes), or two calls where no single one fits: 3 bytes, or 2 bytes at
  an address 4n+1. A bus error in the second of two calls fails the whole cycle: with DF set, RTE of $B makes both
  calls again (only completed cycles are not made again). `read16` / `write16` always get an even address, `read32` /
  `write32` a multiple of 4. The default `read32` / `write32` make two 16-bit calls, high word first: a wait added
  with `addCycles()` in `read16` then counts twice for one cycle, so override `read32` or give the area a 16-bit port.
- A bus cycle (one call, or two as above) is part of the instruction's time ([Time](#time-of-the-68020)): it does not
  take 4 cycles. `Cpu::addCycles()` in a callback adds wait states, which count when the cycle happens. A bus class
  (below) gives an area its port width and wait states without asking the Bus.
- CPU space (function code 7): one `cpuSpaceRead()` / `cpuSpaceWrite()` call per operand, of size 1, 2 or 4, for MOVES
  with SFC / DFC = 7, BKPT (its answer is executed), CALLM / RTM with access level hardware, and the coprocessor
  interface (an FPU, for example). Each is described below; by default nothing answers.
- `busLock(true)` and `busLock(false)` around the read-modify-write cycles of CAS, CAS2 and TAS. On the 68060 also for L
  in the BUSCR, where the lock can last over several instructions and their fetches ([MC68060](#bus-lock-of-the-68060)).
- Bus classes and fast pages above 16 MB need an extension block, memory that you give the CPU (optional):

  ```cpp
  alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(1)]; // 1 detail block for an area above 16 MB
  cpu.setExtension(ext, sizeof ext);
  m68k::BusClass rom;   // the default class 0: Bus::portWidth() decides, no wait states
  rom.portWidth = 16;   // 8, 16 or 32 bits; Bus::portWidth() is then not asked
  rom.waits.read16 = 2; // clocks added to each 2-byte read cycle
  cpu.setBusClass(1, rom);              // classes 0 to 15
  cpu.setPageClass(0x00f0, 16, 1);      // 64 KB pages $00F0-$00FF ($00F00000-$00FFFFFF)
  cpu.setFastPage32(false, 0x0100, ram, ram); // a fast page at $01000000
  ```

  The wait states of a class are added once per bus cycle, by its size (1, 2, or 3 and 4 bytes), also for fast pages
  and TAS. The second to fourth cycle of a burst (a line of the 68040 or 68060, MOVE16, a burst of the 68030) have those
  of `burstRead` or `burstWrite` instead, by default the same as the first cycle: memory with 5 wait states for the first
  long word and 1 for the others has `waits.read32 = 5` and `burstRead = 1`. A class's port width applies to fast pages too; a fast page whose class has width 0 is a 32-bit port. On the
  68030 a class's `cacheInhibit` is the CIIN input of its pages, on the 68040 their TCI input; its `termination` says
  how the devices end a bus cycle: 0 (the default) asynchronous, 1 synchronous, 2 synchronous with bursts, the last two
  only with `portWidth` 32 (`setBusClass()` returns false otherwise). The 68030 bursts with 2 (see the 68030 below),
  and an asynchronous cycle takes 1 clock more there ([Time of the 68030](#time-of-the-68030)); the 68020 and 68040
  ignore `termination`. The 68000 and 68010 ignore both.
  `extensionSize(n)` has room for `n` detail blocks (0 to 127): a 16 MB area above the first takes one when its pages
  differ in class, or for its fast pages. Detail blocks are not given back until the next `setExtension()`. The functions return
  false without a block or when no detail block is left. The block is configuration like the fast pages: it is not
  part of `CpuState`, stays set across `setModel()`, and the 68000 and 68010 ignore it (the 68030 and 68040 use it
  as the 68020 does). `extensionSize(0)` is about 680 bytes, each detail block 4.4 KB with 32-bit pointers (8.4 KB with
  64-bit).

#### What is exact and what is approximate

Exact, as far as the manuals say: which bus cycles an instruction makes, their order, size, address and function
code; the hits and misses of the instruction cache; the results, the flags and the exception frames. Where the manuals
leave something open, this library makes a choice, and each one is in the [list of choices](#choices-of-the-68020).

Approximate: the clocks. The manual gives for each instruction a best case, a cache case and a worst case, and says
that exact times cannot be computed from them (UM 8-1, 8-9). yac68k charges the cache case plus the rules under
[Time](#time-of-the-68020): a program's total is near the manual's examples, but a single instruction can be a few
clocks off, and a bus cycle does not happen at the clock where the chip would make it.

#### Time of the 68020

The manual gives no exact clock counts, only for each instruction a best case, a cache case and a worst case (UM
section 8; its tables are in `tools/timing020/um20-section8.tsv`). yac68k charges an instruction (or the processing of
an interrupt or a trace) when it ends:

1. the cache case of its row and of its effective address (the table that the row's footnote names);
2. for each long word of code really fetched from the Bus, a share of the worst case's extra time: (worst case - cache
   case) / the worst case's prefetches. A cell whose worst case is printed below its cache case (MOVE #<data>.B,W to
   Dn, UM 8-23 and 8-26) adds nothing per long word;
3. 3 clocks (a bus cycle without wait states, UM 5-24, 8-9) for each bus cycle beyond the row's: a misaligned operand,
   a narrow port, a long word of code split by its port;
4. less an overlap after an instruction whose last data bus cycle was a write: 1 clock plus the wait states of that
   write (the fetches of code after it do not count). The next instruction is never below its best case.

Wait states are added to `cycles()` when their bus cycle happens. In a Bus call during an instruction, `cycles()` is
the time at the start of the instruction plus the wait states so far (but in a [coprocessor
instruction](#time-of-a-coprocessor-instruction)). The overlap is part of the CPU state
(`CpuState::overlap`). `setRegisters()` and a change of model clear it, as they start a new instruction stream in which
no write of the old one can be pending; `loadState()` takes the state's value.

- The examples of UM 8-4 to 8-11 (Table 8-1: `MOVE.L D4,(A1)+`, `ADD.L D4,D5`, `MOVE.L (A1),-(A2)`,
  `ADD.L D5,D6`; 32-bit memory) in clocks, for each instruction:

  | Example | Manual | yac68k | The rule behind the difference |
  | --- | --- | --- | --- |
  | 1: no cache, odd word | 6 0 9 1 = 16 | 4 2 7 2 = 15 | A long word of code costs the share (WC - CC) / p of the instruction that fetches it (ADD #2 and ADD #4, 1 clock each); in the manual a prefetch takes its 3 bus clocks where it falls, and delays the data cycles of MOVE #1 and MOVE #3. The overlap is 1 clock; the manual's write of MOVE #1 hides all of ADD #2 |
  | 2: no cache, even word | 4 3 6 3 = 16 | 5 1 9 1 = 16 | The same total. The long words of code are fetched by the MOVEs here (1 and 2 clocks), by the ADDs in the manual; the overlap after each MOVE is 1 clock |
  | 3: cache | 4 0 7 1 = 12 | 4 1 7 1 = 13 | The overlap after the write of MOVE #1 is 1 clock; in the manual ADD #2 (2 clocks) runs entirely during the 3 clocks of that write |
  | 4: cache, 1 wait state | 5 0 8 0 = 13 | 5 0 9 0 = 14 | Every wait state is added when its bus cycle happens; in the manual the waits fall where the bus would be idle anyway (UM 8-8), so 1 of the 2 waits of MOVE #3 adds no time |

  None of these is a slip in a rule: each follows from charging an instruction by its own table row and bus cycles,
  which the timeline of the examples does not do (UM 8-9: exact timing from the tables is impossible). The overlap of
  1 clock fits the four totals best: they are off by 3 clocks in all, by 9, 7 and 9 with 0, 2 and 3. Hiding wait
  states as in example 4 would need the internal steps of each instruction, which the tables do not give.
- `cycles()` never goes back, between any two Bus calls or instructions, the overlap included: an instruction adds
  0 clocks or more. One that follows a write may add 0 (UM 8-5); time advances over any two instructions.
- Outside an instruction (reset, a halted or stopped CPU) a bus cycle takes 4 clocks, as on the 68000.

Choices where the tables say nothing (each is also in the [list of choices](#choices-of-the-68020)):

- An exception that an instruction takes after it started (CHK, CHK2, division by zero, the format error) adds the
  trap time of TRAPcc (UM 8-39) to the instruction's. TRAP #n, TRAPcc and TRAPV have rows of their own; an illegal or
  privileged instruction, line A and line F take only their exception row.
- A bus error ($B frame) takes Bus Cycle Fault (Long) (UM 8-40) in place of the instruction it ends. The $A frame (an
  odd target, a failed fetch of the next opcode, taken at the instruction boundary) takes Bus Cycle Fault (Short) as a
  unit of its own after the instruction's. A fetch fault that is deferred ends nothing: the instruction that runs
  again is timed as a new one (the wait states of the first run stay).
- RTE of $A and $B takes RTE (Short Fault) and RTE (Long Fault); the instruction that RTE of $B runs again is part of
  that unit, its bus cycles beyond the row's reads 3 clocks each.
- BKPT adds its row (UM 8-39) to the time of the instruction that its breakpoint cycle gives, or, when nothing
  answers, to the time of the illegal instruction exception. A BKPT that gets another BKPT takes its row alone; the
  other BKPT runs as the next instruction, in the next step, with a breakpoint cycle of its own.
- RTE takes the row of the frame that ends it, plus RTE (Throwaway) for each throwaway frame before it (the footnote
  of UM 8-40).
- A coprocessor instruction has [times of its own](#time-of-a-coprocessor-instruction).
- Without a row, an instruction takes 3 clocks for each of its bus cycles: RTE that takes the format error for
  a format without a row (3 to 8, $C to $F, or a ninth throwaway frame), with the format error itself, without the trap time or BKPT's row. Line F (without an answer, or as the vector that the coprocessor asks
  for), a privilege violation and a bus error keep their rows.
- Exception processing that ends in a double fault takes 3 clocks for each of its bus cycles, the last one included (a
  choice: the tables have no row for it), at least 1 clock.
- RTE of a frame $9 that it refuses (see [Details](#details-of-the-68020)) takes RTE (Coprocessor) and the trap time of
  the format error, as an instruction that takes an exception after it started.
- NBCD in memory is timed as NEG, EXTB.L and CHK.L as EXT and CHK, MOVE from CCR as MOVE from SR.
- PACK and UNPK on memory take 16 clocks from the cache, where UM 8-32 prints 13: the word is moved as two byte
  accesses (see [Details](#details-of-the-68020)), and the third data cycle costs 3 clocks by rule 3.
- The two CALLM rows that UM 8-38 prints alike are told apart by their reads (5: no change of stack, 6: a change).
- (d16,An,Xn) in the tables is the full extension word format with a word displacement, a base and an index; a word
  displacement without one of them is (d16,B).
- Four rows of the immediate tables have labels that do not say which cell they are (UM 8-15, 8-17, 8-18;
  `tools/timing020/gen.py` names them) and are not used. For those cells, and for the kinds the immediate tables do
  not list (An, and -(An) in the calculate tables), the time is the table without immediate plus the immediate's row
  with Dn.

#### Time of a coprocessor instruction

Section 8 of the 68020's manual and section 11 of the 68030's have no row for a coprocessor instruction. The
MC68881/MC68882 User's Manual ("UM81") has the CPU's part of it in 8.4 and 8.5, for an MC68020 with memory cycles of 3
clocks. yac68k takes the cache case of these tables, and lets the clocks pass while the dialog goes on, so `cycles()` in
`cpuSpaceRead()` and `cpuSpaceWrite()` shows the coprocessor how much time went by between two accesses:

| Part | Clocks | UM81 |
| --- | --- | --- |
| Start of a general instruction, FBcc and FScc, to the end of the first read of the response register and 4 more | 14 | Table 8-9, Figure 8-4 |
| End after a null primitive | 4 | Table 8-10 |
| From one read of the response register to the next while the coprocessor is busy | 10 | 8.4 |
| Operand of 1 to 3 long words from memory, or to it | 19, 25, 31 | Tables 8-11, 8-21 |
| Operand from Dn; to Dn | 14; 17 | Tables 8-11, 8-21 |
| Immediate operand of a byte or word, or of 1 to 3 long words | 14, 18, 22, 26 | Table 8-12 |
| Immediate operand for 1 to 3 control registers of the FPU | 16, 18, 21 | Table 8-21 |
| Effective address of the operand, more | 2 to 21 | Table 8-1 |
| FMOVEM, for each FP register to memory; from memory | 25; 31 | Tables 8-21, 8-6 |
| End of FBcc, taken or not; of the other conditional instructions | 6 or 4; 4 to 29 | Table 8-20 |
| FSAVE; FRESTORE, without the frame | 16; 21 | Tables 8-9, 8-22, 8-23 |
| Each long word of the frame | 6 | Tables 8-22, 8-23 |
| Exception before an instruction; inside one | 22; 32 | Table 8-24 |
| Interrupt inside an instruction (frame $9); with M set | 36; 47 | Table 8-24 |

So FMOVE.X FP0,FP1 takes the CPU 14 + 4 = 18 clocks. The FPU works beside that, if it has a time
([docs/fpu.md](docs/fpu.md#timing)).

FMOVE.L FP0,D0 takes 14 + 10 + 17 + 4 = 45, and to (A0) with its 2 for the address 49; FMOVE.D takes 55 and FMOVE.X 61. The 10
are a second read of the response register: the MC68881 answers the first one with "come again", because it has to convert
the number (8.5.2.2). The 17 to 31 of the transfer do not have them. In the manual that time is in the conversion, a table
of its own (8-16, never less than 16 clocks), so it does not count twice. With `Mc68881::setTiming(true)` the CPU reads on
until the number is ready: FMOVE.S, .D and .X of an ordinary number to (A0) take 79, 85 and 71 clocks, 3 less than Table 8-2
with those 2. The MC68882 lets the CPU go with the request for the transfer in FMOVE.S, .D and .X: 38, 44 and 50.

- The tables include their bus cycles of 3 clocks. yac68k counts those that happen instead (rule 3 above; 3 clocks each on
  the 68020, on the 68030 2 and the wait states of the bus class), so none counts twice. Accesses to the coprocessor are 3
  clocks, and 5 for reads of the response and restore registers. What your Bus adds with `addCycles()` comes on top.
- Code from the Bus costs its bus cycles, and at the end of the instruction a share of the worst case (Tables 8-10, 8-20
  and 8-23).

What of this is not in the manual:

- The 68030 (an inference): UM81 says that it is always faster than the tables, but not by how much. The same numbers fit the
  one instruction that was measured on a 68030 ([below](#the-68030-beside-a-real-one)).
- An operand to the CPU takes the time of one to three control registers, as Table 8-21 gives it (an inference; the rows for
  operands of data count one bus cycle more).
- FMOVEM from memory: Table 8-21 has 23 clocks for a register, both rows of Table 8-6 31. yac68k takes 31 (a choice).
- Table 8-6 (control registers and FMOVEM) adds two clocks if the coprocessor is an MC68882. The CPU does not know which
  one it has: not done (a choice). The tables of the other instructions say nothing like that.
- Primitives that only other coprocessors use take their accesses, and 2 clocks before the next read of the response
  register, as after an operand; a transfer from the instruction stream as an immediate operand (inferences).
- An interrupt before an instruction of the coprocessor, or when it begins again after a busy primitive, is like any other. Table 8-24 has 26
  clocks and 41 with M set, as the 68020's manual; the 68030's has 23 and 33, which yac68k takes there.
- RTE of a frame $9: Table 8-24 has the next read of the response register in its row. Here that read takes its own time, in
  the next `step()`, and the row 5 clocks less.
- A bus error in the dialog adds its row to the clocks that have passed, and the RTE that goes on in the dialog its own
  before the next access: the access that failed counts, nothing else twice. A bus error before the first access to the
  coprocessor (code, the format word of FRESTORE) is as in other instructions.
- Nothing of a coprocessor instruction overlaps with its neighbours, also not with a write before it (a choice).

#### Details of the 68020

- SR has T1 (bit 15), T0 (14), S (13) and M (12). `Registers::ssp` is the supervisor stack pointer that M selects:
  the ISP if M = 0, the MSP if M = 1. A write to SR that changes S or M switches A7 between USP, ISP and MSP.
- MOVEC also reaches CACR ($002), CAAR ($802), MSP ($803) and ISP ($804).
- `ControlRegisters` has CACR (bits E and F are kept; C and CE act as with MOVEC), CAAR, MSP and ISP. On the 68020
  every field of `ControlRegisters` is a register, so read, change and write them:

  ```cpp
  m68k::ControlRegisters c;
  cpu.getControlRegisters(c);
  c.vbr = 0x10000;
  bool ok = cpu.setControlRegisters(c);
  ```

  `setRegisters()` writes `Registers::ssp`, `setControlRegisters()` writes ISP and MSP: the later call wins.
- Reset clears T1, T0 and M, sets S and the mask 7, clears VBR and CACR, and loads the ISP from vector 0. SFC, DFC, CAAR,
  MSP and USP keep their values: the manual does not say, and this is our choice.
- The addressing modes of the 68020 (PRM 2.2): the scale of the index in the brief extension word, and the full
  extension word with base and outer displacements, suppressed base or index, and memory indirect pre- and
  post-indexed.
  - A full extension word with a reserved value (bit 3 set, base displacement size 00, I/IS 100, or I/IS 101 to 111
    with the index suppressed) is an illegal instruction exception that stacks the address of the instruction.
    Registers that the instruction changed before (an (An)+ source, for example) keep the change. The manuals do not
    define these values; this is a choice.
  - With the PC as base (suppressed or not), the pointer of a memory indirect mode is read from program space, as the
    operand is (PRM 2.1; the figures of 2.2.14 and 2.2.15).
- CLR does not read its operand, as on the 68010, and MOVEM to registers reads no word after the last register. The
  68000 does both reads.
- The new integer instructions (PRM section 4): MULU.L, MULS.L, DIVU.L, DIVS.L, DIVUL.L, DIVSL.L, CHK.L, CHK2, CMP2,
  LINK.L, EXTB.L, TRAPcc, PACK, UNPK, and Bcc / BRA / BSR with a 32-bit displacement. Also on the 68020: CMPI with a
  PC-relative destination; TST with An, PC-relative and immediate operands; MOVEM to -(An) with An in the list stores
  the initial An minus the operand size. Where the manual leaves a result undefined:
  - MULU.L / MULS.L with a 64-bit result and Dh = Dl: the register holds the high half.
  - DIVx.L: on overflow V = 1, C = 0, and N, Z and the registers are unchanged; on division by zero C = 0, and N, Z
    and V are unchanged. With Dr = Dq only the quotient is kept.
  - CHK.L sets N, Z, V and C as CHK.W does (N from Dn, Z if Dn = 0, V = C = 0). CHK2 and CMP2 leave N and V unchanged
    on the 68020 and 68040; the 68030 sets them [as a real one does](#choices-of-the-68030).
  - CHK2 / CMP2: the manual asks for the lower bound to be the smaller one (signed or unsigned, as the program
    means them). The range is taken as going up from the lower bound to the upper bound with wraparound, which is
    right for both kinds; bounds in the other order give that wrapped range.
  - PACK and UNPK on memory move bytes: the word side is two byte accesses, low-order byte first (at the higher
    address).
- MOVES makes the 68020's bus cycles in the space of SFC / DFC (split by port width, no error at an odd address, never
  a fast page). In CPU space (FC 7) it makes one `cpuSpaceRead` / `cpuSpaceWrite` call per operand, of size 1, 2 or
  4.
- BKPT #n reads the breakpoint acknowledge cycle with `cpuSpaceRead(n << 2, 2, value)`. If it returns true, the low
  word of `value` is executed in place of BKPT; if it returns false or calls `Cpu::busError()`, BKPT is an illegal
  instruction exception, as on the 68010.
- The bit field instructions (BFTST, BFEXTU, BFEXTS, BFFFO, BFCHG, BFCLR, BFSET, BFINS) read in memory only the 1 to 5
  bytes that hold the field, as one operand of that size; BFCHG, BFCLR, BFSET and BFINS write the same bytes back. On a
  data register the field wraps from bit 0 to bit 31. The manuals do not give the bus cycles, nor some results; this
  library's choices:
  - 5 bytes are split at the long word boundary inside them, so that a 32-bit port sees one bus cycle per long word.
  - All reads come before the writes. BFINS, BFCHG, BFCLR and BFSET also read bytes that they replace completely.
  - A field in a data register with the offset in a register uses the offset modulo 32. BFFFO there returns the whole
    offset of the register plus the position of the bit found (`BFFFO D0{D1:D2},D2` with D1 = 35, D2 = 4 and no bit set
    in the field gives 35 + 4 = 39, not 7): PRM BFFFO says "the bit offset ... plus the offset of the first one bit",
    which allows both.
  - The reserved bits of the extension word (bit 15, bits 10-9 with Do = 1, bits 4-3 with Dw = 1) are not checked, as
    for CAS and CAS2.
- CAS, CAS2 and TAS on memory are locked sequences (read-modify-write cycles with RMC, UM 5-39 and Figure 5-30):
  `Bus::busLock(true)` before the first read, `busLock(false)` after the last access (also when a bus error ends the
  instruction). CAS and CAS2 make ordinary calls in between and never use a fast page; TAS calls `tasRead()` /
  `tasWrite()` in between, as on the other models, which do not call `busLock()`. When the
  comparison fails, nothing is written (UM 5-39 and the timing table on UM 8-38, which has no write cycle for an
  unsuccessful compare; the PRM gives the write-back as a 68040 feature). CAS2 reads operand 1, then
  operand 2, and on success writes operand 1, then operand 2 (the order of the writes is not in the PRM). Operands at
  odd addresses are no error. The reserved bits of the extension words are not checked.
- The instruction cache (UM 4-1 to 4-4) and the cache holding register (UM 1-12, 1-13):
  - Every instruction fetch reads the aligned long word that holds the word (UM 5-21), split by port width as any
    other operand. The next sequential fetch takes the other word from the holding register, without a bus cycle,
    whether the cache is enabled or not.
  - The holding register is emptied by a change of flow (a branch, a jump, an exception, `setRegisters()`) and after
    MOVE to SR, ANDI, EORI and ORI to SR and MOVE to CCR, after which the pipe is refilled from the space that the new
    SR selects (UM 2-3). ANDI, EORI and ORI to CCR do not empty it: UM 4-1 says only "an instruction ... that can modify
    the SR", and this is a choice. The manual promises the hit for "the next sequential prefetch" only; emptying it at a
    change of flow is our choice.
  - The cache: 64 long words, tag address bits 31-8 and FC2, used while CACR.E = 1 and `Cpu::setCacheDisabled()` (the
    CDIS input) is false; a miss is stored unless CACR.F = 1. On the 68EC020 the tag keeps A31-A24 (UM 4-1): addresses
    that differ only there are different entries, although the `Bus` sees the same address.
  - Only instruction fetches use the cache. A data write to code that is in the cache does not change the cached copy:
    the program sees the old instruction until it clears the cache with CACR.C or CE, as on the chip. Fast pages do not
    change this; they only make a miss cheaper.
  - Reset clears E, F and all entries (UM 4-3). A change of model clears the entries.
  - The entries are saved apart from `CpuState`: `saveCacheState()` / `loadCacheState()` with `m68k::CacheState`
    (its own `VERSION`); restore them after `loadState()`. The holding register and CDIS are in `CpuState`.
    `loadState()` of a state of the same model keeps the entries that the `Cpu` has (only a change of model clears
    them): without a `CacheState`, clear them after `loadState()` by setting CACR.C with `setControlRegisters()`, or
    the program may run on entries of another time.
  - A bus error while a long word is fetched for the cache marks its entry invalid (UM 5-56), whatever it held. With
    F = 1, E = 0 or CDIS asserted the cache would not store the long word, and the entry stays as it was (a choice:
    the manual names only the fill). See "Bus and address errors" below for when its exception is taken.
- CALLM and RTM (UM 9.7 to 9.8.2 on 9-15 to 9-20; PRM 4-64, 4-167), with module descriptors and frames of type $00 and
  $01. Type $01 talks to the access control hardware through `Bus::cpuSpaceRead()` / `cpuSpaceWrite()` in CPU space type
  1 (Figure 9-13): CAL at `$10000`, the access status at `$10004`, IAL at `$10008` and DAL at `$1000C` (size 1), and the
  descriptor address at `$10040 + 4 x FC` (size 4). A status of 0 or above 7 (Table 9-6), a bus error there, or a Bus
  that returns false is a format error (vector 14, a format $0 frame as in Table 6-5, the stacked PC is that of CALLM or
  RTM, UM 6.1.8) that changes no register; it is traced as the format error of RTE is (UM Table 6-4 puts both in group
  2), with T1 T0 = 10 and with 01 (a trap that is taken). So a system without access level hardware (the default
  `cpuSpaceRead()` returns false) gets the format error for every type $01 descriptor or frame, and type $00 works
  without the Bus doing anything. Where the manuals leave it open, the choices of this library:
  - CALLM type $01 follows the steps of UM 9.8.1: CAL is read, then a byte at SP, then the descriptor address and IAL
    are written, then the status is read. With a status of 4 to 7 the new SP comes from the descriptor (+$0C) and,
    for opt 000, the arguments are copied a byte at a time from the lowest address. The module entry word is read
    after these steps, so with the new access rights. RTM type $01 writes DAL, then reads the status (UM 9.8.2).
  - The frame (Figure 9-12) is written from its highest long word down. For type $00 its access level is 0. UM 9-19
    says the SP is not saved for type $00 with opt 000, but UM 8.2.16 counts 6 writes for type $00: the saved SP
    (+$14) is written in every case. The reserved word at +6 is written as 0; RTM ignores it and bits 31-24.
  - The high byte of the CALLM extension word and bits 11-0 of the module entry word (Figure 9-11) are not checked.
    The entry word is read as an operand in program space.
- Exceptions (UM section 6, Table 6-5):
  - Format $2 (6 words, the address of the instruction at +$08) for CHK, CHK2, TRAPcc, TRAPV, trace and zero divide;
    format $0 for the others. The stacked PC is that of the next instruction for those and for TRAP #n and
    interrupts, and that of the instruction itself for illegal instructions, line A, line F, privilege violations and
    the format error. The format error stacks format $0, as Table 6-5 (UM 6-27) lists it; the text of 6.1.8 (UM 6-10)
    says "a short bus fault stack frame" instead (a choice between the two).
  - An interrupt taken with M = 1 stacks its frame on the MSP, clears M and stacks a format $1 (throwaway) frame with
    the same PC and vector offset on the ISP, with S set in its copy of the SR. The SR on the MSP is the SR before the
    interrupt, S as it was (UM 6-17 allows either: a choice). The handler runs on the ISP.
  - Each frame is written as long words in ascending address order. The manual gives no order (UM 6-1, 6-26): this is
    a choice.
  - RTE takes formats $0, $1, $2, $9 (the coprocessor's), $A and $B (both below). After a $1 frame it loads the SR and starts again
    with the frame on the stack that is then active (the USP, with user function codes, if that SR has S = 0: UM 6-20
    allows the next frame on any of the three stacks), at most 8 throwaway frames in a row (a choice, so that a forged
    chain ends); a ninth, and every other format, is the format error exception, whose frame
    goes below the faulty one. As TRAP, a traced RTE that takes the format error is followed by the trace exception (UM
    Table 6-4 puts both in group 2).
  - Trace (UM 6.1.7): T1 T0 = 10 traces every instruction, 01 only a change of flow: a branch taken, a jump, a return,
    TRAP and a trap that is taken, and MOVE to SR, ANDI / ORI / EORI to SR, STOP and RTE. Instructions that write only
    the CCR are not a change of flow, and the reserved 11 traces every instruction, as 10 does (both choices). STOP
    under 01 is traced like every SR write, so it does not stop (UM 6-10 says this for 10 only). A trap's frame is
    stacked before the trace frame, so the trace handler runs first and returns to the trap handler (UM 6-20; UM 6-6
    says instead that the trace comes after the RTE of the trap handler).
- Bus and address errors (UM 5.5, 6.1.2, 6.1.3, 6.2, Table 6-5):
  - A data fault stacks the long frame $B (92 bytes), stacked PC the instruction. The UM allows the short frame $A for
    some faults; here every data fault is $B (UM 6-26 tells software to accept either). The SSW has DF, RW, SIZE (the
    bytes of the operand still to do, as SIZ1 SIZ0 in UM Table 5-2), FC2-FC0 and RM for TAS, CAS and CAS2; the data
    output buffer (+$18) holds the remaining bytes of a write, right-justified; the fault address (+$10) is that of the
    first byte still to do. RB is set in every frame and stage B is not modelled (its image is 0).
  - RTE of $B runs the instruction again from its start, as the 68010 does with its $8 frame. What it had completed is
    replayed from the frame, not made again: reads give the logged value, writes are skipped. The faulted operand: with
    DF set its remaining bytes are made again at the frame's fault address; with DF clear the handler did them (a read
    takes them from the data input buffer, +$2C). A write made again sends the data output buffer (+$18), so a register
    that the handler has changed does not change it. The offset and width that a bit field in memory takes from Dn are
    those of the first run too. The accesses after the failed one use the registers as the handler leaves them: with
    another data register, the last byte of a BFINS of 5 bytes is the new one's, and with another An, an operand that
    was read at the old address is written at the new one. A read-modify-write sequence (TAS, CAS, CAS2) runs again
    whole with DF set, the bus locked again (UM 6-26); with DF clear the handler emulated the whole instruction, and RTE
    goes on after it with the SR of the frame (UM 6-25). With DF set the fault address and the data output buffer of a
    locked sequence have no effect: every access of it is made again as the instruction has it (a choice). The same is
    true, with DF set or clear, of a fault while the frame of an exception is written that takes the place of the
    instruction (illegal, privilege violation, line A, line F, a reserved extension word): RTE takes that exception
    again from its start. So every completed read and write is on the bus once (the operands of a locked sequence, with
    DF set, and the writes of such an exception frame are the exceptions).
  - The frame goes on the supervisor stack below the SSP at the start of the instruction, less the bytes that the
    instruction pushes with -(A7) (all registers of MOVEM to -(A7), which moves A7 only at its end; 4 for any other
    push), as for the 68010: neither what it pushed nor what the handler pushed for it is overwritten, also by a second
    frame of the run after RTE. Other data that an instruction wrote below the supervisor SP is overwritten by the frame
    (this is not kept).
  - The words that the manual calls internal (+$08, +$14, +$1C to +$22, +$28 to +$2A, +$30 to +$34, +$36 bits 11-0 and
    +$38 to +$5B) are this library's own: the state of the instruction, its log of up to 9 long words (the reads, and
    the Dn with the offset and width of a bit field), and the change of the SP. Bits 15-12 of +$36 hold version 1, bits
    11-0 the SR stacked at +$00 (so that RTE runs the instruction with the changes that the handler made there); RTE of
    a $B frame of another version, or with values that do not fit, is a format error. A handler may change the SR, the
    PC of $A (RTE of $B has the address of the instruction in the internal words), DF, RC and RB of the SSW, the data
    output and input buffers, the fault address and the images of stages C and B; it has to give the internal words, of
    $A too, back as they are. (UM30 8-29 and 8-30 allow less: the SR, the data input buffer, DF, RC, RB and the images.
    That RTE uses a changed fault address or data output buffer is a choice.) RTE checks what it can of the internal
    words. Beyond that the result is not defined, but `step()` returns, nothing is undefined behavior in C++, and the
    state of the CPU stays a valid one. An instruction whose log does not fit takes the format error at its RTE, except
    RTE, which runs again from its start; the fault address, the buffers and DF have no effect then (this takes a chain
    of $1 frames). A fault in exception processing (writing a frame, reading a vector) stacks $B with the PC of the
    instruction it was for; RTE goes back there (and takes the trace again if that was the one).
  - A bus error in the dialog of a coprocessor instruction (any access after its first one: to an interface
    register, to an operand, to the instruction stream, or to the frame or vector of an exception that the
    coprocessor asks for) stacks $B at once, kind 7 in bits 2-0 of +$08, stacked PC the instruction. RTE goes on at
    that point of the dialog (UM30 10.5.2.8): the accesses to the coprocessor, to operands and to the instruction
    stream that were complete are not made again, and the one that failed is made again, or, with DF clear, not at
    all: the handler made it (a read of an interface register or of an operand takes the data input buffer, +$2C).
    A failed write has its data in the data output buffer (+$18), and the write made again sends that, also when the
    handler changed the register it came from. A fault address (+$10) that the handler changed is used as for any
    data fault when the operand is in memory (with DF set its remaining bytes go to that address), but not for an
    interface register: which access to the coprocessor failed is in the internal words, and DF set makes it again at
    that register. A fault on the frame or the vector of an exception in the dialog
    (one that the coprocessor asks for, a protocol violation, the trap of cpTRAPcc, an interrupt in a wait) takes
    that exception again after RTE, its frame and vector all made again whatever DF says, as for any exception
    processing on the 68020. A coprocessor sees the failed access as not made (a choice: the Bus has no way to say
    that a device took part of it). The position in the dialog is in the internal words; RTE of a frame whose
    position does not fit the instruction (the phase, or more steps done than the primitive has) is a format error,
    and a wait that RTE starts is one that `loadState()` takes.
    The instruction goes on, it does not start again, so the SR of the frame does not change what was decided at its
    start, as after frame $9: its trace comes from the T bits it started with (T1 or T0 set or cleared by the handler
    count from the next instruction), and cpSAVE or cpRESTORE goes on also when the handler cleared S (privilege is
    checked at the start only).
    The frame needs nothing outside itself, so RTE may run in another `Cpu`.
  - Instruction fetches are not logged: the run after RTE fetches its words again. The stage C and B images (+$0C, +$0E)
    are used in place of fetching those two words when the handler clears RC or RB, in that run only, or for the words
    where RTE goes on, if it does not run the instruction again (a locked instruction with DF clear, a fault in
    exception processing): an exception that the instruction takes ends it, and after that exception's handler the words
    come from memory.
  - A bus error on an instruction fetch is taken only if the word is used (UM 5-55, 6-22): the long word is marked (at
    most two), the instruction runs again from its start with the marked long word giving no bus cycle, and the fault
    comes when a marked word is used: as an extension word, $B with FC and RC (stage C is that word); as the next
    opcode, $A (32 bytes) at the end of the instruction, stacked PC that opcode, with FC, RC and RB. There FC and RC
    name the word at the stacked PC, not at PC + 2 as stage C would: the frame has no stage D, so RTE always fetches the
    opcode again, and a handler repairs it by removing the cause. The images are those of the words at PC + 2 (stage C)
    and PC + 4 (stage B): RTE takes each one whose bit RC or RB the handler has cleared, whatever FC says, and fetches
    the others. If the long word of such a word still cannot be read, only its other word is missing
    (`CpuState::failedFetchLow`). The images are for every fetch of the run, also for that of the handler if the
    instruction traps: a handler must not lie on the words whose images it gives. After RTE to an instruction that has
    not run, the word at PC + 4 waits in the holding register: a change of model or `setRegisters()` empties that, and
    the word is fetched from memory. A branch away from it takes no exception. A data fault before the word is used: its
    $B has RC without FC if stage C, the word after the first of the instruction, is a marked one. The run again replays
    the reads the instruction had completed: when they do not fit in its log (32 long words; CALLM copying many
    arguments), the fault is taken at once, $B with FC and RC whose RTE is the format error, as for a data fault whose
    log does not fit. RESET and the breakpoint cycle of BKPT are not in the log: when such an instruction runs again,
    `resetDevices()` or the `cpuSpaceRead()` of BKPT is called a second time. The marks are in `CpuState`
    (`failedFetch`, version 6). `setRegisters()` keeps them if the PC, the two prefetched words and S are unchanged.
  - An odd branch target (jump, branch, return, RTE, JSR after pushing its return address) is an address error at the
    end of that instruction, before the next fetch: $A, stacked PC the odd target, RC and RB set (UM 6-22), no bus
    cycle at the target. DBcc whose count runs out does not branch, so an odd target is no address error there; it
    still reads one word at the target, the one at the even address below an odd target (a choice). An odd initial
    PC in reset halts, as on the 68000.
  - CPU space operands (MOVES with SFC or DFC = 7) are one `cpuSpaceRead` / `cpuSpaceWrite` call; a bus error in it is
    continued as any other operand, FC 7 in the SSW.
- The coprocessor interface (UM20 section 7): line F instructions talk to a coprocessor through
  `cpuSpaceRead()` / `cpuSpaceWrite()`, so an FPU or another coprocessor is whatever your Bus answers there:
  - The coprocessor's interface registers are in CPU space at `0x20000 | id << 13 | offset` (id = bits 11-9 of the
    instruction, 0 to 7; offset as in UM20 Figure 7-5). Each access is one call: size 2 for the response, control,
    save, restore, operation word, command, condition and register select registers, 4 for the instruction and operand
    address registers. The operand register ($10) gets long words, then one call of 1 or 2 bytes for the rest; 3
    bytes are a word at $10 and a byte at $12, the bus cycles to a 16-bit port, as `cpuSpaceRead()` /
    `cpuSpaceWrite()` have no size 3 (a choice). The value is in the low bytes of `value`, as for MOVES. Each access
    is a bus cycle, whose clocks pass as in [Time of a coprocessor instruction](#time-of-a-coprocessor-instruction).
  - cpGEN, cpBcc, cpScc, cpDBcc, cpTRAPcc, cpSAVE and cpRESTORE. If the first access of an instruction gets no answer
    (the call returns false, as by default, or calls `Cpu::busError()`), the instruction is a line F exception, frame
    $0 with its address: a program without a coprocessor runs as before. Types 6 and 7 and encodings that fit no
    instruction are line F without an access. A bus error on a later access is a bus error.
  - All the response primitives of UM20 7.4. Transfer multiple coprocessor registers puts the operands of -(An) down
    in memory, the bytes of each one up. A word whose bits 13-8 name no primitive, a primitive that the instruction's
    category may not use (or only with CA = 1), an odd length where it must be even, a length of top of stack other
    than 1, 2 or 4, and a control register select code not in UM20 Table 7-5 are a protocol violation (vector 13,
    frame $9), which a handler can emulate (UM20 7.5.2.1). The PC bit is served in every primitive. Choices where the
    manual leaves it open:
    - Busy ends `step()` with the PC at the instruction, as it was before it began; the next step starts it again
      (interrupts first, with frame $0). An instruction that a breakpoint acknowledge cycle gave is in IRD, so it
      starts again without a new cycle; after an interrupt the RTE goes back to the BKPT, whose cycle comes again
      (the special case of UM20 7.4.3 and UM30 10.4.3).
    - Supervisor check with S = 1 reads the response again also when CA = 0.
    - Transfer multiple main processor registers goes D0 to D7, then A0 to A7, as UM30 10.4.15 says; UM20 7.4.15 says
      "D7-D0 and then A7-A0" with the same mask (Figure 7-36).
    - Write to previously evaluated effective address, when no address has been evaluated in the instruction, writes
      at address 0 (UM20: "undefined"). Bits 15-12 of the control register select code are not looked at (the table
      writes them as x).
    - Transfer status register and scanPC with DR = 1 fetches the words after the scanPC again in the program space
      of the new S, also when SP = 0. An odd scanPC is an address error (UM30 Table 10-6).
  - Frame $9 (10 words): SR, scanPC, format and vector offset, the instruction's address, an internal word, the
    operation word and the effective address. RTE of it reads the response register again; an operation word that is
    not cpGEN or a conditional instruction there, or other bits in the internal word, is a format error (a choice: the
    manual does not say).
  - A coprocessor that is busy does not stop the CPU inside one `step()`: after a null primitive with CA = 1, and with
    T1 set after one with CA = 0 and PF = 0 (the 68020 waits for the coprocessor before the trace), `step()` returns,
    and the next one reads the response register again. With IA = 1 interrupts are taken in between, with frame $9;
    with IA = 0 none. The same, without interrupts, when FRESTORE reads "not ready" ($01xx) from the restore register.
    FSAVE that reads "not ready" from the save register starts again, so that interrupts in between use frame $0. While
    an instruction waits, `pc()` and `Registers::pc` give its address and `Registers::prefetch` its first two words, and
    `CpuState` holds the dialog (`copState` and the fields after it): a state saved then continues in another `Cpu`
    with the same coprocessor state. `setRegisters()`, `reset()` and any change of model (also between the 68020 and
    the 68EC020) give the waiting instruction up. After a change of model it runs again from its start; after
    `setRegisters()` the registers say what runs next, and after `reset()` the reset vector. `loadState()` takes the
    dialog, or none, from the state it loads.
    Other primitives do not end the step: a coprocessor that answers every read of the response register with a
    primitive other than null and CA = 1 keeps the CPU in the instruction, as it would keep the chip.
  - With T1 set, an instruction is traced when the coprocessor has finished it; a post-instruction exception is
    stacked below the trace frame, as a trap is. With T0 only, cpGEN is traced only after a transfer status register
    and scanPC primitive with DR = 1 (UM20 7.5.2.5), also when a post-instruction exception follows, and a conditional
    instruction is traced when it branches (cpBcc, cpDBcc) or takes a trap (cpTRAPcc, a post-instruction exception),
    as TRAPcc is. The RTE that continues a frame $9 is not traced itself.
  - CpID 0 is a coprocessor like the others (a choice: UM20 6-7 and 5.4.3 give it to the MMU, 7.1.3 says that the
    68020 never accesses it). The RESET instruction does not reach a coprocessor (UM20 7.5.3): reset it with the
    machine.
  - cpRESTORE with immediate data (`#<data>`) is a line F exception. The manuals contradict each other: the text of the
    PRM (6-6) allows only control modes and (An)+, but its table lists `#<data>`, and UM 7-24 allows all memory modes
    except -(An), which include immediate data (PRM Table 2-4). The PRM's page for FRESTORE (6-13) does not allow it.
    This is a choice.
  - A bus error in the middle of the dialog (after the first access), also on an instruction fetch, is taken at once:
    $B of kind 7, whose RTE goes on in the dialog where it was ("Bus and address errors" above).
  - cpRESTORE moves the state frame that the format word read from memory describes, also when the restore register
    then answers the empty / reset format ($00xx): step M6 of UM Figure 7-18 (7-24) does not say which of the two
    format words it tests (a choice).

#### An FPU for the 68020

The 68020 has no FPU of its own, and `Cpu` has no setting for one: the FPU is there if your `Bus` has one. `Mc68881`
([MC68881](#mc68881)) is an MC68881 or MC68882. Forward the two CPU space functions to it, and the CPU executes FPU
instructions, FSAVE and FRESTORE included, also as a 68030:

```cpp
#include "yac68k/m68k.h"
#include "yac68k/mc68881.h" // link yac68k::mc68881 too

struct Board : m68k::Bus {
    m68k::Mc68881 fpu; // or fpu{m68k::FpuModel::MC68882}
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override { return fpu.cpuSpaceRead(a, size, v); }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override { return fpu.cpuSpaceWrite(a, size, v); }
    // read8(), read16(), write8(), write16() as for every Bus
};
```

- The FPU answers coprocessor ID 1 only, and returns false for everything else in CPU space. A Bus that has more there
  (breakpoint cycles, another coprocessor) looks at the address, or goes on when the FPU returns false.
- Without an FPU (the functions return false, the default) its instructions are line F exceptions, vector 11.
- Call `fpu.reset()` when the machine is reset; the RESET instruction does not reach it. A board that is wired in
  another way can call `fpu.reset()` from `resetDevices()`.
- The state of the FPU is not in `CpuState`: save it with `Mc68881::saveState()` beside that of the `Cpu`.
- An instruction takes only the [clocks of the CPU's part](#time-of-a-coprocessor-instruction), as if the FPU were ready at
  once, unless you call `fpu.setTiming(true)` and pass the time that goes by with `addCycles()` ([docs/fpu.md](docs/fpu.md#on-the-bus-of-a-68020)).

[examples/m68020_fpu.cpp](examples/m68020_fpu.cpp) is a complete program, with the execution times and without an FPU.

#### Choices of the 68020

Where the manuals say nothing or contradict each other, and the results of instructions that they leave undefined.
The sections above give the details.

| Area | Choice | The manual |
| --- | --- | --- |
| Bus | Each operand is one or two calls per bus cycle; 3 bytes, or 2 at 4n+1, are two calls | UM 5-5 to 5-21 give the cycles, not an interface |
| Bus | Long words and exception frames are written in ascending address order | UM 6-1, 6-26: the order is not guaranteed |
| Bus | MOVES in CPU space: one call per operand, of size 1, 2 or 4 | the manuals do not describe MOVES in CPU space |
| Cache | The holding register is emptied by a change of flow | UM 1-12, 1-13, 4-1 promise the hit for the next sequential prefetch only |
| Cache | MOVE to CCR empties the holding register; ANDI, EORI and ORI to CCR do not | UM 4-1: "an instruction ... that can modify the SR" |
| Cache | On the 68EC020 the tag keeps A31-A24 | UM 4-1 |
| Bus error | A bus error on a prefetch is taken when a word of its long word is used, with $A at the instruction boundary for the next opcode | UM 6.1.2 (6-4) allows either |
| Bus error | The internal words of $B (the log, the state to continue) are the library's own, with a version; RTE refuses another version with the format error | UM 6-24 leaves them to the chip |
| Bus error | RTE of $B with DF set makes the faulted write again with the data output buffer of the frame, at its fault address, also if the handler has changed them; for TAS, CAS and CAS2 it runs the whole instruction again, and for the frame of an illegal instruction, privilege violation, line A or line F exception the whole exception, and neither has an effect | UM30 8-29, 8-30: the handler should change only the SR, the data input buffer, DF, RC, RB and the images; 8-31: RTE "reruns the entire instruction" |
| Address error | An odd branch target is taken at the end of the instruction: $A, stacked PC the odd target, no bus cycle at it; DBcc whose count runs out reads the word at the even address below an odd target | UM 6.1.3, 6-22 |
| Reset | SFC, DFC, CAAR, MSP and USP keep their values | not given |
| Interrupt | The SR on the MSP is the SR before the interrupt, S as it was | UM 6-17 allows either |
| Addressing | A reserved full extension word is an illegal instruction exception at the instruction's address | PRM 2.2 does not define these values |
| MULU.L, MULS.L | 64-bit result with Dh = Dl: the register holds the high half | PRM MULS, MULU: undefined |
| DIVx.L | Overflow: V = 1, C = 0, N, Z and the registers unchanged; division by zero: C = 0, N, Z, V unchanged; Dr = Dq keeps the quotient | PRM DIVS, DIVU: undefined |
| CHK.L | N, Z, V, C as CHK.W | PRM CHK: undefined |
| CHK2, CMP2 | N and V unchanged (not on the 68030: see [its choices](#choices-of-the-68030)); the range goes up from the lower bound with wraparound | PRM CHK2, CMP2: N, V undefined; the order of the bounds is up to the program |
| PACK, UNPK | On memory the word side is two byte accesses, low-order byte first | PRM PACK, UNPK do not give the bus cycles |
| LINK.L A7 | Pushes A7 as it was before the decrement, as LINK.W | PRM LINK (see [Differences from the manual](#differences-from-the-manual)) |
| BKPT | An answered cycle runs the word read; a BKPT read runs as the next instruction | UM 5.4.2 (5-50) |
| Bit fields | Memory: the 1 to 5 bytes of the field as one operand, 5 bytes split at the long word boundary; all reads before the writes; BFINS, BFCHG, BFCLR and BFSET read the bytes they replace | the manuals do not give the bus cycles |
| Bit fields | A register offset on Dn is used modulo 32; BFFFO on Dn returns the whole register offset plus the position | PRM BFFFO allows both |
| Bit fields, CAS, CAS2 | The reserved bits of the extension words are not checked | not given |
| CAS, CAS2 | A failed compare writes nothing; CAS2 writes operand 1, then operand 2 | UM 5-39, 8-38; the PRM does not give the order |
| CALLM, RTM | The order of the accesses outside UM 9.8.1; the saved SP is always written; the frame from its highest long word down; arguments copied a byte at a time from the lowest address; access level 0 for type $00 | UM 9-19 against UM 8.2.16; the rest not given |
| CALLM, RTM | The high byte of the extension word and bits 11-0 of the entry word are not checked; the entry word is read in program space; the reserved word of the frame is written as 0, and RTM ignores it and bits 31-24 | not given |
| Format error | Format $0 frame | UM Table 6-5 (6-27) against UM 6.1.8 (6-10) |
| Format error | Traced after RTE, CALLM and RTM, under T1 T0 = 10 and 01 | UM Table 6-4: group 2 |
| RTE | At most 8 throwaway frames in a row; the next frame on the stack that the loaded SR selects | UM 6-20 allows any stack |
| Trace | T1 T0 = 11 traces every instruction; instructions that write only the CCR are not a change of flow; STOP under 01 does not stop | UM 6.1.7, 6-10 |
| Trace | A trap's frame is stacked before the trace frame | UM 6-20 against UM 6-6 |
| Coprocessor | 3 bytes to the operand register are a word at $10 and a byte at $12 | UM 7-21; the Bus has no size 3 |
| Coprocessor | A frame $9 with another operation word or other internal bits is a format error | not described |
| Coprocessor | A busy response (null, CA = 1) ends the step; the next step reads the response register again | the chip keeps reading it (UM 7.4.4) |
| Coprocessor | CpID 0 is a coprocessor | UM 6-7, 5.4.3 against 7.1.3 |
| Coprocessor | An access in the dialog that has a bus error had no effect on the coprocessor: RTE of $B makes it again | UM30 10.5.2.8 says only that the CPU returns to the point of the fault |
| Bus error | An access of an exception's frame or vector fails (also one in a coprocessor dialog): that exception comes again after RTE, its accesses all made again; DF is not looked at | UM 6.4 describes the completion of operand cycles by software, not that of exception processing |
| Coprocessor | RTE of $B kind 7 goes on with the trace and the privilege that the instruction had at its start, not with the T bits and S of the frame's SR | not described |
| Coprocessor | cpRESTORE #<data> is line F | PRM 6-6 text against its table, UM 7-24 |
| Coprocessor | cpRESTORE moves the frame of the format word from memory | UM Figure 7-18, step M6 (7-24) |
| Time | The cache case, a share of (worst - cache) per long word of code, 3 clocks per extra bus cycle, an overlap of 1 clock plus the waits after a write | UM 8-1, 8-9: no exact times; the examples of UM 8-4 to 8-11 |
| Time | The rows for cases without one: see [Time](#time-of-the-68020) | UM section 8 |
| Time | Coprocessor instructions: FMOVEM from memory 31 clocks for a register, an operand to the CPU as control registers, no 2 clocks more for an MC68882, RTE of $9 without the read of the response ([list](#time-of-a-coprocessor-instruction)) | UM81 Tables 8-6, 8-21, 8-24 |

### MC68030

The 68030 and the 68EC030 are in the build with `YAC68K_WITH_68030` ([CPU model](#cpu-model)). They are complete since
1.2: the rules of [docs/compatibility.md](docs/compatibility.md) hold for them. The 68030 is the 68020 with an MMU and a
data cache on the chip, without CALLM and RTM, so [MC68020](#mc68020) holds for it too, except where this section says
otherwise. Choose the model before `reset()`, and check the result:

```cpp
m68k::Cpu cpu(&board);
if (!cpu.setModel(m68k::Model::M68030)) return 1; // the build has no 68030
cpu.reset();       // the MMU and both caches are off
m68k::ControlRegisters c;
cpu.getControlRegisters(c);
c.cacr = 0x0101;   // EI and ED: both caches on, as a boot program does with MOVEC
if (!cpu.setControlRegisters(c)) return 1;
m68k::MmuRegisters mmu;
cpu.getMmuRegisters(mmu);
mmu.crp = 0x7fff000200002000; // short descriptors (DT = 2), no limit, the first table at $2000
mmu.tc = 0x80c0aa00;          // E; pages of 4 KB; two levels of tables with 1,024 descriptors each
if (!cpu.setMmuRegisters(mmu)) return 1; // false for values that PMOVE would answer with an exception
```

A system's own code does the last part with PMOVE. [examples/m68030.cpp](examples/m68030.cpp) is a complete program
that does so, with a page that a bus error handler maps when it is needed. "UM30" below is the MC68030 User's Manual,
third edition, "PRM" the M68000 Family Programmer's Reference Manual.

#### The Bus of the 68030

A `Bus` for the [68020](#the-bus-of-the-68020) works. What is different:

- **Addresses are physical.** The MMU translates before the `Bus`, the bus classes and the fast pages see an address.
  The function code is that of the access. To see where a logical address goes, use
  [`Cpu::translate()`](#translating-addresses-for-a-debugger).
- **Table searches** are bus cycles with function code 5, between `busLock(true)` and `busLock(false)`. They read the
  descriptors, and write U and M back. A search inside the locked sequence of TAS, CAS or CAS2 makes no `busLock()`
  calls of its own.
- **Reads can be larger than the operand.** While the data cache is on, a byte read fills a whole long word, so an I/O
  register next to the one that a program reads is read as well. Mark I/O areas as not cachable, as the hardware
  does with CIIN: `BusClass::cacheInhibit` = 2 for their pages, or override `Bus::cacheInhibit()`. (A program can do
  the same with CI in a page descriptor or in TT0 / TT1.)
- **Reads can be missing.** A hit in a cache makes no call. The chip does not watch the bus, so memory that something
  else than this CPU writes is stale in the cache until the program clears it.
- **Bursts** happen only on pages whose bus class has `termination` 2; without one, every fill is a single long word.

#### Exact and approximate on the 68030

Exact, as far as the manual says: the translation of each access and its faults; the table searches with their bus
cycles and the U and M bits; the hits, misses and fills of both caches, and so which bus cycles an instruction makes;
the results of the MMU instructions. Where the manual leaves something open, this library makes a choice, and each one
is in the [list of choices](#choices-of-the-68030).

Approximate or missing:

- The clocks: those of UM30 section 11, with the choices where it leaves something open ([Time of the
  68030](#time-of-the-68030)). They are a model of the chip's overlap, not a measurement of it
  ([some measured ones](#the-68030-beside-a-real-one)).
- Which ATC entry a new one replaces when all 22 are valid. The manual gives no algorithm, so a program with many
  pages can make other table searches than on the chip.
- The internal words of the bus error frames, which the manual leaves open, are yac68k's own ([Details of the
  68030](#details-of-the-68030)).

#### Details of the 68030

- CALLM and RTM are illegal instructions (UM30 12-4).
- Coprocessor ID 0 is its MMU, not a coprocessor (UM30 1-13, 10-4): no line F word with ID 0 makes a coprocessor
  access. A frame $9 or a saved state with a dialog of coprocessor 0 is refused (format error, `loadState()` false).
  The other IDs reach coprocessors as on the 68020.
- The PMMU instructions (UM30 9.8; PRM 6-32 to 6-34, 6-43 to 6-50, 6-63 to 6-67), all privileged: in user mode every
  word with ID 0 takes the privilege violation. In supervisor mode the words that the 68030 does not support take the
  line F exception (UM30 9-64, 9-65): the MC68851's instructions and registers, the other instruction types, an
  effective address that is not control alterable, an FC operand that does not exist, PTEST with level 0 and an
  address register, and (choices) a form with other bits than the PRM's format shows as 0.
  - PMOVE to and from TC, TT0, TT1 (long), CRP, SRP (quad) and MMUSR (word). A load of TC, TT0, TT1, CRP or SRP
    with FD = 0 flushes the ATC (transfers to memory and MMUSR do not). A TC with E = 1 that fails the consistency
    check is loaded with E cleared, a CRP or SRP with DT = 0 as it is, and the MMU configuration exception follows
    (vector 56, frame $2 with the next PC and the PMOVE's address; UM30 8-21, 8-22, 9-54, 9-62). Its flush comes before
    the exception (a choice). With TC.E = 1, a CRP with DT = 0 makes each search of its tables end in a bus error, so
    the stacking of that exception fails and the CPU halts (double fault), unless the supervisor stack is mapped
    otherwise (a TTx, the SRP with SRE = 1, or an entry that FD = 1 left in the ATC).
  - PFLUSHA, PFLUSH FC,#mask and PFLUSH FC,#mask,<ea>; PLOADR and PLOADW, which search the tables as an access would
    and load the entry whatever TC.E is (UM30 9-55) and whatever TTx are (a choice: the manual speaks of E only).
  - PTEST: level 0 reads the ATC (or reports T for a TTx match) and changes nothing else, not even the history bits
    (a choice); levels 1 to 7 search the tables without writing U or M or loading the ATC, and stop after that many
    descriptors. The MMUSR bits that the manual leaves undefined when I is set are 0. With an address register: the
    last descriptor read completely, 0 for a root pointer with DT = 1 (PRM 6-64) and 0 if none was read (a choice).
  - The search with a TC that PMOVE cannot enable (PLOAD and PTEST also run with E = 0) is defined but not from the
    manual: see `src/m68030_mmu.inc`.
- CACR keeps EI (bit 0), FI (1), IBE (4), ED (8), FD (9), DBE (12) and WA (13); the other bits read 0 (UM30 6-20).
- The instruction and data caches (UM30 section 6): each 16 lines of 4 long words, a valid bit per long word, logical
  tags: address bits 31-8 and FC2 for instructions, bits 31-8 and FC2-FC0 for data. Fetches go through the holding
  register as on the 68020; the long word that it misses comes from the instruction cache while EI = 1 and
  `setCacheDisabled()` (CDIS) is false. The data cache sees every data access while ED = 1 and CDIS is false:
  operands, the stack, vectors, PC-relative operands (FC 2 and 6) and MOVES, in every space but CPU space, never a
  table search. An operand that spans two long words is two accesses, a hit or a miss each (UM30 6-6).
  - A hit uses no translation and no bus cycle: no table search, no ATC history bit, and the CI bits are not looked at
    (UM30 6-3). One exception, the choice for the manual's "unless an invalid translation resides in the MMU": when the
    ATC holds an entry with B for the address (and neither TTx nor TC.E = 0 bypasses the ATC), the hit is not used,
    and the access takes the bus error of its translation.
  - A miss is translated first. Its long word is stored only if the cache is not frozen (FI, FD), the translation has
    no CI (CIOUT: the matching TTx, both ORed when both match, or the ATC entry; UM30 6-3, 6-4) and CIIN is negated
    (below). A tag that differs replaces the line, so its other long words become invalid; a tag that matches fills
    only the missing long word. A bus error in a fill marks that long word invalid, whatever tag it had (UM30 6-15,
    7-83); a fault of the translation (no bus cycle) leaves it.
  - A data fill reads the whole long word (UM30 6-10 to 6-14): first the operand's bytes, then the rest of the long
    word from its first byte up. Each bus cycle moves the whole port of the device at the first byte it needs, as one
    call at a multiple of its size: a byte at $03 is `read32($00)` from a 32-bit port, `read16($02)` then
    `read16($00)` from a 16-bit port, and `read8` of $03, $00, $01 and $02 from an 8-bit port. A long word at $06 is
    `read32($04)` and `read32($08)`. A bus error in the operand's bytes is the bus error exception; in the rest it
    only ends the fill, without an exception (UM30 6-15). Without a fill (not cachable, frozen, disabled) the bus
    cycles are those of the 68020.
  - Data writes are write-through. A write is translated first; a fault invalidates an entry that holds the address
    (UM30 6-7). With CIOUT the cache is not touched, so a hit there keeps its old data (UM30 6-9). Otherwise a hit is
    updated, also when frozen. A miss with WA = 1 (not frozen: FD makes WA ignored, UM30 6-21) allocates an aligned
    long word, whose new tag invalidates the other three long words of the line, and invalidates the long word of
    another tag for a smaller or misaligned write; a miss with WA = 0 changes nothing (UM30 figure 6-4; its example 5
    is partly unreadable, and both long words that the write touches are invalidated). The cache is updated before
    the bus cycles, so a bus error there leaves the new data (UM30 6-7, 7-83).
  - TAS, CAS and CAS2 (UM30 6-10): the read always misses and fills when cachable, inside the bus lock; the write is a
    write. TAS's read is `Bus::tasRead()` for its byte; when cachable, the rest of the long word follows as fill
    cycles (ordinary read calls), still inside the lock. As `tasRead()` gives one byte, the fill reads the port of
    the operand's byte again (a choice: the chip takes the whole port from the one cycle): one read call more than
    the chip's bus cycles on a 16- or 32-bit port, counted in the time as a fill cycle.
  - CIIN, the cache inhibit input (UM30 5-7, 6-3, 6-10): `BusClass::cacheInhibit` of the page (0, the default: ask; 1
    cachable; 2 not cachable), or `Bus::cacheInhibit(addr, fc)` (default false: cachable) with the physical address
    of the first byte a fill needs. It is asked once per fill of either cache, before its first bus cycle, and before
    each further cycle of a burst; not for writes, hits, table searches or reads that would not be stored anyway. An
    access through a fast page is cachable unless its class says 2. The answer decides for the whole long word, so
    give the same one for its four bytes (the chip needs CIIN alike in all cycles of an entry, UM30 6-15).
  - Bursts (UM30 6-15 to 6-19, 7-59 to 7-62, 7-88): a fill requests one (CBREQ) when IBE or DBE is set for its cache,
    the cache is not frozen, the read is not that of TAS, CAS or CAS2, and the line has another tag or no valid long
    word; not for the first part of an operand that goes on in the next line. The burst happens if the bus class of
    the first cycle's page says `termination` 2 (STERM with CBACK): after the long word of the first byte needed, the
    other three long words of the line follow in wrap order (from $06: $04, $08, $0C, $00), each a `read32()` at its
    physical address, and each fills its entry. A line never crosses a page, so the page's class and fast page apply
    to the whole line: a fast page is read directly, without calls. Give `termination` 2 only to pages whose devices
    can deliver any long word of a line this way, as a memory that bursts does; for devices with side effects on a
    read, or that cannot give 32 bits, keep 0 or 1, as on the chip, where such a device does not assert CBACK.
    Without an extension block, or with another termination, every fill is a single long word, with the same calls
    as single entry fills (only a bus error in the first cycle of a fill with CBREQ invalidates more, see below). A
    misaligned operand inside the line takes its second part from the burst. CIIN on the first part of such an
    operand ends the request: the second part is read without CBREQ.
    - CIIN in a later cycle: that long word is not cached and the burst ends; if it holds the operand's second part,
      the CPU uses it without another cycle.
    - A bus error in the first cycle with CBREQ asserted makes the whole line invalid (also the long words of the old
      tag): "the entire associated cache line is marked 'invalid'" (UM30 6-19); the exception is that of any bus error
      on a data read or an instruction fetch of the 68030 (as of the 68020). On an 8- or 16-bit port, where the
      operand's cycles come first and other cycles complete the entry, the line is invalid only if one of the operand's
      cycles fails; a bus error in a cycle that only completes the entry makes that entry invalid, as without CBREQ
      ("the corresponding entry is marked invalid", UM30 6-15; a choice: the manual does not say which is the first
      cycle of a burst on such a port, where no burst follows). Without CBREQ only the entry is invalid. Nothing is
      invalidated when no cache fill runs: a frozen cache, CIIN, CIOUT, or a fault of the translation. A bus error in a
      later cycle makes its entry invalid, ends the burst and is no exception; a second part of the operand there is
      read again (without CBREQ), where a bus error is the exception.
    - Each further cycle of a burst takes 1 clock and the wait states `burstRead`, by default those of `read32` ([Time of the
      68030](#time-of-the-68030)).
  - Data writes do not change the instruction cache: changed code runs stale until CI,
    CEI or a miss replaces it, as on the chip. Memory that changes behind the CPU (a host, another bus master) is
    stale in the data cache until CD, CED or a miss: there is no snooping on the chip.
  - CI and CD clear all entries of their cache, CEI and CED the long word of CAAR bits 7-2 without a tag compare,
    whatever the enable and freeze bits are; all four read 0. Reset clears all entries and CACR (UM30 6-20). A change
    of model, to the 68030 and from it, clears all entries and keeps the CACR bits that the new model has.
  - `loadState()` empties both caches, as on the 68040. `saveCache030State()` and `loadCache030State()` save and restore
    them ([saving and restoring state](#saving-and-restoring-state)); `saveCacheState()` and `loadCacheState()`, for the
    68020's cache, return false.
- The MMU registers TC, CRP, SRP, TT0, TT1 and MMUSR, in `m68k::MmuRegisters` with `getMmuRegisters()` and
  `setMmuRegisters()`. The layouts are those of UM30 Figures 9-35 to 9-38; bits that the manual shows as 0 are 0.
  - `setMmuRegisters()` returns false and changes nothing on another model, for such a bit, and for a register it
    changes to a value that PMOVE would load with the MMU configuration exception: a TC with E = 1 that fails the
    consistency check (PS 8 or more, and PS, IS and the TIx fields up to the first 0 add up to 32; UM30 9-54), or a CRP
    or SRP with DT = 0 (UM30 9-53). A register that keeps its value is not checked, so that the values after a change
    of model (all 0, DT = 0) can be read, changed and written back. Bits 3-0 of CRP and SRP are ignored, as PMOVE
    ignores them.
  - `setMmuRegisters()` flushes the ATC, as PMOVE to TC, CRP, SRP, TT0 or TT1 does (UM30 9-61).
  - Reset clears E of TC, TT0 and TT1 (UM30 9-55, 9-57); their other bits, CRP, SRP and MMUSR keep their values, and
    the ATC is not flushed (UM30 9-15).
  - A change of model clears all of them and flushes the ATC, to the 68030 and from it.
  - They are not part of `CpuState`: `loadState()` of a 68030 state into a `Cpu` that is already a 68030 keeps them and
    the ATC, and into any other `Cpu` gives 0. `m68k::MmuState` holds them with the ATC
    ([saving and restoring state](#saving-and-restoring-state)).
- Address translation (UM30 9-14 to 9-44). Each bus cycle is translated from its logical address and function code;
  the `Bus`, the bus classes and the fast pages see physical addresses.
  - CPU space (FC 7) is never translated. A match in TT0 or TT1 gives physical = logical: A31-A24 and the function
    code against base and mask, R/W unless RWM = 1; the cycles of TAS, CAS and CAS2 match only with RWM = 1
    (UM30 9-16, 9-58). With TC.E = 0, physical = logical.
  - Otherwise the address translation cache: 22 entries, an invalid one replaced first (other choices of the
    replacement are yac68k's: UM30 9-18 gives no algorithm). On a miss the tables are searched and the access is
    retried. An entry with B gives a bus error; a write, or a cycle of TAS, CAS or CAS2, to an entry with WP gives
    one, and to an entry with M = 0 searches the tables again to set M (UM30 9-15, 9-19). The frame of these
    bus errors holds the logical address. TAS, CAS and CAS2 search the tables like any access, also when their page is
    not in the ATC (UM30 8-7, 9-4; the example handler of UM30 9-85 is not needed).
  - The table search: FC 5, physical addresses, `Bus::busLock(true)` before its first access and `busLock(false)` after
    its last (none for a search that reads nothing; inside TAS, CAS and CAS2, whose lock is held, it makes no calls of
    its own). SRP for supervisor accesses with SRE, function code lookup with FCL, short and long descriptors, limits,
    early termination at any level, indirect descriptors. U is written back in every descriptor met and M in the page
    descriptor for a write, one long write of the long word that holds them, only when they change. An invalid
    descriptor, a limit or supervisor violation, or `Cpu::busError()` during the search loads the entry with B (UM30
    9-19, 9-32).
  - Where the manual is unclear (the limit of an early termination, the address of an early termination with an
    initial shift, U and M after S or WP, indirect descriptors), the choices are listed in `src/m68030_mmu.inc`. Two
    of them can be read either way in the manual: the initial shift bits stay in the address of an early termination
    (UM30 9-34; 9-33 and 9-10 can be read as clearing them), and a user access sets no U in a descriptor with S = 1
    (UM30 9-21; figure 9-29 can be read as setting it).
  - A root pointer with DT = 1 maps the logical address to its table address plus the page address bits of the logical
    address; the bits of the table address below the page size have no effect, as the processor "internally calculates
    an ATC entry (page descriptor) ... within the current page" (UM30 9-53) and an ATC entry holds a page frame only.
  - Speed: once an access has used an ATC entry, the next ones to the page usually find it with one compare (a hint
    of 64 places; two pages that share a place are searched for as before). They go straight to the host memory if the
    page is a [fast page](#fast-pages) with a 32-bit port; for writes its `read` and `write` pointers have to be the
    same. This changes no result: the clocks, faults, ATC history bits and Bus calls stay. A call of `setFastPage()`,
    `setFastPage32()`, `clearFastPages()`, `setBusClass()`, `setPageClass()` or `setExtension()` makes the next access to
    each page take the longer way once.
- 32 address bits on the bus, as the 68020.
- Bus and address errors (UM30 7.5, 8.1.2, 8.2) stack the $A and $B frames, and RTE of them goes on with the
  instruction, as on the 68020 ("Bus and address errors" in [Details of the 68020](#details-of-the-68020)), with these
  differences and additions:
  - The MMU's faults are bus errors: an ATC entry with B (an invalid descriptor, a limit, a bus error in the table
    search), and a write to an entry with WP. Every cycle of TAS, CAS and CAS2 counts as a write (UM30 8-31). A fault
    does not change MMUSR (a choice). An entry with B stays until it is flushed or loaded again: a handler that repairs
    the tables uses PFLUSH or PLOAD before its RTE, or the access fails again. A read-modify-write sequence to a page
    that is not in the ATC searches the tables like any access, and fails only if the search does (a choice: the example
    of UM30 9-85 has a handler with PLOAD for that case, which also works).
  - All addresses in the frames are logical, also when `Cpu::busError()` was given the physical one.
  - The internal words of $B have version 2: RTE of a $B frame of the 68020 is a format error, and so is RTE of the
    68030's on the 68020.
  - Stage C and stage B of a frame whose FC or FB is set are words of the long word that failed (UM30 8-27: stage B is
    at PC + 4 in $A, at the address at +$24 in $B, stage C 2 before it). So a failed opcode at 4n + 2, whose PC + 2 is
    in the next long word and perhaps on the next page, takes $B and not $A: stacked PC the opcode, stage C the opcode,
    stage B the word after it. RTE takes both from the frame if the handler filled them and cleared RC and RB. FB is set
    with FC when both words are in the failed long word (a choice), so that a handler that fills the stages itself fills
    both. The images are two words: when an instruction has failed words in more than one long word, a handler that only
    fills images does not get to its end, and has to repair the page (as for a failed opcode at 4n, in $A).
  - The access that RTE makes again has the function code of the frame: a handler may change SFC and DFC.
  - A bus error in the exception processing of a bus error, an address error or a reset halts the processor, up to the
    long word of the handler's first instruction word (all its bus cycles on a narrow port), and so does one in RTE
    after the checks of the frame (UM30 7-94, 8-8, 8-26; on the 68020, RTE of $A has no such checks, and a bus error in
    it is an ordinary one). The prefetch of the next long word, for a handler at 4n + 2, is taken as any prefetch: only
    when it is used (in reset it halts). A bus error in the exception processing of anything else, TRAP or an interrupt
    for example, is an ordinary one, whose RTE completes that processing. When the table search for the page of the
    supervisor stack ends in a bus error, the processor halts: the ATC entry then has B set, so the stacking of that bus
    error's own frame fails too.
  - A bus error in the first cycle of a cache fill, or in one that has a part of the operand, is taken; in the cycles
    that only complete the entry, and in the second to fourth cycle of a burst, it is not (see the caches above). With
    the data cache on, the bytes of an operand done before a fault count per long word. RTE's run again reads the rest
    through the cache like any read, and a write that it makes again updates a hit again.
  - PMOVE, PFLUSH, PLOAD and PTEST are not run again when their last prefetch fails: no table search is made twice.
  - A frame is all there is: `saveState()` with `saveMmuState()` and `saveCache030State()` in the handler, and RTE in
    another `Cpu`, give the same result.

#### The MC68EC030

The MC68EC030 is the 68030 with an access control unit in place of the paged MMU (PRM 1-11 to 1-13, 6-51, 6-52, 6-68,
6-69). The MC68EC030 User's Manual was not available: the Programmer's Reference Manual is the only source. What is
above about the 68030 holds for it too, except:

- No address is translated and no access is refused. Its registers are AC0 and AC1, in the layout of TT0 and TT1,
  and ACUSR: `MmuRegisters::tt0`, `tt1` and `mmusr`. A match in AC0 or AC1 with CI puts nothing new into the caches;
  what is there already is still used, as on the 68030. `setMmuRegisters()` returns false if `tc`, `crp` or `srp` is
  not 0.
- PMOVE to and from AC0, AC1 (long) and ACUSR (word). The register field of AC1 is 011. For AC0 both 001 and 010 are
  taken (a choice, as the manual contradicts itself: PRM 6-52 prints 001, but says that the 68030 calls these
  registers TT0 and TT1, and TT0 has 010 on 6-50).
- `PTESTR FC,<ea>` and `PTESTW FC,<ea>` set bit 6 of ACUSR if AC0 or AC1 matches, and clear the others, which are
  undefined (a choice).
- Every other word with ID 0, those of PFLUSH, PLOAD and PMOVE with FD too, takes the line F exception in supervisor
  mode, and the privilege violation in user mode (a choice: PRM A-6 says only that PFLUSH and PLOAD do not apply).
- `MmuState` and `Cache030State` hold its registers and its caches. It has no ATC, so `loadMmuState()` returns false
  for a state with a valid ATC entry, an `atcNext` other than 0, or a `tc`, `crp` or `srp` that is not 0 (a choice),
  and for a state of the 68030, as that of the 68030 for one of the 68EC030. `translate()` gives the logical address,
  `TranslationSource::Transparent` for a match in AC0 or AC1, and its cache mode.
- 32 address bits, as the PRM names no other width (a choice).

#### Time of the 68030

UM30 section 11 gives for each operation and each effective address a head, a tail, the cache case (CC: the code in
the instruction cache) and the no-cache case (NCC), for bus cycles of 2 clocks without wait states and data reads that
miss the data cache (its tables are in `tools/timing030/um30-tables.tsv`, read from the page images). yac68k charges an
instruction (or the processing of an interrupt or a trace) when it ends, by the manual's rules:

1. Its parts: the operation's row, and the row of the effective address table that the row's mark names (none for Dn
   and An). The time is that of UM30 equation 11-2: CCea - min(Hea, Tprev) + CCop - min(Hop, Tea), where Tprev is the
   tail of the instruction before and the instruction leaves Top. The MMU's effective address has no separation from
   the operation (11-59): the head is that of its table (with "+op head"), the tail the operation's, which is
   equation 11-2 with the address part's tail 0.
2. For each long word of code really fetched from the Bus, a share of the no-cache case: (the rows' NCC - the CC of
   1 with its overlap inside the instruction) / the NCC's prefetches, as the NCC assumes no overlap (UM30 11-8),
   truncated for each instruction; 2 clocks for each further bus cycle of a prefetch (a narrow port). The example
   of UM30 11-9 and 11-10 (MOVE.L (d16,An,Dn),Dn; CMPI.W #data,(d16,An), 16 clocks at both alignments) comes out as
   15 at both: each instruction loses the fraction of its share.
3. The data cache (UM30 11-16): when the operand read of a fetch effective address (fea, fiea) hits, a tail of 1
   becomes 0 and CC - 1, a tail above 1 becomes 1 and CC - (tail - 1). A hit makes no bus cycle, so it has no wait
   states. Other hits change nothing; the read of TAS, CAS and CAS2 always misses (UM30 6-10).
4. Wait states (UM30 11-18, 11-19) are added to `cycles()` when their bus cycle happens. The tail of a fetch
   effective address grows by those of its operand read, the operation's tail by those of its last write. MOVEM: the
   formulas of UM30 11-39 (up to 2 wait states of each register's cycle are in the row).
5. 2 clocks for each data bus cycle beyond the rows' reads and writes: a misaligned operand, a narrow port, the rest
   of a long word that the data cache fills. If both parts of a misaligned operand hit, 1 clock for the second look-up (not
   in the manual, see [below](#the-68030-beside-a-real-one)). It is added at once, outside the cache case time, the head
   and the tail, so it never overlaps with the instructions beside it: a choice, as the measured loop cannot tell.
6. An instruction takes 0 clocks or more; `cycles()` never goes back.

The bus: an asynchronous cycle (a bus class with `termination` 0, the default, DSACKx) takes at least 3 clocks (UM30
7-28): 1 wait state more for the rules above. A synchronous one (`termination` 1 or 2, STERM) takes the tables' 2. Each
further cycle of a burst takes 1 clock (UM30 7-48) and its wait states. Cycles in CPU space (interrupt acknowledge,
breakpoint) have no class: their wait states only. Outside an instruction (reset), a bus cycle takes 2 clocks and its
wait states.

A table search of the MMU takes the time of the formula of UM30 11-54 / 11-55, at once, whatever comes of the access: 23
clocks (21 with a function code level), each long descriptor 6 + bus + max(bus - 4, 0) (2 less for a long page
descriptor, also at an early termination), each short one 3 + bus, an indirect descriptor (UM30 9-27, 9-28: the one that
points to the page descriptor) 2 + 2 x bus (long) or 3 + bus (short) with the page descriptor behind it as a long or a
short one, 3 for an early termination, each U bit written in a table descriptor 4 + max(bus - 3, 0), U or M in a page
descriptor 2 + max(bus - 3, 0). bus is the clocks of a long word of the descriptor: all its bus cycles with their wait
states, two on a 16-bit port and four on an 8-bit one (UM30 11-51). The script has one bus for both long words of a long
descriptor; when they are on ports of different widths, the first is bus and the second takes the place of bus in
max(bus - 4, 0) and in the second bus of 2 x bus (a choice). A search after a write of the instruction ends that write:
its wait states are no longer in the tail (a choice). This gives the times of UM30 11-57 but one: xSLLx without U and M
bits takes 42, where the table prints 44 (all other rows of that column are 2 below the page column, as the formula
gives).

Choices where the tables say nothing, or say two things (`tools/timing030/README.md` has the corrections of printed
values):

- Effective addresses in the full extension word format: with a word displacement and the base An or PC, the rows
  "(d16,An)" and "(d16,An,Xn)" of the full format; otherwise (B), (d16,B) and (d32,B); with memory indirection the B
  rows, where an index before the indirection is part of B and I is the index after it. UM30 11-20 times
  ($800,A2,D3) as (d16,An,Xn) and ([$30,A4]) as ([d16,B]). An immediate that a calculate table lacks (MOVE #,CCR)
  takes the fetch table's row.
- An exception that an instruction takes after it started (division by zero, the format error) adds TRAPcc (Trap)
  to the instruction's rows by equation 11-1. CHK and CHK2 have rows with the exception (UM30 11-49). TRAP #n, TRAPcc
  and TRAPV have rows of their own; an illegal or privileged instruction, line A and line F take only their row.
- A bus error with frame $B takes Bus Cycle Fault (Long) (UM30 11-51) in place of the instruction it ends; frame $A, at
  the instruction boundary, takes Bus Cycle Fault (Short) after the instruction. RTE of $A and $B takes RTE (Short
  Fault) and RTE (Long Fault); the instruction that RTE of $B runs again is part of that unit, its bus cycles beyond
  the row's 2 clocks each.
- BKPT's row comes before the instruction that its breakpoint cycle gives, or the illegal instruction exception;
  RTE (Throwaway) before RTE for each throwaway frame; both by equation 11-1.
- NBCD in memory is timed as NEG, EXTB.L as EXT, TST An as TST Dn, MULS.L as MULU.L (the rows are equal).
- PTEST: the row of level 0, and for levels 1 to 7 the time of the table search (the row of level 6 is a maximum that
  includes a search: for its case, a function code level and four long levels with an indirect one, 2-clock cycles, this
  gives 87 where the row prints 88). PLOAD: its row and the time of its search. PMOVE to TC: "translation disabled" when
  E = 0, "valid" or "invalid" (with the MMU configuration exception) when E = 1.
- A coprocessor instruction takes the times of the 68020's ([Time of a coprocessor
  instruction](#time-of-a-coprocessor-instruction)).
- Without a row, an instruction takes 2 clocks for each of its bus cycles, at least 1: RTE that takes the format error.
- Exception processing that ends in a double fault takes 2 clocks for each of its bus cycles, the last one included,
  and their wait states; at least 1 clock.
- The 68EC030 takes the rows of the 68030: PMOVE of AC0 and AC1 those of TT0 and TT1, of ACUSR those of MMUSR,
  PTEST that of level 0.
- UM30 11-12 times SUBA.L D1,A2 with head 4 and CC 4, where its table (11-41) has 2 and 2 for SUBA.L Rn,An (4 and 4 is
  SUBA.W): the table's row.

#### The 68030 beside a real one

Some sequences were measured on an X68030, a computer with an MC68030 of 25 MHz and an MC68882: both caches on with write
allocation, no burst, no translation. The wait states of that computer are not known, nor the operands, nor how exactly
some of the sequences were written. It is one computer. The core gives, with the sequence many times in a loop that is in
the instruction cache:

| Clocks of | Measured | Core | UM30 section 11 |
| --- | --- | --- | --- |
| ADD.L Dn,Dn; NOP | 2 each | 2 | 2 |
| BRA; DBRA, taken | 6 each | 6 | 6 |
| Bcc.B taken; Bcc.B not taken and the ADDA.L after it | 6 each | 6 | 6; 4 + 2 |
| MOVE.L (An),Dn, a hit in the data cache | 4 | 4 | 4 |
| MOVE.L (d16,An),Dn, a hit | 5 | 5 | 5 |
| MULU.W Dn,Dn | 26 | 28 | 28 at most |
| MULU.L Dn,Dn | 44 | 46 | 46 at most |
| MOVE.L (d16,An),Dn from a misaligned address, a hit | 6 | 6 | not given |
| BSR, RTS and BRA together | 20.1 | 21, and what a bus cycle has beyond 3 clocks | 21 without wait states |

That a taken Bcc agrees rests on an assumption: that it skips the ADDA.L, which the measurement does not say. BRA has no
row in section 11; its 6 is that of a taken Bcc (11-48).

The clock of a misaligned operand comes from the measurement alone, as the tables are for aligned ones (11-24). The data
cache is asked for one of the two long words after the other (6-6), and the second time takes a clock, whether both are in
one line or in two. Only MOVE.L (d16,An),Dn was measured. The rest is an inference from the two look-ups, or a choice:

- Every other read of an operand that hits twice takes that clock too: a word over the end of a long word, other
  instructions, the stack in RTS, RTR, UNLK and (SP)+, and each register of MOVEM.
- Operands of the FPU take it for each of their long words: FMOVE.S 1 clock, FMOVE.D 2, FMOVE.X 3, FMOVEM 3 for each FP
  register and 1 for each control register. Where the CPU then waits for the FPU, the clock is part of that wait and does
  not show.
- RTE takes none. Its row counts the reads of the whole frame, and yac68k reads a frame in other parts than the chip. (An
  instruction that RTE runs again after a bus error takes it.)
- The vector of an exception or interrupt on two long words (VBR not a multiple of 4) takes none. The rows count one
  read for it, as for any operand, and say nothing of a second look-up: a choice.
- A bit field in 5 bytes takes none. It has rows of its own, with both reads.
- If one of the two misses, its bus cycle counts as before, and nothing for the look-up. With bus cycles of 2 clocks, a
  MOVE.L (An),Dn whose first part hits and whose second misses is then one clock faster (4) than one that hits twice (5).
  From 3 clocks on it is not, but MOVEM can be, as its row has up to 2 wait states of each register's cycle. Only a
  measurement can settle this.

Where they differ, the core stays as it is:

- MULU: the manual gives the longest time, which depends on the data (11-41), but not how. yac68k always takes the longest.
- BSR writes to the memory, so the sum depends on its wait states. But 20.1 is less than the core gives with any. The
  manual leaves out what RTS gains when it reads from the data cache (11-17: "ignored for computational purposes"), which
  may be the reason.

With an `Mc68881` as an MC68882 with the clock of the CPU, `setTiming(true)` and the operands in FP registers (assumed, as
the form that was measured is not known):

| Clocks of | Measured | Core | MC68881/MC68882 User's Manual, Table 8-3 |
| --- | --- | --- | --- |
| FCMP | 23 | 21 | 38 - 17 |
| FADD, FSUB | 41 each | 39 | 56 - 17 |
| FMUL | 61 | 59 | 76 - 17 |
| FDIV | 91 | 91 | 108 - 17 |
| FSQRT | 93 | 93 | 110 - 17 |
| FMOVE.X | 18 | 18 | 21 (our reading, see below) |

The table of that manual is for an MC68020 with the same clock as the FPU, memory cycles of 3 clocks and reads of the
response register of 5 clocks. It says that a 68030 is always faster than that, but not by how much. The 17 clocks are the
head, in which the instruction overlaps the one before. The clock of the FPU and the length of the bus cycles to it are not
known, so the 2 clocks between some of these say nothing sure.

FMOVE from register to register has a head of 21, all of its time, but no tail (footnote * of the table). We read this, and
the example in Table 8-5, so that a run of them has no overlap: 21 each. In the core the CPU sets the pace here: 14 clocks
for the start and 4 for the end of the dialog ([Time of a coprocessor instruction](#time-of-a-coprocessor-instruction)),
while the FPU needs 10 after its first response. The 18 follow from the manual; no number was fitted to the measurement.
But it is one value, and which form was measured is not known: FMOVE.X to memory takes longer in the core, so the
comparison depends on that. In the other rows the FPU sets the pace.

#### Speed of the 68030

Give the 68030 (or 68EC030) memory for decoded instructions if it is to be fast:

```cpp
static unsigned char blocks[4 << 20];         // MIN_BLOCK_MEMORY (256 KB) at least
cpu.setBlockMemory(blocks, sizeof blocks);    // false: too small
```

`run()` then decodes instructions once, with their time, and goes from one to the next without looking them up again,
with the caches on or off. It is still an interpreter in portable C++: it writes no code for the host. What the program and
the Bus see is the same with it and without it, to the clock, and so is the saved state.

- Without this call nothing changes. The memory is this `Cpu`'s alone, at any address, until `setBlockMemory()` is called
  again; `nullptr` gives it back. That holds for the call with `nullptr` too: it still reads and writes the old memory, so
  free it after that call, not before. Do not call it from a Bus callback. It stays set
  across `reset()`, `loadState()` and `setModel()`; the other models do not use it (the 68060 has [its own](#speed-of-the-68060)). It holds nothing that has to be saved:
  a state from a `Cpu` with it loads into one without it, and the other way round. A `Cpu` cannot be copied or
  moved, so neither can what is in the memory.
- How much: 7 to 15 times the size of the program's code that runs often. 1 MB is enough for a small program, 4 MB for one
  with 300 KB of code. When the memory is full, all of it is given up and the program is decoded again, but not so often that it is
  slower than without: until then the blocks that are there are used, and the rest runs as without the memory.
- It is for programs in [fast pages](#fast-pages) with a 32-bit port and no burst, below 16 MB. Code elsewhere, code while E of TC or of a
  transparent translation register is set, and code with a trace bit set runs as without the memory (2 to 3% slower).
  `step()` does not use it.
- Most instructions of a program go this way if their operands are in fast pages or in the data cache. MOVE, the arithmetic to a register,
  MULU.L, MULS.L, TST, CMPI and BTST also do with operands that call the Bus, only not as fast; best are bytes and aligned words in
  pages whose bus class has a port width.
  The rarer ones (ADDX and SUBX of memory, ABCD and SBCD, the FPU, bit fields in memory, DIVU.L and DIVS.L by an operand in
  memory, memory indirect modes) are executed one at a time, as without the memory. Going from the blocks to such an
  instruction and back takes the host longer than the instruction itself; for several in a row, up to 16, it does that once
  (not for the FPU and memory indirect modes: once for each).
- So some programs are slower than without the memory: loops of little else than those rarer instructions, or than
  arithmetic to memory (ADD Dn,<ea>) in pages that are not fast. In host instructions (64-bit ARM, Clang), a loop of one
  ABCD and a branch takes up to 1.4 times as many as without, one of two to four up to 1.8 times, one of 16 up to 1.6
  times. How many depends also on where the loop is in the long words. MULU.L and MULS.L of long words outside fast pages
  take up to 1.2 times as many if there are four or more in a row. With 16 or more moves between fast pages for each 16
  such instructions it is faster than without.
- Give `run()` at least 128 clocks with block memory: from there on every loop measured of instructions that blocks
  execute with operands in registers and fast pages took fewer host instructions than without the memory. With 64 all did
  but some of MULU.W, MULS.L and DIVx.L, which took up to 1.4 times as many: a `run()` has to execute more than one or two
  instructions. If it executes one at a time, it takes up to 2.7 times as many: leave the memory off then.
- A program that writes into its own code is right, and slower while it does. So is one whose fast pages or bus classes are changed
  often; `setFastPage()` for a few pages costs little.
- Stack: the functions of the blocks call each other as the last thing that they do. Clang makes jumps of that on x86-64 and
  64-bit ARM, and `run()` takes about 1 KB more in optimized builds. Other compilers may not, so the blocks look at the
  stack and return when they have used much of it. `run()` takes at most about 64 KB more than without the memory in 64-bit
  builds and 8 KB more in 32-bit ones, also without optimization, whatever the program does and however long it runs. Keep
  that free on the stack of a thread. (A compiler option that makes every frame larger, a stack alignment of many bytes for
  example, adds to it. The limit is for hosts whose stack grows to lower addresses, as on all but a few old ones such as
  PA-RISC.)
- Code size: it adds about 450 KB on an ARM Cortex-M3. A program that does not call `setBlockMemory()` is linked without
  it if the linker removes unused sections ([Memory](docs/platforms.md#memory)).

#### Choices of the 68030

Where the manual says nothing, contradicts itself, or is unreadable in the copy that was used, and results that it
leaves undefined. The [choices of the 68020](#choices-of-the-68020) hold too, for what the 68030 has in common with
it. The sections above and the comments at the top of `src/m68030_mmu.inc` and `src/m68030_cache.inc` give the
details.

| Area | Choice | The manual |
| --- | --- | --- |
| Instructions | CALLM and RTM are illegal instructions (vector 4), not line F | UM30 12-4 says "unimplemented instruction"; 8-9 and 8-10 use that word for line A and line F only |
| Interface | The MMUDIS input and the STATUS and REFILL outputs do not exist | signals for debugging hardware; `setMmuRegisters()` can clear TC.E |
| CHK2, CMP2 | N and V come from a subtraction of 32-bit numbers, whatever they were before. L and U are the bounds and X is the register, bytes and words sign-extended (all of an address register as it is), all compared as unsigned. X = L or X = U: both 0. L <= U: X - L if X < L, else U - X. L > U: L - X if X < U, else X - L | PRM: N, V undefined. Measured on a real MC68030 with 6336 CMP2 instructions; CHK2 was not measured |
| PMMU instructions | A form with a bit set that the format shows as 0 is line F, except FD in a PMOVE to memory of a register other than MMUSR; so is PTEST with A = 0 and an address register | PRM 6-66: the field "must contain 0"; the rest not given |
| PMMU instructions | The effective address must be control alterable; PFLUSHA and PFLUSH FC,#mask do not look at the field | UM30 12-5 and the PRM, against UM30 9-63 ("CPU register or memory location") |
| PMOVE | A TC that fails the check is loaded with E = 0 | UM30 9-54, 9-62, against PRM 6-47 |
| PMOVE | The flush of the ATC comes before the MMU configuration exception | not given |
| PLOAD | Searches and loads the entry whatever TT0 and TT1 are | UM30 9-55 speaks of TC.E only |
| PLOAD, PTEST | With a TC that PMOVE cannot enable: an index field of 0 gives index 0, a page size below 256 bytes keeps address bits 31-8 | not given |
| PTEST | Level 0 changes nothing but the MMUSR, not even the history bits | not given |
| PTEST | Bits of the MMUSR that are undefined when I is set are 0; the address register gets 0 if no descriptor was read | undefined; not given |
| Translation | TAS, CAS and CAS2 search the tables on an ATC miss, like any access | UM30 8-7, 9-4, against the example handler on 9-85 |
| ATC | One history bit per entry, set by each use; the first entry without it from a rotating pointer is replaced, and the pointer clears the bits it passes | UM30 9-18: "pseudo least recently used", no algorithm |
| ATC | An entry with M = 0 that a write finds is replaced in place | not given |
| Table search | The limit of a root pointer is checked against TIA; with FCL = 1 only if its DT is 1 (with DT = 2 or 3 it is not used, and a long function code descriptor has the limit for TIA) | UM30 9-53, against 9-23 and 9-55 (not used with FCL) |
| Table search | The limit of an early termination is checked at the function code level too | UM30 9-22, 9-33; figure 9-28 leaves that level out |
| Table search | DT = 2 is a table of short descriptors, 3 of long ones | UM30 9-21, 9-53, against one place on 9-34 |
| Table search | The initial shift bits stay in the address of an early termination | UM30 9-34; 9-33 and 9-10 can be read as clearing them |
| Table search | A user access sets no U in a descriptor with S = 1, nor in a later one | UM30 9-21; figure 9-29 can be read as setting it |
| Table search | An indirect descriptor is not written, and its other bits do not count | figures 9-17 and 9-18 show no status bits |
| Table search | Root pointer with DT = 1: the bits of its table address below the page size do not count | UM30 9-53 |
| Table search | Root pointer with DT = 1: the entry gets M = 1 for a write, or for a read of TAS, CAS or CAS2 | there is no descriptor to hold M |
| Table search | M is not set in a page descriptor whose own WP is set | UM30 9-21, 9-22, 9-32 |
| Caches | A hit is not used while the ATC holds an entry with B for the address, unless TC.E = 0 or TT0 / TT1 matches: the access takes the bus error | UM30 6-3: "unless an invalid translation resides in the MMU" |
| Data cache | A misaligned write that misses with WA = 1 (cachable, cache not frozen) invalidates both long words that it touches, if they hold other tags | UM30 figure 6-4; its example 5 is partly unreadable |
| Data cache | TAS's fill from a 16- or 32-bit port reads the port of the operand's byte again: one call more than the chip's cycles | `Bus::tasRead()` gives one byte |
| Bursts | On an 8- or 16-bit port the whole line becomes invalid only if a cycle of the operand fails | UM30 6-19 against 6-15 |
| Bus errors | A fault of the MMU does not change MMUSR | UM30 9-59: the result of PTEST |
| Bus errors | A failed opcode at 4n takes $A, one at 4n + 2 takes $B at the instruction boundary, with the opcode as stage C | UM30 8-27 gives only the stage addresses; stage C of $A would be in a long word that did not fail |
| Bus errors | FB is set with FC when stage B is in the long word that failed, also if that word is not used yet | UM30 8-28: set when the processor "attempted to use" the stage |
| Bus errors | The prefetch of the long word after that of a bus error handler's first word does not halt | UM30 7-94, 8-8, against 8-7: a prefetch may wait until it is used |
| Bus errors | $B has version 2, and is refused by the 68020 | UM30 8-25: the check of the version; no values |
| 68EC030 | See [The MC68EC030](#the-mc68ec030): the register field of AC0, the undefined bits of ACUSR, the words that are line F, `MmuState`, 32 address bits | PRM 6-50, 6-52, 1-11, A-6 |
| Time | See [Time of the 68030](#time-of-the-68030): the full format rows, exceptions, PTEST, rows without a value | UM30 section 11 |

### MC68040

The 68040, the 68LC040 and the 68EC040 are in the build with `YAC68K_WITH_68040` ([CPU model](#cpu-model)). They are
complete since 1.2: the rules of [docs/compatibility.md](docs/compatibility.md) hold for them. The 68040 is the 68020
with two MMUs, two larger caches and an FPU on the chip, without CALLM, RTM and the coprocessor interface, so
[MC68020](#mc68020) holds for it too, except where this section says otherwise. The MMUs, the caches and the FPU are
large, so a `Cpu` does not contain them: the program supplies two objects, which have to exist as long as the `Cpu` uses
them. Without them `setModel()` returns false:

```cpp
#include "yac68k/m68040.h"     // M68040Unit: the MMUs and the caches
#include "yac68k/m68040_fpu.h" // M68040Fpu: the floating-point unit

static m68k::M68040Unit unit; // each Cpu needs its own two objects; this one has about 12,600 bytes
static m68k::M68040Fpu fpu;

bool start040(m68k::Cpu& cpu) {
    if (!cpu.set68040(&unit, &fpu)) return false;           // false if cpu is a 68040 already
    if (!cpu.setModel(m68k::Model::M68040)) return false;   // false if the build has no 68040
    cpu.reset();
    return true;
}
```

- `set68040()` works on every other model, also in a build without the 68040; `nullptr` takes an object away.
  `loadState()` needs them too: both for a 68040 state, only the `M68040Unit` for one of a 68LC040 or 68EC040. A change
  to the 68040 sets them to their state after power-on, a change to another model leaves them attached.
- The FPU is in a library of its own: link `yac68k::fpu_040`, or add `YAC68K_FPU_040_SOURCES` (`YAC68K_FPU_040_SRCS`
  with Make) to your sources.

After `reset()` the MMUs and both caches are off. A system's own code turns them on, with MOVEC; a host that starts a
program without a system can do it instead:

```cpp
m68k::Mmu040Registers mmu; // all 0
mmu.urp = mmu.srp = 0x2000; // the root table, for user and supervisor mode
mmu.tc = 0x8000;            // E; pages of 4 KB
if (!cpu.setMmu040Registers(mmu)) return false; // false for a bit that does not exist
m68k::ControlRegisters c;
cpu.getControlRegisters(c);
c.cacr = 0x80008000;        // DE and IE: both caches on
if (!cpu.setControlRegisters(c)) return false;
```

[examples/m68040.cpp](examples/m68040.cpp) is a complete program: translation tables, a copyback page, a device that
uses the memory directly, and the FPU. "UM40" below is the M68040 User's Manual, "PRM" the M68000 Family Programmer's
Reference Manual.

#### The Bus of the 68040

A `Bus` for the [68020](#the-bus-of-the-68020) with 32-bit memory works. What is different:

- **Addresses are physical.** The MMU translates before the `Bus`, the bus classes and the fast pages see an address.
  The function code is that of the access.
- **Table searches** are bus cycles with function code 5. `busLock()` marks only the read-modify-write that sets U in
  a page descriptor.
- **There is no bus sizing.** `Bus::portWidth()` is not called and `BusClass::portWidth` is ignored; the wait states
  of a class count. Every operand is split into aligned bytes, words and long words, in ascending order, each as large
  as possible (UM40 7-6, 7-7).
- **Reads can be larger than the operand.** While the data cache is on, a read that misses reads a line of 16 bytes
  with four calls of `read32()`, and so does a write to a copyback page. With the MMU off, all memory without a match
  in a transparent translation register is cachable (UM40 3-4, 4-6), I/O registers too. If a read has a side effect in
  your I/O area, the program has to make it noncachable, with CM in a page descriptor or in a transparent translation
  register: only then does the CPU read just the operand. The TCI input (`BusClass::cacheInhibit` = 2, or
  `Bus::cacheInhibit()`) keeps the line out of the cache, so that each read reaches the device, but all four long
  words are read.
- **Reads and writes can be missing, or come later.** While the data cache is on, a read that hits
  makes no call, and a write to a copyback page (without TCI) makes no write call: that data reaches the `Bus` only
  when its line is pushed. A device that uses the memory directly has to say so: see
  [the caches](#the-caches-of-the-68040-and-snooping).
- Operands with a PC-relative address are data for the Bus too, function codes 1 and 5 (UM40 8-28), and so
  are the two vectors of reset (UM40 8-4).
- MOVES: function codes 2 and 6 become 1 and 5. 0, 3, 4 and 7 go to `read8()`, `write8()` and so on as they are, never
  to `cpuSpaceRead()` or `cpuSpaceWrite()`.
- CAS and CAS2 without a match end the locked sequence with a write (UM40 7-26): CAS writes the value that it read, CAS2
  the second operand, to its address (a choice: PRM 4-68 names the first operand).
- BKPT makes one `cpuSpaceRead(0, 1, value)` (UM40 7-35) and is always an illegal instruction exception.

#### Exact and approximate on the 68040

Exact, as far as the manual says, and apart from the points below: the translation of each access and its faults; the
table searches with their bus cycles and the U and M bits; the hits, misses, fills and pushes of both caches; the
results of the MMU, cache and FPU instructions; the layout of the exception frames. Where the manual leaves something
open, this library makes a choice. The [list of choices](#choices-of-the-68040) has them, with the places where the
library knowingly does something else than the manual says.

Approximate or missing:

- The clocks: [Time of the 68040](#time-of-the-68040). An instruction whose accesses all hit takes the times of the
  manual's tables; the bus and the overlap with it are the least exact part.
- Which entry a new one replaces in a full set of an ATC or of a cache. The manual describes the counters, but
  not their start value, nor exactly which accesses count, so a program can make other table searches and line fills
  than on the chip.
- The pipeline. Each instruction ends before the next one starts. The chip can find a failed write or an FP exception
  some instructions later, so the PC in the frame can be another one there.
- The bus cycles of a cache in a few cases: an instruction line that is not kept is read again for each long word, and
  three effects are not modelled; they are in [the
  caches](#the-caches-of-the-68040-and-snooping).

#### Time of the 68040

The clocks follow the manual's tables and its rules for the overlap of instructions (UM40 section 10); they are
approximate. An instruction is charged when it ends, as on the 68020. Wait states are added to `cycles()` when their
bus cycle happens.

- The tables give each instruction and addressing mode a time in the `<ea>` calculate stage and one in the execute
  stage, with a lead ("2L + 1") that can overlap the instruction before. yac68k keeps how far the calculate stage is
  ahead of the execute stage. An instruction takes its execute time and what is left of its lead, or longer if its
  calculate time is not over. An instruction that interlocks the stages (the rows with that note, and every indexed
  mode) keeps the calculate stage while it waits; one that synchronizes (NOP, MOVEC, MOVE to SR, ...) starts with
  empty stages, and waits for the bus.
- The bus: a cycle takes 2 clocks, the further three long words of a line 1 clock each (UM40 7-13, 7-20). The execute
  stage waits for the reads of operands (of a line, for the first long word), the calculate stage for the first fetch
  after a change of flow. Writes, pushes, the rest of a line and the other fetches go on beside the stages; an
  instruction waits only when they are more than 6 clocks behind (a choice). So with the instructions in the cache and
  the data on the bus, `MOVE.L (A0),D0` takes 3 clocks, and in a long row of `MOVE.L D0,(A0)` each takes 2. A table
  search adds 2 clocks for each of its cycles (a choice).
- The FPU works beside the integer unit. An FP instruction waits until the one before it is complete (UM40 10.7.3);
  the overlap of the FPU's own three stages is not emulated, so a sequence of independent FP instructions takes longer
  than on the chip.
- Accuracy: an instruction with a row in the tables, all accesses in the caches, and nothing before it that the
  stages, the bus or the FPU still work on takes exactly the time of that row. The overlap is that of the manual's
  Figures 10-1 to 10-3. The figures print other stage times than the tables for some instructions (ABCD, `ADD.L
  4(A0,D3)`, TRAPF); the tables count here, so those programs differ from the figures by up to 4 clocks for each such
  instruction. The bus is the least exact part: the manual has no tables for accesses that miss.
- Choices where the manual says nothing: an exception takes 16 clocks, the time of TRAP (interrupts, trace, access
  errors and privilege violations too), except TRAPcc and TRAPV, which have rows with 19 (UM40 10-12). The cycles of
  its frame are writes as above. After an instruction has started (CHK, CHK2, the format error, FTRAPcc, an FP
  exception), its calculate time is added, as in the manual's example of a division by zero. RTE that goes on with an
  exception takes its row and 16. STOP is timed as MOVE to SR, CMPA.W as CMPA.L, LINK.L as LINK.W, FTST as FMOVE,
  FSGLMUL and FSGLDIV as FMUL and FDIV. An FP operation on an integer operand takes the time of the conversion and
  that of the operation. CPUSH waits for its pushes, and PTEST for its table search. A line can always burst.
- The times until which the bus and the FPU are busy are not in `CpuState`: `loadState()` empties both, and
  `Cache040State` has them ([saving and restoring state](#saving-and-restoring-state)). After `setRegisters()` the
  stages are empty.

#### The MMU of the 68040

- The MMU registers are also in `m68k::Mmu040Registers`, with `getMmu040Registers()` and `setMmu040Registers()`, which
  returns false and changes nothing on another model or for a bit that does not exist. They are not part of
  `CpuState`, but of `Mmu040State` ([saving and restoring state](#saving-and-restoring-state)). Reset clears E of TC
  and of the four transparent translation registers and leaves the rest (UM40 3-31).
- Address translation (UM40 section 3): transparent translation registers, table search with the updates of U and M,
  instruction and data ATC. The Bus and the fast pages get physical addresses. Choices:
  - An operand is translated before its first bus cycle, once for each page that it touches.
  - A table search uses function code 5. `Bus::busLock()` marks only the read-modify-write that sets U in a page
    descriptor. TAS, CAS and CAS2 search before they lock the bus; only if the pages of a CAS2 push each other out of a
    full set of the ATC, one is searched again within its lock, before the first access to an operand.
  - `setMmu040Registers()` flushes both ATCs, MOVEC does not (UM40 3-34). After a MOVEC to TC, a root pointer or a
    transparent translation register the next words are fetched again.
  - A full set of an ATC loses the entry that a counter points to. It starts with 0, and each translation through that
    ATC counts.
  - Speed: once an access has used an ATC entry, the next reads of the page are not compared with the transparent
    translation registers again, nor are writes if the entry has M set and no W. While the cache of the access is off,
    those of an operand inside the page go straight to the host memory of a [fast page](#fast-pages); for writes its
    `read` and `write` pointers have to be the same. TAS, CAS, CAS2 and MOVES never do. A change of TC, of a
    transparent translation register, or of the fast pages, bus classes or extension block (the functions listed for the
    68030) makes the next access to each page take the longer way once. None of this changes a result.
  - The write of U in a table descriptor is done also if the read of the next one has a bus error. A user access to a
    supervisor page sets U, but not M.
- PFLUSH and PTEST (PRM 6-35, 6-70). Both fetch the next words again, as MOVEC to an MMU register. Choices:
  - With DFC 0, 3, 4 or 7 PTEST and the forms of PFLUSH with An do nothing.
  - PTEST with a matching transparent translation register sets T and R in the MMUSR and flushes the entry of the
    address. It looks only at the two registers of the space of DFC, data or instructions (UM40 3-7 and PRM 6-71 say "an
    instruction or data" one). Without a match and with E of TC clear, the MMUSR becomes 0.
  - PTESTW sets M only where a write would: not on a page that is write-protected or, with DFC 1 or 2, a supervisor's
    (PRM 6-70 has no such limit).
  - After an invalid descriptor the MMUSR has only W, of the descriptors before it. Bit 12 is 0 with 8 Kbyte pages.
  - PTEST does not step the counter for the replacement in the ATC.

#### The caches of the 68040 and snooping

- CACR has DE (bit 31) and IE (15). There is no CAAR: `setControlRegisters()` and `loadState()`
  refuse a nonzero one.
- Caches (UM40 section 4): instructions and data, 4 Kbytes each, 4 lines of 16 bytes per set, physical addresses, with
  the cache modes of the MMU. As on the chip, a program that changes instructions has to use CPUSH or CINV.
  - On the Bus, a line fill calls `read32()` four times, a push `write32()` once, for a single dirty long word, or
    four times. With copyback, memory has old data until a line is pushed; `Cpu::hasDirtyCacheLines()` says whether
    there is any. A device, or your program, that uses the memory directly calls `Cpu::cacheSnoopRead()` before it
    reads and `Cpu::cacheSnoopWrite()` before it writes, with the physical address and the length. Or
    `Cpu::setCacheDisabled(true)`, the CDIS input, from the start: no cache effects. While it is true, the CPU reads and
    writes memory also where a line has newer data. When it is false again, the lines are used as they were, also where
    memory was written since. To set it later without that, call `cacheSnoopRead(0, 0xffffffff)` and then
    `cacheSnoopWrite(0, 0xffffffff)` first; go on only if both return true. A change of the model keeps it between the
    68020, the 68030, the 68040 and the 68060.
  - The caches cost host time: in the measurement of #237, programs took 2.2 to 3.8 times as many host
    instructions as with the caches off.
  - The cache inhibit input (TCI) is `BusClass::cacheInhibit` or `Bus::cacheInhibit()`, asked once before a line fill
    (not for an access through a fast page).
  - A `Cpu` that becomes a 68040 has empty caches, and so has one after `loadState()`; a reset leaves the contents
    (UM40 4-5).

  Choices:
  - TAS, CAS and CAS2 count as noncachable on every page, as the locked part of a table search does (UM40 3-21): a
    line that matches is pushed if dirty, and becomes invalid. So it does for every noncachable operand (UM40 4-7).
    A noncachable instruction fetch leaves the instruction cache as it is. MOVES with
    function code 0, 3, 4 or 7 goes past the data cache.
  - Exception frames and vectors make no new line, but use one that is there (UM40 4-7). The reads of RTE are
    ordinary.
  - The long words of a push are written in ascending order with function code 5, and the addresses of fills and
    pushes are multiples of 4.
  - An instruction line that is not kept (inhibited, or with a bus error in it) gives only one long word, so the next
    one reads the line again: more calls of the Bus than on the chip, whose line register holds 8 bytes (UM40 4-5).
  - Replacement: the first invalid line of the set, otherwise the one that the counter of the cache has before the
    access counts. The data counter steps for each half-line of a read, each line of a copyback write and each bus
    cycle of a write-through write (UM40 4-4), not for locked, noncachable or other accesses past the cache. The
    instruction counter steps for each long word fetched, where the manual has half-lines.
  - A bus error in a line fill counts only if the operand needs that long word (UM40 4-12); the line is not kept. A
    copyback write then goes to memory. If its own long word fails, it is a failed write.
  - A push that fails gives an access error with TT and TM 0, the physical address (of a line, its first byte) and the
    data in PD0 to PD3 (UM40 8-29). A read, or a write of MOVEM, MOVEP or an FP instruction, runs again after RTE.
    Another write is complete, unless it is to follow the push: then it is in write-back 3, or two are in write-backs 2
    and 3 (UM40 Table 8-6): the bytes of UNPK, or a bit field of 3 or 5 bytes whose page became noncachable between its
    read and its write (a changed descriptor without PFLUSH). If the push was for the first part of a bit field of 5
    bytes, the rest is in write-back 3; a rest of 3 bytes is a long word with the byte before it. In a table search the
    push is a bus error of the search, and the line stays dirty. The frame can lie on the line that failed, if that was
    data below the stack pointer; the core does not look for it. The handler must not write the bytes that its own frame
    covers (UM40 8-31 calls the error "normally" fatal).
  - The snoop functions are a simple form of UM40 4-8 to 4-10. They work on caches that are off too, write dirty long
    words with function code 5, and cost no cycles but those that your Bus adds with `addCycles()`; a range that goes
    past $FFFFFFFF ends there. `busError()` may be called in these writes. The function then returns false, also in a
    callback: that data stays in its line, no line becomes invalid, and the device must not write. The access of the
    CPU that is running goes on.
  - `cacheSnoopWrite()` does not change the words that the CPU has already fetched, as with every model: the two of
    `Registers::prefetch`, and perhaps the one after them, in the holding register. To change code at the PC, for
    example from a debugger: `cacheSnoopWrite()`, the write to memory, `getRegisters()`, the new words into `prefetch`,
    and `setRegisters()`, which empties the holding register.

  Not modelled:
  - The line register keeps loops of a few instructions on the chip with the cache off (UM40 4-5). Here it holds 4 bytes.
  - A misaligned operand on two pages: the chip always does the access to the first page twice, with the caches off too
    (UM40 4-3). A device sees one here.
  - After a locked access that would have hit while the data cache was off, the first other miss after it is on again
    makes no line on the chip (UM40 4-7).
- CINV, CPUSH and MOVE16 (PRM 6-3, 6-8, 4-126; UM40 4-5, 4-7). CINV and CPUSH take physical addresses and work on a
  cache that is off too. On the Bus, MOVE16 calls `read32()` four times, unless the line is in the cache, then
  `write32()` four times, each from the long word of its address on, wrapping at 16 bytes. Choices:
  - CINV and CPUSH let no interrupt in before they are done; on the chip one can come in between (UM40 4-5). The order
    of the lines is not defined. The page size
    is TC.P, also with E of TC clear.
  - A push that fails in CPUSH: the line is invalid, its data only in the frame (UM40 7-37), and CPUSH runs again
    after RTE for the other lines.
  - MOVE16 from or to a noncachable page pushes a dirty line there first (UM40 4-7), that of the destination after it
    has read the source. On the other pages the line at its destination becomes invalid without a push. All this only
    while the data cache is on: one that is off keeps its lines. The unused bits of the second word are ignored.
    `MOVE16 (An)+,(An)+` adds 16 once (UM40 1-20).
  - A push of MOVE16 that fails: it runs again after RTE and reads the source again, also from a noncachable page. The
    frame has no write-back 2 for its own write.
  - A bus error of the write of MOVE16 is write-back 1 of a complete instruction, with the data in PD0 to PD3 (UM40
    8-29; 8-26 says no write-back 1). After any other fault it runs again. TT is 1 for its reads too (UM40 5-5), and the
    fault address keeps the low four bits of the operand's address.
  - After a page fault of its write, write-back 2 is in the frame, but not to be written: the handler maps the page, and
    MOVE16 runs again. If the source must not be read twice, the handler writes PD0 to PD3 itself, moves the stacked
    PC past the MOVE16 and changes the address registers of (An)+ (UM40 8-29 to 8-31).

#### The FPU of the 68040

FMOVE, FMOVEM, FADD, FSUB, FMUL, FDIV, FSQRT, FABS, FNEG, FCMP, FTST, their forms with single and double rounding, and
FSGLMUL and FSGLDIV work in the hardware, and so do the conditional instructions, FSAVE and FRESTORE. The others of
the MC68881 (FSIN, FMOD, FINT and so on), packed and denormalized operands, overflow and underflow cause an exception,
as on the chip: the system has to bring the software that finishes them.

- FP instructions: the hardware's part of them, with exceptions, FSAVE and FRESTORE. What is left to software, and the
  choices: [docs/fpu.md](docs/fpu.md#in-the-cpu). The registers of the FPU are not part of `CpuState`: `loadState()`
  of a 68040 state resets the FPU when it changes the model, and leaves the FPU as it is when the `Cpu` already is a
  68040. `M68040Fpu::saveState()` and `loadState()` have all of it ([saving and restoring
  state](#saving-and-restoring-state)).

#### Details of the 68040

- MOVEC (PRM 6-22): SFC, DFC, CACR ($002), TC ($003), ITT0, ITT1, DTT0, DTT1 ($004-$007), USP, VBR, MSP, ISP, MMUSR
  ($805), URP ($806) and SRP ($807). Another code, CAAR ($802) too, is an illegal instruction; the privilege is
  checked first. Bits that a register does not have are ignored and read 0 (a choice).
- No coprocessor interface: line F makes no CPU space access. PFLUSH, PTEST, CINV, CPUSH, FSAVE and FRESTORE are
  privilege violations in user mode. CINV and CPUSH with scope 00 are line F in both modes (UM40 9-20; a choice, as
  PRM 6-4 calls it an illegal instruction).
- Exceptions:
  - RTE takes formats $0 to $3 ($3 is 12 bytes) and $7. All others are format errors.
  - An odd instruction address is an address error with frame $2: the stacked PC is that of the instruction that caused
    it, +$08 has the address with bit 0 cleared (UM40 8-8, 8-22). The instruction completes first (a choice, by "after
    the currently executing instructions have completed", UM40 8-8): BSR and JSR have pushed, RTS has popped, DBcc has
    counted; no trace exception follows. Bcc with an odd target takes it also when it does not branch (UM40 8-8), and so
    does DBcc (a choice).
  - After RTE to an odd address the stacked SR is the loaded one, with S set if that has a trace bit (UM40 8-20).
  - An odd exception vector gives the exception's frame, then the address error. Its PC is that of the instruction that
    caused the exception, after an interrupt that of the next one (a choice). During a bus error, an address error or
    reset the CPU halts.
  - The frame $1 of an interrupt with M = 1 has the new interrupt mask in its SR, with M = 1 (a choice: UM40 8-15 calls
    M clear, but RTE needs it set to find the second frame, as UM40 8-21 describes).
  - T1 T0 = 01 also traces NOP, MOVEC, MOVES, MOVE USP, CAS and CAS2 (UM40 8-10). 11 is as 10 (a choice). No trace
    exception follows a trap that the traced instruction takes or a format error (UM40 8-20; a choice, as 8-10 reads
    otherwise): the handler has to look at the trace bits in the stacked SR.
- Bus errors are access errors with frame $7 (60 bytes; UM40 8-6, 8-24 to 8-31). RTE repeats no access, so the handler
  has to do the writes that the frame lists as pending (UM40 8-29): write-back 1 is the write that failed,
  write-back 3 the one after it. The manual leaves the stacked PC to the pipeline; the first four points are choices:
  - A read that fails: PC of the instruction, with the registers as before it; it runs again after RTE.
  - A write that fails: PC of the next instruction. The instruction is complete, and does not make its other writes on
    the Bus (CAS2, UNPK, a bit field of 3 or 5 bytes).
  - MOVEM, MOVEP and FP instructions that write to memory run again; the write is in the frame, unless it goes to where
    the frame itself is. For MOVEM the frame has the CM bit and the address, An for (An)+ and -(An); other
    registers that it has loaded already keep their new values.
  - An access of another exception fails: that exception comes again after RTE, without a write-back. An
    interrupt comes again only if the device still requests it: the CPU keeps nothing of an acknowledged one. The mask
    in the access error handler is its level (a choice), and the SR in the frame has the old mask; one of level 7 at
    mask 7 comes again at once. After a trace exception, or if the write of a traced instruction fails, the CT bit is
    set.
  - An instruction fetch that fails counts only when the word is needed (UM40 8-6). Until then no further words are
    fetched. `CpuState::failedFetch` has the address. After a change of the model
    the next step fetches the instruction again.
  - RTE goes on as CP, CU, CT or CM say, the first of them if there are several (undefined in the manual). CM runs the
    MOVEM in the same step, with the address in the frame for every addressing mode (UM40 8-27; 8-25 names only
    PC-relative and indexed ones), and has no effect on another instruction. The SR of the frame then decides whether the
    MOVEM is traced, and the trace of the RTE itself is dropped (a choice). The CPU never sets CP and CU.
  - A bus error while RTE reads the frame, also its fields after the format word: RTE starts again after the access error
    (UM40 8-28). It does not halt (UM40 8-7 calls that a double bus fault for the internal state of a frame).
  - The access error of the opcode of an FP instruction, or of the second word of one of the general type, comes before an
    exception that an earlier one left pending (UM40 Table 8-4 has them the other way round). That exception comes before
    the access error of any other word: the ones after these, and the second word of FBcc, FDBcc, FScc and FTRAPcc.
  - The fault address is the first byte of the operand, or the long word of a fetch. Fields without a meaning are 0. The
    arguments of `Cpu::busError()` are not used.
  - A bus error or an odd vector during an access error, an address error or reset, the fetches at the handler's
    address included, halts the CPU.
  - A page fault sets ATC in the SSW, and MA if it is on the second page of the operand. The write is in write-back 2,
    and the fault address is logical (UM40 8-26; 8-29 says physical). TAS, CAS, CAS2 (both
    operands, UM40 8-28) and FSAVE fault before their first bus cycle, without a write-back. A line A, line F, illegal
    or unimplemented instruction or a CHK that traps, just before a missing page, gives the page fault first (UM40
    3-30, for an instruction that is the last word of its page). Of longer instructions a CHK or an FP instruction does
    so too, but not a MOVEC or an addressing mode whose second word is illegal. `CpuState::failedFetchAtc` marks a page
    fault of an instruction fetch.

#### The MC68LC040 and MC68EC040

The MC68LC040 is the 68040 without the FPU, the MC68EC040 without the FPU and without paged translation (UM40
appendices A and B). They need only the first object, `cpu.set68040(&unit, nullptr)`, and no library of the FPU; one
that is there is not used. `set68040()` returns false on these two as on the 68040: to go from one of them to the
68040, set both objects from the start, or change to another model such as the 68000 first, then call `set68040(&unit,
&fpu)` and `setModel(Model::M68040)`. What is above about the 68040 holds for them too, except:

- An FP instruction, also one that the 68040 leaves to software, takes vector 11 with frame $4 (16 bytes; UM40 A-5,
  B-10): SR, PC of the next instruction (+$02), format and vector offset $402C (+$06), effective address (+$08), PC
  of the FP instruction (+$0C). It does nothing else: the operand is not read (a memory indirect mode reads its
  pointer), An keeps its value, and no trace exception follows. FSAVE and FRESTORE in user mode are a privilege
  violation. A command word or an addressing mode that does not exist is line F with frame $0, as on the 68040.
- RTE takes frame $4 too, which is a format error on the 68040. Frame $3 is taken without a look at an FPU. In a
  frame $7, CP has no effect, and CU gives frame $4 with the PC of the frame $7 in both places (a choice).
- Effective address in frame $4, choices: 0 without an operand in memory, also for FBcc, FDBcc and FTRAPcc (UM40 A-6
  says so for registers and immediate operands). For (An)+ An. For -(An) the address of the first byte: An less the
  length of the operand, of all registers in the list of FMOVEM, or 4 for FSAVE (a null frame).
- MC68EC040: the registers ITT0, ITT1, DTT0 and DTT1 are its access control registers IACR0, IACR1, DACR0 and DACR1
  (`Mmu040Registers::itt0` and so on), with the function of the transparent translation registers: cache mode and
  write protection. The user attributes U0 and U1 are kept, but the `Bus` does not see them (UPA0, UPA1), as on the
  68040. An address without a match is neither changed nor checked, and has the cache mode writethrough.
- MC68EC040: TC, URP, SRP and MMUSR can be written and read and have no effect (a choice; UM40 B-12 has the codes of
  TC and MMUSR for compatibility). Pages for CINVP and CPUSHP have 4 Kbytes. PFLUSH and PTEST do nothing, but are
  privileged (PRM 6-37, 6-72).

#### Choices of the 68040

Where the manual says nothing or contradicts itself, and results that it leaves undefined. The [choices of the
68020](#choices-of-the-68020) hold too, for what the 68040 has in common with it. The sections above and the comments
at the top of `src/m68040_mmu.inc`, `src/m68040_cache.inc` and `src/m68040_fault.inc` give the details; those of the
FPU are in [docs/fpu.md](docs/fpu.md#the-fpu-of-the-mc68040).

| Area | Choice | The manual |
| --- | --- | --- |
| Interface | The MDIS input and the UPA1 and UPA0 outputs do not exist | UM40 3-31, 5-7; `setMmu040Registers()` can clear TC.E |
| MOVEC | Bits that a register does not have are ignored and read 0 | not given |
| MOVEC, MMU registers | The next words are fetched again after a MOVEC to TC, a root pointer or a transparent translation register, and after PFLUSH and PTEST | not given |
| Line F | CINV and CPUSH with scope 00 are line F in both modes | UM40 9-20; PRM 6-4 calls it an illegal instruction |
| CAS2 | Without a match, the second operand is written to its address | UM40 7-26; PRM 4-68 names the first operand |
| Odd address | The instruction completes before the address error: BSR and JSR have pushed, DBcc has counted | UM40 8-8: "after the currently executing instructions have completed" |
| Odd address | DBcc with an odd target takes the address error also when it does not branch, as Bcc | UM40 8-8 names Bcc only |
| Odd exception vector | The address error's PC is that of the instruction that caused the exception, after an interrupt that of the next one | not given |
| Interrupt | The SR in frame $1 has M = 1 | UM40 8-15 calls M clear; RTE needs it set (8-21) |
| Trace | T1 T0 = 11 is as 10 | undefined |
| Trace | No trace exception follows a trap that the traced instruction takes, or a format error | UM40 8-20; 8-10 reads otherwise |
| Access error | A read that fails: PC of the instruction, which runs again. A write that fails: PC of the next instruction, the write in write-back 1 (after a page fault 2), and the other writes of the instruction are not made | left to the pipeline (UM40 8-6, 8-7) |
| Access error | MOVEM, MOVEP and the FP instructions run again after a write that failed, and so do BSR and JSR with an odd target | left to the pipeline |
| Access error | An access of another exception fails: that exception comes again after RTE, an interrupt only if the device still requests it (one of level 7 at mask 7 always). For an interrupt, the mask in the handler is its level | UM40 8-8: the stacking must not have a bus error or an access fault; the rest not given |
| Access error | A bus error while RTE reads the frame lets RTE start again | UM40 8-28; 8-7 calls it a double bus fault |
| Access error | The fault address of a page fault is logical | UM40 8-26; 8-29 says physical |
| Access error | The one of an FP instruction's opcode, or of the second word of the general type, comes before a pending FP exception | UM40 Table 8-4 has the other order |
| RTE, frame $7 | The first of CP, CU, CT and CM counts if there are several | undefined |
| RTE, frame $7 | CM holds for every addressing mode of MOVEM; the trace of the RTE is dropped | UM40 8-27; 8-25 names PC-relative and indexed modes only |
| Translation | Both pages of an operand are translated before its first bus cycle | UM40 4-3: the chip does the access to the first page twice |
| ATC | The replacement counter starts with 0, and each translation through that ATC counts | UM40 3-29: "incremented for each ATC access"; no start value |
| Table search | U is written in a table descriptor also if the read of the next one has a bus error | UM40 Figure 3-10 has the write first |
| Table search | A user access to a supervisor page sets U, but not M | UM40 3-21; Figure 3-10 does not look at S |
| PFLUSH, PTEST | With DFC 0, 3, 4 or 7, PTEST and the forms of PFLUSH with An do nothing | PRM 6-35, 6-70: undefined |
| PTEST | Looks only at the two transparent translation registers of the space of DFC | UM40 3-7, PRM 6-71: "an instruction or data" one |
| PTEST | PTESTW sets M only where a write would | PRM 6-70 has no such limit |
| PTEST | With TC.E clear and no match in a transparent translation register the MMUSR becomes 0; bit 12 is 0 with 8 Kbyte pages | UM40 3-4, 3-6: undefined |
| PTEST | After an invalid descriptor the MMUSR has only W; the replacement counter does not step | not given |
| Caches | TAS, CAS and CAS2 count as noncachable on every page | UM40 3-21 says it for table searches; 4-7 calls them serialized |
| Caches | A noncachable instruction fetch leaves the instruction cache as it is | UM40 4-7 speaks of data lines only |
| Caches | The long words of a push are written in ascending order, with function code 5 | not given |
| Caches | The data counter steps for each half-line of a read, each line of a copyback write and each bus cycle of a write-through write; the instruction counter for each long word | UM40 4-4: half-lines for instructions too |
| Caches | An instruction line that is not kept (inhibited, or with a bus error in it) gives only one long word; the next one reads the line again | UM40 4-5: the line register holds 8 bytes |
| Caches | A copyback write goes to memory if its line has a bus error outside the operand | not given |
| Caches | A push that fails in the locked part of a table search ends the search as a bus error, and the line stays dirty | not given |
| Caches | After a push that fails, a read runs again; a write is complete, or in write-back 3 if it was to follow the push | left to the pipeline |
| Snooping | `cacheSnoopRead()` and `cacheSnoopWrite()` work on caches that are off too, and take no clocks but those that the `Bus` adds | a simple form of UM40 4-8 to 4-10 |
| CINV, CPUSH | No interrupt comes before they are done, also with CPUSHA, which can take 267 clocks and more | UM40 4-5, 10-8: they can be interrupted, and sample the request on every clock |
| CINV, CPUSH | The page size is TC.P also with E clear | not given |
| CPUSH | After a push that fails it runs again for the other lines | not given |
| MOVE16 | A dirty line at a noncachable destination is pushed after the source has been read | UM40 4-7 gives no order |
| MOVE16 | After a push that fails, the frame has no write-back 2 for the write of MOVE16, and a noncachable source is read again after RTE | UM40 8-31: Table 8-6 has write-back 2 valid for a MOVE16, which must not have read from the bus (note b) |
| MOVE16 | The unused bits of the second word are ignored | not given |
| MOVE16 | A bus error of the write is write-back 1 of a complete instruction | UM40 8-29; 8-26 says no write-back 1 |
| MOVE16 | The fault address keeps the low four bits of the operand's address | not given |
| State | A change to the 68040 and `loadState()` leave the caches empty; after power-on they are empty too | UM40 4-5: a reset does not empty them |
| FPU | See [docs/fpu.md](docs/fpu.md#the-fpu-of-the-mc68040) | UM40 section 9 |
| 68LC040, 68EC040 | See [above](#the-mc68lc040-and-mc68ec040): the address in frame $4, CU in a frame $7 | UM40 A-6; not given |
| 68EC040 | TC, URP, SRP and MMUSR are kept and have no effect; PFLUSH and PTEST do nothing | UM40 B-12, PRM 6-37, 6-72 |
| Time | An exception without a row takes 16 clocks, the time of TRAP, and the time of its instruction if that had started; an instruction without a row takes the time of a similar one ([list](#time-of-the-68040)) | not given |
| Time | A wait state counts at once, also in a write that goes on beside the stages. So in a long row of `MOVE.L D0,(A0)` with 3 wait states each takes 4 clocks, where the bus needs 5 | not given; UM40 10-8 has wait states only in the times of CPUSH |
| Time | An instruction waits for the writes and fetches beside the stages only when they are more than 6 clocks behind; each bus cycle of a table search adds 2 clocks | not given |
| Time | FMOVE of an FP register to memory or Dn, and FMOVEM, take the times of the integer unit's tables and leave the FPU idle for the next FP instruction | UM40 10-36, 10-37 give them clocks in the FPU's conversion stage too |

### MC68060

The 68060 is in the build with `YAC68K_WITH_68060` ([CPU model](#cpu-model)). It is complete since 1.2: the rules of
[docs/compatibility.md](docs/compatibility.md) hold for it. To a program it is a 68040 with larger caches, one
supervisor stack, other exception frames, and more instructions that are left to software, so [MC68040](#mc68040) and
[MC68020](#mc68020) hold for it too, except where this section says otherwise. As for the 68040, the MMUs, the caches
and the FPU are not in the `Cpu`: the program supplies two objects, which have to exist as long as the `Cpu` uses them.
Without them `setModel()` returns false:

```cpp
#include "yac68k/m68060.h"     // M68060Unit: the MMUs, the caches, BUSCR and PCR
#include "yac68k/m68060_fpu.h" // M68060Fpu: the floating-point unit (library yac68k::fpu_060)

static m68k::M68060Unit unit; // each Cpu needs its own two objects; this one has about 24,000 bytes
static m68k::M68060Fpu fpu;

bool start060(m68k::Cpu& cpu) {
    unit.setRevision(1);                                    // PCR bits 15-8, read-only for the program; 0 by default
    if (!cpu.set68060(&unit, &fpu)) return false;           // false if cpu is a 68060 already
    if (!cpu.setModel(m68k::Model::M68060)) return false;   // false if the build has no 68060
    cpu.reset();
    return true;
}
```

- `set68060()` works as `set68040()`; the two pairs of objects are independent.
- The FPU is in a library of its own: link `yac68k::fpu_060`, or add `YAC68K_FPU_060_SOURCES` (`YAC68K_FPU_060_SRCS`
  with Make) to your sources.

After `reset()` the MMUs, both caches and the store buffer are off. A system's own code turns them on, with MOVEC; a
host that starts a program without a system can do it instead:

```cpp
m68k::Mmu060Registers mmu; // all 0
mmu.urp = mmu.srp = 0x2000; // the root table, for user and supervisor mode
mmu.tc = 0x8000;            // E; pages of 4 KB
if (!cpu.setMmu060Registers(mmu)) return false;
m68k::ControlRegisters c;
cpu.getControlRegisters(c);
c.cacr = 0xa0008000;        // EDC, ESB, EIC: the data cache, the store buffer, the instruction cache
if (!cpu.setControlRegisters(c)) return false;
```

[examples/m68060.cpp](examples/m68060.cpp) is a complete program: translation tables, an access error handler that
supplies a page on demand, a copyback page, and a device that uses the memory directly. "UM60" below is the M68060
User's Manual, "PRM" the M68000 Family Programmer's Reference Manual.

#### The Bus of the 68060

A `Bus` for the [68040](#mc68040) works: addresses are physical, there is no bus sizing, operands come in aligned
pieces, a line fill or a push is four calls of `read32()` or `write32()`, and an I/O area whose reads have side effects
has to be noncachable by CM, in a page descriptor or a transparent translation register: `BusClass::cacheInhibit` and
`Bus::cacheInhibit()` keep the line out of the cache, but its four long words are still read ([reads can be larger than
the operand](#the-bus-of-the-68040)). What is different:

- A push always writes all 16 bytes of a line.
- A line of instructions is read from the long word on that is needed.
- `busError()` in a write does not always stop the instruction: see [access errors](#access-errors-of-the-68060).
- Operands, PC-relative ones too, the exception vectors and the reset vectors are data accesses (UM60 4-2, 8-3).
- CAS without a match writes the value that it read, as on the 68040. CAS2 does not come: it is left to software.
- LPSTOP makes one `cpuSpaceWrite(0xfffffffe, 2, imm)`, whose result is ignored (UM60 D-19).
- `busLock()` comes also for L in the BUSCR, and the lock can then last over several instructions: see [bus
  lock](#bus-lock-of-the-68060).

#### Exact and approximate on the 68060

Exact, as far as the manual says: the translation of each access and its faults; the table searches with their bus
cycles and the U and M bits; the hits, misses, fills and pushes of both caches, and so which bus cycles an instruction
makes; the exception frames with the fault status long word; which instructions are left to software. Where the manual
leaves something open, this library makes a choice, and each one is in the [list of choices](#choices-of-the-68060).

Approximate or missing:

- The clocks ([Time of the 68060](#time-of-the-68060)): the times of the tables of UM60 section 10, with the misses,
  the bus beside the instructions, two instructions at once with ESS and the stalls of 10.2. They are an estimate: the
  manual has no example with a total to compare with.
- The two pipelines and the branch cache. Each instruction ends before the next one starts; only the time counts two
  of them as one dispatch. The branch cache only decides how long branches take ([time](#time-of-the-68060)): no
  instruction is fetched because of it, and BPE in the fault status long word is never set.
- The store buffer and the push buffer. The order of the writes on the bus is that of the program, with ESB too; the
  time counts them beside the instructions. What a program sees of the buffers, the access error after the
  instruction, is there.
- Which entry a new one replaces in a full set of an ATC or of a cache. The manual says only "pseudo round-robin" (UM60
  5-4), so a program can make other table searches and line fills than on the chip.

#### The MMU of the 68060

- The MMU registers are also in `m68k::Mmu060Registers`, with `getMmu060Registers()` and `setMmu060Registers()`, which
  also flushes both ATCs. `Mmu060State` saves them with BUSCR, PCR, the state of LOCK and both ATCs, and why an
  instruction fetch failed whose word is not used yet ([saving and restoring state](#saving-and-restoring-state)); with
  `loadState()` alone that frame has PF, or RE for a bus error. Reset clears TC and E of the four transparent
  translation registers (UM60 8-14).
- `Cpu::translate()` works on it too ([translating addresses](#translating-addresses-for-a-debugger)).
- Address translation (UM60 section 4) is that of the 68040, with its transparent translation registers, 64 entries for
  data and 64 for instructions, table searches on the Bus and PFLUSH, but:
  - An access that no transparent translation register matches has, with E of TC clear, the default attributes of TC
    (DCO, DWO, DCI). With DWO a write is an access error (WP).
  - A search that ends in a fault makes no entry, so a handler that supplies a page needs no PFLUSH. NAD and NAI: a miss
    searches the tables, and makes no entry either.
  - PLPAR and PLPAW, which give the physical address in An, in place of PTEST; there is no MMUSR. A fault is an access
    error, and An keeps its value.
  - The table searches go past the data cache, so the tables must not be in copyback pages (UM60 5-9, 8-26).
- Choices, also in the [list](#choices-of-the-68060):
  - TAS and CAS translate their operand once, as a write. The read of another instruction that writes its operand back
    (ADD Dn,<ea>, NOT, BSET ...) is translated as a read, and sets no M (UM60 4-13, 4-28: only a locked
    read-modify-write counts as a write). So on a page with W it reads the operand before the fault of the write.
  - All pages of an operand are translated before its first write, also those of a bit field in 5 bytes, and only
    once for the write.
  - A user's access to a page with S sets U of the page descriptor, and then faults (UM60 4-19 "for any access"); not a
    write if the page has W too (Table 4-1).
  - A protection fault makes no entry (UM60 4-22, 4-26; 8-26 says that the ATC "has been updated"). An entry that was
    there stays, so a handler that changes a descriptor has to use PFLUSH.
  - A write ends its search at the first table descriptor with W set, and leaves U of this one clear. Below W it changes
    no page descriptor. On a page with S and W a user's write reports SP, not WP.
  - The half-size mode (FOTC, FITC) uses 8 of the 16 sets. A change of these bits, or of the page size, flushes nothing.
  - PLPAR and PLPAW (in the data MMU, UM60 D-23) change nothing with DFC 0, 3, 4 or 7, and the frame of their access
    error has SIZE = byte.
  - The next words are fetched again after MOVEC to TC, a transparent translation register, URP or SRP, and after
    PFLUSH.
  - If memory gives another page descriptor at the locked read before U is set than at the read before it, the later
    one is used, and its S and W count.

#### The caches of the 68060 and the store buffer

- CACR has EDC (bit 31), NAD (30), ESB (29), DPI (28), FOC (27), EBC (23), EIC (15), NAI (14) and FIC (13); CABC and
  CUBC read 0; a MOVEC that writes 1 clears the branch cache, CUBC only its entries of user mode.
  `setControlRegisters()` does not clear it.
- Caches (UM60 section 5) as on the 68040, but 8 Kbytes each, with these differences:
  - One dirty bit for a line.
  - A write-through access, a read too, that hits a dirty line pushes it first; the line stays valid (UM60 5-10).
  - With NAD or NAI a miss makes no line. DPI: CPUSH leaves the lines of the data cache valid.
  - The lines of TAS and CAS are pushed before the lock. While L in the BUSCR is set, every operand goes past the data
    cache as those of TAS and CAS do: a line that it hits is pushed if dirty and invalidated, a miss makes no line
    (UM60 5-5).
- A device, or your program, that uses the memory directly calls `Cpu::cacheSnoopRead()` before it reads and
  `Cpu::cacheSnoopWrite()` before it writes, as on the 68040, or uses `Cpu::setCacheDisabled(true)` from the start.
  `Cpu::hasDirtyCacheLines()` says whether memory has old data anywhere. The snooping of the chip is less: it only
  invalidates, for reads too, and gives no guarantee for copyback pages (UM60 5-10).
- A `Cpu` that becomes a 68060 has empty caches, the branch cache too, and so has one after `loadState()`; a reset
  leaves the contents. `Cache060State` saves them, with the dirty lines, the branch cache and what the clocks of the
  next instruction need (about 21 Kbytes).
- The store buffer (ESB) and the push buffer decide what a bus error on a write does: see [access
  errors](#access-errors-of-the-68060). With ESB, writes to all pages but the cache-inhibited precise ones are buffered.
- Choices:
  - The replacement counters step as on the 68040.
  - Half a cache (FOC, FIC) uses the first 64 of the 128 sets. A change of these bits flushes nothing, so a
    program should use CPUSHA first: otherwise a line can be in the cache twice, and dirty data can be lost. CINV and
    CPUSH work on all lines, also on those that no access finds with this bit.
  - MOVE16 that hits a dirty line follows the general rules (UM60 5-10, 5-14): at its source on a write-through page the
    line is pushed and stays valid; at its destination it is pushed before the write, but on a copyback page only
    invalidated (UM60 5-9).
  - CPUSH lets no interrupt in (on the chip it may, UM60 5-7).

#### Bus lock of the 68060

BUSCR (UM60 7-4, 7-5) drives `Bus::busLock()`. `busLock(true)` comes before the bus cycles of the next operand access
after L is set, after the push of a line that the access hits and after its table search (choices, as for TAS and CAS:
UM60 C-7). `busLock(false)` comes after the bus cycles of the first operand write while LE is set, or when a MOVEC
clears L. The locked operands go past the data cache and the store buffer. Choices:

- After that write the accesses are not locked while L stays set; a MOVEC that writes L = 1 again starts a new
  sequence. LE without L does nothing.
- The lock ends after the whole operand, also when it is misaligned (the manual forbids it for the last write) and its
  bus cycles are in two lines or pages, with the data cache on or off. An FP operand of 8 or 12 bytes, each register of
  FMOVEM.X, the frame of FSAVE, the two bytes of UNPK to memory and a bit field in 5 bytes are one operand each; MOVEM
  and FMOVEM of FPCR, FPSR and FPIAR have one operand for each register, MOVE16 one for its line. (MOVEP, CAS2 and
  CHK2 are not on the 68060: vector 61.)
- The operands of the sequence call the Bus, also in a fast page and in a page that the fast path knows, as those of
  CAS. TAS, CAS and the update of U in a table search make no calls of their own inside the sequence.
- Every exception copies L to SL and LE to SLE, clears L and LE, and calls `busLock(false)` if the lock was asserted:
  before its frame, and for an interrupt before the acknowledge cycle. SLE is a copy, although Figure 7-5 gives it the
  opposite sense. A second exception, a bus error on the frame for example, copies again. Reset and a change of model
  end the lock too.
- `setControl060Registers()` writes BUSCR as MOVEC does: with L set, LOCK comes with the next operand access unless it
  is asserted already. `Mmu060State` has BUSCR and the state of LOCK; `loadMmu060State()` calls `busLock()` if that
  changes whether LOCK is asserted, as its last step. `setRegisters()` leaves BUSCR and the lock alone. `loadState()`,
  also of the same model, keeps BUSCR (it is not part of `CpuState`) but negates LOCK with `busLock(false)` if it is
  asserted: with L set, the next operand access asserts it again; a lock that the write with LE has ended stays ended.
  Load `Mmu060State` after it to have the saved state of LOCK again.
- `reset()`, `loadState()`, a change of model and the next `step()` or `run()` also end, with one `busLock(false)`, a lock
  that a Bus callback left behind when it left `step()` or `run()` for good inside TAS, CAS, CAS2 or a table search (on
  every model that has them, [Leaving a callback](#leaving-a-callback)).
- The reads of RTE's frame are operands: as the first access after L is set, they are locked. A table search whose
  update of U comes before the first locked access locks the bus for that update on its own.
- LK in the FSLW: for an access error while L is set (UM60 8-22), also after the write with LE, and also for a push and
  an instruction word fetched while L was set (see [access errors](#access-errors-of-the-68060)).

#### The FPU of the 68060

FMOVE, FMOVEM, FADD, FSUB, FMUL, FDIV, FSQRT, FABS, FNEG, FCMP, FTST, FINT, FINTRZ, their forms with single and double
rounding, FSGLMUL and FSGLDIV work in the hardware, and so do FBcc, FSAVE and FRESTORE. FSAVE and FRESTORE are
privileged and use frames of three long words. The rest is left to [software](#software-for-the-68060).

- `Cpu::reset()` and a change to the 68060 reset the FPU. `M68060Fpu::getRegisters()` and `setRegisters()` reach its
  registers; `Fpu060State`, with `saveState()` and `loadState()` of the `M68060Fpu`, saves them with a pending
  exception.
- PCR.DFP = 1 turns the FPU off: every FP instruction takes vector 11 with frame $4 (UM60 3-5, 8-9), and the FPU keeps
  its registers and a pending exception. FSAVE and FRESTORE do too, in both modes, before the privilege check. An
  operating system that switches tasks with the FPU off has to clear DFP before FSAVE, or handle FSAVE in its vector 11
  handler.
- FSAVE and FRESTORE with DFP = 1 in user mode take vector 11, not the privilege violation. This is a choice: UM60 3-5
  says "any attempt to execute a floating-point instruction" and 8-9 "an MC68881 instruction", and the MC68LC060 and
  MC68EC060, which have no FPU, take the same exception for them (1-3, A-1, B-1); against it, 8-10, D-13 and D-16 give
  FSAVE and FRESTORE in user mode the privilege violation without a condition.
- Enabled FP exceptions take vectors 48 to 54 with frame $0, or $3 for FMOVE to memory or a data register.
- The order of the checks, the frames and the choices are in [docs/fpu.md](docs/fpu.md#in-the-cpu-of-the-mc68060).

#### Software for the 68060

The chip leaves these instructions to software. They take the exception at once (after one that an earlier FP
instruction left pending) and do nothing else: the operand is not read or written, and An and FP0 to FP7 do not change.
FPIAR gets the address of an FP instruction of vector 11 or 55, and all of them but FScc, FDBcc and FTRAPcc clear the
exception byte of FPSR, as at the start of every FP operation. The program has to bring the handlers, Motorola's M68060
software package or its own. The core has no option to run the instructions itself.

| Instructions | Exception |
| --- | --- |
| MOVEP, CHK2, CMP2, CAS2; MULU.L and MULS.L with a 64-bit product; DIVU.L and DIVS.L with a 64-bit dividend; CAS.W and CAS.L at an address that is not a multiple of the size (UM60 8-8, C-5) | Vector 61, frame $0 with the address of the instruction |
| The transcendental functions, FGETEXP, FGETMAN, FMOD, FREM, FSCALE, FMOVECR, FScc, FDBcc, FTRAPcc, also with a packed operand | Vector 11, frame $2 with the address of the next instruction and that of the operand |
| FMOVEM.X with the list in Dn; FMOVEM.L of two or three control registers from an immediate; an immediate operand in extended or packed precision | Vector 60, frame $0 with the address of the instruction |
| The other FP instructions with a packed operand in memory, also as the destination of FMOVE | Vector 55, frame $2 with the address of the next instruction and that of the operand |

Denormalized and unnormalized FP operands are left to software too (vector 55), but the instruction has done a part of
its work by then ([docs/fpu.md](docs/fpu.md#in-the-cpu-of-the-mc68060)):

- FMOVE of such an FP register to memory (but in packed precision: the table above) or to a data register takes the
  exception at once, with frame $3: the address of the next instruction and that of the operand (0 for a data register).
  Nothing is written, but (An)+ and -(An) have changed An.
- FMOVE to an FP register, an arithmetic instruction, FCMP and FTST take no exception themselves, whether the operand is
  such a value or the FP register that they calculate with. They have read the operand, and (An)+ and -(An) have changed
  An; FP0 to FP7 do not change. The exception comes before the next FP instruction other than FSAVE and FRESTORE,
  with frame $0 and the address of that instruction.

An exception with vector 55, also that of a packed operand, stays pending in its handler until FSAVE, FRESTORE or a
reset; FRESTORE of the frame that FSAVE wrote makes it pending again. A handler that only returns gets it again: at the
next FP instruction, or at once after a frame $3.

- At vector 61, CAS undoes (An)+ and -(An), and a memory indirect mode has read its pointer. An addressing mode that
  the instruction does not have is still an illegal instruction.
- FScc, FDBcc and FTRAPcc do not evaluate the condition, so BSUN is left to their handler too (the chip does not have
  them, UM60 6-20).

#### Details of the 68060

- One supervisor stack pointer (UM60 11-1): `ControlRegisters::isp` is it, `msp` and `caar` have to be 0. The M bit of
  SR is kept and selects nothing; an interrupt clears it and writes no throwaway frame. There is no T0: SR bit 14 reads
  0, so nothing is traced as a change of flow.
- MOVEC (UM60 D-22, D-23): SFC, DFC, CACR ($002), TC ($003), ITT0, ITT1, DTT0, DTT1 ($004-$007), BUSCR ($008), USP,
  VBR, URP ($806), SRP ($807) and PCR ($808). Another code, MSP, ISP, MMUSR and CAAR too, is an illegal instruction,
  also in user mode (UM60 Table 8-3 has it before the privilege violation). Bits that a register does not have are
  ignored and read 0.
- The PCR reads $0430 in bits 31-16 and the revision in 15-8. EDEBUG is kept, without effect; ESS only changes the
  time ([Time of the 68060](#time-of-the-68060)). BUSCR and PCR are
  also in `m68k::Control060Registers` (`getControl060Registers()`, `setControl060Registers()`, which refuses another
  identification or revision), and saved in `Mmu060State`. Reset clears BUSCR and the PCR's bits.
- Line F: PFLUSH, PLPAR, PLPAW, CINV and CPUSH with a scope other than 00, and FSAVE and FRESTORE with the FPU on, are
  privilege violations in user mode. PTEST, and CINV and CPUSH with scope 00, are line F exceptions.
- LPSTOP #imm (UM60 D-19): a privilege violation in user mode and, before the broadcast cycle, with S clear in the
  immediate. Otherwise its one bus cycle, then as STOP. With a second word other than $01C0 it is a line F exception in
  both modes.
- PULSE ($4ACC, UM60 9-30) only drives the PSTx pins, which a Bus does not see: it does nothing, in both modes, and
  takes 1 clock in the pOEP only, without NOP's synchronization: section 10 has no row for it, and 9-30 gives only
  the one clock of its PSTx code (a choice). HALT ($4AC8) is privileged: a privilege violation in user mode. In
  supervisor mode the 68060 would stop until its debug port restarts it; there is no debug port here, so it is the
  illegal instruction exception, vector 4 (a choice). It synchronizes the pipeline first in both modes (10.2, 6.).
  On the other models both words stay illegal instructions.
- BKPT and MOVES are as on the 68040.
- Exceptions (UM60 section 8):
  - RTE takes formats $0, $2, $3 and $4. All others are format errors. An odd PC in the frame is an address error
    with the PC of the RTE.
  - No interrupt is taken before the first instruction of an exception handler has run (UM60 8-3, 8-14), after reset
    too, level 7 included (8-14 excepts level 7 from the mask that the first instruction may set, not from the wait).
    A level 7 request that goes away during that instruction is lost. `CpuState::interruptHeld` keeps this;
    `setRegisters()` does not change it.
  - An address error is as on the 68040: frame $2 with the PC of the instruction and the address with bit 0 cleared. A
    Bcc or DBcc that is not taken takes it too, and JSR and BSR push the return address first.
  - No trace exception follows an exception of group 2 or 3 that the traced instruction takes (UM60 8-11).

#### Access errors of the 68060

A bus error or a fault of the MMU writes frame $4 with the logical address and the fault status long word (FSLW, UM60
8-21 to 8-24). There are two kinds.

**The instruction starts again after RTE.** This is so for every read, for a fault of the MMU, and for a write that is
not buffered. The registers and the condition codes are those of before the instruction.

- The address is the operand's first byte, whichever of its bus cycles failed, and the first word of the instruction for
  an extension word (UM60 8-22). An instruction word that could not be fetched counts when it is used, with the PC of
  its own instruction (UM60 5-12, 8-5, 8-21).
- When a later bus cycle of a write fails, the bytes before it are written (in memory or in the cache). The instruction
  starts again and is not recoverable if it reads them: a read-modify-write, or a MOVE whose operands overlap, as on the
  chip (UM60 8-25, 8-28).
- Choices:
  - LK is set for the locked accesses of TAS and CAS, not for the translation of their operand or the push of its
    line, which come before the lock; for every access while L in the BUSCR is set (also a push, and an instruction
    word that was fetched then; from the write of L on, though UM60 7-5 begins the lock with the next operand); and for
    a bus error in the locked read-modify-write of a table search, which sets U in a page descriptor, not for the
    search's other accesses. TTR is set for each fault of an access that a transparent translation register matched.
  - RW is 11 for each instruction that reads an operand and writes it back, also for the fault of the write.
  - An instruction fetch has SIZE = long word. MOVE16 never sets MA. A bit field in 5 bytes is one long word operand at
    the address of its first byte.
  - A double precision operand has SIZE = double (8-23: "the original access size") and the address of its first byte.
    MA is set only if this address is not a multiple of 8, for the bytes from the next multiple of 8 on. The manual
    names no size for 12 bytes: each long word of an extended precision operand and of FMOVEM is an operand of its
    own (a packed decimal operand takes vector 55 before it is read).
  - An exception whose frame or vector fails comes again after RTE, but not a trace exception.
  - A copyback write whose line cannot be read has RE and RW = 01 (or 11), and the instruction starts again.

**The write is lost, and the error comes after the instruction** (UM60 8-21, 8-27, 8-28). The PC is that of the next
instruction, and WE is set.

- SBE: a write through the store buffer, that is with ESB, to a page that is not cache-inhibited precise. The
  instruction's other writes are done.
- PBE: a push of a dirty line, and the write of MOVE16 to a page that is not cache-inhibited precise (its data is in the
  push buffer, UM60 8-27), with or without ESB. The rest of the line is not written.
- Choices:
  - A copyback write that goes to memory, as with the data cache off, is buffered (8-27 counts copyback to the
    imprecise modes; 5-6 names only write-through and cache-inhibited imprecise).
  - The fault address is that of the operand, for a push the physical one of the line ("meaningless" in UM60 8-28).
    For a push SIZE is 11, TT and TM are 0. The line is then as after a push without an error.
  - Of several failed writes the first counts, with both SBE and PBE if there was one of each kind. A trace exception
    of the instruction does not come.
  - If another access of the same instruction has an access error, its target is odd, it takes a trap, or an FMOVE has
    a floating-point exception of its own, the frame describes the lost write, but has the PC of the instruction, which
    starts again. If the write works then, the other exception comes; if it fails again, so does this access error.
  - Exception frames, TAS, CAS, MOVES with function code 0, 3, 4 or 7, and operands while L in the BUSCR is set do not
    use the store buffer. A push that fails in exception processing ends it, and the exception comes again.

A bus error during an access error, an address error or a reset is a double fault, which halts the CPU. Of the handler's
code only the long word with its first word counts for that (UM60 Figure 8-1).

#### Time of the 68060

Each instruction takes the time of its row in the tables of 10.4 to 10.15 (UM60 section 10, #200), which assume that
every access hits in the ATCs and caches, and these. The clocks are an estimate: the manual has no example with a total
to compare with, and the chip's pipelines (four stages before the OEP) are not modelled.

- Bus cycles on the path of the instruction add the times of 10.3 with w = 2 + the wait states: a line of instructions
  w + x + y + z (each of x, y, z = 1 + the wait states), the first long word of a data line 2 + w (the rest goes on
  beside the instruction, and a later instruction with a memory operand waits for it, also if its operand hits another
  line: 10.3.4 says "a memory data operand reference", UM60 5-12 "all subsequent data cache requests": each operand
  waits for the rest of the fill when it is read or written, the stack of PEA, JSR or BSR too, and such an instruction
  does not go beside the one before while the line fills), a read that is not cached 2 + w, a write that is not
  buffered 3 + w (also one to a copyback page with the data cache off), a table search 8 + 3w (data) or 10 + 3w
  (instructions) and more for its writes and further reads. Buffered writes (ESB) and pushes use the bus beside the
  instructions; the store buffer holds four writes, so a write that finds the bus busy for more than three of its own
  size waits (an estimate); a later cycle on the path, and an instruction that synchronizes the pipeline (10.2, 6.:
  NOP, MOVEC, RTE, ..., also BKPT and HALT before their exception), first waits for them, but a hit does not wait for
  a push. These waits lie on one time line of the instruction (an estimate: the manual does not say when in its row an
  operand comes): its start, 1 clock of its row for each operand before the one under way, and what it has waited so
  far. An operand is an access of at most a long word, as the (r/w) of most rows count: FMOVE.D to or from memory has
  two, extended precision three (a packed decimal operand takes vector 55 before it is read), the bytes of PACK and
  UNPK one each, a bit field of 5 bytes one for each of its two parts; BFCHG, BFCLR and BFSET read their field twice
  by Table 10-16 ((2/1), (4/2)), so their writes come after two or four. So MOVEM.L of 16 registers to memory takes
  what 16 MOVE.L Dn,(An)+ take. An instruction that synchronizes (TAS and CAS too: 10.2, assumption 6) waits for the
  bus and the FPU before its first operand, an exception at its end; an FP instruction waits only for the FPU (10-8),
  not for the bus; the bus cycles of MOVE16, which its row holds, wait for the bus first.
- A misaligned operand in a cached page adds 1 clock for a read, 2 for a write (10.2, 5.). An operand of the FPU
  of 8 bytes is misaligned unless at a multiple of 8, one of 12 unless at a multiple of 4; each costs once, also
  each register of FMOVEM.X and the frame of FSAVE and FRESTORE (12 bytes). FMOVEM of two or three control
  registers moves long words, each aligned at a multiple of 4 and else misaligned as any long word.
- The FPU (Table 10-25 with its notes: 3 more for a byte, word or long operand, also in Dn and as a destination, 2
  for extended precision but in FMOVEM, 1 for a double immediate, 2 and the column (bd,An,Xi) for memory indirect).
  An FP instruction that Table 10-4 calls pOEP-but-allows-sOEP, but for a source in Dn, an immediate or extended
  precision in memory (note 1), holds the OEP for 1 clock and goes on beside the integer instructions for the rest
  of its time (10-8); another may go beside it in the sOEP. The next FP instruction and an instruction that
  synchronizes the pipeline (also an exception) wait for its end. Every other FP instruction holds the OEP for its
  whole time. An FP exception that an earlier instruction left takes the 19 of its row when the next FP instruction
  starts, after the wait; one of FMOVE to memory or Dn itself (frame $3) 19 and the time of the FMOVE less 1 (note 4
  of 10-26); BSUN 21.
- With ESS in the PCR, an instruction goes beside the one before it (0 clocks) when the dispatch tests 2 to 6 of
  10.1 allow it: classes of Tables 10-2 and 10-3, no PC-relative, (bd,An,Xi) or memory indirect mode, one memory
  operand between the two, no register that the first changes used for an address or (but for the two MOVE cases of
  10-9) as an operand. Test 1 always passes (10.2, 2.: the words are there).
- A register that the instruction (or pair) before changed and that this one uses for an address stalls it (10.2, 3.):
  2 clocks for a base or an index .L*1 or .L*4, 3 for an index .W, .L*2 or .L*8, 1 after MOVE.L <mem>,An, and none for
  a base or .L*1/.L*4 index after LEA, MOVE.L #imm,Rn, MOVEQ, CLR.L Dn or the An of (An)+ and -(An). The stall lies
  before the operands: inside what the instruction waits for the bus, the store buffer, a fill or the FPU because of
  the instructions before it, but not inside a wait for its own writes. The part of it that is not inside a wait moves
  the buffered writes and fills of the instruction too (an estimate). The registers
  used for an address are the base and index of an effective address, both An of -(Ay),-(Ax) and (Ay)+,(Ax)+ (ABCD,
  ADDX, CMPM, PACK, ...), the An of CINV, CPUSH, PFLUSH, PLPA and MOVE16, and A7 of the stack: PEA, JSR, BSR, RTS, RTR
  and RTE use it as -(A7) or (A7)+ (an address result), LINK and RTD use it too but add to it, so a later use of A7
  stalls as after any other result; UNLK uses only its An. A register counts as changed if the instruction names it as
  its result, by its opcode and extension word and whether or not its value changes: also MULx.L, DIVx.L, MOVEM,
  MOVEC, MOVES, the bit fields, DBcc, CAS (Dc), MOVE USP,An, UNLK, RTD, PLPA (An) and FMOVE of FPIAR; and A7 after
  MOVE to SR and ANDI, EORI and ORI to SR, whose new S may select the other stack pointer.
- Branches (Tables 10-17, 10-18): with EBC in the CACR off, or without an entry in the branch cache, the columns "not
  predicted"; otherwise as the entry predicts. The manual (UM60 5.11) gives 256 entries, four to a set, and a
  "five-state prediction model"; the rest is a choice: the five states are no entry and a count from 0 to 3, which
  steps up when the branch is taken and down when it is not, and from 2 on the branch is predicted as taken. Only a
  branch that is taken gets an entry, with 3. The set is that of the address bits 7-2, an entry belongs to one address
  in one mode (user or supervisor), and in a full set the one whose number is next is replaced; all sets count
  together. Bcc, BRA, BSR, DBcc, FBcc, and JMP and JSR to xxx.W, xxx.L or (d16,PC) use it. CABC, CUBC, CINV and CPUSH
  of the instruction cache, `loadState()` and a change to a 68060 with `setModel()` clear it, CUBC only the entries of
  user mode; with EBC off it keeps its entries.
- A branch of 0 clocks goes with what is before it, one instruction or two (UM60 10-8), but not with another branch: the
  second one takes 1 clock. So `run()` always goes on.
- An exception takes its time of Table 10-26 (it includes the instruction that took it); one without a row there takes
  that of the nearest: BKPT that of an illegal instruction, every interrupt that of Interrupt. Vector 61 takes the row
  Unimplemented Integer, LPSTOP its row in Table 10-24 (15), which holds its broadcast cycle.
- What an instruction leaves for the next (whether one may go beside it, the registers it changed, the time the bus
  is busy with buffered writes, the time the FPU is busy) is not in `CpuState`: `loadState()`, `setRegisters()`,
  `reset()`, a halt, a change of model and every exception clear it, so the clocks after them depend only on the
  state. `Cache060State` has it, so that a load can put it back ([saving and restoring
  state](#saving-and-restoring-state)). `setCycles()` moves the times the bus and the FPU are busy with the counter.
- Choices where the tables are open: "<= k" is k; tables without columns for the PC-relative modes take those of
  An; a memory indirect mode takes the column of (bd,An,Xi) and 2; a bit field in Dn takes the row "< 5 Bytes".
  Where 10.1 and 10.2 are open: only MOVE.L (not MOVEQ) is the "move long to register" of the first exception of
  test 6; the An of LEA is an address result, so a second instruction may use it as an operand; MOVE.B and MOVE.W
  to Dn do not need the old Dn; an index loaded by MOVE.L <mem>,An stalls 1 clock (3 for .W, .L*2, .L*8); the
  second instruction of a pair waits for a register that the dispatch before the pair changed, as far as its stall
  is longer than that of the first; only the dispatch just before counts for a stall (one instruction between
  removes the whole stall). Of the FPU: FMOVE of FPCR, FPSR or FPIAR takes its row without the 3 clocks of a long
  operand, and the column Dn for FPIAR and An; FMOVEM of two or three of them, FSAVE and FRESTORE take the column
  (An), the only one printed, in every mode; FNOP, which is FBF to the next word, takes the column of FBcc forward
  not taken (2); FBcc takes its row of Table 10-17 as Bcc; FMOVE to memory or Dn holds the OEP for its whole time,
  as its result goes to the integer side, but lets an instruction go beside it (Table 10-4).
- `reset()` takes the 45 clocks of Table 10-26, with its two reads and the first long word of instructions; 47 if
  the PC is 2 mod 4, as the first instruction is then in two long words.
- The time of an exception in Table 10-26 counts its vector read and frame writes (its "(r/w)"): these add only
  their wait states, whether the lines are in the cache or not, and the frame does not use the store buffer. An
  access error takes the 19 clocks on top of the bus cycles before it, the failed one included (a read that is not
  cached: 2 + w, so 23 without wait states), also in CAS, TAS and MOVE16, whose rows hold their bus cycles. A failed
  cycle of the vector or frame of an exception (an interrupt too) adds only its wait states, as those cycles do, and
  the access error takes its own row, not that of the interrupt. Exception processing that ends in a double fault (a
  halt) takes its row as if it did not, on top of the bus cycles before it, and waits for the FPU and the bus as
  well (a choice: the tables have no row for it). PLPA with an ATC miss takes the 28 of its row, which hold the
  table search: the search's cycles add only their wait states. CPUSH takes the maximum of its row ("<= 5394" for
  all lines), whatever it pushes. CINV and CPUSH, MOVE16, CAS and TAS hold the bus cycles of their
  operands in their rows (MOVE16: 18 when its source is not in the cache, else 11); their instruction fetches cost
  as for another instruction, but for the fetch again after CINV and CPUSH, in their maxima.

#### The MC68LC060 and MC68EC060

The MC68LC060 is the 68060 without the FPU, the MC68EC060 without the FPU and without paged translation (UM60 1-3,
appendices A and B). They need only the first object, `cpu.set68060(&unit, nullptr)`, and no library of the FPU; one
that is there is not used. `set68060()` and a change to the 68060 work as for the [68LC040 and
68040](#the-mc68lc040-and-mc68ec040). What is above about the 68060 holds for them too, except:

- Every FP instruction, FSAVE and FRESTORE included, takes the floating-point disabled exception, as on a 68060 with
  PCR.DFP = 1: vector 11, frame $4 with the address of the operand and that of the instruction (UM60 8-9). A command
  word or an addressing mode that does not exist is line F with frame $0, as on the 68060. The words are known without
  an FPU, so the 68060 with DFP = 1 does the same without asking its FPU (a test compares the three for every line F
  word). Unlike the 68LC040, FSAVE and FRESTORE in user mode take this exception, not the privilege violation (the
  same choice as for DFP above).
- The PCR reads $0431 in bits 31-16 (UM60 A-1, B-1). DFP can be written and read, and has no effect (a choice).
- MC68EC060 (UM60 B-1): there is no table search. The transparent translation registers and the default attributes of
  TC work as on the 68060; E and P of TC, URP and SRP can be written and read and have no effect. PFLUSH does nothing;
  PLPA leaves An as it is and gives an access error only if a TTR or TC.DWO protects the address from the write.

#### Speed of the 68060

Give the 68060 memory for decoded instructions if it is to be fast:

```cpp
static unsigned char blocks[16 << 20];        // 256 KB at least; 16 MB for large programs
unit.setBlockMemory(blocks, sizeof blocks);   // the M68060Unit; false: too small
```

While the instruction cache is on, `run()` then decodes the instructions in it once, with their time, and goes from one
to the next without looking them up again. It is still an interpreter in portable C++: it writes no code for the host.
What the program and the Bus see stays the same, to the clock, with two differences in Bus callbacks:

- `getRegisters()` and `pc()` may give some registers as they are before or after the instruction where it gives the other without
  this memory.
- After `busError()` the instruction is done again up to that access, which is not made a second time. So, in the same
  callback that calls `busError()`, do not take a line that this instruction uses out of a cache (`cacheSnoopWrite()`;
  its own words too), unmap a fast page that it has read or change that memory: without the memory for decoded
  instructions it has read the old data by then, with it the new.

`step()` does not use it, nor does `run()` with a trace bit set.

- When the memory is full, all of it is given up and the program is decoded again, which takes a moment. A program that
  goes through much code, as a game does, runs more evenly with 16 MB than with 8; for a small one 1 MB is enough.
- The memory is the unit's until `setBlockMemory()` is called again; `nullptr` gives it back. It holds nothing that has
  to be saved: `saveState()` and `loadState()` work as without it.
- Most instructions of a program go this way with their operands in the data cache, in a [fast page](#fast-pages), or
  written to the Bus; so do MOVE, the arithmetic to a register, TST, CMPI and BTST that read from the Bus. Instructions
  that read an operand from the Bus and write it back, an access that faults and the rarer instructions (the FPU, bit
  fields in memory, memory indirect modes) are executed as without the memory, one at a time.
- So what makes it fast is what makes a real 68060 fast: both caches, the store buffer, the branch cache and superscalar
  dispatch on, and the program's memory cachable. RAM and ROM should be fast pages, as the lines of the caches are
  filled from them.
- The compiler should turn a call at the end of a function into a jump. Clang is told to on x86-64 and 64-bit ARM. GCC
  does so in most functions with `-O2` and `-O3`, not with `-O0`, `-O1` or `-Og`: there the results are the same, but it is
  slower.
- Stack: where the calls do not become jumps they add up, also in a few functions with GCC `-O2` and `-O3`, so `run()`
  looks at the stack and begins again when it has used much of it. It takes at most about 64 KB more than without the
  memory in 64-bit builds and 8 KB more in 32-bit ones, also without optimization, whatever the program does and however
  long it runs. Keep that free on the stack of a thread. Optimized builds with Clang on x86-64 and 64-bit ARM take about
  1 KB more. (Options that make every frame larger add to it, and the stack has to grow to lower addresses, as for the
  [68030](#speed-of-the-68030).)
- Code size: it adds about 1 MB on an ARM Cortex-M3. A program that does not call `setBlockMemory()` is linked without it
  if the linker removes unused sections ([Memory](docs/platforms.md#memory)).

#### Choices of the 68060

Where the manual says nothing or contradicts itself. The choices of the [68040](#mc68040) and the [68020](#mc68020) hold
too, for what the 68060 has in common with them. The sections above and the comments at the top of
`src/m68060_mmu.inc`, `src/m68060_fault.inc` and `src/m68040_cache.inc` give the details; those of the FPU are in
[docs/fpu.md](docs/fpu.md#the-fpu-of-the-mc68060).

| Area | Choice | The manual |
| --- | --- | --- |
| SR | Bit 14 does not exist and reads 0 | UM60 Figure 3-4 does not show it |
| MOVEC | Bits that a register does not have are ignored and read 0 | not given |
| MOVEC, PFLUSH | The next words are fetched again after a change of the translation | not given |
| Line F | PTEST is a line F exception | UM60 8-9; 11-4 calls it an illegal instruction |
| Line F | CINV and CPUSH with scope 00 are line F in both modes | UM60 8-9 for unknown words; D-12 and PRM 6-4 say "illegal instruction trap" |
| LPSTOP | A privilege violation with S clear in the immediate, before the broadcast cycle | not given |
| LPSTOP | A second word other than $01C0 is a line F exception in both modes | not given; by the priorities of Table 8-3 |
| Function codes | PC-relative operands are data accesses | UM60 4-2, 8-3; but the instruction MMU serves the prefetches |
| Interrupt | A level 7 request that goes away during the first instruction of a handler is lost | UM60 8-13 asks for the level to stay until the acknowledge |
| Interrupt | Level 7 waits for the first instruction of a handler too | UM60 8-3; 8-14 excepts level 7 from the mask only |
| Odd address | A Bcc or DBcc that is not taken takes the address error too; JSR and BSR push first | UM60 8-7 names the branch, jump and subroutine call |
| Translation | Only TAS and CAS translate their read as a write | UM60 4-13, 4-28: a locked read-modify-write |
| Translation | All pages of an operand are translated before its first write, also of a bit field in 5 bytes | not given |
| Table search | A user access to a page with S sets U, but not a write if the page has W too | UM60 4-19: "for any access"; Table 4-1 |
| Table search | A write ends at the first table descriptor with W and leaves its U clear | UM60 4-22 |
| Table search | Another page descriptor at the locked read than at the read before: the later one counts | not given |
| ATC | No entry after a protection fault; an entry that was there stays | UM60 4-22, 4-26; 8-26 says "has been updated" |
| ATC | The replacement counter starts with 0, and each translation through that ATC counts, that of PLPA too | UM60 4-27; no start value |
| ATC, caches | Half size drops the highest bit of the index; a change of the bit flushes nothing | not given |
| PLPA | Always in the data MMU; with DFC 0, 3, 4 or 7 nothing changes; its access error has SIZE = byte | UM60 D-23; not given |
| FSLW | SP and not WP if a page has both | not given |
| FSLW | Of a table search, only a bus error in its locked read-modify-write sets LK | UM60 Figure 4-9; 8-22 names "table searches" |
| FSLW | While L in the BUSCR is set, LK from the write of L on | UM60 7-5: the lock begins with the next operand |
| FSLW | RW is 11 for the read and the write of an instruction that does both | UM60 8-23 |
| FSLW | SIZE = long word for an instruction fetch and for a bit field in 5 bytes; MOVE16 never sets MA | not given |
| FSLW | SIZE = double for a double precision operand, MA only past a multiple of 8; each long word of 12 bytes is an operand | UM60 8-23: "the original access size"; none for 12 bytes |
| FSLW | A copyback write whose line cannot be read has RE and RW = 01 (or 11) | not given |
| Access error | An exception whose frame or vector fails comes again after RTE; a trace exception does not | not given |
| Caches | The replacement counters step as on the 68040 | UM60 5-4: "pseudo round-robin" |
| Caches | CINV and CPUSH work on all lines, also with half a cache | not given |
| MOVE16 | A dirty line at the source is pushed on a write-through page; one at the destination on every page but a copyback one | UM60 5-9 names only the read and the invalidation; 5-10 and 5-14 have the general rules |
| CPUSH | No interrupt comes before it is done | UM60 5-7: it may |
| Snooping | `cacheSnoopRead()` and `cacheSnoopWrite()` work as on the 68040, with whole lines, also for copyback pages | UM60 5-10: a snoop only invalidates |
| Bus lock | `busLock(true)` after the push of a hit line and after the table search of the first locked access | UM60 C-7, as for TAS and CAS |
| Bus lock | After the write with LE, later accesses are not locked while L stays set; LE without L does nothing | UM60 7-5 |
| Bus lock | A misaligned or split operand, an FP operand of 8 or 12 bytes, a bit field in 5 bytes are one operand; MOVEM has one for each register | not given |
| Bus lock | SLE is a copy of LE | UM60 Figure 7-5 gives it the opposite sense |
| Bus lock | `loadState()` negates LOCK; `loadMmu060State()` restores it | not given |
| Store buffer | A copyback write that goes to memory is buffered | UM60 8-27; 5-6 names two other modes |
| Store buffer | Exception frames, TAS, CAS, MOVES to other address spaces and locked operands are not buffered | not given |
| Store buffer | Of several failed writes the first counts | not given |
| Store buffer | After a failed write, another exception of the instruction comes when the instruction runs again | UM60 8-28: it is discarded, and the PC has no relationship to the write |
| Push | The address of a failed push is the physical one of the line; SIZE = 11, TT and TM = 0 | UM60 8-28: "meaningless" |
| Push | The line is as after a push without an error | not given |
| FPU | With PCR.DFP = 1, FSAVE and FRESTORE in user mode take vector 11, not the privilege violation; the same on the 68LC060 and 68EC060 | UM60 3-5, 8-9, A-1, B-1; 8-10, D-13 and D-16 read otherwise |
| FPU | FScc, FDBcc and FTRAPcc do not evaluate the condition, so they take no BSUN | UM60 6-20: the chip does not have them |
| 68LC060, 68EC060 | PCR.DFP can be written and read, and has no effect | not given |
| FPU | See [docs/fpu.md](docs/fpu.md#the-fpu-of-the-mc68060) | UM60 section 6 |
| Time | See [Time of the 68060](#time-of-the-68060): rows without a value, the modes without a column, the dispatch tests and stalls where 10.1 and 10.2 are open, PULSE, the FPU's control registers, a double fault | UM60 section 10 |

### Running: reset(), step() and run()

- `Cpu cpu(&bus)` does not reset the CPU and makes no bus access. It starts with SR = $2700, all other registers
  zero, and the cycle counter at 0.
- `reset()` does the reset exception: it reads the initial SSP from address 0 and the PC from address 4, then fetches
  the first two words of the program. A successful reset takes 40 cycles (without wait states; on the 68040 22, on the 68020 28 with a 32-bit port and
  an initial PC at a multiple of 4: 16 internal, two long word reads and one long word fetch) and adds them to the cycle counter (it does not set the
  counter to 0). It sets S, clears T and sets the interrupt mask to 7. D0-D7, A0-A6,
  USP and the condition codes keep their values. It does not call `resetDevices()`. A bus error or an odd initial PC
  during the reset halts the CPU.
- `step()` executes one instruction, or takes one exception, and returns the cycles used (see [instruction
  boundaries](#a-host-loop)). With T set it also takes
  the trace exception that follows the instruction (there is none after an illegal instruction, line A / line F, a
  privilege violation, or a bus or address error). The return value is an `int`, so it is correct while one step
  takes less than 2^31 cycles.
- `run(n)` executes instructions until at least `n` cycles have passed, and returns the cycles used. It stops at the
  first instruction boundary where at least `n` cycles have passed, so it usually runs a little longer than `n`. `n` is
  an `int64_t`: `run(n)` with `n <= 0` returns 0 and does nothing. When you compute `n` from the unsigned `cycles()`,
  keep it below `INT64_MAX`, or it becomes negative. A bus error or address error does not stop `run()`; the CPU takes
  the exception and goes on.
- `endRun()`, called from a Bus callback during `run()`, ends `run()` after the current instruction and its exception
  processing (a trace exception or a bus error that follows included). `run()` then returns the cycles used so far,
  which may be fewer than asked, and the next `run()` goes on from there. Use it when a device changes what the host
  loop must do next, for example when the program sets a timer (see [examples/board.cpp](examples/board.cpp)).
  Outside `run()` it does nothing. Like the other calls, it must come from the thread that runs the CPU.
- `cycles()` is a 64-bit counter. `setCycles(c)` replaces it, for example to move to another time base. `run()`
  works across a wrap of the counter, as long as one instruction with its exception processing and all wait states
  takes less than 2^62 cycles.
- `halted()` is true after a double fault (a bus or address error during the processing of another one, or during
  the reset). A halted CPU executes nothing; each `step()` takes 4 cycles. `reset()` and `setRegisters()` end the
  halted state; `loadState()` sets it as saved.
- `stopped()` is true while the CPU waits in STOP. STOP fetches nothing. While no interrupt wakes the CPU, each
  `step()` takes 4 cycles, and `run()` goes on in steps of 4 cycles, all at once. `waitingInStop()` is true while
  stopped and the current interrupt level would not wake the CPU. The host can then skip ahead to its next device
  event with `setCycles()` (see [A host loop](#a-host-loop)).
- The RESET instruction calls `resetDevices()` at its start and takes 132 cycles on the 68000, 521 on the 68040.
- Cycle counts in this README are without wait states. Instruction cycle counts in the
  [tables](#differences-from-the-manual) are without the effective address time, as in the manual, unless a row says
  otherwise.

### Interrupts

- Call `cpu.setIPL(level)` (0-7) whenever the interrupt request lines change. The CPU looks at it between
  instructions. A level above the interrupt mask is taken. Level 7 is also taken when the mask is 7, once
  on each change to 7 (an edge, like an NMI). As the level is sampled between instructions, a change 7 -> 0 within
  one instruction is lost.
- When the CPU takes an interrupt, it calls `interruptAck(level)`. Return a vector number (0-255), `-1` for an
  autovector (vector 24 + level) or `-2` for a spurious interrupt (vector 24). A bus error during `interruptAck()`
  also gives a spurious interrupt. A device that drops its request on the acknowledge calls `setIPL()` from
  `interruptAck()`; this does not change the interrupt being taken.
- A vectored interrupt takes 44 cycles and an autovectored one 48 (see [Differences from the
  manual](#differences-from-the-manual)). On the 68020 an interrupt takes the time of its row in UM 8-39
  ([Time](#time-of-the-68020)).
- The level you set is part of the saved state: after `loadState()`, you do not need to call `setIPL()` again.

### A host loop

From [examples/board.cpp](examples/board.cpp), which CI builds and runs: a board with a timer that the program
starts. The Bus keeps a pointer to its `Cpu`, set after the `Cpu` is constructed (`board.cpu = &cpu`), to call
`cycles()`, `endRun()`, `setIPL()` and `busError()`. The host runs the CPU up to the next device event. A write that
changes the next event calls `endRun()`:

```cpp
// in Board::write16()
if (addr == IO_TIMER_PERIOD) {
    timerPeriod = value;
    // cpu->cycles() includes this bus access, so the period counts from the end of the write
    nextEvent = cpu->cycles() + value;
    cpu->endRun(); // the host loop computes the next run() from the new event
    return;
}

// in Board::write16(): the handler acknowledges the timer
if (addr == IO_TIMER_ACK) {
    irq = false;
    cpu->setIPL(0);
    return;
}

// in Board
// Called by the host loop after the CPU has run: request the interrupt if the timer has expired.
void updateTimer() {
    if (timerPeriod == 0) return;
    while (cpu->cycles() >= nextEvent) {
        irq = true;
        nextEvent += timerPeriod;
    }
    cpu->setIPL(irq ? TIMER_LEVEL : 0);
}
```

```cpp
m68k::Cpu cpu(&board);
board.cpu = &cpu;
cpu.reset();

const uint64_t limit = 1000000; // give up after this many cycles
while (!board.exited && !cpu.halted() && cpu.cycles() < limit) {
    bool timerPending = board.timerPeriod != 0 && board.nextEvent > cpu.cycles();
    if (cpu.waitingInStop() && timerPending) {
        // Nothing can happen before the next event: skip the idle cycles
        cpu.setCycles(board.nextEvent);
    } else {
        // Run up to the next device event (or to the limit). run() finishes the instruction in progress, so it
        // may run a little longer; the interrupt is then taken after that instruction, as on real hardware. A
        // device that the CPU changes during run() calls endRun(), and run() returns after that instruction.
        uint64_t end = timerPending && board.nextEvent < limit ? board.nextEvent : limit;
        cpu.run((int64_t)(end - cpu.cycles()));
    }
    board.updateTimer();
}
```

An instruction boundary is where `step()` returns, and the only place where `run()` stops:

- after an instruction, together with the exception it causes (such as a bus error, TRAP or divide by zero) and the
  trace exception that follows, if any;
- after the processing of an interrupt. Taking an interrupt is a step of its own: the handler's first instruction is
  the next step, and `run()` can stop in between;
- after one 4-cycle wait, while the CPU is stopped or halted. An interrupt that ends STOP costs only its own
  processing;
- on the 68020, also while a coprocessor instruction waits for a busy coprocessor: after each read of its response
  register, or for cpSAVE and cpRESTORE of their save or restore register ([Details](#details-of-the-68020)).

Unless the CPU is halted, it samples the interrupt level at each boundary. So the loop above requests the timer
interrupt at the first boundary at or after `nextEvent`, whether it uses `run()` or `step()`. Skipping ahead with
`setCycles()` while the CPU waits in STOP changes the cycle count compared with waiting in 4-cycle steps, unless the
event falls on such a step.

### Bus errors

Call `cpu.busError(addr, write, fc)` from a Bus callback, with the address, the direction and the function code of
that access. The CPU aborts the instruction and takes the bus error exception (vector 2). A bus error during the
processing of another bus or address error halts the CPU (double fault). Give the address of the access as the Bus got
it: on the 68010 and 68020 it goes into the frame, and RTE runs the cycle again at the frame's address.

`busError()` does not return (it is `[[noreturn]]`, so a read callback can end with it). It leaves the callback with
`longjmp` to `step()`, `run()` or `reset()` (from
`interruptAck()`, back into the interrupt processing, which then takes a spurious interrupt; from a write of
`cacheSnoopRead()` or `cacheSnoopWrite()`, back into that function, which then returns false). So:

- Call it only inside a bus access that the CPU made, never from outside (for example from a debugger that reads
  memory).
- Do not hold locks or objects with destructors in the callback when you call it. In C++, a `longjmp` that skips a
  non-trivial destructor is undefined behaviour. In CI the destructors ran with some compilers and options and not with
  others ([Compilers](docs/platforms.md#compilers)).
- A bus error costs roughly 1 µs on Windows (the C runtime's `longjmp` unwinds the stack) and tens of ns on Linux and
  macOS. Address errors use the same `longjmp`; their cost was not measured.

### Callbacks

From a Bus callback you may call `addCycles()`, `cycles()`, `setIPL()` (it takes effect between instructions),
`endRun()`, `cacheSnoopRead()`, `cacheSnoopWrite()`, `setFastPage()` / `setFastPage32()` / `clearFastPages()`, and the
functions that only read, such as `halted()`, `pc()` or `getRegisters()`. Call `busError()` only from the memory
callbacks (`read8`, `read16`, `write8`, `write16`, `tasRead`, `tasWrite`, on the 68010 and later `cpuSpaceRead`,
`cpuSpaceWrite`, and on the 68020 and later `read32`, `write32`) and from `interruptAck()`, not from `portWidth()` or
`resetDevices()`. Do not call `step()`, `run()`, `reset()`, `saveState()`, `loadState()`, `setRegisters()` or
`setModel()`: the instruction goes on after the callback. Nor call `setCacheDisabled()`,
`setControlRegisters()`, `setMmuRegisters()`, `setBusClass()`, `setPageClass()` or `setBlockMemory()`: a change in the
middle of an operand, a line fill or a burst would take one part of it from the cache and the other from memory, or
translate or end its cycles in two ways. Do not snoop a line in a `read32()` or `write32()` of its own line fill or
push: it is in no cache then, so the function does nothing for it, and the rest of the push writes old data over that of
the device.

### Leaving a callback

A Bus callback can also leave the call that it is in (`step()`, `run()`, `reset()` or a snoop function) for good, with a
`longjmp` of your own to a place outside of it, for example to stop a machine. Then:

- The instruction ends where it was. Nothing is undone: some of its registers, flags, bus accesses and clocks are done and
  others are not, and the same is true of exception processing. What the emulated program does after that is not defined.
- The host is safe. You can call `step()`, `run()` or `reset()` again. Each begins with no access, exception processing or
  table search in progress, so a bus error or an interrupt in it is handled as usual, and it calls `busLock(false)` first
  if the bus was still locked. Only a lock that the program holds with BUSCR (68060) goes on, except in `reset()`.
- To go on from a defined state, call `reset()`, or load one that was saved before the call that was left: `loadState()`,
  with the functions for the caches, the MMU and the FPU if the model has them. `setRegisters()` sets the registers only.
- `endRun()` between leaving `run()` and the next `run()` is not ignored: `step()` then executes nothing until
  that `run()`, one with `cycles` > 0. `reset()` ends that state too.

A C++ exception does the same if it can pass the functions of the library. The library is built without exceptions, so
that depends on the compiler: it works where there are unwind tables for such code too, by default on Windows (64 bits) and
on Linux on x86-64 and AArch64. Elsewhere, on macOS for example, `std::terminate()` ends the program, unless you build the
library with `-funwind-tables`. Without a hosted C++ library use `longjmp`.

A `longjmp` that skips a non-trivial destructor is undefined behaviour in C++, as [above](#bus-errors).

### Registers and STOP

- `getRegisters()` / `setRegisters()` read and write `m68k::Registers`: D0-D7, A0-A6, USP, SSP, SR, PC and the two
  prefetch words (IRD, the word at PC, and IRC, the word at PC + 2). The CPU executes the instruction in IRD next, so
  if you change the PC, also load the two words at the new PC.
- `setRegisters()` also ends the halted and stopped states.
- `pc()` gives the PC alone, without copying the other registers (for breakpoints or traces, for example). It is
  always the same value as `Registers::pc` after `getRegisters()`. Inside a Bus callback that value moves as the
  instruction reads its extension words and prefetches: it is not the address of the instruction being executed.
- `getControlRegisters()` / `setControlRegisters()` read and write `m68k::ControlRegisters`: VBR, SFC and DFC, the
  registers that the 68010 and later models add. They are not in `Registers`. On the 68000, `getControlRegisters()`
  gives 0 for all three and `setControlRegisters()` returns false. `setControlRegisters()` also returns false for SFC
  or DFC above 7; when it returns false, nothing changes.
- While stopped, `getRegisters()` gives the address of the STOP instruction as PC, and the STOP and its immediate
  as the prefetch words; after the 68060's LPSTOP, its address and its first two words, $F800 and $01C0.
- Passing those registers back to `setRegisters()` leaves the stopped state, so the CPU executes the STOP again:
  - an interrupt taken before that returns to the STOP;
  - in user mode the STOP is a privilege violation;
  - with T set by the STOP, the trace exception follows it.
- Use `saveState()` / `loadState()` to keep the stopped state.
- An interrupt or trace exception that ends the stopped state stacks the address of the instruction after the
  STOP.

### Fast pages

`cpu.setFastPage(supervisor, page, read, write)` maps a 64 KB page (address bits 23-16, `page` 0-255) to host
memory, which holds the bytes in 68000 order (big-endian). `read` and `write` point to the byte at the page's first
address (`page << 16`). The CPU then reads or writes that page directly, without
calling the Bus. Use it only for memory without side effects and without bus errors: plain RAM and ROM.

- `read` and `write` are separate. `nullptr` means "call the Bus" (the default). For ROM, give `read` and leave
  `write` as `nullptr`, so that writes still reach the Bus.
- User (FC 1, 2) and supervisor (FC 5, 6) accesses have separate tables. Map both if both see the same memory.
- All memory accesses except TAS, MOVES (68010 and later), CAS and CAS2 (68020 and later) use the tables, including
  instruction fetches and the vector reads of the reset and of exceptions.
- An access through a fast page counts 4 cycles on the 68000 and 68010. On the 68020 and 68030 it counts like bus
  cycles of the page's bus class, with the class's port width (32 bits if the class gives none) and wait states. It
  cannot have a bus error.
- TAS does not use the table: it always calls `tasRead()` / `tasWrite()` (by default `read8()` / `write8()`). If
  programs use TAS on memory that is mapped as a fast page, the Bus must also handle that memory. The same holds for
  the operand of MOVES on the 68010 and later, whatever its function code (this library's choice: SFC and DFC can name any
  address space, and the tables cover only the user and supervisor data and program spaces).
- The tables can be changed at any time, also from a Bus callback. `clearFastPages()` clears both tables.
- The tables are not part of the saved state.
- The CPU keeps the pointers. The host memory must stay at the same address while it is mapped: for example, do not
  assign to or resize a `std::vector` that holds it.

### Saving and restoring state

`cpu.saveState(m68k::CpuState&)` and `cpu.loadState(const m68k::CpuState&)` copy the whole CPU state: the registers
and the internal state needed to continue exactly (pending level 7 interrupt, STOP, halted, cycle counter and so on).

- Call them outside `step()`, `run()` and `reset()`.
- The fast page tables and the Bus pointer are not part of the state. A 68040 state loads only into a `Cpu` that has its
  two objects, one of a 68LC040 or 68EC040 only into one that has the `M68040Unit` ([MC68040](#mc68040)); the same
  for the 68060, 68LC060 and 68EC060 ([MC68060](#mc68060)).
- **The MMU and the caches are not in `CpuState`.** They have structs of their own, each with its own `VERSION`:

  | Model | Struct | Functions | Contents |
  |---|---|---|---|
  | 68020, 68EC020 | `CacheState` | `saveCacheState()`, `loadCacheState()` | the instruction cache |
  | 68030, 68EC030 | `MmuState` | `saveMmuState()`, `loadMmuState()` | the MMU registers and the ATC (68EC030: AC0, AC1, ACUSR) |
  | 68030, 68EC030 | `Cache030State` | `saveCache030State()`, `loadCache030State()` | both caches |
  | 68040, 68LC040, 68EC040 | `Mmu040State` (`yac68k/m68040.h`) | `saveMmu040State()`, `loadMmu040State()` | the MMU registers and both ATCs (68EC040: the access control registers, and no entry) |
  | 68040, 68LC040, 68EC040 | `Cache040State` (`yac68k/m68040.h`) | `saveCache040State()`, `loadCache040State()` | both caches, with the dirty lines, and how long the bus and the FPU are still busy; about 10 Kbytes |
  | 68040 | `Fpu040State` (`yac68k/m68040_fpu.h`) | `saveState()`, `loadState()` of the `M68040Fpu` | the registers, a pending exception and the frame for FSAVE |
  | 68060, 68LC060, 68EC060 | `Mmu060State` (`yac68k/m68060.h`) | `saveMmu060State()`, `loadMmu060State()` | the MMU registers, BUSCR and PCR, the state of LOCK, both ATCs (68EC060: no entry), and why an instruction fetch that waits has failed |
  | 68060, 68LC060, 68EC060 | `Cache060State` (`yac68k/m68060.h`) | `saveCache060State()`, `loadCache060State()` | both caches, with the dirty lines, the branch cache, and what one instruction leaves for the clocks of the next; about 21 Kbytes. `VERSION` 2; one of version 1 (yac68k 1.2) loads too, with an empty branch cache |
  | 68060 | `Fpu060State` (`yac68k/m68060_fpu.h`) | `saveState()`, `loadState()` of the `M68060Fpu` | the registers and a pending exception with its operand |

  With them, a 68030, 68040 or 68060 continues exactly as without the interruption: the same bus cycles, table searches
  and clocks. Call `loadState()` first, because it selects the model and empties the caches, then the others in any
  order, and nothing after them that flushes (`setMmuRegisters()`, `setMmu040Registers()`, `setMmu060Registers()`). If
  you leave them out, a `Cpu` that had another model before has its MMU off and its FPU as after a reset; one that had
  the same model keeps its MMU registers, ATC and FPU, which may not fit the memory that you restore. Each function of
  `Cpu` returns false and changes nothing on another model than its own. A load function does so for another `VERSION`,
  for a state of another model, and for contents that no program can reach (the header lists them; of the 68060's timing in `Cache060State` only values
  out of range or that contradict each other). Each checks only its
  own struct, but `loadMmu060State()` also compares the reason of a failed fetch with `CpuState::failedFetch`, and the
  revision in PCR with that of the `M68060Unit`. Of the 68030's replacement history only a full ATC without any history
  bit is refused; other combinations that this library never reaches are accepted and only change which entry is
  replaced next. If one of a group fails, load the state from before again, or use a new `Cpu`.
- **Data in dirty lines of the 68040 and 68060 is not in memory.** It is lost if you save the CPU and the memory while
  `hasDirtyCacheLines()` is true. Save `Cache040State` or `Cache060State` too, or call
  `cacheSnoopRead(0, 0xffffffff)` before you save them, which writes it to memory unless there is a bus error.
  `loadState()` of a 68030, 68040 or 68060 state empties both caches (a choice), so that the CPU reads the memory that you
  restore and nothing from after the state was saved; it does not write dirty lines to memory. Without the state of the
  caches, a program that goes on after `saveState()` and `loadState()` into the same `Cpu` therefore reads its lines
  again, with more Bus calls and clocks. The 68020's instruction cache keeps its entries, as in 1.1.0.
- `saveState()` sets `version` to `m68k::CpuState::VERSION` (6) and `model` to the current model. `loadState()` accepts
  versions 4 (1.0.0, a 68000 or 68010 state), 5 (1.1.0, also a 68020 or 68EC020 state) and 6; the fields that a later
  version adds are taken as 0. It returns false and changes nothing if the version is another one, the build does not
  have the model, or a value is out of range (flags other than 0 or 1, `imask`, `ipl` or `lastIpl` outside 0-7, `sfc`
  or `dfc` above 7, CACR bits that the model does not keep, a holding register address with bit 1 set, or a register
  that the model does not have other than 0). Otherwise it also switches to the model.
  The comment on `CpuState` in `yac68k/m68k.h` says how to convert a state of an older version.
  It always clears `inIack` and `inGroup0`, which are only true inside `step()`, `run()` and `reset()`.
- How you write the struct to a file is up to you. Writing it as raw memory depends on the compiler. The unused
  bytes of a struct, between its fields and after the last one, have no defined value: C++ does not promise that they keep
  the one that they had. So compare two states field by field, and write each field to the file if nothing else from your
  memory may get into it. With the compilers in CI the save functions of `Cpu` and of the FPUs leave these bytes as they
  were (`saved_state_bytes_test`): with them it is enough to clear the structs (`memset()`) before each save, to compare
  them by bytes or to write them as raw memory.
- A `Cpu` cannot be copied or moved. To snapshot a CPU, or to start a second one from the same point, save the state
  and load it into the same or another `Cpu`. A newly constructed `Cpu` can take the state without `reset()`. Map its
  fast pages before or after `loadState()`, and restore your memory and devices with it. From
  [examples/fastpages_savestate.cpp](examples/fastpages_savestate.cpp):

```cpp
m68k::CpuState saved;
cpu3.saveState(saved);
memcpy(savedRam, board.ram, sizeof savedRam);
printf("saved at:    %llu cycles\n", (unsigned long long)saved.cycles);

Outcome first = finish(cpu3, board);

memcpy(board2.ram, savedRam, sizeof board2.ram);
m68k::Cpu cpu4(&board2); // the Bus is given to the constructor
mapFastPages(cpu4, board2); // fast pages are not in CpuState
if (!cpu4.loadState(saved)) {
    printf("loadState failed\n");
    return 1;
}
```

### Translating addresses for a debugger

`cpu.translate(logical, fc, write, result)` says where an access would go now, without making it: for breakpoints at
logical addresses, memory views and disassembly in a system with an MMU.

```cpp
m68k::Translation t;
if (cpu.translate(address, m68k::FC_USER_DATA, false, t)) show(memory + t.physical);
```

- `t.fault` is why the access would fail: a write to a protected address, a user access to a supervisor address, an
  invalid descriptor, a limit, an ATC entry of an earlier search that failed (the processor uses it even if the tables
  are right now), or a descriptor that could not be read. The function returns whether it is `None`.
- `t.physical`; for the first two faults it is there as well. `t.writeProtected`, `t.supervisorOnly` (not known from the
  68030's ATC, then false) and `t.cacheMode` describe the address, whatever the access is. `t.source` tells whether the
  answer comes from a transparent translation register, the ATC or a search of the tables.
- Nothing changes: not the ATC and its history, not the U and M bits in the tables, not the clocks. There are no bus
  cycles. Descriptors are read from the fast pages for supervisor reads, and elsewhere with `Bus::peek32()`: override it
  to return memory without any side effect. Its default returns false, and the result is then `Unreadable`.
- You can call it at any time, also while the CPU is stopped or halted and in a callback of the `Bus`. In a callback it
  sees the ATC, the caches and the memory as they are in the middle of the instruction, also a descriptor that is only
  partly written.
- On a model without an MMU the physical address is the logical one, with the bits that the model has on its bus.
- 68040 and 68060 (and their LC and EC models): function codes 2 and 6 are instruction fetches, with their own ATC and
  transparent translation registers. MOVES with these codes makes a data access, so ask for 1 or 5.
- 68040: a descriptor that is in the data cache is read there, as the processor does; but the locked read before U is
  set in a page descriptor goes to memory, unless the line has dirty data that it would push first. So the result can be
  `Unreadable` with the descriptor in the cache. With different `read` and `write` buffers of the fast page the pushed
  data does not reach the read, and the answer is that of the `read` buffer. If only one of the two is a buffer and the
  other the Bus, the library cannot know whether they are the same memory: the result is `Unreadable` if the pushed
  descriptor and the one to be read differ.
- 68060: a table search goes past the data cache, so a descriptor in a dirty line is not seen. A search for a write ends
  at the first descriptor with W, and a user access at one with S. `translate()` looks further then, so that
  `t.physical` has the page; it is 0 if there is none or if a descriptor cannot be read.
- An access of TAS, CAS or CAS2 is like a write, except that TT0 and TT1 of the 68030 match it only with RWM = 1. A
  read that hits in a cache of the 68030 needs no translation, so it can work where `translate()` reports a fault.
- A real search writes U and M, `translate()` does not. So the two can differ if such a write ends with a bus error, or if
  tables overlap and the search reads a descriptor that it has just changed.

### MC68881

`m68k::Mc68881` (`yac68k/mc68881.h`) is an MC68881 on a 16-bit bus, for boards where a 68000 reaches it through its
registers. It comes with version 1.1, so use `find_package(yac68k 1.1)` for it. Link `yac68k::mc68881` as well (every
way with CMake above has this target), or add `YAC68K_MC68881_SOURCES` (`YAC68K_MC68881_SRCS` with Make).

```cpp
Mc68881();                          // an MC68881
explicit Mc68881(m68k::FpuModel model); // or FpuModel::MC68882
uint16_t read16(uint32_t address);  // address bits 4-1 select the register
void write16(uint32_t address, uint16_t value);
// The same registers in the CPU space of a 68020; false if the address is not that of coprocessor `id`
bool cpuSpaceRead(uint32_t address, int size, uint32_t& value, int id = 1);
bool cpuSpaceWrite(uint32_t address, int size, uint32_t value, int id = 1);
void reset();
void saveState(m68k::Mc68881State& s) const;
bool loadState(const m68k::Mc68881State& s); // false: nothing changed
void setTiming(bool on);            // execution times, off by default
void addCycles(uint32_t clocks);    // time that has passed, in clocks of the FPU
```

Call `read16()` and `write16()` from your `Bus`. [docs/fpu.md](docs/fpu.md#as-a-peripheral-of-a-68000-or-68010) says
what to do for byte accesses, and what differs with the MC68882. All results are the same on every platform. The
transcendental functions are more accurate than the chip, so they are not equal to its results in every bit
([details](docs/fpu.md#transcendental-functions)).
[docs/fpu.md](docs/fpu.md#where-the-manuals-contradict-each-other-or-say-nothing) lists what is chosen where the
manuals contradict each other or say nothing, also [for the FPU of the MC68060](docs/fpu.md#the-fpu-of-the-mc68060).
Every instruction is complete at once, unless you call `setTiming(true)`. Then arithmetic and FMOVE take the clocks of
the manual, and you have to call `addCycles()` with the time that passes ([details](docs/fpu.md#timing)).

`cpuSpaceRead()` and `cpuSpaceWrite()` are for the functions of the same name in `Bus`
([details](docs/fpu.md#on-the-bus-of-a-68020)): with them the 68020's coprocessor instructions
([MC68020](#mc68020)) reach the FPU.

The rules for saved states are those of `CpuState`: write the fields one by one, with `version`, and check
`Mc68881State::VERSION` with a `static_assert` ([docs/compatibility.md](docs/compatibility.md#saved-states)).
`loadState()` returns false and changes nothing if the state is not valid or from the other model.

### Threads

Separate `Cpu` objects can run on separate threads. The opcode table (static) is built once, by the first `Cpu`
constructor; threads that construct a `Cpu` at the same time wait for it (on bare metal, see
[Platforms](docs/platforms.md)). One `Cpu`, and its `Bus`, must not be used by two threads at once. The same holds for
`Mc68881` objects, which share nothing.

## Accuracy

The behaviour follows the MC68000 User's Manual and the M68000 Family Programmer's Reference Manual. Where they give
no value, or where the test data disagrees with them, the core follows
[SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) (generated with MAME's 68000 core, which was
built from the microcode). Real hardware was not used. All 317,500 tests of SingleStepTests/m68000 pass; the order
and timing of the bus accesses match in 99.8% of them. Details: [docs/accuracy.md](docs/accuracy.md).

### Differences from the manual

"Manual" means the MC68000 User's Manual (tables of section 8) and the Programmer's Reference Manual. Source:

- SST: the value of SingleStepTests/m68000. No other evidence.
- Inferred: SingleStepTests has no such case. The rule is extended from similar cases in the data.
- Approximation: no data. A simple choice: a fixed value, or one that gives the manual's total.
- WinUAE: chosen to match the behaviour of the WinUAE emulator. SingleStepTests has no such case, so the values are
  not confirmed by data. No hardware measurement or document was found.

Where the manual gives a different value:

| What | Manual | yac68k | Source |
| --- | --- | --- | --- |
| ADDQ.W #,An | 4 cycles (Table 8-5) | 8, like SUBQ.W #,An and the long forms (8 in the manual too) | SST |
| ANDI.L #,Dn | 14 cycles (Table 8-5) | 16 | SST |
| TAS to memory | 14+ cycles (Table 8-6) | 10 + effective address time | SST |
| BTST Dn,#data (immediate destination) | 8 cycles, with the immediate (Tables 8-1, 8-8) | 10, with the immediate | SST |
| CHK, trap taken | 40 cycles (Table 8-14) | 38 if Dn > bound (checked first); otherwise, for Dn < 0, 40, or 38 when the 16-bit Dn - bound overflows to a positive value | SST |
| LINK A7 | SP - 4 -> SP; An -> (SP), so it pushes the new A7 | pushes A7 as it was before the decrement | SST |
| LINK.L A7 (68020) | the same operation as LINK.W (PRM 4-111), so it would push the new A7 | pushes A7 as it was before the decrement, as LINK.W | Inferred |
| UNLK A7 | An -> SP; (SP) -> An; SP + 4 -> SP, so A7 = value read + 4 | A7 = the value read | SST |
| Address error | 50 cycles (Table 8-14) | 58 from the faulting access (4 for that access, 8 internal, 7 writes, the vector, 2 fetches with 2 internal cycles between them) | SST |
| Bus error | 50 cycles (Table 8-14) | 58, as for an address error | Inferred |
| Autovectored interrupt | 44 cycles (Table 8-14, with a 4-cycle acknowledge) | 48 (the synchronisation with the E clock is a fixed 4 cycles) | Approximation |

Where the manual gives only a maximum, or leaves the value undefined:

| What | Manual | yac68k | Source |
| --- | --- | --- | --- |
| BCHG, BCLR, BSET with a Dn destination | maximum (Table 8-8) | 2 cycles less for bit numbers 0-15 | SST |
| DIVU, DIVS | maximum 140 / 158 (Table 8-4) | an operand-dependent count, from a formula fitted to the data: at most 136 / 156; DIVU overflow 10; DIVS overflow found by the first check (upper word of \|dividend\| >= \|divisor\|) 16, 18 with a negative dividend | SST |
| DIVS overflow with the upper word of \|dividend\| < \|divisor\| | not given | the cycles of the normal formula | SST |
| DIVU, DIVS overflow flags | N, Z undefined | N = 1, Z = 0 | SST |
| DIVU, DIVS divide by zero flags | N, Z, V undefined; C cleared | DIVU: N = bit 31 of Dn, Z = (upper word of Dn = 0); DIVS: N = 0, Z = 1; V = C = 0 | WinUAE |
| CHK flags | N set if Dn < 0, cleared if Dn > bound, otherwise undefined; Z, V, C undefined | N = Dn < 0 (also without a trap), Z = (Dn = 0), V = C = 0 | SST |
| ABCD, SBCD, NBCD flags | N, V undefined | N = bit 7 of the result; V set when the decimal correction changes bit 7 from 0 to 1 (ABCD) or from 1 to 0 (SBCD, NBCD) | SST |
| Address error: stacked PC, IR, status word, An after (An)+ / -(An), flags of MOVE.L | not given | rules in [docs/accuracy.md](docs/accuracy.md#address-errors) | SST |
| Address error on a push with an odd stack pointer (BSR, JSR, PEA, LINK) | not given | reported at SP - 4, after the same accesses as with an even SP | Inferred |
| DBcc when the counter expires and the branch target is odd | not given | Dn is not decremented, as for a taken branch | Inferred |
| Bus error in the middle of an instruction: stacked PC and IR | not given | as for an address error at that point; for an access that has no address-error case, the rules in [docs/accuracy.md](docs/accuracy.md#address-errors) | Inferred |
| Interrupt: order of the bus accesses | PC low word, then the acknowledge (Figure 5-11); the rest not given | then SR, PC high word (the order of the other exceptions in the data), vector | Inferred |
| Interrupt: positions of the idle cycles | not given | placed to give the manual's total of 44 | Approximation |

One place where the core follows the manual and SingleStepTests differs: after TRAPV traps in user mode, the data
uses the supervisor function code for the prefetch before the exception; the core uses the user one
([details](docs/accuracy.md#bus-accesses)).

## Platforms

[docs/platforms.md](docs/platforms.md): `setjmp` / `longjmp` without a libc (`YAC68K_SETJMP_HEADER`), the bare-metal
build for ARM Cortex-M3 that CI runs on QEMU, and the compilers in CI with their speed and the cost of a bus error.

## Tests

```sh
cmake -S . -B build && cmake --build build
cd build && ctest
```

[docs/testing.md](docs/testing.md) describes each test, the coverage measurement and the SingleStepTests/m68000
runner with its baselines.

## License

MIT. See [LICENSE](LICENSE). Test values from third parties: [THIRD_PARTY.md](THIRD_PARTY.md).
