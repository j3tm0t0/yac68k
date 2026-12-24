# yac68k

A cycle-counting MC68000 CPU core in C++11, for use in emulators. MIT license.

Status: 1.0, the MC68000 only. The 68010 and the FPU as a peripheral come with later versions. The API follows the
rules in [docs/compatibility.md](docs/compatibility.md). Changes are listed in [CHANGELOG.md](CHANGELOG.md).

- The 68000 instruction set, with the cycles of each instruction and the prefetch (IRD / IRC). Every bus access is
  a call to your code, unless you map the memory as a [fast page](#fast-pages).
- Exceptions: bus error and address error (with the 7-word frame), double fault (halt), trace, interrupts
  (autovectored, vectored, spurious, level 7 edge), STOP, RESET, privilege violation, line A / line F, TRAP, TRAPV,
  CHK, divide by zero.
- No C++ exceptions, RTTI, heap or iostream in the core. It builds for bare-metal targets without a libc
  ([Platforms](docs/platforms.md)).
- All 317,500 tests of [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) pass (registers, memory,
  cycles). See [Accuracy](#accuracy).
- An MC68881 or MC68882 as a memory-mapped peripheral, in a library of its own ([MC68881](#mc68881)): all instructions
  and data formats, exceptions, FSAVE and FRESTORE, and optional execution times.

Not supported: the 68020 and later CPUs, FPU instructions of the CPU (they need the coprocessor interface of the
68020), MMU, bus arbitration (BR / BG). The 68010 is in progress, and off by default (see [CPU model](#cpu-model)).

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
find_package(yac68k 1.0 REQUIRED)     # with -DCMAKE_PREFIX_PATH=/path/to/prefix if it is not a default location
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

- These rules are for the 68000 and 68010; the MC68020 splits operands into bus cycles of its own
  ([CPU model](#cpu-model)).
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
- Each access takes 4 cycles. To add wait states, call `cpu.addCycles(n)` (n >= 0) from the callback.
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
68010. A7 keeps its value.

The MC68010 (`Model::M68010`) is in the build when the core's sources are compiled with `YAC68K_WITH_68010` defined.
It is off by default in every kind of build, because the 68010 is not finished:

- CMake: `-DYAC68K_WITH_68010=ON`. The macro is then also defined for the targets that link `yac68k`.
- The plain source lists (`yac68k.mk`, `yac68k.cmake`) or your own build: add `-DYAC68K_WITH_68010` to the flags of
  the core's sources. Define it the same way for your own code if it tests the macro; `yac68k/m68k.h` itself does not
  depend on it, and `Cpu::modelAvailable()` tells at run time.

The MC68020 (`Model::M68020`) and the MC68EC020 (`Model::M68EC020`, the same CPU with 24 address bits) are in the build
with `YAC68K_WITH_68020`, in the same ways (`-DYAC68K_WITH_68020=ON` in CMake). It is independent of
`YAC68K_WITH_68010`. Both share one opcode table. The MC68030 (`Model::M68030`) is in the build with
`YAC68K_WITH_68030` (`-DYAC68K_WITH_68030=ON`), and the MC68040 (`Model::M68040`) with `YAC68K_WITH_68040`
(`-DYAC68K_WITH_68040=ON`), independent of the others. The 68040 also needs two objects from the program (below).

Each model adds its code and a 128 KB opcode table ([Platforms](docs/platforms.md)). In a build with more than one
model, `step()` checks the model each time: with the 68000, `step()` takes 2-3% more instructions than in a build
with the 68000 only (`run()` checks once per call and is unchanged).

The 68010 is still being written (#13). So far: VBR, SFC and DFC (`ControlRegisters`, `CpuState`), vectors read at VBR +
4 × vector, reset sets VBR to 0, the 4-word format $0 frame for interrupts and for the exceptions of groups 1 and 2,
RTE with format $0, the format error exception for other formats, MOVEC, RTD, MOVE from CCR, and MOVE from SR as a
privileged instruction (MOVE from SR and MOVE from CCR write their operand without reading it first, with the cycles of
the 68010's tables), MOVES (cycles of UM Table 9-16; it never uses the fast pages), and BKPT (a breakpoint
acknowledge cycle through `cpuSpaceRead()`, then the illegal instruction exception; 46 cycles, where UM Table 9-19
prints an impossible 45). The cycles of the 68010 follow UM Tables 9-1 to 9-19 outside loop mode, as corrected
in `tests/m68010/timing_tables.h`. Where the tables give only a maximum or a single value, it is the time for any
operand here: MULS 42, MULU 40, DIVU 108, DIVS 122 (also on overflow). Not yet: the format $8 frame of bus and
address errors (they still push the 68000's frame, with its timing), and loop mode.

The 68020 is at its start (#14); for now it runs as the 68010 above, with these differences:

- 32 address bits on the Bus (24 on the 68EC020). `setFastPage()` covers the first 16 MB; above, the 68020 has
  `setFastPage32()` with an extension block (below).
- Bus cycles as on the chip (UM 5-5 to 5-21, Table 5-6): each operand is split into bus cycles by the port width of the
  device, which `Bus::portWidth(addr, fc)` returns (8, 16 or 32; default 32; a fast page counts as 32), and by the
  address. A cycle moves the bytes up to the next boundary of the port, in ascending address order. It is one call of
  `read8`, `read16` or the new `read32` (and the writes), or two calls where no single one fits: 3 bytes, or 2 bytes at
  an address 4n+1. `read16` / `write16` always get an even address, `read32` / `write32` a multiple of 4. The default
  `read32` / `write32` make two 16-bit calls, high word first: a wait added with `addCycles()` in `read16` then counts
  twice for one cycle, so override `read32` or give the area a 16-bit port. Each bus cycle costs 4 clocks for now.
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
  and TAS. A class's port width applies to fast pages too; a fast page whose class has width 0 is a 32-bit port.
  `extensionSize(n)` has room for `n` detail blocks (0 to 127): a 16 MB area above the first takes one when its pages
  differ in class, or for its fast pages. Detail blocks are not given back until the next `setExtension()`. The functions return
  false without a block or when no detail block is left. The block is configuration like the fast pages: it is not
  part of `CpuState`, stays set across `setModel()`, and other models ignore it. `extensionSize(0)` is about 650 bytes,
  each detail block 4.4 KB with 32-bit pointers (8.4 KB with 64-bit).
- Words and longs may be at any address: only an instruction fetch from an odd address is an address error. Every long
  is written in ascending address order (the 68000 writes some low word first).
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
    operand is. PRM 2-1 calls PC-relative references program references, but no manual we have names the space of
    this pointer read: this is a choice.
- CLR does not read its operand, as on the 68010, and MOVEM to registers reads no word after the last register. The
  68000 does both reads.
- The new integer instructions (PRM section 4): MULU.L, MULS.L, DIVU.L, DIVS.L, DIVUL.L, DIVSL.L, CHK.L, CHK2, CMP2,
  LINK.L, EXTB.L, TRAPcc, PACK, UNPK, and Bcc / BRA / BSR with a 32-bit displacement. Also on the 68020: CMPI with a
  PC-relative destination; TST with An, PC-relative and immediate operands; MOVEM to -(An) with An in the list stores
  the initial An minus the operand size. Where the manual leaves a result undefined:
  - MULU.L / MULS.L with a 64-bit result and Dh = Dl: the register holds the high half.
  - DIVx.L: on overflow V = 1, C = 0, and N, Z and the registers are unchanged; on division by zero C = 0, and N, Z
    and V are unchanged. With Dr = Dq only the quotient is kept.
  - CHK.L sets N, Z, V and C as CHK.W does (N from Dn, Z if Dn = 0, V = C = 0). CHK2 and CMP2 leave N and V unchanged.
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
  bytes that hold the field, as one operand of that size, and write the same bytes back. On a data register the field
  wraps from bit 0 to bit 31. The manuals do not give the bus cycles; this library's choices, which the tests check:
  - 5 bytes are split at the long word boundary inside them, so that a 32-bit port sees one bus cycle per long word.
  - All reads come before the writes. BFINS, BFCHG, BFCLR and BFSET also read bytes that they replace completely.
- CAS, CAS2 and TAS on memory are locked sequences (read-modify-write cycles with RMC, UM 5-39 and Figure 5-30):
  `Bus::busLock(true)` before the first read, `busLock(false)` after the last access (also when a bus error ends the
  instruction). CAS and CAS2 make ordinary calls in between and never use a fast page; TAS calls `tasRead()` /
  `tasWrite()` in between, as on the other models, which do not call `busLock()`. When the
  comparison fails, nothing is written (UM 5-39 and the timing table on UM 8-38, which has no write cycle for an
  unsuccessful compare; the PRM gives the write-back as a 68040 feature). CAS2 reads operand 1, then
  operand 2, and on success writes operand 1, then operand 2 (the order of the writes is not in the PRM). Operands at
  odd addresses are no error.
- The instruction cache (UM 4-1 to 4-4) and the cache holding register (UM 1-12, 1-13):
  - Every instruction fetch reads the aligned long word that holds the word (UM 5-21), split by port width as any
    other operand. The next sequential fetch takes the other word from the holding register, without a bus cycle,
    whether the cache is enabled or not.
  - The holding register is emptied by a change of flow (a branch, a jump, an exception, `setRegisters()`) and after
    MOVE to SR, ANDI, EORI and ORI to SR and MOVE to CCR, after which the pipe is refilled from the space that the new
    SR selects (UM 2-3). The manual promises the hit for "the next sequential prefetch" only; emptying it at a change of
    flow is our choice.
  - The cache: 64 long words, tag address bits 31-8 and FC2, used while CACR.E = 1 and `Cpu::setCacheDisabled()` (the
    CDIS input) is false; a miss is stored unless CACR.F = 1. On the 68EC020 the tag keeps A31-A24 (UM 4-1): addresses
    that differ only there are different entries, although the `Bus` sees the same address.
  - Only instruction fetches use the cache. A data write to code that is in the cache does not change the cached copy:
    the program sees the old instruction until it clears the cache with CACR.C or CE, as on the chip. Fast pages do not
    change this; they only make a miss cheaper.
  - Reset clears E, F and all entries (UM 4-3). A change of model clears the entries.
  - The entries are saved apart from `CpuState`: `saveCacheState()` / `loadCacheState()` with `m68k::CacheState`
    (its own `VERSION`); restore them after `loadState()`. The holding register and CDIS are in `CpuState`.
  - A bus error while a long word is fetched leaves the entry as it was; the exception is taken at once (taking it
    only when the word is used comes with the bus error frames).
- Exceptions (UM section 6, Table 6-5):
  - Format $2 (6 words, the address of the instruction at +$08) for CHK, CHK2, TRAPcc, TRAPV, trace and zero divide;
    format $0 for the others. The stacked PC is that of the next instruction for those and for TRAP #n and
    interrupts, and that of the instruction itself for illegal instructions, line A, line F, privilege violations and
    the format error.
  - An interrupt taken with M = 1 stacks its frame on the MSP, clears M and stacks a format $1 (throwaway) frame with
    the same PC and vector offset on the ISP, with S set in its copy of the SR. The SR on the MSP is the SR before the
    interrupt, S as it was (UM 6-17 allows either: a choice). The handler runs on the ISP.
  - Each frame is written as long words in ascending address order. The manual gives no order (UM 6-1, 6-26): this is
    a choice.
  - RTE takes formats $0, $1 and $2. After a $1 frame it loads the SR and starts again with the frame on the stack
    that is then active (the USP, with user function codes, if that SR has S = 0: UM 6-20 allows the next frame on
    any of the three stacks), at most 8 throwaway frames in a row (a choice, so that a forged chain ends); a ninth, and
    every other format, is the format error exception, whose frame goes below the faulty one. As TRAP, a traced RTE
    that takes the format error is followed by the trace exception (UM Table 6-4 puts both in group 2).
  - Trace (UM 6.1.7): T1 T0 = 10 traces every instruction, 01 only a change of flow: a branch taken, a jump, a return,
    TRAP and a trap that is taken, and MOVE to SR, ANDI / ORI / EORI to SR, STOP and RTE. Instructions that write only
    the CCR are not a change of flow, and the reserved 11 traces every instruction, as 10 does (both choices). STOP
    under 01 is traced like every SR write, so it does not stop (UM 6-10 says this for 10 only). A trap's frame is
    stacked before the trace frame, so the trace handler runs first and returns to the trap handler (UM 6-20; UM 6-6
    says instead that the trace comes after the RTE of the trap handler).
- The coprocessor interface (UM20 section 7): line F instructions talk to a coprocessor through
  `cpuSpaceRead()` / `cpuSpaceWrite()`, so an FPU or another coprocessor is whatever your Bus answers there:
  - The coprocessor's interface registers are in CPU space at `0x20000 | id << 13 | offset` (id = bits 11-9 of the
    instruction, 0 to 7; offset as in UM20 Figure 7-5). Each access is one call: size 2 for the response, control,
    save, restore, operation word, command, condition and register select registers, 4 for the instruction and operand
    address registers. The operand register ($10) gets long words, then one call of 1 or 2 bytes for the rest; 3
    bytes are a word at $10 and a byte at $12, the bus cycles to a 16-bit port, as `cpuSpaceRead()` /
    `cpuSpaceWrite()` have no size 3 (a choice). The value is in the low bytes of `value`, as for MOVES. Each access
    costs 4 clocks for now.
  - cpGEN, cpBcc, cpScc, cpDBcc, cpTRAPcc, cpSAVE and cpRESTORE. If the first access of an instruction gets no answer
    (the call returns false, as by default, or calls `Cpu::busError()`), the instruction is a line F exception, frame
    $0 with its address: a program without a coprocessor runs as before. Types 6 and 7 and encodings that fit no
    instruction are line F without an access. A bus error on a later access is a bus error.
  - Of the response primitives: null, evaluate effective address and transfer data, transfer single main processor
    register, transfer multiple coprocessor registers (the operands of -(An) go down in memory, the bytes of each one
    up), and take pre-, mid- and post-instruction exception. Every other primitive is a protocol violation (vector 13,
    frame $9), which a handler can emulate (UM20 7.5.2.1). The PC bit is served in every primitive.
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
    the 68EC020) give the waiting instruction up: it runs again from its start.
  - With T1 set, an instruction is traced when the coprocessor has finished it; a post-instruction exception is
    stacked below the trace frame, as a trap is. With T0 only, cpGEN is never traced (UM20 7.5.2.5: only the transfer
    status register and scanPC primitive, which is not served, would make it a change of flow), and a conditional
    instruction is traced when it branches (cpBcc, cpDBcc) or takes a trap (cpTRAPcc, a post-instruction exception),
    as TRAPcc is. The RTE that continues a frame $9 is not traced itself.
  - CpID 0 is a coprocessor like the others (a choice: UM20 6-7 and 5.4.3 give it to the MMU, 7.1.3 says that the
    68020 never accesses it). The RESET instruction does not reach a coprocessor (UM20 7.5.3): reset it with the
    machine.
  - cpRESTORE with immediate data (`#<data>`) is a line F exception. The manuals contradict each other: the text of the
    PRM (6-6) allows only control modes and (An)+, but its table lists `#<data>`, and UM 7-24 allows all memory modes
    except -(An), which include immediate data (PRM Table 2-4). The PRM's page for FRESTORE (6-13) does not allow it.
    This is a choice.
  - Not yet: continuing an instruction after a bus error in the middle of its dialog (#40).
- Not yet: CALLM and RTM, the bus and address error frames $A and $B (bus and address
  errors still stack the 68000's frame), and the 68020 timing (the new instructions and the exceptions take only their
  bus cycles and the internal cycles of the 68010, and a cache hit takes none; until then every 68020 instruction takes
  at least 2 clocks, the shortest cache-case time in UM section 8, so that a loop served by the cache still advances
  `run()`).

The 68030 is at its start (#16); for now it runs as the 68020 above, with these differences (MC68030 User's Manual,
third edition, "UM30"):

- Coprocessor ID 0 is its MMU, not a coprocessor (UM30 1-13, 10-4): no line F word with ID 0 makes a coprocessor
  access. None of them is a PMMU instruction yet. Each takes the rule for the encodings that the 68030 does not
  support (UM30 8-10, 9-64, 12-4): a privilege violation in user mode, a line F exception in supervisor mode. A frame
  $9 or a saved state with a dialog of coprocessor 0 is refused (format error, `loadState()` false). The other IDs
  reach coprocessors as on the 68020.
- CACR keeps EI (bit 0), FI (1), IBE (4), ED (8), FD (9), DBE (12) and WA (13); the other bits read 0 (UM30 6-20).
  The caches themselves are not there yet: the bits have no effect, and `setCacheDisabled()`, `saveCacheState()` and
  `loadCacheState()` return false. Instructions are fetched as long words through the holding register, as on the
  68020, but never from a cache.
- The MMU registers TC, CRP, SRP, TT0, TT1 and MMUSR, in `m68k::MmuRegisters` with `getMmuRegisters()` and
  `setMmuRegisters()`. The layouts are those of UM30 Figures 9-35 to 9-38; bits that the manual shows as 0 are 0.
  - `setMmuRegisters()` returns false and changes nothing on another model, for such a bit, and for a register it
    changes to a value that PMOVE would load with the MMU configuration exception: a TC with E = 1 that fails the
    consistency check (PS 8 or more, and PS, IS and the TIx fields up to the first 0 add up to 32; UM30 9-54), or a CRP
    or SRP with DT = 0 (UM30 9-53). A register that keeps its value is not checked, so that the values after a change
    of model (all 0, DT = 0) can be read, changed and written back. Bits 3-0 of CRP and SRP are ignored, as PMOVE
    ignores them.
  - Reset clears E of TC, TT0 and TT1 (UM30 9-55, 9-57); their other bits, CRP, SRP and MMUSR keep their values.
  - A change of model clears all of them, to the 68030 and from it.
  - They are not part of `CpuState` (a later `MmuState` will hold them with the ATC): `loadState()` of a 68030
    state into a `Cpu` that is already a 68030 keeps them, and into any other `Cpu` gives 0.
  - Addresses are not translated yet: the registers have no effect.
- 32 address bits on the bus, as the 68020.
- Not yet: translation (TTx, TC, the table walk and the ATC), the PMMU instructions and the MMU configuration
  exception (vector 56), the instruction and data caches and burst fills, and the 68030 timing. The design is in #16.

The 68040 is at its start (#17); for now it runs as the 68020 above, with the differences below (M68040 User's Manual,
"UM40"). Its MMUs, caches and FPU are large, so a `Cpu` does not contain them: the program supplies two objects, which
have to exist as long as the `Cpu` uses them. Without them `setModel()` returns false:

```cpp
#include "yac68k/m68040.h"     // M68040Unit: the MMUs and the caches
#include "yac68k/m68040_fpu.h" // M68040Fpu: the floating-point unit

static m68k::M68040Unit unit; // each Cpu needs its own two objects; this one has about 11,500 bytes
static m68k::M68040Fpu fpu;

bool start040(m68k::Cpu& cpu) {
    if (!cpu.set68040(&unit, &fpu)) return false;           // false if cpu is a 68040 already
    if (!cpu.setModel(m68k::Model::M68040)) return false;   // false if the build has no 68040
    cpu.reset();
    return true;
}
```

- `set68040()` works on every other model, also in a build without the 68040; `nullptr` takes an object away.
  `loadState()` of a 68040 state needs the objects too. A change to the 68040 sets them to their state after power-on, a
  change to another model leaves them attached.
- MOVEC (PRM 6-22): SFC, DFC, CACR ($002), TC ($003), ITT0, ITT1, DTT0, DTT1 ($004-$007), USP, VBR, MSP, ISP, MMUSR
  ($805), URP ($806) and SRP ($807). Another code, CAAR ($802) too, is an illegal instruction; the privilege is
  checked first. Bits that a register does not have are ignored and read 0 (a choice).
- The MMU registers are also in `m68k::Mmu040Registers`, with `getMmu040Registers()` and `setMmu040Registers()`, which
  returns false and changes nothing on another model or for a bit that does not exist. They are not part of
  `CpuState`. Reset clears E of TC and of the four
  transparent translation registers and leaves the rest (UM40 3-31).
- Address translation (UM40 section 3): transparent translation registers, table search with the updates of U and M,
  instruction and data ATC. The Bus and the fast pages get physical addresses. Choices:
  - An operand is translated before its first bus cycle, once for each page that it touches.
  - A table search uses function code 5. `Bus::busLock()` marks only the read-modify-write that sets U in a page
    descriptor.
  - `setMmu040Registers()` flushes both ATCs, MOVEC does not (UM40 3-34). After a MOVEC to TC, a root pointer or a
    transparent translation register the next words are fetched again.
  - A full set of an ATC loses the entry that a counter points to. It starts with 0, and each translation through that
    ATC counts.
  - The write of U in a table descriptor is done also if the read of the next one has a bus error. A user access to a
    supervisor page sets U, but not M.
- CACR has DE (bit 31) and IE (15). There is no CAAR: `setControlRegisters()` and `loadState()`
  refuse a nonzero one.
- Operands with a PC-relative address are data for the Bus too, function codes 1 and 5 (UM40 8-28), and so
  are the two vectors of reset (UM40 8-4).
- Bus: every operand is split into aligned bytes, words and long words, in ascending order, each as large as possible
  (UM40 7-6, 7-7). `Bus::portWidth()` is not called and `BusClass::portWidth` is ignored; the wait states of a class
  count.
- No coprocessor interface: line F makes no CPU space access. PFLUSH, PTEST, CINV, CPUSH, FSAVE and FRESTORE are
  privilege violations in user mode. CINV and CPUSH with scope 00 are line F in both modes (UM40 9-20; a choice, as
  PRM 6-4 calls it an illegal instruction).
- MOVES: function codes 2 and 6 become 1 and 5. 0, 3, 4 and 7 go to `read8()`, `write8()` and so on as they are, never
  to `cpuSpaceRead()` or `cpuSpaceWrite()`.
- CAS and CAS2 without a match end the locked sequence with a write (UM40 7-26): CAS writes the value that it read, CAS2
  the second operand, to its address (a choice: PRM 4-68 names the first operand).
- BKPT makes one `cpuSpaceRead(0, 1, value)` (UM40 7-35) and is always an illegal instruction exception.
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
- FP instructions: the hardware's part of them, with exceptions, FSAVE and FRESTORE. Link `yac68k::fpu_040` as well, or
  add `YAC68K_FPU_040_SOURCES` (`YAC68K_FPU_040_SRCS` with Make). What is left to software, and the choices:
  [docs/fpu.md](docs/fpu.md#in-the-cpu). The registers of the FPU are not part of `CpuState`.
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
    MOVEM in the same step, and has no effect on another instruction. The CPU never sets CP and CU.
  - The fault address is the first byte of the operand, or the long word of a fetch. Fields without a meaning are 0. The
    arguments of `Cpu::busError()` are not used.
  - A bus error or an odd vector during an access error, an address error or reset, the fetches at the handler's
    address included, halts the CPU.
  - A page fault sets ATC in the SSW, and MA if it is on the second page of the operand. The write is in write-back 2,
    and the fault address is logical (UM40 8-26; 8-29 says physical). TAS, CAS, CAS2 (both
    operands, UM40 8-28) and FSAVE fault before their first bus cycle, without a write-back. A line A, line F, illegal
    or unimplemented instruction or a CHK that traps, just before a missing page, gives the page fault first (UM40
    3-30). `CpuState::failedFetchAtc` marks a page fault of an instruction fetch.
- Caches (UM40 section 4): instructions and data, 4 Kbytes each, 4 lines of 16 bytes per set, physical addresses, with
  the cache modes of the MMU. As on the chip, a program that changes instructions has to use CPUSH or CINV.
  - On the Bus, a line fill calls `read32()` four times, a push `write32()` once, for a single dirty long word, or
    four times. With copyback, memory has old data until a line is pushed; `Cpu::hasDirtyCacheLines()` says whether
    there is any. A device, or your program, that uses the memory directly calls `Cpu::cacheSnoopRead()` before it
    reads and `Cpu::cacheSnoopWrite()` before it writes, with the physical address and the length. Or
    `Cpu::setCacheDisabled(true)`, the CDIS input, from the start: no cache effects, and faster; set later, it leaves
    dirty lines behind. A change of the model keeps it between the 68020 and the 68040.
  - The cache inhibit input (TCI) is `BusClass::cacheInhibit` or `Bus::cacheInhibit()`, asked once before a line fill.
  - A `Cpu` that becomes a 68040 has empty caches; a reset leaves the contents (UM40 4-5).

  Choices:
  - TAS, CAS and CAS2 count as noncachable on every page, as the locked part of a table search does (UM40 3-21): a
    line that matches is pushed if dirty, and becomes invalid. A noncachable instruction fetch leaves the instruction
    cache as it is. MOVES with function code 0, 3, 4 or 7 goes past the data cache.
  - Exception frames and vectors make no new line, but use one that is there (UM40 4-7). The reads of RTE are
    ordinary.
  - The long words of a push are written in ascending order with function code 5, and the addresses of fills and
    pushes are multiples of 4.
  - An instruction line that is not kept (inhibited, or with a bus error in it) gives only one long word, so the next
    one reads the line again: more calls of the Bus than on the chip, whose line register holds 8 bytes (UM40 4-5).
    The same register keeps short loops on the chip with the cache off; here it holds 4 bytes.
  - Replacement: the first invalid line of the set, otherwise the one that the counter of the cache has before the
    access counts. The data counter steps for each half-line of a read, each line of a copyback write and each bus
    cycle of a write-through write (UM40 4-4), not for locked, noncachable or other accesses past the cache. The
    instruction counter steps for each long word fetched, where the manual has half-lines.
  - A bus error in a line fill counts only if the operand needs that long word (UM40 4-12); the line is not kept. A
    copyback write then goes to memory. If its own long word fails, it is a failed write.
  - A push that fails gives an access error with TT and TM 0, the physical address (of a line, its first byte) and the
    data in PD0 to PD3 (UM40 8-29). A read, or a write of MOVEM, MOVEP or an FP instruction, runs again after RTE.
    Another write is complete, unless it is to follow the push: then it is in write-back 3. So is the rest of a bit
    field of 5 bytes, if the push was for the first part; a rest of 3 bytes is a long word with the byte before it. In
    a table search the push is a bus error of the search, and the line stays dirty. The frame can lie on the line that
    failed, if that was data below the stack pointer; the core does not look for it. The handler must not write the
    bytes that its own frame covers (UM40 8-31 calls the error "normally" fatal).
  - The snoop functions are a simple form of UM40 4-8 to 4-10. They work on caches that are off too, write dirty long
    words with function code 5, and cost no cycles; a range that goes past $FFFFFFFF ends there. `busError()` may be
    called in these writes. The function then returns false: that data stays in its line, no line becomes invalid, and
    the device must not write. But in the callback of an access whose bus errors the CPU catches itself, as most
    writes of the 68040, the function does not return, and that access ends with the bus error; so hold no locks or
    objects with destructors there ([Bus errors](#bus-errors)).
- PFLUSH and PTEST (PRM 6-35, 6-70). Both fetch the next words again, as MOVEC to an MMU register. Choices:
  - With DFC 0, 3, 4 or 7 PTEST and the forms of PFLUSH with An do nothing.
  - PTEST with a matching transparent translation register sets T and R in the MMUSR and flushes the entry of the
    address. Without a match and with E of TC clear, the MMUSR becomes 0.
  - After an invalid descriptor the MMUSR has only W, of the descriptors before it. Bit 12 is 0 with 8 Kbyte pages.
  - PTEST does not step the counter for the replacement in the ATC.
- CINV, CPUSH and MOVE16 (PRM 6-3, 6-8, 4-126; UM40 4-5, 4-7). CINV and CPUSH take physical addresses and work on a
  cache that is off too. On the Bus, MOVE16 calls `read32()` four times, unless the line is in the cache, then
  `write32()` four times, each from the long word of its address on, wrapping at 16 bytes. Choices:
  - CINV and CPUSH let no interrupt in before they are done, and the order of the lines is not defined. The page size
    is TC.P, also with E of TC clear.
  - A push that fails in CPUSH: the line is invalid, its data only in the frame (UM40 7-37), and CPUSH runs again
    after RTE for the other lines.
  - MOVE16 from a noncachable page pushes a dirty line first. The line at its destination becomes invalid without a
    push, on every page. The unused bits of the second word are ignored. `MOVE16 (An)+,(An)+` adds 16 once (UM40
    1-20).
  - A bus error of the write of MOVE16 is write-back 1 of a complete instruction, with the data in PD0 to PD3 (UM40
    8-29; 8-26 says no write-back 1). After any other fault it runs again; for a page fault of the write, write-back 2
    is in the frame, but not to be written (UM40 8-30). TT is 1 for its reads too, and the fault address keeps the low
    four bits of the operand's address.
- Not yet: saving the ATCs, the caches and the state of the FPU, and the 68040 timing. The design is in #17.

### Running: reset(), step() and run()

- `Cpu cpu(&bus)` does not reset the CPU and makes no bus access. It starts with SR = $2700, all other registers
  zero, and the cycle counter at 0.
- `reset()` does the reset exception: it reads the initial SSP from address 0 and the PC from address 4, then fetches
  the first two words of the program. A successful reset takes 40 cycles (without wait states) and adds them to the
  cycle counter (it does not set the counter to 0). It sets S, clears T and sets the interrupt mask to 7. D0-D7, A0-A6,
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
- `stopped()` is true while the CPU waits in STOP. STOP fetches nothing. While no interrupt wakes the CPU, each `step()`
  takes 4 cycles, and `run()` goes on in steps of 4 cycles. `waitingInStop()` is true while stopped and the current
  interrupt level would not wake the CPU. The host can then skip ahead to its next device event with `setCycles()` (see
  [A host loop](#a-host-loop)).
- The RESET instruction calls `resetDevices()` at its start and takes 132 cycles.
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
  manual](#differences-from-the-manual)).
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
  processing.

Unless the CPU is halted, it samples the interrupt level at each boundary. So the loop above requests the timer
interrupt at the first boundary at or after `nextEvent`, whether it uses `run()` or `step()`. Skipping ahead with
`setCycles()` while the CPU waits in STOP changes the cycle count compared with waiting in 4-cycle steps, unless the
event falls on such a step.

### Bus errors

Call `cpu.busError(addr, write, fc)` from a Bus callback, with the address, the direction and the function code of
that access. The CPU aborts the instruction and takes the bus error exception (vector 2). A bus error during the
processing of another bus or address error halts the CPU (double fault).

`busError()` does not return (it is `[[noreturn]]`, so a read callback can end with it). It leaves the callback with
`longjmp` to `step()`, `run()` or `reset()` (from
`interruptAck()`, back into the interrupt processing, which then takes a spurious interrupt). So:

- Call it only inside a bus access that the CPU made, never from outside (for example from a debugger that reads
  memory).
- Do not hold locks or objects with destructors in the callback when you call it. In C++, a `longjmp` that skips a
  non-trivial destructor is undefined behaviour. In CI the destructors ran with some compilers and options and not with
  others ([Compilers](docs/platforms.md#compilers)).
- A bus error costs roughly 1 µs on Windows (the C runtime's `longjmp` unwinds the stack) and tens of ns on Linux and
  macOS. Address errors use the same `longjmp`; their cost was not measured.

### Callbacks

From a Bus callback you may call `addCycles()`, `cycles()`, `setIPL()` (it takes effect between instructions),
`endRun()`, `cacheSnoopRead()`, `cacheSnoopWrite()`, `setFastPage()` / `clearFastPages()`, and the functions that only
read, such as `halted()`, `pc()` or `getRegisters()`. Call `busError()` only from the memory callbacks (`read8`,
`read16`, `write8`, `write16`, `tasRead`, `tasWrite`, on the 68010 and later `cpuSpaceRead`, `cpuSpaceWrite`, and on
the 68020 and later `read32`, `write32`) and from `interruptAck()`, not from `portWidth()` or `resetDevices()`. Do not
call `step()`, `run()`, `reset()`, `saveState()` or `loadState()`.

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
  as the prefetch words.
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
- All memory accesses except TAS and MOVES (68010, 68020) use the tables, including instruction fetches and the vector
  reads of the reset and of exceptions.
- An access through a fast page still counts 4 cycles, but cannot have wait states or a bus error.
- TAS does not use the table: it always calls `tasRead()` / `tasWrite()` (by default `read8()` / `write8()`). If
  programs use TAS on memory that is mapped as a fast page, the Bus must also handle that memory. The same holds for
  the operand of MOVES on the 68010 and 68020, whatever its function code (this library's choice: SFC and DFC can name any
  address space, and the tables cover only the user and supervisor data and program spaces).
- The tables can be changed at any time, also from a Bus callback. `clearFastPages()` clears both tables.
- The tables are not part of the saved state.
- The CPU keeps the pointers. The host memory must stay at the same address while it is mapped: for example, do not
  assign to or resize a `std::vector` that holds it.

### Saving and restoring state

`cpu.saveState(m68k::CpuState&)` and `cpu.loadState(const m68k::CpuState&)` copy the whole CPU state: the registers
and the internal state needed to continue exactly (pending level 7 interrupt, STOP, halted, cycle counter and so on).

- Call them outside `step()`, `run()` and `reset()`.
- The fast page tables and the Bus pointer are not part of the state. Neither are the MMU registers of the 68030 and the
  68040, and a 68040 state loads only into a `Cpu` that has its two objects ([CPU model](#cpu-model)).
- **The caches of the 68040 are not in the state yet** (#170). Data in dirty lines, which is not in memory, is lost if
  you save the CPU and the memory while `hasDirtyCacheLines()` is true: call `cacheSnoopRead(0, 0xffffffff)` before
  you save them, which writes it to memory unless there is a bus error. `loadState()` leaves the caches of a `Cpu`
  that is a 68040 as they are, with lines from after the state was saved: change to another model first
  (`setModel(m68k::Model::M68000)`), then `loadState()` starts with empty caches. For states that can be saved at any
  time, the pages of the program have to be write-through or noncachable, or the data cache off from the start:
  turning it off later leaves dirty lines behind.
- `saveState()` sets `version` to `m68k::CpuState::VERSION` (5) and `model` to the current model. `loadState()`
  accepts versions 4 (1.0.0, a 68000 or 68010 state; the fields that 5 adds are taken as 0) and 5. It returns false
  and changes nothing if the version is another one, the build does not have the model, or a value is out of range
  (flags other than 0 or 1, `imask`, `ipl` or `lastIpl` outside 0-7, `sfc` or `dfc` above 7, CACR bits that the
  model does not keep, a holding register address with bit 1 set, or a register that the model does not have other
  than 0). Otherwise it also switches to the model.
  The comment on `CpuState` in `yac68k/m68k.h` says how to convert a state of an older version.
  It always clears `inIack` and `inGroup0`, which are only true inside `step()`, `run()` and `reset()`.
- How you write the struct to a file is up to you. Writing it as raw memory depends on the compiler.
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
([details](docs/fpu.md#transcendental-functions)). Every instruction is complete at once, unless you call
`setTiming(true)`. Then arithmetic and FMOVE take the clocks of the manual, and you have to call `addCycles()` with
the time that passes ([details](docs/fpu.md#timing)).

`cpuSpaceRead()` and `cpuSpaceWrite()` are for the functions of the same name in `Bus`
([details](docs/fpu.md#on-the-bus-of-a-68020)). They are preparation for the 68020, whose coprocessor instructions are
not in the library yet.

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
