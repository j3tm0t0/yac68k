# Platforms

## setjmp without a libc

The core uses `setjmp` / `longjmp` to abort an instruction on a bus or address error. On macOS and other Unix
systems it uses `_setjmp` / `_longjmp` (no signal mask save). Without a libc, give a header that declares `jmp_buf`,
`setjmp` and `longjmp`; the core then calls `setjmp` / `longjmp` (also on Unix systems, where `setjmp` may
save the signal mask with a system call). Its `jmp_buf` must be an array (or another type that can be
value-initialized and copied), as in the C library: the CPU state holds two and copies them when the model changes.
The header must be on the include path of the library and of your code:

```sh
cmake -DYAC68K_SETJMP_HEADER='<my_setjmp.h>' ...     # passed on to targets that link yac68k::yac68k
c++ -DYAC68K_SETJMP_HEADER='"my_setjmp.h"' ...       # without CMake
```

To use other functions, define both `YAC68K_SETJMP(buf)` and `YAC68K_LONGJMP(buf, value)`.
`jmp_buf` is a member of the CPU state (`m68k::detail::CpuCore`, which sets the size of `m68k::Cpu`), so every file that
includes `yac68k/m68k.h` (the library and your code) must be compiled with the same definitions.

## Bare metal

CI builds the core for ARM Cortex-M3 with `-ffreestanding -nostdinc -nostdlib` (only the compiler's own `stdint.h` /
`stddef.h`, no libc, no libstdc++), with GCC (`arm-none-eabi-g++`) and with Clang (`--target=thumbv7m-none-eabi`), as
C++11 and C++17, and runs a test on QEMU (`mps2-an385`) with semihosting: a small 68000 program with DIVS that takes a
bus error (`longjmp` out of a bus callback) and an address error, once with `step()` and once with `run()`. See
[tests/baremetal](../tests/baremetal) (`make -C tests/baremetal run`, `COMPILER=clang` for Clang). Every function of
the core is linked (no `--gc-sections`), also those the test does not call. What the build needed:

- `setjmp` / `longjmp` through `YAC68K_SETJMP_HEADER` (a few lines of assembly for ARMv7-M:
  [setjmp.S](../tests/baremetal/setjmp.S), [baremetal_setjmp.h](../tests/baremetal/baremetal_setjmp.h)).
- libgcc for 64-bit division (`__aeabi_ldivmod`, used by DIVS). Outside themselves, the core's objects may refer only
  to `setjmp` / `longjmp`, libgcc's integer division (`__aeabi_*div*`), `memset` / `memcpy` and
  `__cxa_guard_acquire` / `__cxa_guard_release` (CI checks this with `nm`). With the GCC and Clang versions in CI at
  the time of writing, they referred to `setjmp`, `longjmp`, `__aeabi_ldivmod` and the two guard functions only (CI
  prints the list).
- `__cxa_guard_acquire` / `__cxa_guard_release`: the opcode table is built once by the first `Cpu` constructor, as a
  function-local static, which C++11 initializes once even when several threads construct the first `Cpu` at the same
  time. The compiler guards it with these two functions. A toolchain's C++ runtime (libsupc++, libc++abi) provides
  them. Without one, either define them (the test's [runtime.cpp](../tests/baremetal/runtime.cpp) has a
  single-threaded version for ARM), or build the core with `-fno-threadsafe-statics`, which removes the calls; then
  construct the first `Cpu` before other threads construct one.
  A toolchain built without thread support (many bare-metal GCC builds have the thread model `single`) has guards that
  do not lock. With an RTOS, either provide guard functions that lock, or construct the first `Cpu` before starting
  the threads.
- `operator delete`, because `m68k::Bus` has a virtual destructor (the deleting destructor of a `Bus` subclass refers
  to it; it is not called unless you delete a bus). As C++14 and later, the sized `operator delete(void*, size_t)`.
- Depending on the compiler and options, `__cxa_pure_virtual` and `memset` / `memcpy` (Clang may use
  `__aeabi_memcpy` / `__aeabi_memset` / `__aeabi_memclr` instead), which the build in CI did not refer to.
  [runtime.cpp](../tests/baremetal/runtime.cpp) defines `__cxa_pure_virtual`, `memset`, `memcpy` and
  `__aeabi_memclr`. A program with an `M68040Unit` may refer to them too: the unit clears itself.
- Only because the test has a global `Bus` subclass with a non-trivial destructor, depending on the compiler and
  options: `__cxa_atexit` (Clang) or `__aeabi_atexit` (GCC), and `__dso_handle`.

Each CPU model in the build has its own opcode table (the 68000's; the 68010's with `YAC68K_WITH_68010`; one for the
68020 and 68EC020 with `YAC68K_WITH_68020`; the 68030's, also for the 68EC030, with `YAC68K_WITH_68030`; the 68040's,
also for the 68LC040 and 68EC040, with `YAC68K_WITH_68040`; the 68060's, also for the 68LC060 and 68EC060, with
`YAC68K_WITH_68060`). A table is static and filled when the first `Cpu` of that model is constructed or switched to, so
it takes RAM (`.bss`): a 16-bit index per opcode (128 KB) into an array of the distinct handlers (512 entries: 2 KB with
32-bit pointers, 4 KB with 64-bit pointers), and a 2 KB hash used only while it is built (also static, so it stays
allocated). The tables of the 68020 and later models also keep the timing of each entry (10 bytes: 5 KB; the 68060's
2 bytes: 1 KB). The 68060 has a second table, of what each opcode says about the time and the registers of its
instruction: another 16-bit index per opcode (128 KB) into 4,352 records of 16 bytes (68 KB), and 12.5 KB used only while
it is built. The memory for decoded instructions of the 68030 (`Cpu::setBlockMemory()`) and of the 68060
(`M68060Unit::setBlockMemory()`), 256 KB or more, is the program's; without it they work the same, more slowly
(README, [68030](../README.md#speed-of-the-68030) and [68060](../README.md#speed-of-the-68060)).
`Cpu::setModel()` and a `loadState()` that changes the model copy the CPU's state on the stack (about 4 KB with 32-bit
pointers, mostly the fast page tables).

## Compilers

CI builds and tests the core with GCC and Clang on Linux (amd64, arm64), Apple Clang on macOS (arm64), and MSVC
(`cl`) and clang-cl on Windows x64 (Visual Studio generator). On Windows, the SingleStepTests runner (it needs
`<dirent.h>`) and the consumer tests in `tests/consumer` (shell scripts) are not run. The core is built with
`/W4 /EHs-c- /GR-` by MSVC and clang-cl, and with `-Wall -Wextra -fno-exceptions -fno-rtti` otherwise.

`m68k::Cpu` constructs the core in its own storage and reaches it through `YAC68K_LAUNDER(p)`. By default this is
`__builtin_launder(p)` when `__has_builtin` reports it, or, without `__has_builtin`, for a compiler that claims GCC 7
or later. Otherwise, as with MSVC (`cl`), which has it only in C++17 mode, and with GCC 6 and earlier, the pointer is
used as it is. (`std::launder` needs `<new>`, which a build without a C++ library does not have.) Define
`YAC68K_LAUNDER(p)` yourself (for example as `p`) only for a compiler without `__has_builtin` that claims GCC 7 or
later but has no `__builtin_launder`.

`YAC68K_LAUNDER`, `YAC68K_SETJMP` and `YAC68K_LONGJMP` must have the same definition for the library and for every
file that includes `yac68k/m68k.h`. Unlike `YAC68K_SETJMP_HEADER`, the CMake build does not pass them on: give them
to both, for example in `CMAKE_CXX_FLAGS`.

Bus errors and address errors on Windows: the core leaves the Bus callback and the instruction with `longjmp`, and
`longjmp` of the Microsoft C runtime (used by MSVC and clang-cl) unwinds the stack like a C++ exception.

- The core's own frames have nothing to destroy, so unwinding through them is safe.
- In C++, a `longjmp` that skips a non-trivial destructor is undefined behaviour. What CI observed: the destructors of
  local objects in a Bus callback ran when the callback was compiled with `/EHsc` (CMake's default), and did not run
  with `/EHs-c-`. With GCC and Clang on Linux and macOS (`_longjmp`) they did not run. This is not guaranteed. Keep
  objects with destructors out of the scope that calls `busError()`.
- The unwinding makes a bus error slow: roughly 1 µs each on Windows, against tens of ns on Linux and macOS. Address
  errors leave the instruction with the same `longjmp`, but their cost was not measured. This matters only for
  programs that take very many bus errors (for example, probing memory in a loop).

`tests/bench/bench.cpp` (`yac68k_bench`, built with the tests, not run by ctest) measures this; CI prints its output
for each platform in the job summary. In one run (CI machines, so only a rough comparison):

| Platform | Mixed loop, emulated cycles/s | Bus error |
| --- | ---: | ---: |
| Linux amd64, GCC | 944 M | 39 ns |
| Linux arm64, GCC | 970 M | 49 ns |
| macOS arm64, Apple Clang | 561 M | 51 ns |
| Windows x64, MSVC | 836 M | 1,374 ns |
| Windows x64, clang-cl | 871 M | 1,153 ns |

## Size and speed of the models

The speed measurements use Apple Clang 21 on macOS arm64, CMake Release, of version 1.4.0. For each model
and mode we counted the host instructions retired for 100 million emulated cycles with
`/usr/bin/time -l ./yac68k_bench fixed MODE 100 MODEL`. This includes startup. Small differences of a few tenths
of a percent can depend on the build and the run. Elapsed time also depends on the host and its load.

`bus` uses `run()` through the `Bus`, `fast` uses `run()` with fast pages, and `step` uses `step()` with fast pages
([Tests](testing.md)). A negative percentage means fewer host instructions for the same work. Compare fixed
cycle counts only when the emulated cycles per instruction (cpi) agree. The suffix `c` enables caches, `m` enables
the MMU with 4 KB pages and `cm` enables both.

### 1.4.0 against 1.3.0

Both builds include all models, and the mixed loop takes the same number of emulated cycles per instruction in both. With
memory for decoded instructions ([Speed of the 68030](../README.md#speed-of-the-68030)) `run()` of the 68030 goes through
blocks of instructions in fast pages. The loop fits in this memory; a program that does not gains less. Through the Bus and
with the MMU the 68030 cannot use the memory, and it costs a little there. The other models change by at most 1.1%.

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68030, without block memory | -0.1% | -0.1% | 0.0% |
| 68030, with block memory | +2.9% | -81.1% | -0.1% |
| 68030c, without block memory | -1.0% | -11.5% | -9.2% |
| 68030c, with block memory | +1.9% | -79.2% | -9.3% |
| 68030m, without block memory | +2.0% | -0.2% | -0.1% |
| 68030m, with block memory | +3.4% | +2.5% | +0.5% |
| 68030cm, without block memory | -1.5% | -1.6% | -1.3% |
| 68030cm, with block memory | +0.8% | +0.9% | -1.3% |

### 1.3.0 against 1.2.1

Both builds include all models, and the mixed loop takes the same number of emulated cycles per instruction in both. The
68060 has its tables of the time and registers of an opcode, and with memory for decoded instructions
([Speed of the 68060](../README.md#speed-of-the-68060)) `run()` goes through its blocks while the instruction cache is
on. The loop fits in the caches; a program that does not gains less. The rows 68060 and 68060m are measured with that
memory too, which they cannot use: without it `run()` with fast pages takes about 3% fewer host instructions there.

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68000 | +2.3% | +1.1% | +0.6% |
| 68010 | +2.4% | +1.3% | +0.5% |
| 68020 | +0.6% | +0.2% | +0.2% |
| 68020c | +0.4% | +0.3% | +0.1% |
| 68030 | +0.7% | +0.4% | +0.2% |
| 68030c | +0.3% | +0.3% | +0.2% |
| 68030m | +0.5% | +0.3% | +0.2% |
| 68040 | +0.8% | +0.8% | +0.4% |
| 68040c | -0.9% | -0.8% | -0.9% |
| 68040m | +0.2% | +1.3% | +0.7% |
| 68040cm | -0.1% | -0.2% | +0.1% |
| 68060 | -27.3% | -31.0% | -28.4% |
| 68060c, without block memory | -28.7% | -28.9% | -25.4% |
| 68060c, with block memory | -88.7% | -92.9% | -25.4% |
| 68060m | -19.9% | -25.1% | -23.7% |
| 68060cm, without block memory | -23.5% | -23.5% | -21.7% |
| 68060cm, with block memory | -90.7% | -94.1% | -21.5% |

### 1.2.1 against 1.2.0

Both builds include all models. The benchmark runs the same mixed loop in each. Register operands, simple
addressing modes and conditions T and F take shorter paths. The 68020 and later also have changes to instruction
timing and fetches. On the 68040 and 68060 a cached fetch with translation off skips the MMU lookup. On the 68030 with
translation on, a page that was used before and an operand that takes one bus cycle take shorter paths.

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68000 | -7.6% | -8.8% | -5.9% |
| 68010 | -5.3% | -6.3% | -4.3% |
| 68020 | -9.7% | -11.4% | -7.1% |
| 68020c | -5.5% | -5.6% | -2.2% |
| 68030 | -13.3% | -15.1% | -11.4% |
| 68030c | -10.2% | -10.4% | -7.5% |
| 68030m | -17.5% | -13.5% | -10.4% |
| 68040 | -4.3% | -5.4% | -0.9% |
| 68040c | -13.2% | -13.3% | -8.8% |
| 68040m | -3.4% | -4.5% | -1.2% |
| 68040cm | -3.6% | -3.7% | -1.1% |
| 68060 | -8.5% | -9.6% | -7.8% |
| 68060c | -13.7% | -13.8% | -11.9% |
| 68060m | -6.5% | -8.0% | -6.7% |
| 68060cm | -7.2% | -7.2% | -6.1% |

### The 68060 in a build

Adding `YAC68K_WITH_68060` to the sources of 1.2.1, with the other options unchanged:

| Build before adding the 68060 | Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | --- | ---: | ---: | ---: |
| 68000 only | 68000 | +0.2% | +0.3% | +2.9% |
| 68010 to 68040 | 68000, 68010 | +0.1 to +0.2% | +0.2 to +0.3% | +0.1 to +0.2% |
| 68010 to 68040 | 68020, 68030 (each form) | 0.0 to +0.1% | 0.0 to +0.1% | 0.0 to +0.1% |
| 68010 to 68040 | 68040 (each form) | 0.0% | 0.0 to +0.1% | +0.5 to +0.8% |

`run()` checks the model once per call, `step()` once per instruction ([CPU model](../README.md#cpu-model)).

### Against 1.1.0

All three builds enable just the 68010 and 68020 in addition to the 68000. The mixed loop takes the same
number of emulated cycles per instruction in each build, so the fixed-cycle runs do the same work.

#### 1.2.0 against 1.1.0

The measurements published with 1.2.0 used 300 million emulated cycles per run.

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68000 | -4.2% | -7.0% | -3.5% |
| 68010 | -2.9% | -2.8% | -0.1% |
| 68020 | -25.6% | -24.3% | -20.1% |

Compared with the code before work on the 68060 began, the 1.2.0 measurements showed 3 to 28% more host
instructions per emulated instruction on the 68030 for its timing (#276) and bus error frames (#140), and
5 to 28% more on the 68040 for its timing (#261). Both models track overlapping stages, writes and fetches.
See [Time of the 68030](../README.md#time-of-the-68030) and [Time of the 68040](../README.md#time-of-the-68040).

#### 1.2.1 against 1.1.0

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68000 | -11.8% | -15.4% | -9.3% |
| 68010 | -8.0% | -8.8% | -4.4% |
| 68020 | -32.7% | -32.9% | -25.6% |

### The models side by side

Host instructions per emulated instruction in the all-model build. The cpi column is the mean over the first
million instructions of the mixed loop, rounded here to two decimals. The other columns use the unrounded mean.

| Model | cpi | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: | ---: |
| 68000 | 8.28 | 120 | 95 | 149 |
| 68010 | 8.00 | 162 | 139 | 208 |
| 68020 | 5.85 | 282 | 241 | 323 |
| 68020c | 4.71 | 214 | 204 | 286 |
| 68030 | 5.71 | 323 | 283 | 365 |
| 68030, with block memory | 5.71 | 332 | 53 | 365 |
| 68030c | 4.07 | 292 | 255 | 337 |
| 68030c, with block memory | 4.07 | 302 | 60 | 337 |
| 68030m | 5.71 | 443 | 322 | 404 |
| 68040 | 2.86 | 350 | 273 | 369 |
| 68040c | 1.86 | 363 | 358 | 453 |
| 68040m | 2.86 | 523 | 375 | 470 |
| 68040cm | 1.86 | 472 | 468 | 566 |
| 68060 | 6.29 | 432 | 357 | 435 |
| 68060c | 2.29 | 424 | 420 | 507 |
| 68060c, with block memory | 2.29 | 67 | 42 | 507 |
| 68060m | 6.29 | 640 | 479 | 556 |
| 68060cm | 2.29 | 552 | 549 | 634 |
| 68060cm, with block memory | 2.29 | 67 | 42 | 635 |

### Memory

Object sizes in bytes. The 64-bit host is macOS arm64. The 32-bit target is ARM Cortex-M3 with
`arm-none-eabi-g++` and the `jmp_buf` of [the bare-metal test](../tests/baremetal/baremetal_setjmp.h).
Alignment and the size of `jmp_buf` depend on the target. On i386, 64-bit integers require only 4-byte
alignment. With the macOS SDK's 72-byte `jmp_buf`, `sizeof(Cpu)` on i386 is 6,212 bytes. Library sizes are for
the macOS Release builds above (1 KB = 1,000 bytes).

| | 1.1.0 | now |
| --- | ---: | ---: |
| `sizeof(Cpu)`, 64-bit host | 9,656 | 10,688 |
| `sizeof(Cpu)`, 32-bit host | 5,240 | 6,168 |
| `sizeof(M68040Unit)` / `sizeof(M68040Fpu)`, 64-bit host | - | 12,776 / 344 |
| `sizeof(M68040Unit)` / `sizeof(M68040Fpu)`, 32-bit host | - | 12,248 / 336 |
| `sizeof(M68060Unit)` / `sizeof(M68060Fpu)`, 64-bit host | - | 24,136 / 192 |
| `sizeof(M68060Unit)` / `sizeof(M68060Fpu)`, 32-bit host | - | 23,592 / 184 |
| `libyac68k.a`, 68000 only | 331 KB | 351 KB |
| `libyac68k.a`, 68000 only with the 68060 | - | 2,277 KB |
| `libyac68k.a`, every model | 1,122 KB | 4,836 KB |
| `libyac68k.a`, every model but the 68060 | - | 2,910 KB |

The blocks of decoded instructions are a large part of the code. On ARM Cortex-M3 (GCC, `-O2`):

| | code of the blocks | the core with that model, all code | most of it |
| --- | ---: | ---: | --- |
| 68030 | 446 KB | 734 KB | `rd()`, instructions with an operand in memory and a register: 201 KB; `mm()`, MOVE from memory to memory: 69 KB |
| 68060 | 1,042 KB | 1,260 KB | `moveToM()`, `toMem()`, `toD()` and `toA()`: 728 KB |

These are templates, with a function for each operation, size and addressing mode.

A program that does not call `Cpu::setBlockMemory()` (68030) or `M68060Unit::setBlockMemory()` (68060) is linked without
them if unused sections are removed (`-ffunction-sections` with `--gc-sections`, or `-dead_strip` on macOS): the code of
a small program with the 68060 is 198 KB then, and 1,261 KB with the call (GCC; with Clang 254 KB and 1,215 KB). CI
checks this for both models (`make -C tests/baremetal check-without-blocks MODELS=-DYAC68K_WITH_68060`, or `_68030`).
The library has them in every build with the model; those of the 68060 make it 1.5 MB larger since 1.2.1. A build
without the 68030 has 164 bytes more for its blocks.

In 1.2.1, with Apple Clang, the `__text` section of `m68k.cpp.o` grew from 110,840 to 118,452 bytes (+6.9%) for the 68000 alone and
from 1,191,888 to 1,263,112 bytes (+6.0%) for all models, compared with 1.2.0. On Linux arm64 with
GCC 14.2 (`-std=c++11 -O3 -DNDEBUG -fno-exceptions -fno-rtti`), the `text` size reported by GNU `size` for
the same object fell from 145,842 to 144,538 bytes (-0.9%) and from 1,474,927 to 1,456,263 bytes (-1.3%)
respectively. The two tools count different sections, so compare builds within each toolchain.

The FPUs of the 68040 and 68060 are libraries of their own, `libyac68k_fpu_040.a` (45 KB) and `libyac68k_fpu_060.a`
(42 KB). The `M68040Unit` and `M68060Unit` hold the ATCs and the caches; a program that has no 68040 or 68060 does not
need them, and `sizeof(Cpu)` is the same in every build. Each model adds its opcode table in `.bss`, 128 KB and a few
KB more, the 68060 another 205 KB (above).
