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
allocated). The tables of the 68020 and later models also keep the timing of each entry (10 bytes: 5 KB).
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

Each model that a build has costs memory, and a little speed for the others. The numbers below are host instructions
retired, from `yac68k_bench fixed bus|fast|step 300 MODEL` under `/usr/bin/time -l` (Apple Clang, arm64, Release),
which a busy machine disturbs far less than the time: runs of the same build differ by less than 0.05%. `bus` is
`run()` through the `Bus`, `fast` `run()` with fast pages, `step` `step()` with fast pages ([Tests](testing.md)).
`fixed` runs a number of emulated cycles, so two builds can be compared by it only if the model has the same cycles per
instruction in both; where they differ, the numbers are per emulated instruction. A plus is more host instructions,
that is slower. They are of the sources of 33006767, the last commit of #304 (the saved timing state of the 68060,
#295), with the `yac68k_bench` of #201, which adds `68060c` and `68060cm`; later changes of a model's code change its
numbers.

### The 68060 in a build

What adding `YAC68K_WITH_68060` costs the other models, against the same build without it:

| Build | Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | --- | ---: | ---: | ---: |
| 68000 only | 68000 | +0.0% | +0.1% | +2.6% |
| 68010 to 68040 | 68000, 68010 | +0.1 to +0.2% | +0.1% | 0.0 to +0.2% |
| 68010 to 68040 | 68020, 68030 (each form) | 0.0 to +0.1% | 0.0 to +0.2% | -0.1 to +0.1% |
| 68010 to 68040 | 68040 (each form) | 0.0 to +0.1% | 0.0 to +0.1% | +0.5 to +0.8% |

`run()` checks the model once per call, `step()` once per instruction; so `step()` pays for each model in the build,
2 to 3% on the 68000 in a build of the 68000 alone ([README](../README.md#cpu-model)).

### Against 1.1.0

A build with the 68010 and the 68020, as 1.1.0 had them, against 1.1.0 with the same options. The cycles per
instruction of the bench's program are the same in both (68000 8.28, 68010 8.00, 68020 5.86).

| Model | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: |
| 68000 | -3.2% | -5.9% | -2.7% |
| 68010 | -1.5% | -1.3% | +1.0% |
| 68020 | -8.3% | +0.2% | +0.5% |

The 68030 and the 68040 run more host instructions per emulated instruction than before the 68060 work began: the
68030 36 to 52% more, for its clocks (#276) and its bus error frames (#140), the 68040 22 to 30% more, for its clocks
(#261). Both follow the overlap of the chip's stages and the writes and fetches beside them ([Time of the
68030](../README.md#time-of-the-68030), [Time of the 68040](../README.md#time-of-the-68040)).

### The models side by side

Host instructions per emulated instruction, in a build with every model. `c` has the caches on, `m` the MMU with pages
of 4 KB. The forms of one model run the same program with other cycles per instruction (cpi), so compare them by this
table, not by `fixed`.

| Model | cpi | `run()`, through the Bus | `run()`, fast pages | `step()` |
| --- | ---: | ---: | ---: | ---: |
| 68000 | 8.28 | 126 | 103 | 157 |
| 68010 | 8.00 | 168 | 147 | 218 |
| 68020 | 5.86 | 381 | 357 | 434 |
| 68020c | 4.71 | 270 | 262 | 339 |
| 68030 | 5.71 | 487 | 464 | 542 |
| 68030c | 4.07 | 420 | 415 | 493 |
| 68030m | 5.71 | 560 | 425 | 503 |
| 68040 | 2.86 | 366 | 289 | 372 |
| 68040c | 1.86 | 423 | 419 | 502 |
| 68040m | 2.86 | 543 | 390 | 473 |
| 68040cm | 1.86 | 494 | 490 | 573 |
| 68060 | 6.29 | 650 | 577 | 659 |
| 68060c | 2.29 | 692 | 689 | 770 |
| 68060m | 6.29 | 858 | 700 | 782 |
| 68060cm | 2.29 | 780 | 776 | 858 |

### Memory

Sizes in bytes; 32-bit host is armv7 (on i386 `sizeof(Cpu)` is 6,184, as a 64-bit integer there needs only 4-byte
alignment). The libraries are those of the release build above (1 KB = 1,000 bytes).

| | 1.1.0 | now |
| --- | ---: | ---: |
| `sizeof(Cpu)`, 64-bit host | 9,656 | 10,656 |
| `sizeof(Cpu)`, 32-bit host | 5,376 | 6,264 |
| `sizeof(M68040Unit)` / `sizeof(M68040Fpu)`, 64-bit host | - | 12,688 / 344 |
| `sizeof(M68040Unit)` / `sizeof(M68040Fpu)`, 32-bit host | - | 12,172 / 264 |
| `sizeof(M68060Unit)` / `sizeof(M68060Fpu)`, 64-bit host | - | 22,984 / 192 |
| `sizeof(M68060Unit)` / `sizeof(M68060Fpu)`, 32-bit host | - | 22,464 / 148 |
| `libyac68k.a`, 68000 only | 331 KB | 343 KB |
| `libyac68k.a`, 68000 only with the 68060 | - | 796 KB |
| `libyac68k.a`, every model | 1,122 KB | 2,687 KB |
| `libyac68k.a`, every model but the 68060 | - | 2,233 KB |

The FPUs of the 68040 and 68060 are libraries of their own, `libyac68k_fpu_040.a` (45 KB) and `libyac68k_fpu_060.a`
(42 KB). The `M68040Unit` and `M68060Unit` hold the ATCs and the caches; a program that has no 68040 or 68060 does not
need them, and `sizeof(Cpu)` is the same in every build. Each model adds its opcode table in `.bss`, 128 KB and a few
KB more (above).
