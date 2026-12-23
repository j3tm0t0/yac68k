# Changelog

Changes that users of the library can see. The version rules are in [docs/compatibility.md](docs/compatibility.md);
how a version is released is in [docs/release.md](docs/release.md).

## Unreleased

## 0.1.0 (not tagged)

The first version. It was never tagged: it is the state of `main` before 1.0.

- A cycle-counting MC68000 core: the whole instruction set with the cycles of each instruction and the prefetch,
  bus and address errors, double fault, trace, interrupts (autovectored, vectored, spurious, level 7 edge), STOP,
  RESET, and the other exceptions.
- Every bus access is a call to a `m68k::Bus` method, except for memory mapped as a fast page.
- `saveState()` / `loadState()` with `m68k::CpuState`.
- All 317,500 tests of SingleStepTests/m68000 pass. Where the core differs from the manual, the README lists it.
- No C++ exceptions, RTTI or heap. C++11. Replaceable `setjmp` / `longjmp` for targets without a libc.
- Ways to add it: `add_subdirectory`, `FetchContent`, `find_package` after `cmake --install`, `yac68k.cmake`,
  `yac68k.mk`, or the source files. While the version is 0.x, `find_package` accepts only the same minor version.
- CI: GCC and Clang on Linux (amd64, arm64) and macOS (arm64), MSVC and clang-cl on Windows, and a bare-metal build
  for ARM Cortex-M3 run on QEMU.

### `CpuState` versions

`CpuState::VERSION` counts changes of `CpuState`. It is not the library version. `loadState()` accepts only the
current value.

| | Version 1 | Version 2 (since #11) |
|---|---|---|
| `pc` while stopped | the instruction after STOP | the same |
| `ird`, `irc` while stopped | the two words at `pc` | the STOP opcode (`0x4E72`) and its immediate, the two words at `pc - 4` |
| not stopped | - | no change in meaning |

To convert a version 1 state: if `stopped` is set, load `ird` / `irc` from the words at `pc - 4` and `pc - 2`; then
set `version` to 2.
