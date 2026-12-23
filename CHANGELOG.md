# Changelog

Changes that users of the library can see. The version rules are in [docs/compatibility.md](docs/compatibility.md);
how a version is released is in [docs/release.md](docs/release.md). From 1.0 on, each change of the emulated
behaviour (cycles, flags, the order or timing of bus accesses) gets its own line under "Emulated behaviour".

## Unreleased

Not in a release yet. These go into 1.0.

- A `Cpu` can no longer be copied or moved. To snapshot or duplicate a CPU, use `saveState()` and `loadState()`
  (#62).
- The internal members that were public in `Cpu` (data members whose names end in `_`, the bus access, addressing and
  instruction functions, the opcode table) are no longer part of `Cpu`. The CPU state is in `m68k::detail::CpuCore`,
  which is internal (#62).
- `YAC68K_LAUNDER(p)` can be defined, for a compiler without `__has_builtin` that claims GCC 7 or later but has no
  `__builtin_launder` ([docs/platforms.md](docs/platforms.md#compilers), #62).
- The comments in `src/` are in English (#50).

Coming with #65 (not merged yet):

- `m68k::Model`, `Cpu::setModel()`, `Cpu::modelAvailable()` and `Cpu::model()`. `Cpu(Bus*)` is still a 68000, and
  the 68000 is the only model available so far.
- `CpuState` version 3 adds `model`. To convert a version 2 state, set `model` to `m68k::Model::M68000`.
- `setModel()` and `loadState()` warn when their result is ignored (`YAC68K_NODISCARD`).
- `traceAtStart_` is removed.

## 0.1.0 (not tagged)

The first version: `main` up to commit `e231ac9` (#46). It was never tagged.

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

### `CpuState` versions

`CpuState::VERSION` counts changes of `CpuState`. It is not the library version. `loadState()` accepts only the
current value.

| | Version 1 | Version 2 (since #11) |
|---|---|---|
| `pc` while stopped | the instruction after STOP | the same |
| `ird`, `irc` while stopped | the two words at `pc` | the STOP opcode (`0x4E72`) and its immediate, the two words at `pc - 4` |

When the CPU is not stopped, nothing changed.

To convert a version 1 state: if `stopped` is set, load `ird` / `irc` from the words at `pc - 4` and `pc - 2`; then
set `version` to 2. This reads the memory saved with the state, so the STOP instruction must still be there.
