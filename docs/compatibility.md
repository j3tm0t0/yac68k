# Compatibility

What may change between versions from 1.0 on. Before 1.0 (0.x), any minor version may change the API.

> **Draft.** The points marked *Open* are decided before 1.0 (#7).

## Two kinds of behaviour

- The **host API**: the types, functions and callbacks your code uses, what they do, and the build interface.
- The **emulated behaviour**: what the 68000 does in the emulation. The cycles of each instruction and exception, the
  registers and flags, and the order and timing of the bus accesses.

The README documents both. The rules below treat them differently: a change of the emulated behaviour that makes the
core closer to the hardware is not a major change, even where the README described the old behaviour.

## Version numbers

Versions are `MAJOR.MINOR.PATCH`.

- **Major**: a change of the host API that can stop a correct program from building, or make it do something else
  (list below).
- **Minor**: new features, and changes of the emulated behaviour. The changelog lists each change of the emulated
  behaviour under "Behaviour".
- **Patch**: fixes that change neither the host API nor the emulated behaviour: build fixes, documentation, fixes for
  crashes or undefined behaviour, and code that did not do what the README or the header says.

`find_package(yac68k 1.2)` accepts 1.2.0 and every later 1.x, not 2.0. If your program depends on exact results, for
example to replay recorded input, fix the version: `find_package(yac68k 1.2.3 EXACT)`, or a tag with `FetchContent`.

## The host API

- The types, functions and constants in `include/yac68k/`, except `m68k::detail` and what the header marks as internal.
- What the README and the header comments say about them.
- The build interface: the CMake target `yac68k::yac68k`, the `YAC68K_*` CMake options, the variables of
  `yac68k.cmake` and `yac68k.mk`, the macros `YAC68K_SETJMP_HEADER`, `YAC68K_SETJMP`, `YAC68K_LONGJMP` and
  `YAC68K_LAUNDER`, C++11 as the minimum, and the compilers that CI tests.

Not part of it: `m68k::detail`, the files in `src/` and their names, the test and bench programs, and the
SingleStepTests baselines.

Only source compatibility is kept, not binary compatibility. The size and layout of `Cpu`, `Bus`, `Registers` and
`CpuState` may change in a minor version. Build the library with the same compiler, the same C++ version and the same
`YAC68K_*` definitions as your program. With `find_package`, this means the installed library too.

Source compatibility holds for code that uses the API as documented. It does not cover code that:

- initializes `Registers` or `CpuState` by position, or takes them apart with structured bindings (fields may be
  added);
- depends on the size of a yac68k type;
- has a method in a class derived from `Bus` with the same name as a method that a later version adds.

## Changes that need a major version

- Removing or renaming a public type, function, constant or field.
- Changing the parameters, return value or meaning of a public function, or what a `Bus` callback must do.
- A new `Bus` method without a default, or with a default that does something else than before.
- Changing a default: the CPU model (68000), the default `Bus` methods (for example `tasRead()` calls `read8()`), or a
  CMake option.
- Raising the minimum C++ version or the minimum CMake version, dropping a compiler that CI tests, or needing
  exceptions, RTTI, the heap or other parts of the C++ library in the core.
- Removing a way to add the library (`add_subdirectory`, `FetchContent`, `find_package`, `yac68k.cmake`,
  `yac68k.mk`, the source files).
- A change of `CpuState` that the [saved states](#saved-states) rules do not allow in a minor version.

## Changes in a minor version

- New types, functions and CPU models.
- New `Bus` methods with a default that keeps the old behaviour.
- New fields in `Registers`, where 0 means the old behaviour. Value-initialize a `Registers` that you fill yourself
  (`m68k::Registers r{};`), or start from `getRegisters()`.
- New fields in `CpuState`, under the [saved states](#saved-states) rules.
- New source files. Use the variables of `yac68k.cmake` / `yac68k.mk`, or all of `src/*.cpp`, not a list of your own.
- Changes of the emulated behaviour.

## Saved states

`CpuState::VERSION` counts the changes of `CpuState`: fields added, removed, or changed in meaning. It is separate
from the library version, and it changes only in a minor or major version. The changelog lists each value and what
changed.

How the struct is written to a file is up to you (writing it as raw memory depends on the compiler). If you write the
fields one by one, add `static_assert(m68k::CpuState::VERSION == 2, "...")` (with the current value) next to that
code. A new field then stops the build, instead of being left out of your files.

Today `loadState()` accepts only the current `VERSION`. The changelog says how to convert an older state by hand.
Under this rule, every change of `VERSION` needs a major version, because older save files stop loading.

*Open*, for 1.0 (needs a change in `loadState()`):

- `loadState()` also accepts every older `VERSION` of the same major version. You fill the fields that the older
  version had and set `version` to the value the state was saved with. Fields that the older version did not have get
  the values that the changelog gives.
- A minor version may then add a field or change a meaning only if the conversion needs nothing but the state. The
  conversion from version 1 to 2, which reads memory, would need a major version.
- States from before 1.0 are not accepted. The changelog says how to convert them.

In every case:

- `loadState()` rejects a `VERSION` higher than its own.
- A major version may stop accepting older states. The changelog then says how to convert them.
- A state saved by one version and loaded into a later one continues with the later version's emulated behaviour. It
  is the same CPU state, not a promise of the same results afterwards.
