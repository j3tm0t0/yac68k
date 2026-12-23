# Compatibility

What may change between versions from 1.0 on. Before 1.0 (0.x), any minor version may change the API.

> **Draft.** The points marked *Open* depend on the public API review for 1.0 (#7) and are decided there.

## Version numbers

Versions are `MAJOR.MINOR.PATCH`.

- **Major**: a change that can stop a correct program from building, or change what it does without a change on its
  side (list below).
- **Minor**: new features, and changes of the emulated behaviour (cycles, flags, bus accesses) that make the core
  closer to the hardware.
- **Patch**: fixes that change neither the API nor the emulated results: build fixes, documentation, and fixes for
  crashes or undefined behaviour in the core.

`find_package(yac68k 1.2)` accepts 1.2.0 and later 1.x versions, not 2.0.

## The public API

The public API is:

- the types, functions and constants in `include/yac68k/` that the header documents as public (*Open*: which members
  of `m68k::Cpu` stay public);
- the behaviour the README and the header comments describe;
- the build interface: the CMake target `yac68k::yac68k`, the `YAC68K_*` CMake options, the variables of
  `yac68k.cmake` and `yac68k.mk`, the `YAC68K_SETJMP_HEADER` hook, and C++11 as the minimum.

Not part of it: members the header marks as internal, the names of the files in `src/`, the test and bench programs,
and the SingleStepTests baselines.

Only source compatibility is kept, not binary compatibility. The size and layout of `Cpu`, `Bus` and `CpuState` may
change in a minor version. Build yac68k together with your program, with the same compiler and flags (CMake does
this for you).

## Changes that need a major version

- Removing or renaming a public type, function, constant or field.
- Changing the parameters, return value or meaning of a public function, or the meaning of a `Bus` callback.
- A new `Bus` method without a default, or a default that behaves differently from before.
- Changing a default: the CPU model (68000), the default `Bus` methods (for example `tasRead()` calls `read8()`), or a
  CMake option.
- Raising the minimum C++ version, or needing exceptions, RTTI, the heap or other parts of the C++ library in the core.
- Removing a way to add the library (`add_subdirectory`, `FetchContent`, `find_package`, `yac68k.cmake`,
  `yac68k.mk`, the source files).
- `loadState()` no longer accepting a state that an earlier version of the same major version saved (see below).

## Changes in a minor version

- New types, functions and CPU models.
- New `Bus` methods with a default that keeps the old behaviour. A class derived from `Bus` that already has a method
  of the same name and signature would then override it, so new names are chosen to make this unlikely.
- New fields in `CpuState` or `Registers`.
- New source files. Use the variables of `yac68k.cmake` / `yac68k.mk`, or all of `src/*.cpp`, not a list of your own.
- Changes of the emulated behaviour: cycles, flags, the order or timing of bus accesses. The changelog lists each one
  under "Behaviour". If your program depends on exact results, for example to replay input or to compare with a
  recording, use the same version for recording and replaying.

## Saved states

`CpuState::VERSION` counts the changes of `CpuState` (fields added, removed, or changed in meaning). It is separate
from the library version. The changelog lists each value and what changed.

How the struct is written to a file is up to you (writing it as raw memory depends on the compiler). To read a state
saved by an older version, fill the fields that the older version had, and set `version` to the value it was saved
with.

Today `loadState()` accepts only the current `VERSION`, and the changelog says how to convert an older state by hand
(see version 1 to 2). From 1.0 on:

- *Open*: `loadState()` accepts every `VERSION` saved by an earlier version of the same major version. Fields that the
  older version did not have get the values the changelog gives. Without this, adding a field (for example for the
  68010) would make older save files fail to load, which would need a major version.
- `loadState()` rejects a `VERSION` newer than its own: an older library cannot load a state from a newer one.
- A major version may stop accepting older states. The changelog then says how to convert them.
- A state saved by one version and loaded into a later one continues with the later version's behaviour (cycles,
  flags). It is the same CPU state, not a guarantee of the same results afterwards.
