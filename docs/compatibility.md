# Compatibility

What may change between versions. These rules hold from 1.0 on; before 1.0 (0.x), any minor version could change
the API.

yac68k keeps source compatibility, not binary compatibility: within a major version your code keeps compiling and
working, but you build it with the library again.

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
- **Minor**: new features, and changes of the emulated behaviour. The changelog gives each change of the emulated
  behaviour its own line, under the heading "Emulated behaviour".
- **Patch**: fixes that do not change the host API: build fixes, documentation, fixes for crashes or undefined
  behaviour, and code that did not do what the README or the header says. A patch changes the emulated behaviour only
  where the old behaviour contradicted the README or the header, and the changelog lists it under "Emulated
  behaviour" too.

`find_package(yac68k 1.4)` accepts 1.4.0 and every later 1.x, not 2.0. If your program needs identical results from
one build to the next, for example to replay recorded input, pin a tag (`GIT_TAG v1.2.3` with `FetchContent`) or ask
for the exact version (`find_package(yac68k 1.2.3 EXACT)`).

## The host API

- The types, functions and constants in `include/yac68k/`, except `m68k::detail` and what the headers mark as internal.
- What the README and the header comments say about them.
- The build interface: the CMake targets `yac68k::yac68k`, `yac68k::mc68881`, `yac68k::fpu_040` and `yac68k::fpu_060`,
  the `YAC68K_*` CMake options, the variables of `yac68k.cmake` and `yac68k.mk`, the macros `YAC68K_SETJMP_HEADER`,
  `YAC68K_SETJMP`, `YAC68K_LONGJMP`, `YAC68K_LAUNDER` and `YAC68K_NODISCARD`, C++11 as the minimum, and the compilers
  that CI tests.

Not part of it: `m68k::detail`, `m68k::fpu`, `include/yac68k/m68k_internal.h`, `include/yac68k/detail/`, the files in
`src/` and their names, the test and bench programs, and the SingleStepTests baselines.

The size and layout of `Cpu`, `Bus`, `BusClass`, `Registers`, `ControlRegisters`, `CpuState`, `M68040Unit`, `M68040Fpu`,
`M68060Unit`, `M68060Fpu`, `Mc68881`, `Mc68881State`, `FpuState`, `FpuExtended` and the other state and register structs
of the models (`CacheState`, `MmuState`, `Cache030State`, `Mmu040State`, `Cache040State`, `Fpu040State`, `Mmu060State`,
`Cache060State`, `Fpu060State`, `MmuRegisters`, `Mmu040Registers`, `Mmu060Registers`, `Control060Registers`,
`M68060FpuRegisters`) may change in a minor version, not in a patch version. Build the library with the same compiler,
the same C++ version and the same `YAC68K_*` definitions as your program. With `find_package`, this means the installed
library too.

The linker finds the usual mistake: a program that constructs a `Cpu` does not link with a library for which
`detail::CpuCore` (the state of the CPU inside `Cpu`) has another size or alignment, or `CpuState` another size, for
example because of another `jmp_buf`. (`Mc68881` does not depend on any of these settings.) It reports an undefined
constructor of `Cpu` with `LibraryBuiltWithOtherSettings` in its name; the numbers there are the program's. Other
differences are not detected, and neither are files of one program that were compiled with different settings.

Source compatibility holds for code that uses the API as documented. It does not cover code that:

- initializes `BusClass`, `Registers`, `ControlRegisters`, `CpuState`, `Translation`, `Mc68881State`, `FpuState`,
  `FpuExtended` or another of the structs above by position, or takes them apart with structured bindings (fields may be
  added);
- depends on the size of a yac68k type;
- has a method in a class derived from `Bus` with the same name as a method that a later version adds.

## In progress

Some models and parts of the API are in a release before they are finished, so that they can be tried. Until a
release declares them complete in the changelog, the rules of this document do not hold for them: a minor version may
change or remove them, and change their emulated behaviour, also where that would otherwise need a major version. They
are off by default (a CMake option) or used only by a model that is, so a program that does not use them is not
affected.

Nothing is in progress in 1.4. 1.1 had the 68020 and 68EC020 in progress; 1.2 declares them complete, and with them
the 68030, 68040 and 68060 and the API that only these models use:

- The 68020 and 68EC020: `Model::M68020`, `Model::M68EC020` and the CMake option `YAC68K_WITH_68020` (off by default).
- The 68030 and 68EC030: `Model::M68030`, `Model::M68EC030`, the CMake option `YAC68K_WITH_68030` (off by
  default), `MmuRegisters` with `Cpu::getMmuRegisters()` and `setMmuRegisters()`, `MmuState` and `Cache030State` with
  the functions that save and load them, and the 68030's bits of `ControlRegisters::cacr`.
- `Cpu::translate()` with `Translation`, `TranslationFault`, `TranslationSource` and `CacheMode`, and
  `Bus::peek32()`.
- The 68040, 68LC040 and 68EC040: `Model::M68040`, `Model::M68LC040`, `Model::M68EC040`, the CMake option
  `YAC68K_WITH_68040` (off by default), `Cpu::set68040()` with `M68040Unit` (`yac68k/m68040.h`) and `M68040Fpu`
  (`yac68k/m68040_fpu.h`), the library of the FPU (the CMake target `yac68k::fpu_040`, `YAC68K_FPU_040_SOURCES`,
  `YAC68K_FPU_040_SRCS`), `Mmu040Registers` with `Cpu::getMmu040Registers()` and `setMmu040Registers()`,
  `Cpu::hasDirtyCacheLines()`, `Cpu::cacheSnoopRead()` and `cacheSnoopWrite()`, and
  `Mmu040State`, `Cache040State` and `Fpu040State` with the functions that save and load them.
- The 68060, 68LC060 and 68EC060: `Model::M68060`, `Model::M68LC060`, `Model::M68EC060`, the CMake option
  `YAC68K_WITH_68060` (off by default), `Cpu::set68060()` with `M68060Unit` (`yac68k/m68060.h`) and `M68060Fpu`
  (`yac68k/m68060_fpu.h`) with `M68060FpuRegisters`, the library of the FPU (the CMake target `yac68k::fpu_060`,
  `YAC68K_FPU_060_SOURCES`, `YAC68K_FPU_060_SRCS`), `Mmu060Registers` with `Cpu::getMmu060Registers()` and
  `setMmu060Registers()`, `Control060Registers` with `Cpu::getControl060Registers()` and `setControl060Registers()`, and
  `CpuState::interruptHeld`.
- For the 68030, 68040 and 68060: `Bus::cacheInhibit()`, `BusClass::cacheInhibit` and `BusClass::termination`.
- What only these models use:
  - `Bus::read32()`, `Bus::write32()`, `Bus::portWidth()` and `Bus::busLock()`, and the calls of `cpuSpaceRead()` and
    `cpuSpaceWrite()` that the 68020 and later make (BKPT, MOVES with function code 7, CALLM and RTM, the coprocessor
    interface);
  - the extension block: `Cpu::extensionSize()`, `setExtension()`, `setBusClass()`, `setPageClass()`,
    `setFastPage32()` (for the pages above the first 256; below, it does what `setFastPage()` does), `BusClass`
    and `WaitStates`;
  - the instruction cache: `CacheState`, `Cpu::saveCacheState()`, `loadCacheState()` and `setCacheDisabled()`;
  - the fields `cacr`, `caar`, `msp` and `isp` of `ControlRegisters`;
  - `Mc68881::cpuSpaceRead()` and `Mc68881::cpuSpaceWrite()` (the MC68881 on the 68020's bus).
- The fields of `CpuState` that only the 68020 and later use. A state that 1.1 saved from a 68020 or 68EC020 (version 5)
  is not covered by the [saved states](#saved-states) rules; 1.2 still accepts it.

The 68000, the 68010 (with `YAC68K_WITH_68010`, off by default), the later models and the MC68881 / MC68882 as a
peripheral are complete, and the rules hold for them.

## Changes that need a major version

- Removing or renaming a public type, function, constant or field.
- Changing the parameters, return value or meaning of a public function, or what a `Bus` callback must do.
- A new `Bus` method without a default, or with a default that does something else than before.
- Changing a default: the CPU model (the 68000), the default `Bus` methods (for example `tasRead()` calls
  `read8()`), or a CMake option.
- Raising the minimum C++ version or the minimum CMake version, dropping a compiler that CI tests, or needing
  exceptions, RTTI, the heap or other parts of the C++ library in the core.
- Removing a way to add the library (`add_subdirectory`, `FetchContent`, `find_package`, `yac68k.cmake`,
  `yac68k.mk`, the source files).
- A change of `CpuState`, `Mc68881State` or `FpuState` that the [saved states](#saved-states) rules do not allow in a
  minor version.

## Changes in a minor version

- New types, functions and CPU models.
- New `Bus` methods with a default that keeps the old behaviour.
- New fields in `Registers`, where 0 means the old behaviour, for registers that all models have. Registers of later
  models go into separate structs (see [CPU models](#cpu-models)). Value-initialize a `Registers` that you fill
  yourself (`m68k::Registers r{};`), or start from `getRegisters()`.
- New fields in `ControlRegisters`, for the registers that MOVEC reaches on later models. Each field has a default
  member initializer that means the old behaviour on the models that existed before the field. On a model that has
  the register, the field is that register: ISP and MSP of the 68020 have no value that means "as before". Read the
  struct with `getControlRegisters()`, change it, and write it back.
- New fields in `BusClass`, with a default member initializer that keeps the old behaviour.
- New fields in `CpuState`, `Mc68881State` or `FpuState`, under the [saved states](#saved-states) rules.
- New source files. Use the variables of `yac68k.cmake` / `yac68k.mk`, or all of `src/*.cpp`, not a list of your own.
  `src/*.cpp` also has the sources of peripherals such as the MC68881, which a program without them does not need.
- Changes of the emulated behaviour.

## Saved states

`CpuState::VERSION` counts the changes of `CpuState`: fields added, removed, or changed in meaning. It is separate
from the library version. It changes only in a minor or major version, and the changelog lists each value and what
changed. The same rules hold for `Mc68881State` with the `FpuState` in it, and the text below means them too:

| State | First `VERSION` covered |
|---|---|
| `CpuState` | 4, from 1.0 |
| `Mc68881State` | 1, from 1.1 |
| `FpuState` | 1, from 1.1 |
| `CacheState`, `MmuState`, `Cache030State` | 1, from 1.2 |
| `Mmu040State`, `Cache040State`, `Fpu040State` | 1, from 1.2 |
| `Mmu060State`, `Cache060State`, `Fpu060State` | 1, from 1.2 |

`VERSION` increases at most once per release. All changes of `CpuState` between two releases share one new value,
so each new `VERSION` comes with one release. A state saved by a build of `main` between two releases may already carry
the new value without all of the release's fields, and these rules do not cover it.

### Storing a state

How a state is written to a file is up to you. Write the fields one by one, together with `version`, and read them
back the same way. Do not write the struct as raw memory: its layout depends on the compiler, and a struct written by
an older build cannot be read into the struct of a newer one, because fields may be added. Next to your code that
writes and reads the fields, add `static_assert(m68k::CpuState::VERSION == N, "...")` with the current value. A new
field then stops the build, so it is not left out of your files.

### Loading older states

`loadState()` accepts a state saved by any earlier release with the same major version. To load one, fill
the fields that its `VERSION` had, leave the others value-initialized (`m68k::CpuState s{};`), and set `version` to
the value it was saved with.

- The first `VERSION` covered is the one in the table. `CpuState`s with an earlier `VERSION`, from before 1.0, are not
  accepted. The changelog says how to convert them by hand.
- A new field needs a value that means "as before". `loadState()` gives it that value for older states, so the
  conversion needs nothing but the state. A change that cannot be converted from the state alone, such as the change
  from version 1 to 2 (it reads memory), needs a major version.
- `loadState()` rejects a `VERSION` higher than its own.
- A major version may stop accepting older states. The changelog then says how to convert them.
- A state saved by one version and loaded into a later one continues with the later version's emulated behaviour. It
  is the same CPU state, not a promise of the same results afterwards.

1.0.0 ships `VERSION` 4. 1.1.0 ships 5 and also accepts 4. 1.2.0 ships 6, where the later models add their fields, and
accepts 4 and 5. 1.3.0 ships `Cache060State` `VERSION` 2 and also accepts 1.

### CPU models

These rules also hold for the 68010 and later models:

- A state names the CPU model it was saved from (`CpuState::model`). `loadState()` switches the `Cpu` to that model,
  and returns false and changes nothing if the build does not have it (`Cpu::modelAvailable()`).
- The few registers that the 68010 adds (VBR, SFC, DFC) are fields of `CpuState` itself, so that `saveState()` is
  complete for the 68010. On the 68000 they are 0.
- `Registers` does not grow for the registers of later models. Code written for the 68000 may fill a `Registers`
  field by field without value-initializing it, and would then set those registers by accident.
- The registers that MOVEC reaches (VBR, SFC, DFC, and on later models CACR, CAAR, MSP, ISP and so on) are fields of
  `ControlRegisters`, read and written with `getControlRegisters()` / `setControlRegisters()`. Its fields have
  defaults, so adding one is a minor change.
- The FPU, the MMU and the contents of the caches get structs of their own, each with its own `VERSION` and the same
  rules. `Mc68881State` is the first one. It contains a `FpuState`, and its `VERSION` changes whenever that of
  `FpuState` does, so one `static_assert` is enough. For an older state, fill in both `version` fields as saved. Its
  model is fixed when the object is constructed, so `loadState()` rejects the state of the other model.
