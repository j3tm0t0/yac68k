# Releasing

How to release a version. The version rules are in [compatibility.md](compatibility.md).

## Checklist

1. Choose the version from the "Unreleased" part of [CHANGELOG.md](../CHANGELOG.md) and the rules in
   [compatibility.md](compatibility.md). For a major version, also do the [README trial](#readme-trial) first.
2. In one pull request:
   - Change the version in every place in the [table below](#where-the-version-is).
   - Rename "Unreleased" in the changelog to the version and the date, and start a new empty "Unreleased".
   - Compile the Quick start code of the README by hand (CI does not compile the README).
3. Merge it when CI and the reviews pass.
4. Tag the merge commit on `main`, after `ci-ok` and `baremetal-ok` have passed on that commit. Pushing a tag does not
   run CI: the workflows run only for pull requests and pushes to `main`.

   ```sh
   git tag -a v1.0.0 <commit> -m "yac68k 1.0.0"
   git push origin v1.0.0
   ```

5. Make a GitHub release from the tag, with the changelog part of that version as the text.
6. In an empty directory, build a small program with `FetchContent` and `GIT_TAG v1.0.0`, as in the README.

## Where the version is

`project(yac68k VERSION ...)` in `CMakeLists.txt` is the only place the build reads. The others are text and tests
that must agree with it. After the change, `git grep -nE '0\.x|\b0\.[0-9]+\b'` (with the old version) should find
nothing that is left over.

| Place | What to change |
|---|---|
| `CMakeLists.txt`, `project(yac68k VERSION ...)` | The version. `yac68kConfigVersion.cmake` is made from it. |
| `CMakeLists.txt`, comment `find_package(yac68k 0.1 REQUIRED)` | The new `MAJOR.MINOR`. |
| `README.md`, the `find_package(yac68k 0.1 REQUIRED)` example | The new `MAJOR.MINOR`. |
| `tests/consumer/find_package/CMakeLists.txt`, default of `YAC68K_REQUIRED_VERSION` | A version that the new one is compatible with: the new `MAJOR.MINOR`. |
| `tests/consumer/run.sh`, the check that an incompatible version is rejected (`-DYAC68K_REQUIRED_VERSION=0.2`) and its message | A version the new one must reject: the next minor while 0.x, the next major from 1.0 on (2.0 for 1.x). |
| `CHANGELOG.md` | The heading of the new version. |

Once, for 1.0:

| Place | What to change |
|---|---|
| `README.md`, the status line and the paragraph about 0.x under `find_package` | Say that the API follows [compatibility.md](compatibility.md), and that `find_package` accepts the same major version. |
| `CMakeLists.txt`, the comment on `YAC68K_COMPATIBILITY` | Nothing in the code: it already uses `SameMajorVersion` from 1.0. Check that the comment still reads true. |
| `include/yac68k/m68k.h`, comments that say "0.x" | What stays internal after 1.0. |
| `tests/consumer/run.sh`, the comment above the incompatible-version check | From 1.0, another major version is not compatible. |
| `docs/compatibility.md` | Remove the "Draft" note when the open points are decided. |

Checked once by hand: with only `project(yac68k VERSION 1.0.0)` changed, `tests/consumer/run.sh` fails, because the
consumer still asks for 0.1. With the two `tests/consumer` changes above (1.0, and 2.0 rejected), it passes.

Not the library version, and not changed by a release: `CpuState::VERSION` (changes only with `CpuState`, see
[compatibility.md](compatibility.md#saved-states)), `cmake_minimum_required`, the LLVM version of the coverage job,
and the SingleStepTests commit in `tests/sst/fetch.sh`.

## What CI checks

Both workflows run for every pull request and every push to `main`. Branch protection requires `ci-ok` and
`baremetal-ok`, which pass only when every other job of their workflow passed.

| Job | Platforms | Checks |
|---|---|---|
| `build` | Linux amd64, Linux arm64, macOS arm64 (default compilers) | Release build; unit tests (fails if a test is skipped); the bench runs; every way of adding the library, including that `find_package` rejects an incompatible version (`tests/consumer/run.sh`); the core and the examples as C++11 with `-Wall -Wextra -Werror`, and the tests as C++11 (syntax only); a build and test run with `YAC68K_SETJMP_HEADER` |
| `sst` | GCC and Clang on Linux amd64 and arm64, Apple Clang on macOS arm64 | Unit tests; SingleStepTests/m68000, which fails when a file's pass count, or that of its bus order or timing, falls below the baselines in `tests/sst/` |
| `coverage` | Linux, LLVM 18 | Fails when a line, branch or opcode is not covered and `tests/coverage/gaps.txt` does not list it |
| `windows` | MSVC and clang-cl | Release build; unit tests; the bench, with the test code built with `/EHsc` and with `/EHs-c-`. SingleStepTests do not run here. |
| `arm-cortex-m3` (Bare metal) | GCC and Clang, C++11 and C++17, on amd64 and arm64 hosts | Build without a libc; fails if the core needs a symbol from outside other than `setjmp`, `longjmp`, `memset`, `memcpy` and libgcc's integer division; runs a small program on QEMU and checks its output |

CI does not check: that the tag matches `project(yac68k VERSION ...)`, the changelog, or the code in the README.

## README trial

Before a major version (and before 1.0), someone who has seen neither the source nor this project writes a small
emulator from `README.md` and the header alone. What got in the way is fixed in the README or the header before the
release.

Plan for 1.0. Run it after the public API changes of #7 are merged, not before.

- **Who.** A new agent with no context from this project (not a copy of an agent that worked on it), or a person who
  has not seen the code.
- **What it gets.** An empty directory outside the repository with `README.md`, `include/yac68k/m68k.h`, and yac68k
  built and installed with `cmake --install` into a prefix. No access to the repository, `docs/`, the examples or the
  web. The Quick start uses `FetchContent`, which would fetch the sources, so the task says to use `find_package`
  with the installed prefix. Links from the README to `docs/` or `examples/` are not followed; each one it wanted is
  a finding.
- **The task.** Emulate an invented board, given as a hardware description:
  - a 68000 at 8 MHz;
  - 64 KB ROM at `$000000` (contents from a file, writes give a bus error);
  - 256 KB RAM at `$100000`;
  - a serial port: writing a byte to `$E00001` prints it, the status byte at `$E00003` always reads "ready";
  - a timer: a word written to `$E00010` is its period in CPU cycles; at the end of each period it requests
    interrupt level 4, with the vector number written to `$E00013`; the interrupt acknowledge clears the request;
  - writing to `$E00020` ends the emulation;
  - every other address gives a bus error.

  It must map RAM and ROM as fast pages, run the ROM, print what the ROM prints, print the cycle count at the end,
  and check that saving the state in the middle and loading it again gives the same output and cycle count.
- **The ROM.** Prepared beforehand, with a listing: prints a line, starts the timer, waits for some interrupts with
  STOP, reads an unmapped address once and counts the bus error in its handler, prints the counts and ends. Its
  expected output and cycle count come from a reference program written by someone who knows the API, and are not
  given to the trial.
- **Pass.** The output and the cycle count match the reference, and the state check passes.
- **What it reports.** Besides the program: every point where it had to guess, every question it would have asked,
  every compile or run error caused by the documents, and what it looked for and did not find. These are the result
  of the trial, more than whether it passes.
- **After.** Fix the README and the header for each point. If the fixes are large, run the trial again with another
  new agent.
