# Releasing

How to release a version. The version rules are in [compatibility.md](compatibility.md).

## Checklist

1. Choose the version from the "Unreleased" part of [CHANGELOG.md](../CHANGELOG.md) and the rules in
   [compatibility.md](compatibility.md). For a major version, do the [README trial](#readme-trial) first.
2. In one pull request:
   - Change the version in every place in the [table below](#where-the-version-is).
   - Rename "Unreleased" in the changelog to the version and the date, and start a new empty "Unreleased".
   - Compile the Quick start code of the README by hand. CI does not compile the README.
   - Run `tests/mutation/run.py` ([testing.md](testing.md#mutation-check)); it must end with `PASS`. CI runs only its
     `--check`, which makes no mutation and only warns about entries that no longer fit the source.
3. Merge it when CI and the reviews pass.
4. Wait until `ci-ok` and `baremetal-ok` have passed on the merge commit on `main`. Pushing a tag does not run CI: the
   workflows run only for pull requests and pushes to `main`.
5. In an empty directory, build a small program with `FetchContent` and `GIT_TAG <the merge commit>`, as in the
   README.
6. Tag the merge commit and push the tag:

   ```sh
   git tag -a v1.0.0 <commit> -m "yac68k 1.0.0"
   git push origin v1.0.0
   ```

   Do not move a tag after it is pushed. If it is wrong, release a new patch version.
7. Make a GitHub release from the tag, with the changelog part of that version as the text.

## Where the version is

`project(yac68k VERSION ...)` in `CMakeLists.txt` is the only place the build reads. The other places are text and
tests that must agree with it.

| Place | What to change |
|---|---|
| `CMakeLists.txt`, `project(yac68k VERSION ...)` | The version. `yac68kConfigVersion.cmake` is made from it. |
| `CMakeLists.txt`, the comment `find_package(yac68k 0.1 REQUIRED)` | The new `MAJOR.MINOR`. |
| `README.md`, the example `find_package(yac68k 0.1 REQUIRED)` | The new `MAJOR.MINOR`. |
| `README.md`, "(0.1.x for 0.1)" under `find_package` | The new version. |
| `tests/consumer/find_package/CMakeLists.txt`, `YAC68K_REQUIRED_VERSION`: the default and the "0.2" in its help text | The new `MAJOR.MINOR`, and the version that `run.sh` rejects. |
| `tests/consumer/run.sh`, the check that an incompatible version is rejected: `-DYAC68K_REQUIRED_VERSION=0.2`, the directory and log names, the message | A version that the new one must reject: the next minor while 0.x, the next major from 1.0 on (2.0 for 1.x). |
| `CHANGELOG.md` | The heading of the new version. |

Once, for 1.0:

| Place | What to change |
|---|---|
| `README.md`, the status line and the paragraph about 0.x under `find_package` | Say that the API follows [compatibility.md](compatibility.md), and that `find_package` accepts the same major version. |
| `CMakeLists.txt`, the comment above `YAC68K_COMPATIBILITY` | Nothing in the code: it already uses `SameMajorVersion` from 1.0. Check that the comment is still true. |
| `tests/consumer/run.sh`, the comment above the incompatible-version check | From 1.0, another major version is not compatible. |
| `docs/compatibility.md` | Remove the note that the rules take effect with 1.0. |

Then search for the old version and for "0.x": `git grep -nE '0\.x|0\.[0-9]+'` for 0.x versions (`\b` does not
work in `git grep -E` on every system). What is left should be only the older changelog entries, the examples in this
file, the sentences about 0.x in `docs/compatibility.md` and in the comment above `YAC68K_COMPATIBILITY` in
`CMakeLists.txt`, and numbers that are not versions (`0.0` in `1.0.0`, and in `tests/sst/sst_runner.cpp`).

Checked once by hand: with only `project(yac68k VERSION 1.0.0)` changed, `tests/consumer/run.sh` fails, because the
consumer still asks for 0.1. With the consumer at 1.0 and 2.0 as the rejected version, it passes.

Not the library version, and not changed by a release: `CpuState::VERSION` (it changes only with `CpuState`, see
[compatibility.md](compatibility.md#saved-states)), `cmake_minimum_required`, the LLVM version of the coverage job,
and the SingleStepTests commit in `tests/sst/fetch.sh`.

## What CI checks

Both workflows run for every pull request and every push to `main`. Branch protection requires `ci-ok` and
`baremetal-ok`. Each passes only when every other job of its workflow passed.

`build`, on Linux amd64, Linux arm64 and macOS arm64 with the default compilers:

- a Release build, and the unit tests (the job fails if a test is skipped);
- `tests/mutation/run.py --check`: the script of the mutation check works with the unchanged core;
- the bench runs;
- every way of adding the library, and that `find_package` rejects an incompatible version (`tests/consumer/run.sh`);
- the core and `examples/hello.cpp` built as C++11 with `-Wall -Wextra -Werror` and run; the other examples and the
  tests checked as C++11 with `-fsyntax-only`;
- a build and test run with `YAC68K_SETJMP_HEADER`.

`sst`, with GCC and Clang on Linux amd64 and arm64, and Apple Clang on macOS arm64: the unit tests, and
SingleStepTests/m68000. It fails when the pass count of a file, or of its bus order or bus timing, falls below the
baselines in `tests/sst/`.

`coverage`, on Linux with LLVM 18: fails when the gaps in line, branch or opcode coverage differ from
`tests/coverage/gaps.txt`, in either direction.

`windows`, with MSVC and clang-cl: a Release build, the unit tests, and the bench with the test code built with
`/EHsc` and with `/EHs-c-`. SingleStepTests and the consumer tests do not run here.

`arm-cortex-m3` (Bare metal), with GCC and Clang, C++11 and C++17, on amd64 and arm64 hosts: a build without a libc. It
fails if the core needs a symbol from outside other than `setjmp`, `longjmp`, `memset`, `memcpy`, libgcc's integer
division and `__cxa_guard_acquire` / `__cxa_guard_release`. It runs a small program on QEMU and checks its output.

CI does not check that the tag matches `project(yac68k VERSION ...)`, the changelog, or the code in the README.

## README trial

Before a major version (and before 1.0), someone who has seen neither the source nor this project writes a small
emulator from the documentation alone: `README.md`, `docs/` and the header. What got in the way is fixed in the
documents or the header before the release.

Plan for 1.0. Run it after the public API changes of #7 are merged, not before.

### Setup

- **Who.** A new agent with no context from this project (not a copy of an agent that worked on it), or a person who
  has not seen the code. Record the agent's model and the full prompt in #7.
- **What it gets.** An empty directory outside the repository with `README.md`, `CHANGELOG.md`, `docs/` without this
  file (it describes the trial), `include/yac68k/m68k.h`, yac68k built and installed with `cmake --install` into a
  prefix, the ROM file and its listing, and the board description below. A C++ compiler and CMake are installed. No
  access to the repository, GitHub, other directories, the examples or the web.
- **Building.** The Quick start uses `FetchContent`, which would fetch the sources. The task says to use
  `find_package` with the installed prefix instead.
- **Links.** Links from the README or `docs/` to the sources, the tests or `examples/` are not followed. Each one it
  wanted is a finding.

### The board

- A 68000. The emulator starts with `reset()`. Cycle counts are the values of `cycles()`, which include the reset.
- 64 KB ROM at `$000000`, from the ROM file. A write gives a bus error.
- 256 KB RAM at `$100000`.
- Serial port: writing a byte to `$E00001` prints it. Reading `$E00003` gives `$01` (ready).
- Timer: writing a word P to `$E00010` starts it. Writing a byte V to `$E00013` sets the interrupt vector.
  - The emulator checks the timer after every `step()`. The first deadline is the value of `cycles()` after the
    instruction that wrote P, plus P. When `cycles()` reaches a deadline, the timer requests interrupt level 4, and
    the next deadline is P cycles later.
  - The interrupt acknowledge for level 4 returns V and clears the request.
- Writing to `$E00020` ends the emulation after that instruction. The emulator then prints `cycles=<decimal>` on a
  line of its own.
- Every other address gives a bus error.
- RAM and ROM must be mapped as fast pages.

The emulator is run as `board rom.bin`, and as `board rom.bin --state-check N`. With `--state-check N`, it runs until
`cycles()` first reaches N (checked after each `step()`). It saves the CPU state, RAM and the timer (with its next
deadline and a pending interrupt request), and runs to the end. Then it makes a new `Cpu` and a new board, loads the
saved state into them, and runs to the end again. It prints `state ok` if the output and the final `cycles()` after
the save point are the same in both runs.

### The ROM

Prepared beforehand, with a listing. It prints a line, starts the timer, waits for some interrupts with STOP, reads
an unmapped address once and counts the bus error in its handler, prints the counts, and ends. Its output and the
final cycle count come from a reference program, written by someone who knows the API. The trial does not get them.
The evaluator chooses N for `--state-check` so that the save point falls while the CPU waits in STOP, and gives
another value that does not.

### Evaluation

- **Pass.** The evaluator runs both commands. The output and the `cycles=` line match the reference, `--state-check`
  prints `state ok` for both values of N. In the code, RAM and ROM are mapped with `setFastPage()`, and the state
  check loads the saved state into a new `Cpu`.
- **On a mismatch,** the evaluator finds the cause by comparing traces of the two programs. A cause in the README,
  `docs/` or the header is a finding. A cause in the reference or the board description is fixed there, and the
  trial is evaluated again.
- **What it reports.** Besides the program: every point where it had to guess, every question it would have asked,
  every compile or run error caused by the documents, and what it looked for and did not find.
- **Gate.** The release can go on when the program passes, and every reported point is fixed or answered in #7 with a
  reason. If the program failed, or a fix changed the public API, run the trial again with another new agent.
