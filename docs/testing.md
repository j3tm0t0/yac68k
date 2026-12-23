# Testing and development

## Unit tests

```sh
cmake -S . -B build && cmake --build build
cd build && ctest
```

- `cpu_test`: exceptions, interrupts, STOP, trace, RESET, bus errors, state save/load, `run()` edge cases.
- `cpu_divbcd_test`: DIVU / DIVS cycle counts and ABCD / SBCD / NBCD results and flags. Most expected values are
  register-direct cases taken from [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) (MIT, see
  [THIRD_PARTY.md](../THIRD_PARTY.md)).
- `opcode_test`: the opcode map. Each of the 65,536 opcodes is compared with a table of the 68000 instructions and
  their addressing modes written from the M68000 Family Programmer's Reference Manual, independently of the decoder.
  45,815 are instructions. The 19,721 others (with `ILLEGAL`, 4AFC) are executed, and must take the illegal
  instruction, line A or line F exception.
- `instruction_test`: executes the instruction opcodes (all but the BRA / BSR opcodes with an odd 8-bit displacement),
  each with 8 sets (256 for an instruction with a single opcode) of random registers, memory, flags and extension
  words, in user and supervisor mode. Registers, SR, PC, prefetch, memory writes and cycles are compared with a model
  written from the programmer's reference manual and the timing tables of the MC68000 User's Manual; where the core
  follows SingleStepTests instead (a few cycle counts, LINK A7 and UNLK A7, marked `[SST]` in the source), the model
  does too. Not checked: undefined flags, address errors, the order, timing and function codes of bus accesses,
  execution with T set, BCD instructions on values that are not BCD; the cycles of DIVU / DIVS are only checked
  against a range.
- `address_error_test`: 51 instructions with an odd operand address or branch target, in user and supervisor mode (RTE
  only in supervisor mode), with T clear and set. Registers, frame, memory and cycles are compared with the rules under
  [Address errors](accuracy.md#address-errors). The same for all 256 BRA / BSR opcodes with an odd 8-bit displacement.
  Also an odd exception vector, and an odd PC set by the caller (without the stacked PC, which nothing defines).
- `trace_test`: the trace exception after executed instructions and after those that force an exception, none after
  illegal, privilege-violating or aborted ones, its order relative to interrupts, STOP, changes of T, single-stepping
  with RTE.
- `bus_order_test`: order and timing of the bus accesses for the 43 combinations of instruction, size and addressing
  modes (of 1,457) that SingleStepTests do not run to the end.
- `cpu_api_test`: fast pages, `waitingInStop()`, the halted state, spurious and autovectored interrupts,
  bus error frames, `run()` across a bus error, `loadState()` checks.
- `fpu_arith_test`: the arithmetic of a future MC68881/MC68882 (`src/fpu_*.cpp`, internal, see
  [fpu.md](fpu.md)): cases from its User's Manual, and a checksum over 20,000 generated cases.
- `fpu_test`: the registers and command words of the same FPU (`src/fpu.cpp`): all 65,536 command words against a table
  written from the manual, control registers, FMOVEM, reset and saved state.
- `fpu_oracle_test`: the same arithmetic, 5 million generated cases against [GNU MPFR](https://www.mpfr.org/) and, on
  x86-64, those that are comparable also against the x87 FPU. Added only with `-DYAC68K_FPU_ORACLE=ON`; needs MPFR 4.1
  (LGPL), which nothing else uses. Many operands are next to the hard places: table entries and the midpoints between
  them, multiples of pi/4, 1 for the logarithms, the ends of the range, denormalized numbers. Every result must be equal
  to MPFR's. If a transcendental function ever differs because the exact value is too close to a rounding boundary (see
  [fpu.md](fpu.md#transcendental-functions)), that operand is recorded as a known case with its reason; the comparison
  is not loosened. There is none so far. The x87 part needs a real x86-64 processor: an emulated x87 may round wrongly.
- `fpu_accuracy_test`: measures the error of the transcendental functions before the final rounding, also against MPFR and
  with the same option.
- `tests/fpu_decimal_proof.py` (not a ctest test; Python 3, runs in CI): proves that the conversions from and to packed
  decimal round correctly for every operand. `tests/fpu_reduction_proof.py` does the same for the reduction of angles.
- `hello`, `board`, `fastpages_savestate`: the examples.
- `yac68k_bench` (not a ctest test): run speed (`run()` through the bus and with fast pages, `step()` per instruction)
  and the cost of a bus error ([Compilers](platforms.md#compilers)). `yac68k_bench fixed bus|fast|step [M cycles]` runs
  a fixed amount of work instead (`run()` through the bus, `run()` with fast pages, or `step()` with fast pages), to
  compare two builds by the instructions retired (`/usr/bin/time -l` on macOS, `perf stat` on Linux), which a busy
  machine disturbs less than the time.
- `sst`: the [SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) comparison below. Added only when
  the test data is given with `YAC68K_SST_DIR`.

What the expected values rest on, where SingleStepTests/m68000 has no data:

| Area | Basis |
| --- | --- |
| Trace: when, stacked SR and PC, order with other exceptions, 34 cycles | User's Manual 6.2.3, 6.3.8, Table 8-14 |
| Trace and STOP | Programmer's Reference Manual (STOP); that the stacked SR is the operand and the stacked PC the next instruction follows from the general rule |
| Order of the bus accesses of the trace exception | analogy with TRAP and the other exceptions in the data |
| Interrupts: frame, mask, 44 cycles | User's Manual 6.3.2, Table 8-14 |
| Order of the bus accesses of an interrupt | Figure 5-11 for the acknowledge cycle, the rest by analogy; idle cycles approximate |
| 4 more cycles for an autovectored interrupt | approximation |
| Bus errors: frame, status bits, access address, IR (the first word of the instruction) | User's Manual 6.3.9 |
| Bus errors: exact stacked PC (the manual generally gives a range), IR for MOVE to -(An), cycles | analogy with the address errors in the data |
| Address errors: odd exception vector, odd stack pointer | inferred ([Address errors](accuracy.md#address-errors)) |
| Bus accesses of the 43 combinations in `bus_order_test` | inferred from the same operands in other combinations; totals from section 8 |

## Coverage

`tests/coverage/run.sh SST_DIR` measures the line and branch coverage of `src/` and `include/` with Clang and llvm-cov,
and which of the instruction opcodes were executed: once for the unit tests alone (without `hello`) and once for
the unit tests and SingleStepTests/m68000 together. The report goes to `build-coverage/report`: `summary.md`, the
annotated source as HTML and text, and `gaps-*.txt` with every line, branch outcome (of the lines that were executed)
and opcode that was not reached.

```sh
tests/sst/fetch.sh
tests/coverage/run.sh build-sst/m68000
```

`tests/coverage/gaps.txt` lists what is not covered, with the reason for each gap. CI fails when something is not
covered that the file does not list, and also when a listed gap is covered or gone; the summary shows what to add or
remove. The result depends on the LLVM version: the list is for LLVM 18 (`clang-18` and
`llvm-18` of Ubuntu 24.04).

- Lines and branches of a template are counted once, as covered if any instantiation covers them. The opcode count
  shows whether each size and addressing mode was used. Templates that nothing instantiates do not appear at all.
- An opcode counts as executed when the instruction ran to its end, not when it ended in a bus error, an address error
  or a privilege violation. The 256 BRA and BSR opcodes with an odd 8-bit displacement always end in an address error;
  they count when they start with an even stack pointer. `opcode_test` does not execute valid opcodes, so that it does
  not hide missing tests.
- Coverage counts what was executed, also by SingleStepTests that fail and are accepted by `tests/sst/baseline.txt`.

## SingleStepTests/m68000

The test data is not part of this repository. `tests/sst/fetch.sh` fetches it with git at the pinned commit
(into `build-sst/m68000` by default, ignored by git); CI caches it. `yac68k_sst_runner` (`tests/sst/sst_runner.cpp`)
reads the `v1/*.json.bin` files directly (no conversion to JSON) and prints the pass counts per file and in total.

```sh
tests/sst/fetch.sh
cmake -S . -B build -DYAC68K_SST_DIR="$PWD/build-sst/m68000" && cmake --build build
(cd build && ctest)                                       # includes the sst test
build/yac68k_sst_runner build-sst/m68000/v1               # the table only
build/yac68k_sst_runner --fails 5 build-sst/m68000/v1/UNLINK.json.bin # with the differences of failed tests
build/yac68k_sst_runner --bus-fails 5 build-sst/m68000/v1/JSR.json.bin # with the bus accesses of tests where they differ
```

`tests/sst/baseline.txt` holds the pass counts of each file (all tests, the tests with an address error, and the runs
with the trace exception described in [Accuracy](accuracy.md#results-against-singlesteptestsm68000)). The `sst` test
(and CI, with GCC and Clang) fails when a file passes fewer tests with or without an address error, or fewer runs with
the trace exception, than the baseline, or compares a different number of them. A file that passes more is reported as
`IMPROVED` but does not fail. Only counts are compared, so a change that fixes some tests of a file and breaks as many
others of the same kind is not detected. When a change fixes tests (or intentionally changes the counts), regenerate the
baseline and commit it with the change:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt build-sst/m68000/v1
```

`--write-baseline` needs the whole `v1` directory and refuses to replace a baseline that lists other files; after
changing the pinned commit in `tests/sst/fetch.sh`, delete the old baselines first.

The [bus access](accuracy.md#bus-accesses) counts have their own baselines in the same format,
`tests/sst/bus_order_baseline.txt` and `tests/sst/bus_timing_baseline.txt`, checked by the same `sst` test. The options
are `--order-baseline`, `--timing-baseline`, `--write-order-baseline` and `--write-timing-baseline`. The counts in
`baseline.txt` do not depend on the bus accesses, and the bus counts do not depend on the final state. To regenerate all
three:

```sh
build/yac68k_sst_runner --write-baseline tests/sst/baseline.txt --write-order-baseline tests/sst/bus_order_baseline.txt \
  --write-timing-baseline tests/sst/bus_timing_baseline.txt build-sst/m68000/v1
```
