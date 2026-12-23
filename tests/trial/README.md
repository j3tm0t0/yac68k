# README trial

Material for the trial before a major version ([docs/release.md](../../docs/release.md#readme-trial)): someone who has
seen neither the source nor this project writes an emulator of an invented board from the documentation alone.

| File | What | Given to the trial |
|---|---|---|
| `board.md` | The board and the program to write | yes |
| `prompt.md` | The task (for an agent; replace `<DIR>`) | yes |
| `make_rom.py` | Builds `rom.bin` and its listing `rom.lst`. The few instructions are encoded by hand. | `rom.bin`, `rom.lst` |
| `reference.cpp` | The reference emulator. Its output is what the trial program must print. | no |
| `evaluate.sh` | Runs the trial program and the reference with the same arguments and compares the output | no |

## Running a trial

1. Make an empty directory outside the repository, `<DIR>`, and put in it:
   - `README.md`, `CHANGELOG.md`, `docs/` without `docs/release.md` (it describes the trial), and
     `include/yac68k/m68k.h`, from the commit under test. Check that nothing else in the copy describes the trial or
     this material;
   - `prefix/`: `cmake -S . -B build -DYAC68K_BUILD_TESTS=OFF -DYAC68K_BUILD_EXAMPLES=OFF`,
     `cmake --build build`, `cmake --install build --prefix <DIR>/prefix`;
   - `board.md`, `prompt.md` (with `<DIR>` replaced), and `rom.bin` and `rom.lst` from
     `python3 tests/trial/make_rom.py <DIR>`.
2. Give `prompt.md` to a new agent (one with no context from this project, not a copy of an agent that worked on it)
   or to a person, with access only to `<DIR>`. Do not help while it works: a question it would have asked is a
   finding. Record the agent's model and the prompt in the issue of the release.
3. Check in the agent's tool calls that it read nothing outside `<DIR>`. If it did, the result does not count.
4. Run `tests/trial/evaluate.sh <DIR>/work/build/board <DIR>/work/*.cpp`. Read the lines it lists, to check that RAM and
   ROM are fast pages and that `--state-check` loads the state into a new `Cpu`.
5. Go through `report.md`. Each point is fixed in the README or the header, or answered in the issue with a reason.
   If the trial found real gaps, run it again with another new agent after the fixes.

The reference shows the expected values: `ticks=5 bus errors=1` and the final cycle count. With `--state-check N` it
also prints on standard error where it saved and whether the CPU was stopped there; `evaluate.sh` uses 3000 (stopped),
7000 (not stopped), 1500 (before the timer starts) and 1000000 (after the end).
