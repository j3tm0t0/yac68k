"""Summarize the coverage measured by run.sh and compare it with the baseline (see README, Coverage).

Input:  REPORT/<set>.txt   llvm-cov show -show-branches=count -show-expansions -show-instantiations=false
        DATA/opcodes.txt   yac68k_opcode_test --list: every opcode that is a 68000 instruction
        DATA/<dir>/*.ops   opcode_recorder.cpp
Output: REPORT/summary.md, REPORT/gaps-<set>.txt; exit status 1 if something got worse than the baseline.

Lines and branch outcomes are counted once per source location. Code in a template counts as covered when any
instantiation covers it; a condition that is constant in every instantiation is not counted. Whether every size and
addressing mode is used shows in the opcode count instead.
"""

import argparse
import collections
import pathlib
import re
import sys

INSTRUCTIONS = 45815  # opcodes in the list of opcode_test, which checks the same number
SETS = {"unit": ["unit"], "unit+sst": ["unit", "sst"]}
LINE = re.compile(r"^ *(\d+)\| *([0-9.]+[kMGTPEZY]?)?\|(.*)$")
BRANCH = re.compile(r"^ *((?:\| *)*)Branch \((\d+):(\d+)\): \[(.*)\]$")
COUNTS = re.compile(r"^(?:True: ([0-9.]+[kMGTPEZY]?|\d+), False: ([0-9.]+[kMGTPEZY]?|\d+)|Folded - Ignored)$")


class File:
    def __init__(self):
        self.lines = {}  # line -> executed
        self.branches = {}  # (line, position) -> [true taken, false taken]
        self.source = {}  # line -> text

    def missed_lines(self):
        return [n for n, hit in sorted(self.lines.items()) if not hit]

    def missed_branches(self):
        return [(line, col, outcome) for (line, col), hits in sorted(self.branches.items())
                for outcome, hit in zip(("true", "false"), hits) if not hit]


def read_show(path, root):
    """Parse the text output of llvm-cov show. Returns {relative file name: File}."""
    files = {}
    cur = None
    line = 0  # last line of the file itself, as opposed to the body of a macro shown below it
    for raw in path.read_text(encoding="utf-8").splitlines():
        if raw.startswith("/") and raw.endswith(":"):
            cur = files.setdefault(str(pathlib.Path(raw[:-1]).relative_to(root)), File())
            continue
        m = LINE.match(raw)
        if m:
            n = line = int(m[1])
            cur.source[n] = m[3].strip()
            if m[2]:
                cur.lines[n] = cur.lines.get(n, False) or m[2] != "0"
            continue
        if re.match(r"^ *\d+\|", raw):
            sys.exit(f"{path}: cannot parse: {raw}")
        if "Branch (" in raw:
            m = BRANCH.match(raw)
            counts = m and COUNTS.match(m[4])
            if not counts:
                sys.exit(f"{path}: cannot parse: {raw}")
            if counts[1] is None:
                continue  # constant condition in this instantiation
            if m[1].count("|") > 1:  # in a macro: belongs to the line that uses it, not to the #define
                key = (line, f"macro:{m[2]}:{m[3]}")
            else:
                key = (int(m[2]), f"{int(m[3]):03d}")
            hits = cur.branches.setdefault(key, [False, False])
            hits[0] = hits[0] or counts[1] != "0"
            hits[1] = hits[1] or counts[2] != "0"
    if not files:
        sys.exit(f"{path}: no coverage data")
    for name, f in files.items():
        if not f.lines or (name.startswith("src/") and not f.branches):
            sys.exit(f"{path}: no line or branch data for {name}")
    return files


def read_opcodes(path):
    valid = {}
    for line in path.read_text().splitlines():
        op, name = line.split(" ", 1)
        if int(op, 16) in valid:
            sys.exit(f"{path}: {op} appears twice")
        valid[int(op, 16)] = name
    if len(valid) != INSTRUCTIONS or not all(0 <= op < 65536 for op in valid):
        sys.exit(f"{path}: {len(valid)} opcodes, expected {INSTRUCTIONS}")
    # BRA and BSR with an odd 8-bit displacement always end in an address error, so they never run to the end
    return {op: name for op, name in valid.items() if (op & 0xFE01) != 0x6001}


def read_executed(dirs):
    best = [0] * 65536
    for d in dirs:
        files = sorted(d.glob("*.ops"))
        if not files:
            sys.exit(f"{d}: no .ops files")
        for f in files:
            data = f.read_text()
            if len(data) != 65536:
                sys.exit(f"{f}: bad size")
            for op, c in enumerate(data):
                best[op] = max(best[op], int(c))
    return {op for op, v in enumerate(best) if v == 2}


def percent(missed, total):
    # rounded down, so that 100% means nothing is missed
    return f"{int(10000 * (total - missed) / total) / 100:.2f}%" if total else "-"


def write_gaps(path, files, valid, missing):
    with path.open("w", encoding="utf-8") as out:
        for name, f in files.items():
            for n in f.missed_lines():
                out.write(f"{name}:{n}: not executed: {f.source[n]}\n")
            for line, col, outcome in f.missed_branches():
                if f.lines.get(line):  # else the whole line is listed above
                    out.write(f"{name}:{line}:{col}: never {outcome}: {f.source[line]}\n")
        by_name = collections.defaultdict(list)
        for op in missing:
            by_name[valid[op]].append(op)
        totals = collections.Counter(valid.values())
        for name, ops in by_name.items():
            out.write(f"opcodes: {name}: {len(ops)} of {totals[name]} not executed: "
                      f"{' '.join(f'{op:04x}' for op in ops)}\n")


def read_baseline(path):
    base = {}
    for n, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip() or line.startswith("#"):
            continue
        try:
            key, value = line.rsplit(" ", 1)
            count = int(value)
        except ValueError:
            count = -1
        if count < 0:
            sys.exit(f"{path}:{n}: expected \"<set> <kind> [<file>] <count>\"")
        if key in base:
            sys.exit(f"{path}:{n}: {key} appears twice")
        base[key] = count
    return base


HEADER = """\
# Coverage not reached by the tests, measured by tests/coverage/run.sh with LLVM 18 (README, Coverage):
# <set> lines|branches <file> <lines or branch outcomes not executed>, <set> opcodes <instructions not executed>.
# CI fails when a count goes up. Regenerate the file with run.sh --write-baseline when a count goes down.
"""


def main():
    ap = argparse.ArgumentParser()
    for arg in ("--root", "--data", "--report", "--baseline"):
        ap.add_argument(arg, type=pathlib.Path, required=True)
    ap.add_argument("--write-baseline", action="store_true")
    args = ap.parse_args()

    valid = read_opcodes(args.data / "opcodes.txt")
    result = {}  # baseline key -> count
    md = ["### Coverage", "",
          "| Tests | File | Lines | Lines missed | Branch outcomes | Outcomes missed |",
          "| --- | --- | ---: | ---: | ---: | ---: |"]
    opcodes = ["", f"Opcodes executed, of the {len(valid)} instruction opcodes that can run to the end:", "",
               "| Tests | Executed | Not executed |", "| --- | ---: | ---: |"]
    for name, dirs in SETS.items():
        files = dict(sorted(read_show(args.report / f"{name}.txt", args.root).items()))
        total = [0, 0, 0, 0]
        for file, f in files.items():
            row = [len(f.missed_lines()), len(f.lines), len(f.missed_branches()), 2 * len(f.branches)]
            total = [a + b for a, b in zip(total, row)]
            result[f"{name} lines {file}"] = row[0]
            result[f"{name} branches {file}"] = row[2]
            md.append(f"| {name} | {file} | {percent(row[0], row[1])} | {row[0]} of {row[1]} "
                      f"| {percent(row[2], row[3])} | {row[2]} of {row[3]} |")
        md.append(f"| **{name}** | **total** | **{percent(total[0], total[1])}** | {total[0]} of {total[1]} "
                  f"| **{percent(total[2], total[3])}** | {total[2]} of {total[3]} |")
        executed = read_executed([args.data / d for d in dirs])
        missing = [op for op in valid if op not in executed]
        result[f"{name} opcodes"] = len(missing)
        opcodes.append(f"| {name} | {len(valid) - len(missing)} ({percent(len(missing), len(valid))}) "
                       f"| {len(missing)} |")
        write_gaps(args.report / f"gaps-{name}.txt", files, valid, missing)

    if args.write_baseline:
        args.baseline.write_text(HEADER + "".join(f"{k} {v}\n" for k, v in result.items()))
        print(f"{args.baseline}: written")
    base = read_baseline(args.baseline)
    worse = []
    better = []
    for key in sorted(result.keys() | base.keys()):
        if key not in base:
            worse.append(f"{key}: not in the baseline ({result[key]} missed)")
        elif key not in result:
            worse.append(f"{key}: in the baseline, but not measured")
        elif result[key] > base[key]:
            worse.append(f"{key}: {result[key]} missed, baseline {base[key]}")
        elif result[key] < base[key]:
            better.append(f"{key}: {result[key]} missed, baseline {base[key]}")
    status = []
    if worse:
        status += ["", "**Worse than the baseline** (tests/coverage/baseline.txt):", ""] + [f"- {w}" for w in worse]
    if better:
        status += ["", "Better than the baseline; regenerate it to keep the gain:", ""] + [f"- {b}" for b in better]
    if not status:
        status = ["", "Same as the baseline."]
    text = "\n".join(md + opcodes + status) + "\n"
    (args.report / "summary.md").write_text(text)
    print(text)
    return 1 if worse else 0


if __name__ == "__main__":
    sys.exit(main())
