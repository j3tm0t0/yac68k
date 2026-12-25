"""Summarize the coverage measured by run.sh and compare the gaps with gaps.txt (see docs/testing.md, Coverage).

Input:  REPORT/<set>.txt   llvm-cov show -show-branches=count -show-expansions -show-instantiations=false
        DATA/opcodes-<model>.txt   yac68k_opcode_test --list <model>: every opcode that is an instruction of the model
        DATA/<dir>/*.<model>.ops   opcode_recorder.cpp
Output: REPORT/summary.md, REPORT/gaps-<set>.txt; exit status 1 if the gaps differ from gaps.txt
(with --allow-gaps only a warning).

Lines and branch outcomes are counted once per source location. Code in a template counts as covered when any
instantiation covers it; a condition that is constant in every instantiation is not counted. Whether every size and
addressing mode is used shows in the opcode count instead.
"""

import argparse
import collections
import pathlib
import re
import sys

INSTRUCTIONS = 45815  # opcodes in the 68000's list of opcode_test, which checks the same number
# The models whose opcodes are counted, and the name of their opcodes in gaps.txt. A coprocessor form counts once,
# whatever the ID in bits 11-9: opcode_test --list gives each opcode the one that stands for its group
MODELS = {"68000": "opcodes", "68010": "opcodes-68010", "68020": "opcodes-68020", "68030": "opcodes-68030",
          "68040": "opcodes-68040", "68060": "opcodes-68060"}
# Declarations only, or data outside of functions, so llvm-cov does not list them
NO_CODE = {"include/yac68k/detail/nodiscard.h", "include/yac68k/fpu_state.h", "include/yac68k/m68040_fpu.h",
           "src/fpu_arith.h", "src/fpu_clocks.h", "src/fpu_tables.inc", "src/m68020_timing_data.inc",
           "src/m68030_timing_data.inc", "src/m68060_timing_data.inc", "src/m68060_timing_rows.inc"}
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
            if m[2] and cur.source[n].strip("}; "):  # a line with only a closing brace holds no code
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
    sources = [*root.glob("src/*"), *root.glob("include/**/*.h")]
    expected = {str(p.relative_to(root)) for p in sources if p.suffix in (".cpp", ".inc", ".h")} - NO_CODE
    if not files or files.keys() != expected:
        sys.exit(f"{path}: coverage data for {sorted(files)}, but the source files are {sorted(expected)}")
    # A file may have no branches (src/m68k_core.h: only the class definition), but every file has lines, and the
    # files together have branches
    for name, f in files.items():
        if not f.lines:
            sys.exit(f"{path}: no line data for {name}")
    if not any(f.branches for f in files.values()):
        sys.exit(f"{path}: no branch data")
    return files


def read_opcodes(path, model):
    """{opcode: (whether it has an effective address, name, the opcode that stands for its group)}"""
    valid = {}
    for line in path.read_text().splitlines():
        op, ea, group, name = (line.split(" ", 3) + ["", "", ""])[:4]
        if ea not in ("ea", "-") or not re.fullmatch(r"[0-9a-f]{4}", group) or not name:
            sys.exit(f"{path} is from another version: run tests/coverage/run.sh again")
        if int(op, 16) in valid:
            sys.exit(f"{path}: {op} appears twice")
        valid[int(op, 16)] = (ea == "ea", name, int(group, 16))
    if not all(0 <= op < 65536 and valid[op][2] in valid for op in valid):
        sys.exit(f"{path}: an opcode or group out of range")
    if model == "68000" and len(valid) != INSTRUCTIONS:
        sys.exit(f"{path}: {len(valid)} opcodes, expected {INSTRUCTIONS}")
    return valid


def read_executed(dirs, model):
    best = [0] * 65536
    for d in dirs:
        files = sorted(d.glob(f"*.{model}.ops"))
        if not files:
            sys.exit(f"{d}: no .{model}.ops files")
        for f in files:
            data = f.read_text()
            if len(data) != 65536 or data.strip("012"):
                sys.exit(f"{f}: not 65536 digits 0 to 2")
            for op, c in enumerate(data):
                best[op] = max(best[op], int(c))
    return {op for op, v in enumerate(best) if v == 2}


def percent(missed, total):
    # rounded down, so that 100% means nothing is missed
    return f"{int(10000 * (total - missed) / total) / 100:.2f}%" if total else "-"


def find_gaps(files, opcodes):
    """Returns {(file, kind, which, text): location for people}. The key is what gaps.txt lists. It has no line numbers,
    so that changes elsewhere in the file do not matter: `which` counts the lines of the file with the same text."""
    gaps = {}
    for name, f in files.items():
        which = {}
        seen = collections.Counter()
        for n, text in sorted(f.source.items()):
            seen[text] += 1
            which[n] = str(seen[text])
        for n in f.missed_lines():
            gaps[(name, "line", which[n], f.source[n])] = f"{name}:{n}"
        for line, position, outcome in f.missed_branches():
            if f.lines.get(line) is not False:  # else the whole line is listed above
                gaps[(name, f"never-{outcome}@{position}", which[line], f.source[line])] = f"{name}:{line}"
    for model, (valid, missing) in opcodes.items():
        for op in missing:
            gaps[(MODELS[model], "not-executed", f"{op:04x}", valid[op][1])] = f"{model} {op:04x}"
    return gaps


def expand(which, opcodes=False):
    """1-3,5 -> 1 2 3 5. Opcodes are hexadecimal: 0a00-0a02 -> 0a00 0a01 0a02."""
    out = []
    for part in which.split(","):
        if opcodes:
            m = re.match(r"^([0-9a-f]{4})(?:-([0-9a-f]{4}))?$", part)
            numbers = [f"{n:04x}" for n in range(int(m[1], 16), int(m[2] or m[1], 16) + 1)] if m else []
            if not numbers:
                return []
            out += numbers
            continue
        m = re.match(r"^(\d+)-(\d+)$", part)
        numbers = [str(n) for n in range(int(m[1]), int(m[2]) + 1)] if m else [part]
        if not numbers or not part:
            return []
        out += numbers
    return out


def read_expected(path):
    """Parse gaps.txt: blocks separated by blank lines, each a reason (lines with #) and then its gaps."""
    expected = {name: set() for name in SETS}
    reason = False
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            reason = False
        elif line.startswith("#"):
            reason = reason or bool(line.lstrip("#").strip())
        else:
            m = re.match(r"^(\S+) (\S+) (line|never-(?:true|false)@\S+|not-executed) ([0-9a-f,-]+) (.+)$", line)
            opcodes = m and m[2] in MODELS.values()
            if not m or (m[1] != "all" and m[1] not in SETS) or not expand(m[4], opcodes):
                sys.exit(f"{path}:{n}: expected \"all|<set> <file>|opcodes <kind> <which> <source text>\"")
            if not reason:
                sys.exit(f"{path}:{n}: no reason (a line with #) above this gap")
            for which in expand(m[4], opcodes):
                key = (m[2], m[3], which, m[5])
                for name in SETS if m[1] == "all" else [m[1]]:
                    if key in expected[name]:
                        sys.exit(f"{path}:{n}: {which} listed twice for {name}")
                    expected[name].add(key)
    return expected


def main():
    ap = argparse.ArgumentParser()
    for arg in ("--root", "--data", "--report", "--gaps"):
        ap.add_argument(arg, type=pathlib.Path, required=True)
    ap.add_argument("--allow-gaps", action="store_true", help="gaps that differ from GAPS are only a warning")
    args = ap.parse_args()

    valid = {model: read_opcodes(args.data / f"opcodes-{model}.txt", model) for model in MODELS}
    expected = read_expected(args.gaps)
    unlisted = []
    closed = []
    md = ["### Coverage", "",
          "| Tests | File | Lines | Lines missed | Branch outcomes | Outcomes missed |",
          "| --- | --- | ---: | ---: | ---: | ---: |"]
    opcodes = ["", "Opcodes executed, of the instruction opcodes of each model (a coprocessor form once for all IDs):", "",
               "| Tests | Model | Executed | Not executed |", "| --- | --- | ---: | ---: |"]
    for name, dirs in SETS.items():
        files = dict(sorted(read_show(args.report / f"{name}.txt", args.root).items()))
        total = [0, 0, 0, 0]
        for file, f in files.items():
            row = [len(f.missed_lines()), len(f.lines), len(f.missed_branches()), 2 * len(f.branches)]
            total = [a + b for a, b in zip(total, row)]
            md.append(f"| {name} | {file} | {percent(row[0], row[1])} | {row[0]} of {row[1]} "
                      f"| {percent(row[2], row[3])} | {row[2]} of {row[3]} |")
        md.append(f"| **{name}** | **total** | **{percent(total[0], total[1])}** | {total[0]} of {total[1]} "
                  f"| **{percent(total[2], total[3])}** | {total[2]} of {total[3]} |")
        found = {}
        for model, ops in valid.items():
            executed = {ops[op][2] for op in read_executed([args.data / d for d in dirs], model) if op in ops}
            groups = sorted({group for _, _, group in ops.values()})
            missing = [group for group in groups if group not in executed]
            found[model] = (ops, missing)
            opcodes.append(f"| {name} | {model} | {len(groups) - len(missing)} ({percent(len(missing), len(groups))}) "
                           f"| {len(missing)} |")
        gaps = find_gaps(files, found)
        with (args.report / f"gaps-{name}.txt").open("w", encoding="utf-8") as out:
            for (_, kind, _, text), where in gaps.items():
                out.write(f"{where}: {kind}: {text}\n")
        unlisted += [f"- `{name} {' '.join(key)}` ({where})" for key, where in gaps.items() if key not in expected[name]]
        closed += [f"- `{name} {' '.join(key)}`" for key in sorted(expected[name] - gaps.keys())]

    status = []
    if unlisted:
        status += ["", "**Not covered and not in tests/coverage/gaps.txt.** Add a test, or an entry with the reason:",
                   ""] + unlisted
    if closed:
        status += ["", "**Covered now, or changed: remove or correct the entry in tests/coverage/gaps.txt**:",
                   ""] + closed
    if not status:
        status = ["", "Every gap is in tests/coverage/gaps.txt with its reason."]
    text = "\n".join(md + opcodes + status) + "\n"
    (args.report / "summary.md").write_text(text)
    print(text)
    if (unlisted or closed) and args.allow_gaps:
        print("::warning::the coverage gaps differ from tests/coverage/gaps.txt (see the summary): an error in main")
        return 0
    return 1 if unlisted or closed else 0


if __name__ == "__main__":
    sys.exit(main())
