#!/usr/bin/env python3
"""Does tests/equiv060 find errors? Makes each error of mutations.txt in a copy of a tree and runs run.sh on it.

    tests/equiv060/mutate.py [--seeds 1000] [--jobs N] [--only TEXT] [TREE]

TREE (this one) has to be the same as 1.4.0 for the harness, which is checked first. A table: how many seeds of 1000
(from 0, or from the entry's "@" on) differ, the first one, and what differed first. Exit status 1 if an error is not found or not tested (it does not fit
the source or compile, or the base fails). BUILD=DIR as for run.sh. By hand; some seconds for each error.
"""
import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent


def pattern(text):
    # a comment in the text has to be there; other spaces and line breaks do not matter
    words = re.findall(r"\w+|[^\w\s]", text)
    return r"\s*".join(re.escape(w) for w in words)


def read(path):
    entries = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("["):
            entries.append([line[1:line.rindex("]")], "", "", 0])
        elif line.startswith("-"):
            entries[-1][1] += line[1:].strip() + "\n"
        elif line.startswith("+"):
            entries[-1][2] += line[1:].strip() + "\n"
        elif line.startswith("@"):
            entries[-1][3] = int(line[1:])
    return entries


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("tree", nargs="?", default=str(HERE.parents[1]))
    parser.add_argument("--seeds", type=int, default=1000)
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    parser.add_argument("--only", default="")
    a = parser.parse_args()
    tree = pathlib.Path(a.tree).resolve()
    build = pathlib.Path(os.environ.get("BUILD", HERE.parents[1] / "build-equiv060")).resolve()
    copy = build / "mutant"
    entries = [e for e in read(HERE / "mutations.txt") if a.only in e[0]]
    if not entries:
        sys.exit(f"no error has \"{a.only}\" in its name")
    copy.mkdir(parents=True, exist_ok=True)
    for name in ("CMakeLists.txt", "yac68k.cmake", "yac68k.mk"):
        shutil.copyfile(tree / name, copy / name)
    for name in ("src", "include", "cmake"):
        shutil.rmtree(copy / name, ignore_errors=True)
        shutil.copytree(tree / name, copy / name, copy_function=shutil.copyfile)

    def run(first):
        return subprocess.run([str(HERE / "run.sh"), str(copy), str(a.seeds), str(a.jobs)], stdin=subprocess.DEVNULL,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                              env=dict(os.environ, FIRST=str(first)))

    for first in sorted({e[3] for e in entries}):
        r = run(first)
        if r.returncode:
            sys.exit(f"{r.stdout}without an error the tree has to be the same as the base")
    missed = 0
    print(f"{'error':<66} {'of ' + str(a.seeds):>8} {'first':>6}  what differed first", flush=True)
    for name, old, new, start in entries:
        files = sorted((copy / "src").iterdir()) + sorted((copy / "include").rglob("*.h"))
        found = [(p, m) for p in files if p.suffix in (".cpp", ".h", ".inc")
                 for m in re.finditer(pattern(old), p.read_text(encoding="utf-8"))]
        if len(found) != 1:
            print(f"{name:<66} the old text is there {len(found)} times", flush=True)
            missed += 1
            continue
        path, m = found[0]
        text = path.read_text(encoding="utf-8")
        path.write_text(text[:m.start()] + new + text[m.end():], encoding="utf-8")
        try:
            r = run(start)
        finally:
            path.write_text(text, encoding="utf-8")
        n = re.search(r"^(\d+) seeds differ: (\d+)", r.stdout, re.M)
        if r.returncode != 1 or not n:  # 2: the base or a build failed, which says nothing about the error
            why = "NOT FOUND" if r.returncode == 0 else "FAILED: " + " / ".join(r.stdout.splitlines()[-4:])
            print(f"{name:<66} {why}", flush=True)
            missed += 1
            continue
        lines = r.stdout.splitlines()
        first = [x[2:].strip() for x in lines if x[:2] in ("< ", "> ") and "the base, >" not in x]
        print(f"{name:<66} {n.group(1):>8} {n.group(2):>6}  {first[0][:60] if first else '(only the hash)'}", flush=True)
    print("PASS" if not missed else f"FAIL: {missed} not found or not tested")
    return 1 if missed else 0


if __name__ == "__main__":
    sys.exit(main())
