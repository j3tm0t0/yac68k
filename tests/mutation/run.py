#!/usr/bin/env python3
"""Mutation check: do the unit tests notice when the core is wrong?

    tests/mutation/run.py [--only TEXT] [--jobs N] [--cxx c++]

Each entry of tests/mutation/mutations.txt changes one place of src/ or include/. The core is built with that change
(in a temporary directory; the source tree is not touched) and every unit test (tests/*_test.cpp and
tests/*/*_test.cpp) runs with it. A change that no test notices is a gap in the tests.

Exit status 1 if a mutation survives, no longer fits the source, does not compile, is marked as equivalent but is
noticed, or is not noticed by the test that the entry names. Run by hand, not in CI: after a change of the structure of
the core, after a change of the tests, and for a new CPU model. See docs/testing.md.
"""
import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = pathlib.Path(__file__).resolve().parents[2]
SUFFIXES = (".cpp", ".h", ".hpp", ".inc")


class Mutation:
    def __init__(self, name, line):
        self.name, self.line, self.old, self.new, self.equivalent, self.test = name, line, [], [], None, None


def read_mutations(path):
    mutations = []
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if line.startswith("[") and line.endswith("]"):
            mutations.append(Mutation(line[1:-1], n))
        elif not line.strip() or line.startswith("#"):
            continue
        elif not mutations or line[0] not in "-+=@":
            sys.exit(f"{path}:{n}: expected \"[name]\", \"- old\", \"+ new\", \"= equivalent: reason\", "
                     "\"@ test\" or \"# comment\"")
        elif line[0] == "-":
            mutations[-1].old.append(line[1:].strip())
        elif line[0] == "+":
            mutations[-1].new.append(line[1:].strip())
        elif line[0] == "@":
            mutations[-1].test = line[1:].strip()
        else:
            reason = re.fullmatch(r"= equivalent: (.+)", line)
            if not reason:
                sys.exit(f"{path}:{n}: expected \"= equivalent: reason\"")
            mutations[-1].equivalent = reason[1]
    if not mutations:
        sys.exit(f"{path}: no mutations")
    names = [m.name for m in mutations]
    for m in mutations:
        if not m.old:
            sys.exit(f"{path}:{m.line}: [{m.name}] has no \"-\" line")
        if names.count(m.name) > 1:
            sys.exit(f"{path}:{m.line}: [{m.name}] is there twice")
    return mutations


def sources():
    return sorted(p for d in ("src", "include") for p in (ROOT / d).rglob("*") if p.suffix in SUFFIXES)


def find(mutation, texts):
    """The only place of the old text, as (path, match); otherwise a message. Line breaks, indentation and // comments
    between the words do not matter, so moving code or changing a comment does not break an entry."""
    words = " ".join(mutation.old).split()
    pattern = re.compile(r"(?:\s|//[^\n]*\n)+".join(re.escape(w) for w in words))
    places = [(p, m) for p, text in texts.items() for m in pattern.finditer(text)]
    if len(places) == 1:
        return places[0], None
    where = ", ".join(f"{p.relative_to(ROOT)}:{texts[p].count(chr(10), 0, m.start()) + 1}" for p, m in places)
    return None, f"found at {len(places)} places ({where}), must be 1" if places else "not found in src/ and include/"


class Builder:
    def __init__(self, cxx, tmp):
        self.cxx, self.tmp = cxx, tmp
        self.tests = sorted((ROOT / "tests").glob("*_test.cpp")) + sorted((ROOT / "tests").glob("*/*_test.cpp"))
        self.units = sorted((ROOT / "src").glob("*.cpp"))

    def compile(self, source, include, out):
        command = [self.cxx, "-std=c++11", "-O1", "-I", str(include), "-c", str(source), "-o", str(out)]
        return subprocess.run(command, capture_output=True, text=True)

    def compile_tests(self, include, out):
        for t in self.tests:
            r = self.compile(t, include, out / f"{self.name(t)}.o")
            if r.returncode:
                return r.stderr
        return None

    @staticmethod
    def name(test):
        return "_".join(test.relative_to(ROOT / "tests").with_suffix("").parts)

    def run(self, tree, test_objects):
        """Builds the core of `tree` and runs the tests. Returns the names of those that fail, or a compiler error"""
        core = []
        for unit in self.units:
            out = tree / f"core_{unit.stem}.o"
            r = self.compile(tree / "src" / unit.name, tree / "include", out)
            if r.returncode:
                return None, r.stderr
            core.append(str(out))
        failed = []
        for t in self.tests:
            program = tree / self.name(t)
            r = subprocess.run([self.cxx, str(test_objects / f"{self.name(t)}.o"), *core, "-o", str(program)],
                               capture_output=True, text=True)
            if r.returncode:
                return None, r.stderr
            try:
                status = subprocess.run([str(program)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                        timeout=300).returncode
            except subprocess.TimeoutExpired:
                status = "timeout"
            if status:
                failed.append(self.name(t))
            program.unlink()
        return failed, None

    def tree(self, name):
        tree = self.tmp / name
        for d in ("src", "include"):
            shutil.copytree(ROOT / d, tree / d)
        return tree


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--only", metavar="TEXT", help="only the mutations with TEXT in the name")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument("--cxx", default=os.environ.get("CXX", "c++"))
    args = parser.parse_args()

    mutations = read_mutations(pathlib.Path(__file__).with_name("mutations.txt"))
    texts = {p: p.read_text(encoding="utf-8") for p in sources()}
    # All entries are looked up first, also those that --only leaves out
    places, bad = {}, 0
    for m in mutations:
        places[m.name], error = find(m, texts)
        if error:
            print(f"DOES NOT APPLY  [{m.name}] (mutations.txt:{m.line}): {error}")
            bad += 1
    selected = [m for m in mutations if places[m.name] and (not args.only or args.only in m.name)]
    if args.only and not selected:
        sys.exit(f"no mutation that applies has \"{args.only}\" in its name")

    with tempfile.TemporaryDirectory(prefix="yac68k-mutation-") as tmp:
        builder = Builder(args.cxx, pathlib.Path(tmp))
        for m in mutations:
            if m.test and m.test not in map(builder.name, builder.tests):
                sys.exit(f"mutations.txt:{m.line}: there is no test {m.test}")
        original = builder.tree("original")
        error = builder.compile_tests(original / "include", original)
        failed = None
        if not error:
            failed, error = builder.run(original, original)
        if error or failed:
            sys.exit(f"the unchanged core fails: {error or ', '.join(failed)}")

        def check(item):
            number, m = item
            path, match = places[m.name]
            tree = builder.tree(str(number))
            relative = path.relative_to(ROOT)
            text = texts[path]
            (tree / relative).write_text(text[:match.start()] + "\n".join(m.new) + text[match.end():], encoding="utf-8")
            # A change of a header is also one for the test programs
            objects, error = original, None
            if relative.parts[0] == "include":
                objects, error = tree, builder.compile_tests(tree / "include", tree)
            failed = None
            if not error:
                failed, error = builder.run(tree, objects)
            shutil.rmtree(tree)
            return m, failed, error

        noticed = equivalent = 0
        with ThreadPoolExecutor(args.jobs) as pool:
            for m, failed, error in pool.map(check, enumerate(selected)):
                if error:
                    print(f"DOES NOT BUILD  [{m.name}] (mutations.txt:{m.line}):\n{error[:2000]}")
                    bad += 1
                elif m.equivalent and failed:
                    print(f"NOT EQUIVALENT  [{m.name}] (mutations.txt:{m.line}): noticed by {', '.join(failed)}")
                    bad += 1
                elif m.equivalent:
                    print(f"equivalent      [{m.name}]")
                    equivalent += 1
                elif failed and m.test and m.test not in failed:
                    print(f"NOT BY {m.test}  [{m.name}] (mutations.txt:{m.line}): only {', '.join(failed)}")
                    bad += 1
                elif not failed:
                    print(f"SURVIVED        [{m.name}] (mutations.txt:{m.line}): no test notices it")
                    bad += 1
                else:
                    path, match = places[m.name]
                    place = f"{path.relative_to(ROOT)}:{texts[path].count(chr(10), 0, match.start()) + 1}"
                    print(f"noticed         [{m.name}] ({place}): {', '.join(failed)}")
                    noticed += 1
    left_out = len(mutations) - len(selected) - sum(not p for p in places.values())
    print(f"{'FAIL' if bad else 'PASS'}: {len(mutations)} mutations: {noticed} noticed, {equivalent} equivalent, "
          f"{bad} with a problem" + (f", {left_out} not run" if left_out else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
