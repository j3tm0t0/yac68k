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
        self.name, self.line, self.old, self.new, self.equivalent, self.test = name, line, "", "", None, None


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
            mutations[-1].old += line[1:].strip() + "\n"
        elif line[0] == "+":
            mutations[-1].new += line[1:].strip() + "\n"
        else:
            rule = re.fullmatch(r"= equivalent: (\S.*)|@ (\w+)", line)
            if not rule:
                sys.exit(f"{path}:{n}: expected \"= equivalent: reason\" or \"@ test\"")
            if mutations[-1].equivalent or mutations[-1].test:
                sys.exit(f"{path}:{n}: more than one \"=\" or \"@\" line in an entry")
            mutations[-1].equivalent, mutations[-1].test = rule.groups()
    if not mutations:
        sys.exit(f"{path}: no mutations")
    names = [m.name for m in mutations]
    for m in mutations:
        old, new = ([t for t, _, _ in tokens(text)] for text in (m.old, m.new))
        if not old:
            sys.exit(f"{path}:{m.line}: [{m.name}] has no old text")
        if old == new:
            sys.exit(f"{path}:{m.line}: [{m.name}] changes nothing")
        if names.count(m.name) > 1:
            sys.exit(f"{path}:{m.line}: [{m.name}] is there twice")
    return mutations


def sources():
    return sorted(p for d in ("src", "include") for p in (ROOT / d).rglob("*") if p.suffix in SUFFIXES)


# Comments, strings and characters, words and numbers, operators (longest first); any other character is a token
TOKEN = re.compile(r'''(//[^\n]*|/\*.*?\*/)|"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'|\w+
                   |<<=|>>=|\.\.\.|->\*|::|->|\.\*|\+\+|--|<<|>>|<=|>=|==|!=|&&|\|\||[-+*/%&|^]=|\#\#|\S''',
                   re.DOTALL | re.VERBOSE)


def tokens(text):
    """The C++ tokens without the comments, as [(token, start, end)]"""
    return [(m[0], m.start(), m.end()) for m in TOKEN.finditer(text) if not m[1]]


def find(mutation, sources):
    """The only place of the old text in the code, as (path, start, end); otherwise a message. Tokens are compared, so
    spaces, line breaks and comments make no difference, and a comment, a string or a part of a name is no match."""
    old = [t for t, _, _ in tokens(mutation.old)]
    places = []
    for path, code in sources.items():
        names = [t for t, _, _ in code]
        places += [(path, code[i][1], code[i + len(old) - 1][2]) for i in range(len(names) - len(old) + 1)
                   if names[i:i + len(old)] == old]
    if len(places) == 1:
        return places[0], None
    where = ", ".join(position(*p[:2]) for p in places)
    return None, f"found at {len(places)} places ({where}), must be 1" if places else "not found in src/ and include/"


def position(path, start):
    return f"{path.relative_to(ROOT)}:{path.read_text(encoding='utf-8').count(chr(10), 0, start) + 1}"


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
    parser.add_argument("--cxx", default=os.environ.get("CXX") or "c++")
    args = parser.parse_args()

    if not shutil.which(args.cxx):
        sys.exit(f"there is no compiler \"{args.cxx}\"")

    mutations = read_mutations(pathlib.Path(__file__).with_name("mutations.txt"))
    texts = {p: p.read_text(encoding="utf-8") for p in sources()}
    code = {p: tokens(text) for p, text in texts.items()}
    # All entries are looked up first, also those that --only leaves out
    places, bad = {}, 0
    for m in mutations:
        places[m.name], error = find(m, code)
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
            path, start, end = places[m.name]
            tree = builder.tree(str(number))
            relative = path.relative_to(ROOT)
            text = texts[path]
            (tree / relative).write_text(text[:start] + m.new.rstrip() + text[end:], encoding="utf-8")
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
                    print(f"noticed         [{m.name}] ({position(*places[m.name][:2])}): {', '.join(failed)}")
                    noticed += 1
    left_out = len(mutations) - len(selected) - sum(not p for p in places.values())
    print(f"{'FAIL' if bad else 'PASS'}: {len(mutations)} mutations: {noticed} noticed, {equivalent} equivalent, "
          f"{bad} with a problem" + (f", {left_out} not run" if left_out else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
