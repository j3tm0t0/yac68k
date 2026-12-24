#!/usr/bin/env python3
"""Mutation check: do the unit tests notice when the core is wrong?

    tests/mutation/run.py [--only TEXT | --check] [--shard I/N] [--jobs N] [--cxx c++]

Each entry of tests/mutation/mutations.txt changes one place of src/ or include/. The core is built with that change
(in a temporary directory; the source tree is not touched) and every unit test (tests/*_test.cpp and
tests/*/*_test.cpp, except those that need GNU MPFR) runs with it. A change that no test notices is a gap in the tests.

Exit status 1 if a mutation survives, no longer fits the source, does not compile, is in code that is not compiled, is
marked as equivalent but is noticed, or is not noticed by the test that the entry names. Run by hand: after a change of
the structure of the core, after a change of the tests, and for a new CPU model. CI runs only --check, which
builds and tests the unchanged core, so that the script keeps working, and fails (exit status 1) for entries that no
longer fit the source or name a test that does not run, so that a change of the core updates them. See
docs/testing.md.
"""
import argparse
import os
import pathlib
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor

ROOT = pathlib.Path(__file__).resolve().parents[2]
SUFFIXES = (".cpp", ".h", ".hpp", ".inc")
# Seconds for one test with the unchanged core. With a change: LEAST, or FACTOR times what the unchanged core took if
# that is more, so that a slow test or a busy machine does not count as a change that the test notices
UNCHANGED, LEAST, FACTOR = 1800, 300, 5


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
            rule = re.fullmatch(r"= equivalent: (\S.*)|@ (\S+)", line)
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
        tests = sorted((ROOT / "tests").glob("*_test.cpp")) + sorted((ROOT / "tests").glob("*/*_test.cpp"))
        # Not the comparisons with GNU MPFR, which need that library
        self.tests = [t for t in tests if "<mpfr.h>" not in t.read_text(encoding="utf-8")]
        self.left_out = [self.name(t) for t in tests if t not in self.tests]
        self.units = sorted((ROOT / "src").glob("*.cpp"))
        self.limits = {}  # seconds, by the index of the test: run()

    def compile(self, source, tree, out, optimize="-O1"):
        """Compiles the copy in `tree` of a file of src/ or tests/, and writes the names of the files used to a .d file
        next to `out`. With all models, so that their tests run too. All names are relative to the tree, so that the
        code does not depend on where it is"""
        return self.error([self.cxx, "-std=c++11", optimize, "-DYAC68K_WITH_68010", "-DYAC68K_WITH_68020",
                           "-DYAC68K_WITH_68030", "-DYAC68K_WITH_68040", "-DYAC68K_WITH_68060",
                           "-I", "include", "-I", "src",
                           "-MMD", "-MF", str(out.with_suffix(".d")), "-c", str(source.relative_to(ROOT)),
                           "-o", str(out)], tree)

    @staticmethod
    def error(command, directory=None):
        """Runs a compiler or linker. Returns its message if it fails, and None if not"""
        r = subprocess.run(command, capture_output=True, text=True, cwd=directory)
        return (r.stderr or f"exit status {r.returncode}") if r.returncode else None

    def compile_original(self, tree):
        """Compiles the tests with the unchanged headers, and notes which files of src/ and include/ each one uses"""
        self.original, self.uses = tree, []
        for i, t in enumerate(self.tests):
            error = self.compile(t, tree, tree / f"test{i}.o")
            if error:
                return error
            rule = (tree / f"test{i}.d").read_text(encoding="utf-8")
            files = [(tree / f).resolve() for f in shlex.split(rule.split(": ", 1)[1].replace("\\\n", " "))]
            for f in files:
                if ROOT / "src" in f.parents or ROOT / "include" in f.parents:
                    return f"{t} includes {f} by an absolute path: it would not see the change"
            self.uses.append({f.relative_to(tree.resolve()) for f in files if tree.resolve() in f.parents})
        return None

    def code(self, tree, source):
        """The object code of a file of src/ or tests/ with the core of `tree`. Without optimization, so that a change
        without effect is still seen, but one in code that is not compiled (an unused file or template) is not"""
        out = tree / "compare.o"
        error = self.compile(source, tree, out, "-O0")
        if error:
            sys.exit(error)
        return out.read_bytes()

    def compile_reference(self, copy):
        """Notes the code of the original for same_code(). Returns a message if the code of `copy`, a second copy of the
        original, differs from it: then same_code() could never find a change that is not compiled"""
        self.reference = {}
        for source in self.units + self.tests:
            self.reference[source] = self.code(self.original, source)
            if self.code(copy, source) != self.reference[source]:
                return (f"two copies of the unchanged core give different code for {source.relative_to(ROOT)} (is the "
                        "path of the directory in it?)")
        return None

    def same_code(self, tree, changed):
        """Whether the core of `tree`, where the file `changed` differs from the original, compiles to the same code.
        The tests that use the file count too: inline functions of the header may be called only there"""
        users = [t for t, uses in zip(self.tests, self.uses) if changed in uses]
        return all(self.code(tree, source) == self.reference[source] for source in self.units + users)

    @staticmethod
    def name(test):
        return test.relative_to(ROOT / "tests").with_suffix("").as_posix()

    def run(self, tree, changed=None):
        """Builds the core of `tree`, where the file `changed` differs from the original, and runs the tests. Returns
        {name: how it ended} of those that fail, or a compiler error. The first run, with changed=None, is that of the
        unchanged core: it sets the time limits of the others"""
        core = []
        for unit in self.units:
            out = tree / f"core_{unit.stem}.o"
            error = self.compile(unit, tree, out)
            if error:
                return None, error
            core.append(str(out))
        failed = {}
        for i, t in enumerate(self.tests):
            program, test_object = tree / f"test{i}", self.original / f"test{i}.o"
            error = None
            if changed in self.uses[i]:
                test_object = tree / f"test{i}.o"
                error = self.compile(t, tree, test_object)
            error = error or self.error([self.cxx, "-pthread", str(test_object), *core, "-o", str(program)])
            if error:
                return None, error
            start = time.monotonic()
            try:
                status = subprocess.run([str(program)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                        timeout=self.limits[i] if changed else UNCHANGED).returncode
            except subprocess.TimeoutExpired:
                status = "timeout"
            if not changed:
                self.limits[i] = max(LEAST, FACTOR * (time.monotonic() - start))
            if status:
                failed[self.name(t)] = " (timeout)" if status == "timeout" else ""
            program.unlink()
        return failed, None

    def tree(self, name):
        """A copy of the core, and of the tests, which may include files of src/ by a relative path"""
        tree = self.tmp / name
        for d in ("src", "include", "tests"):
            shutil.copytree(ROOT / d, tree / d, ignore=lambda directory, names: [
                n for n in names if not n.endswith(SUFFIXES) and not os.path.isdir(os.path.join(directory, n))])
        return tree


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--only", metavar="TEXT", help="only the mutations with TEXT in the name")
    group.add_argument("--check", action="store_true", help="no mutation, only test the unchanged core")
    parser.add_argument("--shard", metavar="I/N", default="1/1",
                        help="only part I of N of the mutations, for a run on N machines")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument("--cxx", default=os.environ.get("CXX") or "c++")
    args = parser.parse_args()

    cxx = shutil.which(args.cxx)
    if not cxx:
        sys.exit(f"there is no compiler \"{args.cxx}\" (one command, without options)")
    if args.jobs < 1:
        sys.exit("--jobs must be at least 1")
    shard = re.fullmatch(r"([1-9]\d*)/([1-9]\d*)", args.shard)
    if not shard or int(shard[1]) > int(shard[2]):
        sys.exit("--shard must be I/N with 1 <= I <= N")

    mutations = read_mutations(pathlib.Path(__file__).with_name("mutations.txt"))
    texts = {p: p.read_text(encoding="utf-8") for p in sources()}
    code = {p: tokens(text) for p, text in texts.items()}

    def stale(m, error):
        print(f"DOES NOT APPLY  [{m.name}] (mutations.txt:{m.line}): {error}")
        if args.check and os.environ.get("GITHUB_ACTIONS") == "true":  # shown with the pull request
            print(f"::error file=tests/mutation/mutations.txt,line={m.line}::[{m.name}] does not apply: {error}")

    # All entries are looked up first, also those that --only leaves out
    places, bad = {}, 0
    for m in mutations:
        places[m.name], error = find(m, code)
        if error:
            stale(m, error)
            bad += 1
    selected = [m for m in mutations if places[m.name] and (not args.only or args.only in m.name)]
    if args.only and not selected:
        sys.exit(f"no mutation that applies has \"{args.only}\" in its name")
    selected = selected[int(shard[1]) - 1::int(shard[2])]

    with tempfile.TemporaryDirectory(prefix="yac68k-mutation-") as tmp:
        builder = Builder(os.path.abspath(cxx), pathlib.Path(tmp))  # absolute, as it runs in other directories
        if builder.left_out:
            print(f"left out, as they need GNU MPFR: {', '.join(builder.left_out)}")
        for m in mutations:
            if not m.test or m.test in map(builder.name, builder.tests):
                continue
            error = f"the test {m.test} {'is left out' if m.test in builder.left_out else 'does not exist'}"
            if not args.check:
                sys.exit(f"mutations.txt:{m.line}: {error}")
            stale(m, error)
            bad += places[m.name] is not None  # otherwise it is counted already
        original = builder.tree("original")
        failed, error = None, builder.compile_original(original)
        if not error:
            failed, error = builder.run(original)
        if error or failed:
            tests = error or ", ".join(name + end for name, end in failed.items())
            sys.exit(f"it does not work with the unchanged core: {tests}")
        error = builder.compile_reference(builder.tree("copy"))
        if error:
            sys.exit(error)
        if args.check:
            if bad:
                print(f"FAIL: {len(builder.tests)} tests pass with the unchanged core, but {bad} of {len(mutations)} "
                      "entries no longer apply: correct them in tests/mutation/mutations.txt")
                return 1
            print(f"PASS: {len(builder.tests)} tests pass with the unchanged core; every entry applies")
            return 0

        def check(item):
            number, m = item
            path, start, end = places[m.name]
            tree = builder.tree(str(number))
            relative = path.relative_to(ROOT)
            text = texts[path]
            (tree / relative).write_text(text[:start] + m.new + text[end:], encoding="utf-8")
            failed, error = builder.run(tree, relative)
            unused = not error and not failed and builder.same_code(tree, relative)
            shutil.rmtree(tree)
            return m, failed, error, unused

        noticed = equivalent = 0
        with ThreadPoolExecutor(args.jobs) as pool:
            for m, failed, error, unused in pool.map(check, enumerate(selected)):
                what = f"[{m.name}] (mutations.txt:{m.line}, {position(*places[m.name][:2])})"
                tests = ", ".join(name + end for name, end in failed.items()) if failed else "no test"
                if error:
                    print(f"DOES NOT BUILD  {what}:\n{error[:2000]}")
                    bad += 1
                elif unused:
                    print(f"NOT COMPILED    {what}: the compiled code is the same as without the change")
                    bad += 1
                elif m.equivalent and failed:
                    print(f"NOT EQUIVALENT  {what}: noticed by {tests}")
                    bad += 1
                elif m.equivalent:
                    print(f"equivalent      {what}")
                    equivalent += 1
                elif failed and m.test and m.test not in failed:
                    print(f"NOT BY {m.test}  {what}: only {tests}")
                    bad += 1
                elif not failed:
                    print(f"SURVIVED        {what}: no test notices it")
                    bad += 1
                else:
                    print(f"noticed         {what}: {tests}")
                    noticed += 1
    left_out = len(mutations) - len(selected) - sum(not p for p in places.values())
    print(f"{'FAIL' if bad else 'PASS'}: {len(mutations)} mutations: {noticed} noticed, {equivalent} equivalent, "
          f"{bad} with a problem" + (f", {left_out} not run" if left_out else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
