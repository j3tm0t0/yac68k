#!/usr/bin/env python3
"""Mutation check: do the unit tests notice when the core is wrong?

    tests/mutation/run.py [--only TEXT | --changed BASE [--list] | --check] [--all-tests] [--shard I/N]
                          [--minutes N] [--jobs N] [--cxx c++]

Each entry of tests/mutation/mutations.txt changes one place of src/ or include/. The core is built with that change
(in a temporary directory; the source tree is not touched) and the unit tests (tests/*_test.cpp and
tests/*/*_test.cpp, except those that need GNU MPFR) run with it until one notices it, first the one that the entry
names; with --all-tests always all of them. A change that no test notices is a gap in the tests.

Exit status 1 if a mutation survives, no longer fits the source, does not compile, is in code that is not compiled, is
marked as equivalent but is noticed, or is not noticed by the test that the entry names; also if --minutes N were over
before the first one, so that none has run. Run by hand: after a change of
the structure of the core, after a change of the tests, and for a new CPU model. CI runs --check, which
builds and tests the unchanged core, so that the script keeps working, and fails (exit status 1) for entries that no
longer fit the source or name a test that does not run, so that a change of the core updates them. For a pull request it
also runs --changed: the entries that the difference to BASE concerns (tests/mutation/changed.py). See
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
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import changed as changes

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


class Code(list):
    """The tokens of a file, with the index of each"""

    def __init__(self, text):
        super().__init__(tokens(text))
        self.names, self.places = [t for t, _, _ in self], {}
        for i, t in enumerate(self.names):
            self.places.setdefault(t, []).append(i)


def find(mutation, sources):
    """The only place of the old text in the code, as (path, start, end); otherwise a message. Tokens are compared, so
    spaces, line breaks and comments make no difference, and a comment, a string or a part of a name is no match."""
    old = [t for t, _, _ in tokens(mutation.old)]
    places = []
    for path, code in sources.items():
        # The rarest token of the text says where to look: this is done for every entry
        at, rest = min(((at, code.places.get(t, ())) for at, t in enumerate(old)), key=lambda p: len(p[1]))
        places += [(path, code[i - at][1], code[i - at + len(old) - 1][2]) for i in rest
                   if i >= at and code.names[i - at:i - at + len(old)] == old]
    if len(places) == 1:
        return places[0], None
    where = ", ".join(position(*p[:2]) for p in places)
    return None, f"found at {len(places)} places ({where}), must be 1" if places else "not found in src/ and include/"


def position(path, start):
    return f"{path.relative_to(ROOT)}:{path.read_text(encoding='utf-8').count(chr(10), 0, start) + 1}"


class Builder:
    def __init__(self, cxx, tmp, jobs):
        self.cxx, self.tmp, self.jobs = cxx, tmp, jobs
        tests = sorted((ROOT / "tests").glob("*_test.cpp")) + sorted((ROOT / "tests").glob("*/*_test.cpp"))
        # Not the comparisons with GNU MPFR, which need that library
        self.tests = [t for t in tests if "<mpfr.h>" not in t.read_text(encoding="utf-8")]
        self.left_out = [self.name(t) for t in tests if t not in self.tests]
        self.units = sorted((ROOT / "src").glob("*.cpp"))
        # By the index of the test: the seconds that it took with the unchanged core, and those that it may take
        self.seconds, self.limits = {}, {}
        self.uses, self.unit_uses, self.reference = {}, {}, {}
        self.locks = {source: threading.Lock() for source in self.units + self.tests}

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

    def used(self, tree, source, out):
        """The files of the tree that went into `out`, from its .d file, and a message if there is a wrong one"""
        rule = out.with_suffix(".d").read_text(encoding="utf-8")
        files = [(tree / f).resolve() for f in shlex.split(rule.split(": ", 1)[1].replace("\\\n", " "))]
        for f in files:
            if ROOT / "src" in f.parents or ROOT / "include" in f.parents:
                return None, f"{source} includes {f} by an absolute path: it would not see the change"
        return {f.relative_to(tree.resolve()) for f in files if tree.resolve() in f.parents}, None

    def compile_test(self, i):
        """Compiles a test with the unchanged headers, if that is not done, and notes which files of src/ and include/ it
        uses"""
        with self.locks[self.tests[i]]:
            if i in self.uses:
                return None
            out = self.original / f"test{i}.o"
            error = self.compile(self.tests[i], self.original, out)
            if not error:
                uses, error = self.used(self.original, self.tests[i], out)
            if not error:
                self.uses[i] = uses
            return error

    def run_original(self, tree, copy, tests):
        """Builds the unchanged core in `tree` and runs these tests (their indexes) with it, which sets their time
        limits. `copy` is a second tree of the same, for code_of(). Returns what run() does"""
        self.original, self.copy = tree, copy
        with ThreadPoolExecutor(self.jobs) as pool:
            for error in pool.map(self.compile_test, tests):
                if error:
                    return None, error

            def unit(source):
                out = tree / f"core_{source.stem}.o"
                error = self.compile(source, tree, out)
                if not error:
                    self.unit_uses[source], error = self.used(tree, source, out)
                return error
            for error in pool.map(unit, self.units):
                if error:
                    return None, error
            core = [str(tree / f"core_{u.stem}.o") for u in self.units]
            failed = {}
            for i, (status, seconds, error) in zip(tests, pool.map(
                    lambda i: self.run_test(tree, core, i, None, UNCHANGED), tests)):
                if error:
                    return None, error
                self.seconds[i], self.limits[i] = seconds, max(LEAST, FACTOR * seconds)
                if status:
                    failed[self.name(self.tests[i])] = " (timeout)" if status == "timeout" else ""
        return failed, None

    def code(self, tree, source):
        """The object code of a file of src/ or tests/ with the core of `tree`. Without optimization, so that a change
        without effect is still seen, but one in code that is not compiled (an unused file or template) is not"""
        out = tree / f"compare{(self.units + self.tests).index(source)}.o"
        error = self.compile(source, tree, out, "-O0")
        if error:
            sys.exit(error)
        code = out.read_bytes()
        out.unlink()
        return code

    def code_of(self, source):
        """The code of the original, for same_code(), and a message if that of a second copy of the original differs from
        it: then same_code() could never find a change that is not compiled"""
        with self.locks[source]:
            if source not in self.reference:
                code = self.code(self.original, source)
                self.reference[source] = code, None if self.code(self.copy, source) == code else (
                    f"two copies of the unchanged core give different code for {source.relative_to(ROOT)} (is the path "
                    "of the directory in it?)")
            return self.reference[source]

    def same_code(self, tree, changed):
        """Whether the core of `tree`, where the file `changed` differs from the original, compiles to the same code.
        The tests that use the file count too: inline functions of the header may be called only there"""
        for i in range(len(self.tests)):
            error = self.compile_test(i)
            if error:
                sys.exit(error)
        users = [u for u in self.units if changed in self.unit_uses[u]] + [
            t for i, t in enumerate(self.tests) if changed in self.uses[i]]
        for source in users:
            code, error = self.code_of(source)
            if error:
                sys.exit(error)
            if self.code(tree, source) != code:
                return False
        return True

    @staticmethod
    def name(test):
        return test.relative_to(ROOT / "tests").with_suffix("").as_posix()

    def run_test(self, tree, core, i, changed, limit):
        """Links a test with the objects of the core and runs it: (exit status or "timeout", seconds, None), or an error
        of the compiler as the last one"""
        program, test_object = tree / f"test{i}", self.original / f"test{i}.o"
        error = self.compile_test(i)
        if not error and changed in self.uses[i]:
            test_object = tree / f"test{i}.o"
            error = self.compile(self.tests[i], tree, test_object)
        error = error or self.error([self.cxx, "-pthread", str(test_object), *core, "-o", str(program)])
        if error:
            return None, 0, error
        start = time.monotonic()
        try:
            status = subprocess.run([str(program)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    timeout=limit).returncode
        except subprocess.TimeoutExpired:
            status = "timeout"
        program.unlink()
        return status, time.monotonic() - start, None

    def run(self, tree, changed, order, enough=None):
        """Builds the core of `tree`, where the file `changed` differs from the original, and runs the tests in this
        order (their indexes), until one fails that is in `enough`. Returns {name: how it ended} of those that fail, or a
        compiler error"""
        core = []
        for unit in self.units:
            out = tree / f"core_{unit.stem}.o"
            if changed in self.unit_uses[unit]:
                error = self.compile(unit, tree, out)
                if error:
                    return None, error
            else:
                out = self.original / out.name
            core.append(str(out))
        failed = {}
        for i in order:
            # Without a limit: --changed has not run it with the unchanged core, as it was to be needed only if the test
            # that an entry names does not notice it, which is an error in any case
            status, _, error = self.run_test(tree, core, i, changed, self.limits.get(i, LEAST))
            if error:
                return None, error
            if status:
                failed[self.name(self.tests[i])] = " (timeout)" if status == "timeout" else ""
                if enough and i in enough:
                    break
        return failed, None

    def tree(self, name):
        """A copy of the core, and of the tests, which may include files of src/ by a relative path"""
        tree = self.tmp / name
        for d in ("src", "include", "tests"):
            shutil.copytree(ROOT / d, tree / d, ignore=lambda directory, names: [
                n for n in names if not n.endswith(SUFFIXES) and not os.path.isdir(os.path.join(directory, n))])
        return tree


def concerned(base, mutations, places, texts):
    """The mutations that the difference to `base` concerns, the nearest first, as [((order, why), mutation)], and the
    members that are too common to select by"""
    change = changes.Change(ROOT, base, texts, tokens)
    before = changes.old_entries(ROOT, change.commit, read_mutations)
    selected = []
    for m in mutations:
        old, (path, start, _) = before.get(m.name), places[m.name]
        if not old or any(getattr(old, a) != getattr(m, a) for a in ("old", "new", "equivalent", "test")):
            why = 0, "is new" if not old else "has changed"
        else:
            why = change.reason(path.relative_to(ROOT).as_posix(), texts[path].count("\n", 0, start) + 1,
                                [t for t, _, _ in tokens(m.old)])
        if why:
            selected.append((why, m))
    selected.sort(key=lambda s: s[0][0])  # (stable)
    return selected, change.common


def select_changed(base, mutations, places, texts):
    """The mutations of concerned(); prints which, and why"""
    selected, common = concerned(base, mutations, places, texts)
    for (_, text), m in selected:
        print(f"selected        [{m.name}] (mutations.txt:{m.line}): {text}")
    if common:
        print(f"in changed lines, but in too many places to select by: {', '.join(common)}")
    return [m for _, m in selected]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--only", metavar="TEXT", help="only the mutations with TEXT in the name")
    group.add_argument("--changed", metavar="BASE", help="only the mutations that the changes since the branch left the "
                       "commit BASE concern, and those that are new or changed (tests/mutation/changed.py)")
    group.add_argument("--check", action="store_true", help="no mutation, only test the unchanged core")
    parser.add_argument("--all-tests", action="store_true",
                        help="run all tests with each mutation, to list all those that notice it")
    parser.add_argument("--shard", metavar="I/N", default="1/1",
                        help="only part I of N of the mutations, for a run on N machines")
    parser.add_argument("--list", action="store_true", help="with --changed: only say which, and why")
    parser.add_argument("--minutes", type=float, metavar="N",
                        help="start no mutation after N minutes; those left out are listed (NOT RUN), but are no "
                        "failure, unless no mutation has run")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument("--cxx", default=os.environ.get("CXX") or "c++")
    args = parser.parse_args()

    started = time.monotonic()
    if args.list and not args.changed:
        sys.exit("--list is for --changed")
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
    code = {p: Code(text) for p, text in texts.items()}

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
    if args.changed:
        selected = select_changed(args.changed, selected, places, texts)
        print(f"{len(selected)} of {len(mutations)} mutations selected", flush=True)
        if args.list:
            return 1 if bad else 0  # (an entry that does not apply)
    selected = selected[int(shard[1]) - 1::int(shard[2])]
    if args.changed and not selected:
        print(f"{'FAIL' if bad else 'PASS'}: nothing to run, {bad} with a problem")
        return 1 if bad else 0

    with tempfile.TemporaryDirectory(prefix="yac68k-mutation-") as tmp:
        builder = Builder(os.path.abspath(cxx), pathlib.Path(tmp),
                          args.jobs)  # absolute, as it runs in other directories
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
        everything = list(range(len(builder.tests)))
        number_of = {builder.name(t): i for i, t in enumerate(builder.tests)}
        needed = everything
        if args.changed and not args.all_tests and all(m.test for m in selected):
            needed = sorted({number_of[m.test] for m in selected})
        failed, error = builder.run_original(builder.tree("original"), builder.tree("copy"), needed)
        if error or failed:
            tests = error or ", ".join(name + end for name, end in failed.items())
            sys.exit(f"it does not work with the unchanged core: {tests}")
        if args.check:  # otherwise only for the files that need it: same_code()
            with ThreadPoolExecutor(args.jobs) as pool:
                for _, error in pool.map(builder.code_of, builder.units + builder.tests):
                    if error:
                        sys.exit(error)
        print(f"the unchanged core: {(time.monotonic() - started) / 60:.1f} minutes", flush=True)
        if args.check:
            if bad:
                print(f"FAIL: {len(builder.tests)} tests pass with the unchanged core, but {bad} of {len(mutations)} "
                      "entries no longer apply: correct them in tests/mutation/mutations.txt")
                return 1
            print(f"PASS: {len(builder.tests)} tests pass with the unchanged core; every entry applies")
            return 0

        def check(item):
            number, m = item
            if args.minutes and time.monotonic() - started > 60 * args.minutes:
                return m, None, None, None
            path, start, end = places[m.name]
            tree = builder.tree(str(number))
            relative = path.relative_to(ROOT)
            text = texts[path]
            (tree / relative).write_text(text[:start] + m.new + text[end:], encoding="utf-8")
            order, enough = everything, None
            if m.test and not args.all_tests:  # the others only if this one does not notice it, for the message
                order = [number_of[m.test]] + [i for i in everything if i != number_of[m.test]]
                enough = everything
            elif not m.equivalent and not args.all_tests:  # those that take the least time first
                order = enough = sorted(everything, key=lambda i: builder.seconds[i])
            failed, error = builder.run(tree, relative, order, enough)
            unused = not error and not failed and builder.same_code(tree, relative)
            shutil.rmtree(tree)
            return m, failed, error, unused

        noticed = equivalent = late = 0
        with ThreadPoolExecutor(args.jobs) as pool:
            for m, failed, error, unused in pool.map(check, enumerate(selected)):
                what = f"[{m.name}] (mutations.txt:{m.line}, {position(*places[m.name][:2])})"
                tests = ", ".join(name + end for name, end in failed.items()) if failed else "no test"
                if unused is None:
                    print(f"NOT RUN         {what}: --minutes {args.minutes:g} are over")
                    late += 1
                elif error:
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
                    print(f"NOT BY {m.test}  {what}: {'only ' if args.all_tests else ''}{tests}")
                    bad += 1
                elif not failed:
                    print(f"SURVIVED        {what}: no test notices it")
                    bad += 1
                else:
                    print(f"noticed         {what}: {tests}")
                    noticed += 1
                sys.stdout.flush()
    if late and late == len(selected):
        print(f"FAIL: --minutes {args.minutes:g} were over before the first mutation")
        return 1
    left_out = len(mutations) - len(selected) - sum(not p for p in places.values()) + late
    print(f"{'FAIL' if bad else 'PASS'}: {len(mutations)} mutations: {noticed} noticed, {equivalent} equivalent, "
          f"{bad} with a problem" + (f", {left_out} not run" if left_out else "") +
          (f" ({late} of them as the time was over)" if late else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
