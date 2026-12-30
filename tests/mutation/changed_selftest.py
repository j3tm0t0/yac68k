#!/usr/bin/env python3
"""Does run.py --changed select what it should? Changes a small core in a repository of its own, and compares the reasons
(tests/mutation/changed.py). Needs git and no compiler. CI runs it before run.py --check."""
import pathlib
import subprocess
import sys
import tempfile

import changed
import run

HEADER = """#ifndef CORE_H
#define CORE_H
// a comment
namespace m68k {
class Core {
public:
    int d_ = 0;
    bool wait_ = false, held_ = false;
    void (*hook_)(Core& c, int size) = nullptr;
    void step();
    int size() const { return d_ * 2; }
private:
    int other_[2] = {1, 2};
};
enum Kind { NONE, ONE = 1 };
} // namespace m68k
#endif
"""
CODE = """#include "core.h"
#define LOW(x) ((x) & 7)
#define SIX 6
#define INLINE inline
#define PLACE(x) (LOW(x) + 1)
namespace m68k {
static const int LIMIT = 5;
static const int TABLE[] = {
#include "table.inc"
};
static void first(Core& c) {
    c.d_ = PLACE(c.d_);
}
template <int N> struct Unit {
    int second(int a) const {
        if (a > LIMIT) { return a; }
        return TABLE[a];
    }
};
void Core::step() {
    clearWait();
    held_ = false;
}
static int kind(Core& c) {
    c.wait_ = true;
    return ONE;
}
static void hooks(Core& c) {
    c.hook_(c, 1);
}
#ifdef EXTRA
static int extra() { return 77; }
#endif
static int plain() { return 88; }
static int inside() {
#ifdef CHECKED
    check();
#endif
    return 55;
}
struct Made {
    int e, g; // (BUSY: so many uses that unit_ alone selects nothing)
    Made() : e{1}, g(2) {
        e = 3;
        g = 99;
    }
};
INLINE int inlined() { return 66; }
static void early(Core& c) {
    c.unit_.first = 0;
    BUSY
}
static void late(Core& c) {
    c.unit_.last = 0;
    c.unit_.first = 1;
}
template <int M> static int push(int a) { return a + M; }
static void flushAll(Core& c) {
    c.f = 44;
}
template <int S> static int sized(int a) { return a - S; }
static int opcode(int a) { return a - 11; }
static void table() {
    enter(1, thunk<&C::opcode>);
    enter(3, &C::template sized<4>);
}
static int tryPush(Core& c) {
    if (c.f) return 33;
    push<4>(c.f);
    flushAll(c);
    return 22;
}
static void refer(Core& c) {
    Part& t = c.part_;
    t.count = 7;
}
static void direct(Core& c) {
    c.part_.count = 8;
}
static void unlike(Unit<1>& t) {
    t.count = 9;
}
static void ending(Core& c) {
    c.part_.end = 6;
}
static void several(Core& c) {
    auto& p = *c.unit_->part_;
    p.used = 1;
    p.end = 2;
}
} // namespace m68k
"""
TABLE = "1, 2, 3,\n4, 5, SIX\n"
# An entry in each function, and one in the table
ENTRIES = {"first": "c.d_ = PLACE(c.d_);", "second": "return TABLE[a];", "step": "clearWait();\n- held_ = false;",
           "kind": "return ONE;", "wait": "c.wait_ = true;", "hooks": "c.hook_(c, 1);", "size": "return d_ * 2;",
           "table": "4, 5, SIX", "extra": "return 77;", "plain": "return 88;", "made": "g = 99;",
           "inlined": "return 66;", "inside": "return 55;",
           "late": "c.unit_.last = 0;", "push": "return a + M;", "flush": "c.f = 44;", "opcode": "return a - 11;", "sized": "return a - S;",
           "try": "return 22;", "refer": "t.count = 7;", "direct": "c.part_.count = 8;", "unlike": "t.count = 9;",
           "ending": "c.part_.end = 6;"}
CODE = CODE.replace("BUSY\n}", "c.unit_.other++; " * (changed.COMMON + 1) + "\n}")
MUTATIONS = "".join(f"[{name}]\n- {old}\n+ 0; // changed\n\n" for name, old in ENTRIES.items())

# (what is changed, file, old text, new text, the entries that have to be selected)
CASES = [
    ("a comment", "src/core.cpp", "namespace m68k {\n", "namespace m68k { // the core\n", ""),
    ("only spaces", "src/core.cpp", "{ return a; }", "{\n            return a;\n        }", ""),
    ("a function", "src/core.cpp", "return a;", "return a + 1;", "second"),
    ("a line more in a function", "src/core.cpp", "    return ONE;", "    c.d_++;\n    return ONE;", "kind wait first size"),
    ("a line less in a function", "src/core.cpp", "        if (a > LIMIT) { return a; }\n", "", "second"),
    ("another function clears a member", "src/core.cpp", "    c.hook_(c, 1);", "    c.held_ = true;\n    c.hook_(c, 1);",
     "hooks step"),
    ("another function calls clearWait()", "src/core.cpp", "    return ONE;", "    clearWait();\n    return ONE;",
     "kind wait step"),
    ("a macro in a macro", "src/core.cpp", "& 7)", "& 15)", "first"),
    ("a constant", "src/core.cpp", "LIMIT = 5", "LIMIT = 6", "second"),
    ("a part of a table", "src/table.inc", "1, 2", "1, 9", "second table"),
    ("the type of a member", "include/core.h", "int d_ = 0;", "long d_ = 0;", "first size"),
    ("a line with two members", "include/core.h", "held_ = false;", "held_ = true;", "step kind wait"),
    ("a pointer to a function", "include/core.h", "Core& c, int size)", "Core& c, long size)", "hooks"),
    ("an enum", "include/core.h", "ONE = 1", "ONE = 2", "kind wait"),
    ("a function in a class", "include/core.h", "int size() const", "long size() const", "size first"),
    ("a member at another place", "include/core.h", "    void step();\n", "", ""),
    ("a new member that nothing uses", "include/core.h", "    void step();\n", "    void step();\n    int last;\n", ""),
    ("an #if around a function", "src/core.cpp", "static void hooks(Core& c) {\n    c.hook_(c, 1);\n}\n",
     "#ifdef HOOKS\nstatic void hooks(Core& c) {\n    c.hook_(c, 1);\n}\n#endif\n", "hooks"),
    ("braces that do not match", "src/core.cpp", "static const int LIMIT = 5;", "}\nstatic const int LIMIT = 5;",
     "first second step kind wait hooks extra plain made inlined inside late push flush try opcode sized "
     "refer direct unlike ending"),
    ("a macro in an #ifdef inside a function", "src/core.cpp", "#define SIX 6\n", "#define SIX 6\n#define CHECKED\n",
     "inside"),
    ("a macro in a part of a table", "src/core.cpp", "SIX 6", "SIX 7", "second table"),
    ("a macro that hides a constant", "src/core.cpp", "template <int N>", "#define LIMIT 6\ntemplate <int N>", "second"),
    ("an #endif at another place", "src/core.cpp", "#endif\nstatic int plain() { return 88; }",
     "static int plain() { return 88; }\n#endif", "plain"),
    ("another #ifdef that is there already", "src/core.cpp", "static int plain() { return 88; }\n",
     "#ifdef EXTRA\nstatic int plain() { return 88; }\n#endif\n", "plain"),
    ("a constructor with braces for a member", "src/core.cpp", "e = 3;", "e = 4;", "made"),
    ("a macro before a function", "src/core.cpp", "INLINE inline", "INLINE static", "inlined"),
    ("a macro in the #ifdef around a function", "src/core.cpp", "#define SIX 6\n", "#define SIX 6\n#define EXTRA\n",
     "extra"),
    ("another function sets a field of a common member", "src/core.cpp", "    c.hook_(c, 1);",
     "    c.unit_.last = 5;\n    c.hook_(c, 1);", "hooks late"),
    ("a call is gone", "src/core.cpp", "    push<4>(c.f);\n", "", "try push"),
    ("a call only in some cases", "src/core.cpp", "    flushAll(c);\n", "    if (c.f) flushAll(c);\n", "try flush"),
    ("a function whose address is taken", "src/core.cpp", "enter(1,", "enter(2,", "opcode"),
    ("a template whose address is taken", "src/core.cpp", "enter(3,", "enter(4,", "sized"),
    ("a member through a reference", "src/core.cpp", "p.used = 1;", "p.count = 1;", "direct refer"),
    ("no member through a reference any more", "src/core.cpp", "    p.end = 2;\n", "", "ending"),
    ("a member that an entry names through a reference", "src/core.cpp", "    c.hook_(c, 1);",
     "    c.part_.count = 5;\n    c.hook_(c, 1);", "hooks direct refer ending"),
    ("the same name, but no reference to a member", "src/core.cpp", "    c.hook_(c, 1);",
     "    t.count = 5;\n    c.hook_(c, 1);", "hooks"),
    ("a new entry", "tests/mutation/mutations.txt", "[kind]", "[kind of another name]", "kind of another name"),
    ("another test in an entry", "tests/mutation/mutations.txt", "- return ONE;\n+ 0; // changed\n",
     "- return ONE;\n+ 0; // changed\n@ some_test\n", "kind"),
]


def main():
    failures = 0
    with tempfile.TemporaryDirectory(prefix="yac68k-changed-") as tmp:
        root = pathlib.Path(tmp).resolve()
        files = {"include/core.h": HEADER, "src/core.cpp": CODE, "src/table.inc": TABLE,
                 "tests/mutation/mutations.txt": MUTATIONS}

        def write():
            for name, text in files.items():
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_text(text, encoding="utf-8")
        write()
        for command in ("init -q", "add -A", "-c user.name=test -c user.email=test@example.invalid commit -q -m base"):
            subprocess.run(["git", "-C", str(root), "-c", "commit.gpgsign=false", *command.split()], check=True)
        run.ROOT = root
        for title, name, old, new, expected in CASES:
            assert files[name].count(old) == 1, title
            write()
            (root / name).write_text(files[name].replace(old, new), encoding="utf-8")
            texts = {p: p.read_text(encoding="utf-8") for p in run.sources()}
            code = {p: run.Code(text) for p, text in texts.items()}
            mutations = run.read_mutations(root / "tests/mutation/mutations.txt")
            places = {m.name: run.find(m, code)[0] for m in mutations}
            got = {m.name: why for why, m in run.concerned("HEAD", [m for m in mutations if places[m.name]], places,
                                                           texts)[0]}
            expected = {expected} if expected in got else set(expected.split())
            if set(got) != expected:
                failures += 1
                print(f"{title}: selected {got}, not {sorted(expected)}")
    print(f"{'FAIL' if failures else 'PASS'}: {len(CASES)} changes, {failures} with another selection")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
