"""Which entries of mutations.txt a change of src/ and include/ concerns (run.py --changed BASE, docs/testing.md).

An entry is selected if
1. it is new or changed itself;
2. its place is in a function with changed code (not only a comment);
3. its old text names a member (name_, or name_.field) or a function that ends or clears state (CLEARING) that is in a
   changed line, as another function may do now what the line of the entry does; or its place is in a function that a
   changed line calls, as that call may be gone, or be made in other cases. Without names that src/ and include/ have
   more than COMMON times: they would select a large part of all entries. In a function with T& x = member_;
   (references()), x.field counts as member_.field, in the entry and in the changed line;
4. its place is in a function that uses something which has changed outside functions: a macro, a member, a type, a
   constant or a table, also through other macros, constants and tables.
Where the structure of a file cannot be found, the whole file counts as changed. A file that is a part of a table or a
function (#include in the middle of one) counts as a change of that table or function.
"""
import bisect
import pathlib
import re
import subprocess
import tempfile

COMMON = 60
MEMBER = re.compile(r"[A-Za-z]\w*_")
CLEARING = re.compile(r"(clear|left|leave|reset|flush|forget|drop|finish)[A-Z0-9]\w*|end[A-Z]\w*")
NAME = re.compile(r"[A-Za-z_]\w*")
# Names in a declaration that say nothing about what is declared
WORDS = set("""alignas alignof auto bool break case char class const constexpr continue default defined define delete do
    double elif else endif enum explicit extern false final float for friend goto if ifdef ifndef include inline int long
    mutable namespace new noexcept nullptr operator override private protected public register return short signed sizeof
    static static_assert struct switch template this true typedef typename undef union unsigned using virtual void
    volatile while std int8_t int16_t int32_t int64_t uint8_t uint16_t uint32_t uint64_t uintptr_t size_t MODEL m68k
    detail""".split())


def names(tokens):
    return {t for t in tokens if NAME.fullmatch(t)} - WORDS


def references(tokens):
    """The local references to members in the code of a function: {x: {member_}} for T& x = member_; and also for
    a->member_, a.member_ and *member_"""
    found = {}
    for i, t in enumerate(tokens):
        if t == "&" and tokens[i + 2:i + 3] == ("=",):
            end = i + 3
            while end < len(tokens) and (tokens[end] in (".", "->", "*") or NAME.fullmatch(tokens[end])):
                end += 1
            if tokens[end:end + 1] == (";",) and MEMBER.fullmatch(tokens[end - 1]):
                found.setdefault(tokens[i + 1], set()).add(tokens[end - 1])
    return found


def pairs(tokens, refs):
    """The fields of members in these tokens, name_.field, also for name_->field, and for x.field with a reference x to
    name_ (references())"""
    return [f"{name}.{b}" for a, dot, b in zip(tokens, tokens[1:], tokens[2:])
            if dot in (".", "->") and NAME.fullmatch(b)
            for name in sorted(refs.get(a, ())) or [a] if MEMBER.fullmatch(name)]


def calls(tokens):
    """The names before a "(", also with template arguments between: name<4>(. And those whose address is taken, as for the
    table of the opcodes: &name, &C::name, &C::template name"""
    found = set()
    for i, t in enumerate(tokens):
        if t == "&":
            while tokens[i + 2:i + 3] == ["::"]:
                i += 2 + (tokens[i + 3:i + 4] == ["template"])
            found |= {name for name in tokens[i + 1:i + 2] if NAME.fullmatch(name) and name not in WORDS}
    for i, t in enumerate(tokens):
        if t != "(":
            continue
        at = i - 1
        if at > 0 and tokens[at] == ">":
            at = next((k - 1 for k in range(at, max(at - 16, 0), -1) if tokens[k] == "<"), at)
        if at >= 0 and NAME.fullmatch(tokens[at]) and tokens[at] not in WORDS:
            found.add(tokens[at])
    return found


class Region:
    """A function, or a declaration outside functions (a macro, a member, a type's head, a table), with its lines"""

    def __init__(self, first, last, function, words):
        self.first, self.last, self.function, self.words = first, last, function, words
        self.defines = set()  # of a declaration: the names that it declares
        self.code = ()  # its tokens
        self.name = ""  # of a function
        self.refs = {}  # of a function: its references()
        self.conditions = ()  # the #if, #elif and #else lines around it


class File:
    """The regions of a file. `tokens` is run.tokens()"""

    def __init__(self, text, tokens):
        self.text = text
        self.regions, self.includes, self.whole = [], [], False
        starts = [0] + [m.end() for m in re.finditer("\n", text)]
        # Preprocessor lines are regions of their own, and no part of the code around them
        blank, directives = list(text), []
        code = self.without_comments(text, tokens)
        for m in re.finditer(r"^[ \t]*#(?:[^\n]*\\\n)*[^\n]*", code, re.M):
            directives.append((m.start(), m.end()))
            blank[m.start():m.end()] = [c if c == "\n" else " " for c in text[m.start():m.end()]]
        line = self.line_of(starts)
        for start, end in directives:
            words = [t for t, _, _ in tokens(code[start:end])]
            region = Region(line(start), line(end), False, names(words))
            region.code = tuple(words)
            if words[1:2] in (["define"], ["undef"]):
                region.defines = set(words[2:3])
            elif words[1:2] == ["include"]:
                path = re.search(r'"([^"]+)"', text[start:end])
                if path:
                    self.includes.append((pathlib.PurePosixPath(path[1]).name, region.first))
            self.regions.append(region)
        self.parse(tokens("".join(blank)), line)
        self.condition()

    def condition(self):
        """Notes the #if ... around each region. Their names count as used in it, and so do those of the preprocessor
        lines inside it"""
        lines = [r for r in self.regions if r.code[:1] == ("#",)]
        for r in self.regions:
            if r.code[:1] != ("#",):
                r.words = r.words.union(*(d.words for d in lines if r.first < d.first < r.last))
        around = []
        for r in sorted(self.regions, key=lambda r: r.first):
            what = r.code[1] if r.code[:1] == ("#",) and len(r.code) > 1 else ""
            if what in ("if", "ifdef", "ifndef"):
                around.append((r.code,))
            elif what in ("elif", "else") and around:
                around[-1] += (r.code,)
            elif what == "endif" and around:
                around.pop()
            else:
                r.conditions = tuple(around)
                r.words = r.words | names(t for branch in around for code in branch for t in code)

    @staticmethod
    def without_comments(text, tokens):
        """The text with spaces instead of comments, so that the lines keep their numbers"""
        out, at = [], 0
        for _, start, end in tokens(text):
            out += [re.sub(r"[^\n]", " ", text[at:start]), text[start:end]]
            at = end
        return "".join(out) + re.sub(r"[^\n]", " ", text[at:])

    @staticmethod
    def line_of(starts):
        return lambda at: bisect.bisect_right(starts, at)

    def parse(self, code, line):
        """Finds the regions by the braces: those of a namespace, a class and an extern "C" are looked into"""
        i, head, scopes = 0, [], 0
        while i < len(code):
            t = code[i][0]
            if t == ";" or (t == ":" and head and head[-1][0] in ("public", "private", "protected")):
                if t == ";":
                    self.declaration(head + [code[i]], line)
                head = []
            elif t == "}":
                self.declaration(head, line)
                head, scopes = [], scopes - 1
                if scopes < 0:
                    self.whole = True
                    return
            elif t == "{":
                kind = self.kind([h[0] for h in head])
                if kind == "scope":
                    self.declaration(head, line)
                    head, scopes = [], scopes + 1
                else:
                    end = self.closing(code, i)
                    if end is None:
                        self.whole = True
                        return
                    if kind == "function":
                        block = head + code[i:end + 1]
                        region = Region(line(block[0][1]), line(block[-1][1]), True, names(b[0] for b in block))
                        region.code = tuple(b[0] for b in block)
                        region.refs = references(region.code)
                        region.name = next((a for a, b in zip(region.code, region.code[1:])
                                            if b == "(" and NAME.fullmatch(a) and a not in WORDS), "")
                        self.regions.append(region)
                        head = []
                    else:  # an initializer or an enum: a part of the declaration
                        head = head + code[i:end + 1]
                    i = end
            else:
                head.append(code[i])
            i += 1
        self.declaration(head, line)
        self.whole = self.whole or scopes != 0

    @staticmethod
    def closing(code, i):
        depth = 0
        for j in range(i, len(code)):
            depth += (code[j][0] == "{") - (code[j][0] == "}")
            if depth == 0:
                return j
        return None

    @staticmethod
    def kind(head):
        depth, plain = 0, []  # the words outside (...) and the <...> of a template
        words = list(head)
        while words[:1] == ["template"]:
            for j, t in enumerate(words):
                depth += {"<": 1, ">": -1, ">>": -2}.get(t, 0)
                if j and depth <= 0:
                    break
            words, depth = words[j + 1:], 0
        for t in words:
            depth -= t in (")", "]", "}")
            if depth == 0:
                plain.append(t)
            depth += t in ("(", "[", "{")
        if "namespace" in plain or words[:1] == ["extern"] and len(words) == 2:
            return "scope"
        if "=" in plain and "operator" not in plain or "enum" in plain:
            return "data"
        if ")" in plain:
            # Core() : d_{0} { ... }: the first brace belongs to the member before it
            member = ":" in plain[plain.index(")"):] and (NAME.fullmatch(words[-1]) or words[-1] == ">")
            return "data" if member else "function"
        return "scope" if {"class", "struct", "union"} & set(plain) else "data"

    def declaration(self, head, line):
        if head:
            region = Region(line(head[0][1]), line(head[-1][1]), False, names(h[0] for h in head))
            region.code = tuple(h[0] for h in head)
            region.defines = self.declares(region.code) or region.words
            self.regions.append(region)

    @staticmethod
    def declares(code):
        """The names before the first (...), "=", "[", "{", "," or ";" of each declarator, and those in an enum; none
        if it has another form"""
        found, depth, value = set(), 0, False
        for i, t in enumerate(code):
            following = code[i + 1] if i + 1 < len(code) else ";"
            if t in ("(", "[", "{"):
                depth += 1
            elif t in (")", "]", "}"):
                depth -= 1
            elif depth == 0 and t == ",":
                value = False
            elif depth == 0 and t == "=":
                value = True
            elif NAME.fullmatch(t) and t not in WORDS:
                if "enum" in code[:2]:
                    if depth == 0 or following in ("=", ",", "}"):
                        found.add(t)
                elif depth == 0 and not value and following in ("(", "[", "{", "=", ",", ";", ":"):
                    found.add(t)
                    value = following == "("  # what follows the parameters declares nothing
                elif depth == 1 and code[i - 2:i] == ("(", "*") and not value:  # a pointer to a function
                    found.add(t)
                    value = True
        if {"class", "struct", "union"} & set(code) and not found:
            found = {t for i, t in enumerate(code) if i and code[i - 1] in ("class", "struct", "union") and NAME.match(t)}
        return found

    def at(self, first, last=None):
        return [r for r in self.regions if r.first <= (last or first) and first <= r.last]

    def refs(self, first, last=None):
        """The references() of the functions that have these lines"""
        found = {}
        for r in self.at(first, last):
            for x, members in r.refs.items():
                found[x] = found.get(x, set()) | members
        return found


def git(root, *args):
    r = subprocess.run(["git", "-C", str(root), *args], capture_output=True)
    if r.returncode:
        raise SystemExit(f"git {' '.join(args)}: {r.stderr.decode(errors='replace').strip()}")
    return r.stdout.decode("utf-8")


def hunks(old, new):
    """The changed lines of two texts without comments: [(first and count in old, first and count in new)]. Without
    lines, `first` is the line before them"""
    with tempfile.TemporaryDirectory() as tmp:
        for name, text in (("old", old), ("new", new)):
            pathlib.Path(tmp, name).write_text(text, encoding="utf-8")
        r = subprocess.run(["git", "diff", "--no-index", "--no-color", "--no-ext-diff", "-U0", "old", "new"], cwd=tmp,
                           capture_output=True)
        if r.returncode > 1:
            raise SystemExit(f"git diff: {r.stderr.decode(errors='replace')}")
    return [((int(a), int(b or 1)), (int(c), int(d or 1))) for a, b, c, d in re.findall(
        r"(?m)^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@", r.stdout.decode("utf-8"))]


class Change:
    """What differs between the commit where the work left `base` and the files of the working tree"""

    def __init__(self, root, base, texts, tokens):
        self.root, self.tokens = root, tokens
        self.commit = git(root, "merge-base", base, "HEAD").strip()
        old_names = [p for p in git(root, "ls-tree", "-r", "--name-only", self.commit, "src", "include").splitlines()]
        self.texts = {p.relative_to(root).as_posix(): t for p, t in texts.items()}
        self.files = {p: File(t, tokens) for p, t in self.texts.items()}
        self.functions, self.members, self.declared, self.whole, self.called = {}, {}, {}, {}, {}
        declared = {}, {}  # before and after, in the files that differ: {name: {its declarations: place}}
        for path in sorted(set(old_names) | set(self.texts)):
            if pathlib.PurePosixPath(path).suffix not in (".cpp", ".h", ".hpp", ".inc"):
                continue
            old = git(root, "show", f"{self.commit}:{path}") if path in old_names else ""
            new = self.texts.get(path, "")
            if old == new:
                continue
            before, after = File(old, tokens), self.files.get(path) or File(new, tokens)
            self.compare(path, before, after)
            for file, names_of in zip((before, after), declared):
                for r in file.regions:
                    for word in () if r.function else r.defines:
                        names_of.setdefault(word, {}).setdefault((r.code, r.conditions), f"{path}:{r.first}")
        # A name whose declaration is not there any more, but another one is. A declaration that only has another place is
        # no change. What uses a name that is new or gone has changed itself, but for a macro, which can hide another name.
        # (Not seen: a new function or constant that hides one, or an overload that fits better)
        for word in sorted(set(declared[0]) | set(declared[1])):
            old, new = (names_of.get(word, {}) for names_of in declared)
            other = [code for code in list(old) + list(new) if (code in old) != (code in new)]
            if (old and new and set(old) - set(new)) or any(code[0][:1] == ("#",) for code in other):
                self.declared[word] = ([place for code, place in new.items() if code not in old] or
                                       list(new.values()) or list(old.values()))[0]
        self.spread()
        count = {}
        for path, text in self.texts.items():
            words = [word for word, _, _ in tokens(text)]
            for word in words + pairs(words, {}):
                count[word] = count.get(word, 0) + 1
        self.common = sorted(m for m in self.members if count.get(m, 0) > COMMON)
        for m in self.common:
            del self.members[m]
        self.called = {word: path for word, path in self.called.items() if count.get(word, 0) <= COMMON}

    def compare(self, path, before, after):
        """Notes the functions with changed code, and the members and functions of CLEARING that the changed lines name"""
        texts = [File.without_comments(file.text, self.tokens) for file in (before, after)]
        for places in hunks(*texts):
            was, now = ([t for t, _, _ in self.tokens("\n".join(text.split("\n")[max(first - 1, 0):first - 1 + count]))]
                        if count else [] for text, (first, count) in zip(texts, places))
            if was == now:
                continue
            for word in was + now:
                if MEMBER.fullmatch(word) or CLEARING.fullmatch(word):
                    self.members.setdefault(word, path)
            for words, file, (first, count) in zip((was, now), (before, after), places):
                for word in pairs(words, file.refs(first, first + count - 1)) if count else ():
                    self.members.setdefault(word, path)
            # In a function or a macro; a declaration calls nothing
            for words, file, (first, count) in zip((was, now), (before, after), places):
                if any((r.function or r.code[:2] == ("#", "define")) and r.first < first + count and first <= r.last
                       for r in file.regions):
                    for word in calls(words):
                        self.called.setdefault(word, path)
            first, count = places[1]
            for r in after.regions:  # without a line: in the function that has the lines before and after it
                if r.function and (r.first < first + count and first <= r.last if count else r.first <= first < r.last):
                    self.functions.setdefault(path, set()).add((r.first, r.last))
            self.touch_file(path)
        # A function that has other #if ... around it than before
        old = {}
        for r in before.regions:
            if r.function:
                old.setdefault(r.code, set()).add(r.conditions)
        for r in after.regions:
            if r.function and r.conditions not in old.get(r.code, {r.conditions}):
                self.functions.setdefault(path, set()).add((r.first, r.last))

    def touch_file(self, path, seen=()):
        """A changed file whose lines do not say what they belong to: the regions that include it have changed"""
        file = self.files.get(path)
        if file is None or path in seen or path in self.whole:
            return
        name = pathlib.PurePosixPath(path).name
        around = [(p, r) for p, f in self.files.items() for n, line in f.includes if n == name
                  for r in f.regions if r.first < line <= r.last]
        if not file.whole and not around:
            return
        self.whole[path] = "a part of what includes it" if around else "its structure is not known"
        for p, r in around:
            if r.function:
                self.functions.setdefault(p, set()).add((r.first, r.last))
            else:
                for word in r.defines:
                    self.declared.setdefault(word, f"{p}:{r.first}")
            self.touch_file(p, (*seen, path)) if self.files[p].whole else None

    def spread(self):
        """Macros, constants and tables that use a changed one, also in a file that is a part of a table. Not types and
        members: with them nearly every function would count"""
        parts = {pathlib.PurePosixPath(n).name for f in self.files.values() for n, line in f.includes
                 if any(r.first < line <= r.last for r in f.regions)}
        while True:
            done = set(self.declared)
            for path, file in self.files.items():
                part = pathlib.PurePosixPath(path).name in parts
                for r in file.regions:
                    if r.function or not r.words & done:
                        continue
                    if part:
                        self.touch_file(path)
                    if r.code[:2] == ("#", "define") or {"const", "constexpr"} & set(r.code) and "=" in r.code:
                        for word in r.defines - set(self.declared):
                            self.declared[word] = f"{path}:{r.first}"
            if done == set(self.declared):
                return

    def reason(self, path, line, old_words):
        """Why an entry with this place and these words in its old text is selected: (order, text), or None"""
        if path in self.whole:
            return 2, f"{path}: {self.whole[path]}"
        for first, last in self.functions.get(path, {}):
            if first <= line <= last:
                return 1, f"in changed code, {path}:{first}-{last}"
        named = sorted(set(old_words).union(pairs(old_words, self.files[path].refs(line))) & set(self.members))
        if named:
            return 2, f"names {named[0]}, changed in {self.members[named[0]]}"
        for r in self.files[path].at(line):
            if r.function and r.name in self.called:
                return 3, f"in {r.name}(), which a changed line of {self.called[r.name]} calls"
            used = sorted(r.words & set(self.declared))
            if used:
                return 3, f"uses {used[0]}, declared in changed code at {self.declared[used[0]]}"
        return None


def old_entries(root, commit, read):
    """The entries of mutations.txt at the commit, by name. `read` is run.read_mutations()"""
    path = "tests/mutation/mutations.txt"
    if not git(root, "ls-tree", "--name-only", commit, path):
        return {}
    with tempfile.TemporaryDirectory() as tmp:
        copy = pathlib.Path(tmp, "mutations.txt")
        copy.write_text(git(root, "show", f"{commit}:{path}"), encoding="utf-8")
        return {m.name: m for m in read(copy)}
