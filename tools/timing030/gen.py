#!/usr/bin/env python3
# Turns the transcription of the MC68030 User's Manual's timing tables (section 11, pages 11-26 to 11-60), in
# um30-tables.tsv, into src/m68030_timing_data.inc. The transcription is by hand from the page images, one line per
# printed row (README.md in this directory). This script reorders it, resolves each row's mark by the legend of its
# own page (the same mark means another table on another page), and applies the corrections in OVERRIDES, each with
# its reason. Anything it does not expect stops it.
#
#   python3 tools/timing030/gen.py > src/m68030_timing_data.inc
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
rows = list(csv.DictReader(open(os.path.join(HERE, 'um30-tables.tsv'), encoding='utf-8'), delimiter='\t'))
rows = [r for r in rows if '#legend' not in (r['instruction'] + r['operands'])]

# Effective address kinds. The full extension word formats (README, the choice of rows): without memory indirection, a
# word displacement with the base An or PC takes the rows "(d16,An)" and "(d16,An,Xn)" of the full format (kinds with
# F; 11-20 uses (d16,An,Xn) for ($800,A2,D3)), the others (B), (d16,B) and (d32,B); with memory indirection the B rows
# (B = base: 0, An, PC, Xn, An+Xn, PC+Xn, "Form does not affect timing", 11-27; 11-20 uses ([d16,B]) for ([$30,A4])),
# where an index before the indirection is part of B and I is the index after it. The memory indirect rows of the full
# format with An in place of B are not used.
MI = ['([%sB]%s%s)' % (bd, i, od) for bd in ('', 'd16,', 'd32,') for od in ('', ',d16', ',d32') for i in ('', ',I')]
# Python orders that as bd, od, i: index = 16 + 6 * bd + 2 * od + i
KINDS = ['Dn', 'An', '(An)', '(An)+', '-(An)', '(d16,An)', '(xxx).W', '(xxx).L', '#W', '#L', '(d8,An,Xn)',
         '(B)', '(d16,B)', '(d32,B)', '(d16,An)F', '(d16,An,Xn)F'] + MI
K = {k: i for i, k in enumerate(KINDS)}
assert K['([B])'] == 16 and K['([B],I)'] == 17 and K['([B],d16)'] == 18 and K['([d16,B])'] == 22
assert K['([d32,B],I,d32)'] == 33
NK = 34


def num(v):
    v = v.strip()
    return int(v) if v.isdigit() else None


# A part of an instruction's time: head, tail, cache case, no-cache case, prefetches of the no-cache case, reads and
# writes of the cache case, and whether the head adds the operation's head ("X+op head")
class Cell:
    def __init__(self, head, tail, cc, ncc, p, r, w, op_head=False):
        self.head, self.tail, self.cc, self.ncc, self.p, self.r, self.w = head, tail, cc, ncc, p, r, w
        self.op_head = op_head

    def c(self):
        return 'C030(%d, %d, %d, %d, %d, %d, %d, %d)' % (self.cc, self.ncc, self.head, self.tail, self.p, self.r,
                                                         self.w, 1 if self.op_head else 0)


def cell(r):
    h = r['head'].strip()
    op_head = h.endswith('+op head')
    if op_head:
        h = h[:-len('+op head')]
    head = 0 if h == '-' else int(h)
    tail = 0 if r['tail'].strip() == '-' else int(r['tail'])
    vals = [num(r[k]) for k in ('cc', 'cc_r', 'cc_w', 'ncc', 'ncc_p')]
    if any(v is None for v in vals):
        sys.exit('%s %s: not a number' % (r['page'], r['instruction'] + r['operands']))
    cc, cr, cw, ncc, p = vals
    return Cell(head, tail, cc, ncc, p, cr, cw, op_head)


def norm(s):
    s = s.replace('\u2013', '-').strip()
    for a, b in ((' or (d16,PC)', ''), (' or (d8,PC,Xn)', ''), (' or (d16,PC,Xn)', ''), ('$XXX', '(xxx)'),
                 ('XXX', '(xxx)')):
        s = s.replace(a, b)
    if ' or ([' in s:
        s = s[:s.index(' or ([')]
    return s


# A row label of the full format with An: its kind, or None for the memory indirect ones (not used)
def full_an(s):
    if s in ('(d16,An)', '(d16,An,Xn)'):
        return s + 'F'
    return None


def table(name):
    return [r for r in rows if r['table'] == name]


# Fetch, calculate and jump effective address (11.6.1, 11.6.3, 11.6.5) and the MMU's (11.7.1): one row per kind.
# The full format rows with An (FULL FORMAT group, "(d16,An)" to "([d16,An],Xn,d32)") are skipped
def kind_table(name):
    t = [None] * NK
    for r in table(name):
        s = norm(r['operands'])
        if s == '#<data>.B':
            continue  # equal to #<data>.W (checked below)
        if r['group'].startswith('FULL FORMAT') and 'An' in s:
            s = full_an(s)
            if s is None:
                continue
        if s == '#<data>.W':
            s = '#W'
        elif s == '#<data>.L':
            s = '#L'
        k = K.get(s)
        if k is None:
            sys.exit('%s: unknown kind %s' % (name, r['operands']))
        c = cell(r)
        if t[k] is not None:
            if t[k].c() == c.c():
                continue  # 11-36 prints ([B],d32) twice with the same values
            sys.exit('%s: two rows for %s' % (name, s))
        t[k] = c
    return t


fea = kind_table('Fetch Effective Address')
b_row = [r for r in table('Fetch Effective Address') if norm(r['operands']) == '#<data>.B'][0]
if cell(b_row).c() != fea[K['#W']].c():
    sys.exit('11-26: #<data>.B and #<data>.W differ')
cea = kind_table('Calculate Effective Address')
jea = kind_table('Jump Effective Address')
# The MMU table (11-58, 11-59) has no FULL FORMAT group label on its first rows; its "(d16,An)" and "(d16,An,Xn)"
# after (d8,An,Xn) are full format rows with An, and so are the memory indirect rows with An
def mmu_table():
    t = [None] * NK
    seen_brief = False
    for r in table('MMU Effective Address Calculation'):
        s = norm(r['operands'])
        if s == '(d8,An,Xn)':
            seen_brief = True
        elif seen_brief and 'An' in s:
            s = full_an(s)
            if s is None:
                continue
        k = K.get(s)
        if k is None:
            sys.exit('MMU: unknown kind ' + s)
        if t[k] is not None:
            sys.exit('MMU: two rows for ' + s)
        t[k] = cell(r)
    # 11-58 has no ([d16,B],I,d32) row: that of ([d16,B],d32) (as the other I / no I pairs of the table are equal)
    t[K['([d16,B],I,d32)']] = t[K['([d16,B],d32)']]
    return t


mmu_ea = mmu_table()


# The immediate tables (11.6.2, 11.6.4): "#<data>.W,<kind>" and "#<data>.L,<kind>"
def imm_tables(name):
    t = {'W': [None] * NK, 'L': [None] * NK}
    for r in table(name):
        s = r['operands'].strip()
        if not s.startswith('#<data>.'):
            sys.exit('%s: %s' % (name, s))
        size, rest = s[8], norm(s[10:])
        if r['group'].startswith('FULL FORMAT') and 'An' in rest:
            rest = full_an(rest)
            if rest is None:
                continue
        if rest == '#<data>.L':
            rest = '#L'
        k = K.get(rest)
        if k is None:
            sys.exit('%s: unknown kind %s' % (name, s))
        if t[size][k] is not None:
            sys.exit('%s: two rows for %s' % (name, s))
        t[size][k] = cell(r)
    return t


fiea = imm_tables('Fetch Immediate Effective Address')
ciea = imm_tables('Calculate Immediate Effective Address')

# MOVE (11.6.6): the operation by destination; a source in memory or immediate adds its fetch effective address
move_rn = [None] * NK
move_ea = [None] * NK
for r in table('MOVE Instruction'):
    src, dst = r['operands'].split(',', 1)
    dst = norm(dst)
    if r['group'].startswith('FULL FORMAT') and 'An' in dst:
        dst = full_an(dst)
        if dst is None:
            continue
    k = K.get(dst)
    if k is None:
        sys.exit('MOVE: unknown destination ' + r['operands'])
    c = cell(r)
    if src == 'Rn':
        move_rn[k] = c
    elif src in ('EA', 'SOURCE'):
        if move_ea[k] is not None:
            sys.exit('MOVE: two rows for ' + r['operands'])
        move_ea[k] = c
    else:
        sys.exit('MOVE: unknown source ' + r['operands'])
for k in range(NK):  # a register source takes the EA row where there is no Rn row; the fetch of Rn is no part
    if move_rn[k] is None:
        move_rn[k] = move_ea[k]

# The marks of the instruction rows, by page (each page's legend): which effective address table to add. The others
# are cases ("+" maximum time, "%" and "+" of 11-45 the shift count) or notes (11-60's numbers, "***")
FEA, FIEA, CEA, CIEA, JEA, MMU = 'EA30_FETCH', 'EA30_FETCH_IMM', 'EA30_CALC', 'EA30_CALC_IMM', 'EA30_JUMP', 'EA30_MMU'
LEGEND = {
    '11-39': {'*': CEA, '#': FEA, '%': CIEA},
    '11-40': {'*': FEA, '**': FIEA},
    '11-41': {'*': FEA, '**': FIEA},
    '11-42': {'*': FEA, '**': FIEA},
    '11-43': {},
    '11-44': {'*': FEA, '**': CEA},
    '11-45': {'*': FEA},
    '11-46': {'*': FEA, '#': FIEA},
    '11-47': {'*': CIEA},
    '11-48': {},
    '11-49': {'*': FEA, '**': CEA, '#': FIEA, '##': CIEA, '%': JEA},
    '11-50': {},
    '11-51': {},
    '11-60': {'*': MMU, '**': MMU},
}
CASES = {'+', '1', '2', '3', '4', '***'}


def mark_of(r):
    marks = r['marks'].replace('*+', '* +').replace('#+', '# +').replace('%+', '% +')
    found = None
    for m in marks.split():
        if m[0].isdigit():
            m = m[1:]  # 11-60: "1*" to "4*", a note and a mark
        if not m or m in CASES:
            continue
        if r['page'] == '11-45' and m == '%':
            continue
        t = LEGEND[r['page']].get(m)
        if t is None:
            sys.exit('%s: mark %s of %s not in the legend' % (r['page'], m, r['instruction']))
        if found:
            sys.exit('%s: two marks' % r['instruction'])
        found = t
    return found or 'EA30_NONE'


# Corrections of the printed values (README.md, "Corrections"): (page, label) -> (field, printed, used, reason)
OVERRIDES = {
    ('11-45', 'ROXd Mem by 1'): [('w', 0, 1, 'no write cycle printed for a memory operand; it writes one')],
    ('11-51', 'RTE (Short Fault)'): [('ncc', 26, 36, 'CC 36 > NCC 26 printed: the NCC as CC (no prefetch share)')],
}
KIND_OVERRIDES = [
    # (table, kind, field, printed, used, reason)
    (cea, '([B],I,d32)', 'r', 2, 1, '11-31: 2 reads printed where every other memory indirect row has 1'),
    (ciea['L'], '([B],I,d16)', 'r', 2, 1, '11-34: 2 reads printed where every other memory indirect row has 1'),
]
for t, k, f, was, now, why in KIND_OVERRIDES:
    c = t[K[k]]
    if getattr(c, f) != was:
        sys.exit('override of %s %s: printed %s, not %s' % (k, f, getattr(c, f), was))
    setattr(c, f, now)

# Names of the rows that the label does not give, or gives twice
RENAME = {
    ('11-40', 'ADD.W EA,An'): 'R30_ADDA_W_EA_AN',  # printed ADD.W; the other rows of the table have ADDA.W
    ('11-45', 'LSd Dx,Dy', '%'): 'R30_LSD_DX_DY_LE',
    ('11-45', 'LSd Dx,Dy', '+'): 'R30_LSD_DX_DY_GT',
    ('11-45', 'ASR Dx,Dy', '%'): 'R30_ASR_DX_DY_LE',
    ('11-45', 'ASR Dx,Dy', '+'): 'R30_ASR_DX_DY_GT',
}
OP_TABLES = ('Special-Purpose MOVE Instruction', 'Arithmetical/Logical Instructions',
             'Immediate Arithmetical/Logical Instructions', 'Binary-Coded Decimal and Extended Instructions',
             'Single Operand Instructions', 'Shift/Rotate Instructions', 'Bit Manipulation Instructions',
             'Bit Field Manipulation Instructions', 'Conditional Branch Instructions', 'Control Instructions',
             'Exception-Related Instructions and Operations', 'Save and Restore Operations', 'MMU Instruction Timing')
instr = []
linear = []  # MOVEM: (name, base cell, per-register cell)
used_overrides = set()
for r in rows:
    if r['table'] not in OP_TABLES:
        continue
    label = (r['instruction'] + ' ' + r['operands']).strip()
    key3 = (r['page'], label, r['marks'].strip())
    name = RENAME.get(key3) or RENAME.get((r['page'], label))
    if not name:
        clean = label.replace('<5', 'LT5').replace('< 5', 'LT5').replace('*', '')
        name = 'R30_' + ''.join(ch if ch.isalnum() else '_' for ch in clean).upper()
        while '__' in name:
            name = name.replace('__', '_')
        name = name.rstrip('_')
    if any(name == x[0] for x in instr):
        sys.exit('two rows named ' + name)
    mark = mark_of(r)
    if label.startswith('MOVEM'):
        base = Cell(int(r['head']), int(r['tail']), 0, 0, num(r['ncc_p']), 0, 0)
        per = Cell(0, 0, 0, 0, 0, 0, 0)
        for f, k in (('cc', 'cc'), ('ncc', 'ncc'), ('r', 'cc_r'), ('w', 'cc_w')):
            v = r[k].replace(' ', '')
            a, b = (v.split('+') + [''])[:2] if '+' in v else ('0', v) if v.endswith('n') else (v, '0n')
            setattr(base, f, int(a))
            setattr(per, f, int(b[:-1] or 1) if b != '0n' else 0)
        linear.append((name, per))
        c = base
    else:
        c = cell(r)
    for f, was, now, why in OVERRIDES.get((r['page'], label), []):
        if getattr(c, f) != was:
            sys.exit('override of %s %s: printed %s, not %s' % (label, f, getattr(c, f), was))
        setattr(c, f, now)
        used_overrides.add((r['page'], label))
    instr.append((name, r['page'], label, c, mark))
if used_overrides != set(OVERRIDES):
    sys.exit('overrides not used: %s' % sorted(set(OVERRIDES) - used_overrides))

# Rows that the core takes one for the other (src/m68030_timing.inc): they must be equal
SAME = [('R30_MULS_L_EA_DN', 'R30_MULU_L_EA_DN')]
for a, b in SAME:
    ca = [c for n, p, l, c, m in instr if n == a][0]
    cb = [c for n, p, l, c, m in instr if n == b][0]
    if ca.c() != cb.c():
        sys.exit('%s and %s differ' % (a, b))

# What the core relies on: a unit's time from the tables is not below 0 before the overlap with the unit before
# (head <= cache case for every operation row: CC - min(H, T) >= 0), and the no-cache case is not below the cache case
for name, p, label, c, mark in instr:
    if c.cc < 1:
        sys.exit('a row with a cache case below 1: ' + name)
    if c.ncc < c.cc:
        sys.exit('a row with NCC below CC: ' + name)
    if c.head > c.cc:
        sys.exit('a row with a head above its cache case: ' + name)
for name, t in (('fea', fea), ('cea', cea), ('jea', jea), ('mmu', mmu_ea), ('fiea.W', fiea['W']),
                ('fiea.L', fiea['L']), ('ciea.W', ciea['W']), ('ciea.L', ciea['L']), ('move Rn', move_rn),
                ('move', move_ea)):
    for k, c in enumerate(t):
        if c is not None and c.ncc < c.cc:
            sys.exit('%s %s: NCC below CC' % (name, KINDS[k]))


def c_kind_table(name, t, note):
    print('// %s' % note)
    print('static const uint64_t %s[K30_COUNT] = {' % name)
    for k, c in zip(KINDS, t):
        print('    %s, // %s' % (c.c() if c else 'NONE30', k))
    print('};')
    print()


def enum_name(k):
    s = k.replace('#', 'IMM').replace('(xxx).', 'ABS')
    s = ''.join(ch if ch.isalnum() else '_' for ch in s).upper().strip('_')
    while '__' in s:
        s = s.replace('__', '_')
    return 'K30_' + ('MI_' if k.startswith('([') else '') + s


names = {}
for i, k in enumerate(KINDS):
    if not k:
        continue
    n = enum_name(k)
    if k == '(An)+':
        n = 'K30_PI'
    elif k == '-(An)':
        n = 'K30_PD'
    elif k == '(An)':
        n = 'K30_AI'
    elif k == '(d16,An)':
        n = 'K30_DI'
    elif k == '(d8,An,Xn)':
        n = 'K30_IX'
    elif k == '(d16,An)F':
        n = 'K30_DI_F'
    elif k == '(d16,An,Xn)F':
        n = 'K30_IX_F'
    if n in names.values():
        sys.exit('two kinds named ' + n)
    names[i] = n

print('// Generated by tools/timing030/gen.py from tools/timing030/um30-tables.tsv: do not edit.')
print("// MC68030 User's Manual, section 11 (pages 11-26 to 11-60): head, tail, cache case (CC) and no-cache case (NCC)")
print('// clocks, the prefetches of the NCC and the reads and writes of the CC, packed by C030(). NONE30: not a mode of')
print('// the instructions that use the table.')
print()
print('enum EaKind030 {')
for i in range(NK):
    if i in names:
        print('    %s = %d, // %s' % (names[i], i, KINDS[i]))
print('    K30_MI = 16, // memory indirect: K30_MI + 6 x (base displacement: null, word, long) + 2 x (outer: none,')
print('                 // word, long) + I (an index after the indirection)')
print('    K30_COUNT = %d' % NK)
print('};')
print()
c_kind_table('fea030', fea, 'Fetch effective address (11.6.1, 11-26, 11-27)')
c_kind_table('fieaW030', fiea['W'], 'Fetch immediate effective address, #<data>.W (11.6.2, 11-28 to 11-30)')
c_kind_table('fieaL030', fiea['L'], 'Fetch immediate effective address, #<data>.L (11.6.2, 11-28 to 11-30)')
c_kind_table('cea030', cea, 'Calculate effective address (11.6.3, 11-31, 11-32)')
c_kind_table('cieaW030', ciea['W'], 'Calculate immediate effective address, #<data>.W (11.6.4, 11-33 to 11-35)')
c_kind_table('cieaL030', ciea['L'], 'Calculate immediate effective address, #<data>.L (11.6.4, 11-33 to 11-35)')
c_kind_table('jea030', jea, 'Jump effective address (11.6.5, 11-36)')
c_kind_table('mmuEa030', mmu_ea, 'MMU effective address calculation (11.7.1, 11-58, 11-59); ([d16,B],I,d32), which the '
             'table lacks, as ([d16,B],d32)')
c_kind_table('moveRn030', move_rn, 'MOVE (11.6.6, 11-37, 11-38) from Dn or An, by destination')
c_kind_table('moveEa030', move_ea, 'MOVE (11.6.6, 11-37, 11-38) from memory or an immediate, by destination (with the '
             'source\'s fea030)')
print('// Instructions (11.6.7 to 11.6.18, 11.7.2; 11-39 to 11-51, 11-60), in the order of the manual')
print('enum InstrRow030 {')
for name, p, label, c, mark in instr:
    print('    %s, // %s %s' % (name, p, label))
print('    R30_COUNT')
print('};')
print('// The time of each row (MOVEM: with n = 0, per030 has what each register adds)')
print('static const uint64_t instr030[R30_COUNT] = {')
for name, p, label, c, mark in instr:
    print('    %s, // %s' % (c.c(), name))
print('};')
print('static const uint8_t instrEa030[R30_COUNT] = {')
for name, p, label, c, mark in instr:
    print('    %s, // %s' % (mark, name))
print('};')
print('enum PerN030 {')
for name, per in linear:
    print('    N30_%s,' % name[4:])
print('};')
print('static const uint64_t perN030[%d] = {' % len(linear))
for name, per in linear:
    print('    %s, // %s' % (per.c(), name))
print('};')
