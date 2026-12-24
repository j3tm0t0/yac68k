#!/usr/bin/env python3
# Turns the transcription of the MC68020 User's Manual's timing tables (section 8.2, pages 8-13 to 8-40), in
# um20-section8.tsv, into src/m68020_timing_data.inc. The transcription is by hand, one line per printed table cell,
# with the page, and doubtful cells checked against the page image (column "note"). This script only reorders it.
# Rows whose label cannot say which cell they are are not used (UNUSED_IMM). A cell of an immediate table that the
# manual does not give is filled here by the rule that the README names (the table without immediate plus the
# immediate's row with Dn); only the cells in EXPECTED_FILLS may be filled, so a cell left out of the transcription
# stops the script. Any other cell the manual does not give is NONE (0xffff).
#
#   python3 tools/timing020/gen.py > src/m68020_timing_data.inc
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
rows = list(csv.DictReader(open(os.path.join(HERE, 'um20-section8.tsv'), encoding='utf-8'), delimiter='\t'))
rows = [r for r in rows if not r['row'].startswith('#legend')]

# Effective address kinds, in the order of the fetch effective address table (8-13)
KINDS = ['Dn', 'An', '(An)', '(An)+', '-(An)', '(d16,An)', '(xxx).W', '(xxx).L', '#W', '#L', '(d8,An,Xn)',
         '(d16,An,Xn)', '(B)', '(d16,B)', '(d32,B)', '([B],I)', '([B],I,d16)', '([B],I,d32)', '([d16,B],I)',
         '([d16,B],I,d16)', '([d16,B],I,d32)', '([d32,B],I)', '([d32,B],I,d16)', '([d32,B],I,d32)']
K = {k: i for i, k in enumerate(KINDS)}


def norm(label):
    s = label.replace('\u2013', '-').replace(' ', '')
    for mark in ('\u2020', '\u2021', '**', '*', '%'):
        if s.startswith(mark):
            s = s[len(mark):]
    s = s.replace('(d16,An)of(d16,PC)', '(d16,An)').replace('(d16,An)or(d16,PC)', '(d16,An)')
    s = s.replace('(d8,An,Xn)or(d8,PC,Xn)', '(d8,An,Xn)').replace('(d16,An,Xn)or(d16,PC,Xn)', '(d16,An,Xn)')
    s = s.replace('[d32,b]', '[d32,B]').replace('(B,d16)', '(d16,B)').replace('(B,d32)', '(d32,B)')
    return s


def cell(r):
    def num(k):
        v = r[k].strip()
        return int(v) if v.isdigit() else None
    out = []
    for c in ('bc', 'cc', 'wc'):
        out.append([num(c), num(c + '_r'), num(c + '_p'), num(c + '_w')])
    return out


def page(p):
    return [r for r in rows if r['page'] == p]


NONE = None


def kind_table(rs, mapping):
    t = [NONE] * len(KINDS)
    for r in rs:
        k = mapping(norm(r['row']))
        if k is None:
            continue
        if t[k] is not None:
            sys.exit('duplicate ' + r['row'])
        t[k] = cell(r)
    return t


def plain(s):
    s = {'#<data>.W': '#W', '#<data>.L': '#L', '<data>.W': '(xxx).W', '<data>.L': '(xxx).L'}.get(s, s)
    return K.get(s)


imm_b = [cell(r) for r in page('8-13') if norm(r['row']) == '#<data>.B']
fetch_ea = kind_table([r for r in page('8-13') if norm(r['row']) != '#<data>.B'], plain)
if imm_b != [fetch_ea[K['#W']]]:
    sys.exit('8-13: #<data>.B and #<data>.W differ')  # they are equal, so one kind serves both
calc_ea = kind_table(page('8-16'), plain)
jump_ea = kind_table(page('8-19'), plain)


# The immediate tables (8-14/15 fetch, 8-17/18 calculate): one row per immediate size (.W, .L) and kind, in the order
# of 8-13. Rows whose label cannot say which cell they are are not used; fill_imm() below gives their cells the
# table without immediate plus the immediate's row with Dn instead (for the two rows of 8-18, that sum is what they
# print):
# - 8-15: after "#<data>.W,([B],I,d32)" comes "#<data>.L,([d16,B],I,d32)"; the table has no other row for either
#   ([B],I,d32).L or ([d16,B],I,d32), so the label of this row, or the rows themselves, are misprinted.
# - 8-17: the same as 8-15: after "#<data>.W,([B],I,d32)" comes "#<data>.L,([d16,B],I,d32)".
# - 8-18: "#<data>.([d16,B],I,d32)" twice, without the size.
UNUSED_IMM = {('8-15', '#<data>.L,([d16,B],I,d32)'), ('8-17', '#<data>.L,([d16,B],I,d32)'),
              ('8-18', '#<data>.([d16,B],I,d32)')}


def imm_tables(rs):
    t = {'W': [NONE] * len(KINDS), 'L': [NONE] * len(KINDS)}
    order = []
    for r in rs:
        s = norm(r['row'])
        if s == '#<data>.L,#(data>.L':  # "#(data>" as printed
            s = '#<data>.L,#<data>.L'
        if (r['page'], r['row']) in UNUSED_IMM:
            continue
        order.append((s, r))
    for s, r in order:
        size = s[8]
        rest = s[10:]
        if s[9] != ',' or size not in 'WL':
            sys.exit('immediate row without a size ' + r['row'])
        if rest in ('#<data>.B,W',):
            rest = '#W'
        elif rest == '#<data>.L':
            rest = '#L'
        elif rest == '(bd,An)':
            rest = '(d16,An)'
        elif rest == '(bd,PC)':
            continue  # a row between (B) and (d16,B) with the values of (d32,B); not used
        elif rest in ('xxx.W', 'xxx.L'):
            rest = '(' + rest[:3] + ')' + rest[3:]
        k = K.get(rest)
        if k is None:
            sys.exit('unknown immediate row ' + r['row'])
        if t[size][k] is not None:
            sys.exit('duplicate immediate row ' + r['row'])
        t[size][k] = cell(r)
    return t


fetch_imm = imm_tables(page('8-14') + page('8-15'))
calc_imm = imm_tables(page('8-17') + page('8-18'))


# A kind that an immediate table does not have: the table without immediate plus the immediate's row with Dn
def fill_imm(imm, plain):
    filled = {}
    for size in ('W', 'L'):
        for k in range(len(KINDS)):
            if imm[size][k] is None and plain[k] is not None:
                imm[size][k] = [[a + b for a, b in zip(x, y)] for x, y in zip(plain[k], imm[size][K['Dn']])]
                filled[(size, k)] = True
    return filled


fetch_filled = fill_imm(fetch_imm, fetch_ea)
calc_filled = fill_imm(calc_imm, calc_ea)
# The cells that the immediate tables do not have: An (no immediate form is listed), -(An) in 8-17/18, and the
# cells of the rows in UNUSED_IMM
UNUSED_KINDS = [('W', '([d16,B],I,d32)'), ('L', '([d16,B],I,d32)'), ('L', '([B],I,d32)')]
EXPECTED_FILLS = {
    'fetch': {(sz, K[k]) for sz, k in [('W', 'An'), ('L', 'An')] + UNUSED_KINDS},
    'calc': {(sz, K[k]) for sz, k in [('W', 'An'), ('L', 'An'), ('W', '-(An)'), ('L', '-(An)')] + UNUSED_KINDS},
}
for name, got in (('fetch', fetch_filled), ('calc', calc_filled)):
    if set(got) != EXPECTED_FILLS[name]:
        sys.exit('%s immediate: filled cells %s, expected %s' % (name, sorted(got), sorted(EXPECTED_FILLS[name])))

# MOVE: 23 source rows x 22 destination columns (8-20 to 8-28)
MOVE_SRC = ['Rn', '#W', '#L'] + KINDS[2:8] + KINDS[10:]
MOVE_DST = ['Dn', 'An'] + KINDS[2:8] + KINDS[10:]
move = [[NONE] * len(MOVE_DST) for _ in MOVE_SRC]
for r in rows:
    if r['table'] != 'MOVE':
        continue
    src, dst = [norm(x) for x in r['row'].split('|')]
    src = {'#<data>.B,W': '#W', '#<data>.L': '#L', '([d16,B],d32)': '([d16,B],I,d32)'}.get(src, src)
    src = src.replace('or(d16,PC)', '').replace('or(d8,PC,Xn)', '').replace('or(d16,PC,Xn)', '')
    dst = {'([B],I,D32)': '([B],I,d32)'}.get(dst, dst)
    move[MOVE_SRC.index(src)][MOVE_DST.index(dst)] = cell(r)

# Instruction rows (8-29 to 8-40), by their printed label. The mark before a label says which effective address
# table to add (the footnotes of each table): * fetch, ** fetch immediate, \u2020 calculate, \u2021 calculate immediate,
# % jump
MARKS = [('**', 'EA_FETCH_IMM'), ('*', 'EA_FETCH'), ('\u2020', 'EA_CALC'), ('\u2021', 'EA_CALC_IMM'), ('%', 'EA_JUMP')]
# The manual prints two CALLM rows as "CALLM (Type 1)\u2014No Stack Copy". Their reads (5 and 6) tell them apart: the
# second reads the new stack pointer from the descriptor, so it is the change of stack without a copy
RENAME = {('8-38', 0): 'R_CALLM_TYPE_1_SAME_STACK', ('8-38', 1): 'R_CALLM_TYPE_1_NEW_STACK'}
instr = []
callm = 0
for r in rows:
    if r['page'] < '8-29' or ',' in r['page']:
        continue
    if r['table'] == 'MOVE':
        continue
    label = r['row'].strip()
    mark = 'EA_NONE'
    for m, name in MARKS:
        if label.startswith(m):
            mark = name
            label = label[len(m):].strip()
            break
    if 'No Stack Copy' in label:
        name = RENAME[(r['page'], callm)]
        callm += 1
    else:
        clean = label.replace('< 5', 'LT5').replace('*', '')
        name = 'R_' + ''.join(ch if ch.isalnum() else '_' for ch in clean).upper()
        while '__' in name:
            name = name.replace('__', '_')
        name = name.rstrip('_')
    if any(name == x[0] for x in instr):
        sys.exit('two rows named ' + name)
    instr.append((name, r['page'], r['row'].strip(), r, mark))


# A cell with n (MOVEM, CALLM with a copy): "A + Bn", "n", "A + n" -> (A, B)
def linear(v):
    v = v.replace(' ', '')
    if v.isdigit():
        return int(v), 0
    a, _, b = v.rpartition('+')
    if not b.endswith('n'):
        sys.exit('cannot read ' + v)
    b = b[:-1]
    return (int(a) if a else 0), (int(b) if b else 1)


def lin_cells(r):
    out = []
    for c in ('bc', 'cc', 'wc'):
        out.append([linear(r[c + k]) for k in ('', '_r', '_p', '_w')])
    return out


def c_cell(c):
    if c is None:
        return 'NONE_T'
    for v in c:
        if any(x is None for x in v):
            return 'NONE_T'
    return 'T020(%d, %d, %d, %d, %d, %d)' % (c[0][0], c[1][0], c[2][0], c[1][1], c[2][2], c[1][3])


def c_kind_table(name, t, note, filled=None):
    print('// %s' % note)
    print('static const uint64_t %s[EK_COUNT] = {' % name)
    for i, (k, c) in enumerate(zip(KINDS, t)):
        extra = ' (not in the table: the kind without immediate + Dn)' if filled and filled.get(i) else ''
        print('    %s, // %s%s' % (c_cell(c), k, extra))
    print('};')
    print()


print('// Generated by tools/timing020/gen.py from tools/timing020/um20-section8.tsv: do not edit.')
print('// MC68020 User\'s Manual, section 8.2 (pages 8-13 to 8-40): best case, cache case and worst case clocks, and')
print('// the read, prefetch (worst case) and write cycles of the cache case, packed by T020(). NONE_T: no time')
print('// (not an addressing mode of the instructions that use the table).')
print()
c_kind_table('fetchEa020', fetch_ea, 'Fetch effective address (8.2.1, 8-13)')
c_kind_table('fetchImmW020', fetch_imm['W'], 'Fetch immediate effective address, #<data>.W (8.2.2, 8-14, 8-15)',
             {k: True for (sz, k) in fetch_filled if sz == 'W'})
c_kind_table('fetchImmL020', fetch_imm['L'], 'Fetch immediate effective address, #<data>.L (8.2.2, 8-14, 8-15)',
             {k: True for (sz, k) in fetch_filled if sz == 'L'})
c_kind_table('calcEa020', calc_ea, 'Calculate effective address (8.2.3, 8-16)')
c_kind_table('calcImmW020', calc_imm['W'], 'Calculate immediate effective address, #<data>.W (8.2.4, 8-17, 8-18)',
             {k: True for (sz, k) in calc_filled if sz == 'W'})
c_kind_table('calcImmL020', calc_imm['L'], 'Calculate immediate effective address, #<data>.L (8.2.4, 8-17, 8-18)',
             {k: True for (sz, k) in calc_filled if sz == 'L'})
c_kind_table('jumpEa020', jump_ea, 'Jump effective address (8.2.5, 8-19)')
print('// MOVE (8.2.6, 8-20 to 8-28): [source][destination]. Sources: Rn, #<data>.B/W, #<data>.L, then the kinds from')
print('// (An) to (xxx).L and from (d8,An,Xn) on; destinations: Dn, An, then the same kinds')
# The core relies on this: a unit without overlap takes at least 1 clock (src/m68020_timing.inc, chargeUnit020)
for s, line in zip(MOVE_SRC, move):
    for c in line:
        if c is not NONE and not c[1][0] >= 1:
            sys.exit('a MOVE cell with a cache case below 1: ' + s)
for name, p, label, r, mark in instr:
    c = cell(r)
    if c[1][0] is not None and c[1][0] < 1:
        sys.exit('a row with a cache case below 1: ' + name)
print('static const uint64_t move020[23][22] = {')
for s, line in zip(MOVE_SRC, move):
    cells = [c_cell(c) for c in line]
    print('    // %s' % s)
    print('    {')
    for i in range(0, len(cells), 4):
        print('        ' + ', '.join(cells[i:i + 4]) + ',')
    print('    },')
print('};')
print()
print('// Instructions (8.2.7 to 8.2.18, 8-29 to 8-40), in the order of the manual')
print('enum InstrRow020 {')
for name, p, label, r, mark in instr:
    print('    %s, // %s %s' % (name, p, label))
print('    R_COUNT')
print('};')
print('// The time of each row (for the rows with n, n = 0), and which effective address table its footnote adds')
print('static const uint64_t instr020[R_COUNT] = {')
per_n = []
for name, p, label, r, mark in instr:
    c = cell(r)
    if any(x is None for v in c for x in v):
        lc = lin_cells(r)
        per_n.append((name, lc))
        c = [[a for a, b in v] for v in lc]
    print('    %s, // %s' % (c_cell(c), name))
print('};')
print('static const uint8_t instrEa020[R_COUNT] = {')
for name, p, label, r, mark in instr:
    print('    %s, // %s' % (mark, name))
print('};')
print('// What each n adds to the rows with n (n: registers of MOVEM, operand transfers of the copy of CALLM)')
print('enum PerN020 {')
for name, lc in per_n:
    print('    N_%s,' % name[2:])
print('};')
print('static const uint64_t perN020[%d] = {' % len(per_n))
for name, lc in per_n:
    print('    %s, // %s' % (c_cell([[b for a, b in v] for v in lc]), name))
print('};')
