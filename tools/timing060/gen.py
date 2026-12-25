#!/usr/bin/env python3
# Turns the transcription of the MC68060 User's Manual's timing tables (section 10, pages 10-4 to 10-26), in
# um60-tables.tsv, into src/m68060_timing_data.inc. The transcription is by hand, one line per printed cell; this script
# only reorders it. A cell is the printed number of clocks, with all accesses in the caches (UM60 10.2); its reads and
# writes are not used here, as the core makes the real bus cycles. A cell that the manual leaves empty is NONE.
#
# Each table becomes an array of 16-bit cells: bits 12-0 the clocks, bits 15-13 how many clocks to add for each register
# ("n": MOVEM, FMOVEM). The rows and columns are in the order of the TSV, which is that of the page; an enum names them.
# The classification tables (10-2 to 10-4) are not generated: the core decodes the class (src/m68060_timing.inc), and
# its test compares that with the TSV.
#
#   python3 tools/timing060/gen.py > src/m68060_timing_data.inc
import csv
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
rows = list(csv.DictReader(open(os.path.join(HERE, 'um60-tables.tsv'), encoding='utf-8'), delimiter='\t'))

# The generated tables: TSV table -> C name. 10-6 and 10-7 are the same (byte and word, long): one array
TABLES = [('10-5', 'ea060'), ('10-7', 'move060'), ('10-8', 'move16060'), ('10-9', 'standard060'),
          ('10-10', 'immediate060'), ('10-11', 'single060'), ('10-12', 'clr060'), ('10-13', 'shift060'),
          ('10-14', 'bitDynamic060'), ('10-15', 'bitStatic060'), ('10-16', 'bitField060'), ('10-17', 'branch060'),
          ('10-18', 'jump060'), ('10-19', 'return060'), ('10-20', 'leaPeaMovem060'), ('10-21', 'multiprecision060'),
          ('10-22', 'sr060'), ('10-23', 'moves060'), ('10-24', 'misc060'), ('10-25', 'fp060'),
          ('10-26', 'exception060')]
NONE = 0xffff


def ident(label):
    s = re.sub(r',$', ' TO EA', label.replace(' ,', ' EA TO '))
    s = s.replace('],', ' POST ').replace('-(', ' PD ').replace(')+', ' PI ').replace('(<', '( LT ').replace('(=', '( EQ ')
    s = s.replace('->', ' TO ').replace('[', ' M ').replace('(', ' I ').replace('#', ' IMM ')
    s = re.sub(r'[^A-Za-z0-9]+', '_', s).strip('_').upper()
    return s or 'X'


# The order of columns that are all effective addresses, as on the pages; other columns keep their first appearance
EA_ORDER = ['Dn', 'An', '(An)', '(An)+', '-(An)', '(d16,An)', '(d8,An,Xi*SF)', '(bd,An,Xi*SF)', '([bd,An,Xn],od)',
            '([bd,An],Xn,od)', '(xxx).W', '(xxx).L', '(xxx).WL', '(d16,PC)', '(d8,PC,Xi*SF)', '(bd,PC,Xi*SF)',
            '#<data>', '([bd,PC,Xn],od)', '([bd,PC],Xn,od)', '(Ax)', '(Ax)+']


def cell(r):
    m = re.fullmatch(r'(?:([0-9]+)\+)?([0-9]*)(n?)', r['clocks'])
    if not m:
        sys.exit('bad cell %r' % (r,))
    if m.group(3):  # a + b n
        base = int(m.group(1) or 0)
        mult = int(m.group(2) or 1)
    else:
        if m.group(1):
            sys.exit('bad cell %r' % (r,))
        base, mult = int(m.group(2)), 0
    if base >= 1 << 13 or mult >= 8:
        sys.exit('cell too large %r' % (r,))
    return base | mult << 13


def table(t):
    sel = [r for r in rows if r['table'] == t]
    rlabels, clabels = [], []
    for r in sel:
        if r['row'] not in rlabels:
            rlabels.append(r['row'])
        if r['column'] not in clabels:
            clabels.append(r['column'])
    if all(c in EA_ORDER for c in clabels):
        clabels.sort(key=EA_ORDER.index)
    grid = [[NONE] * len(clabels) for _ in rlabels]
    for r in sel:
        i, j = rlabels.index(r['row']), clabels.index(r['column'])
        if grid[i][j] != NONE:
            sys.exit('cell twice: %r' % (r,))
        grid[i][j] = cell(r)
    for names in (rlabels, clabels):
        ids = [ident(x) for x in names]
        if len(set(ids)) != len(ids):
            sys.exit('table %s: two labels with one name: %r' % (t, ids))
    return rlabels, clabels, grid


# The kinds of effective address that the core tells apart (src/m68060_timing.inc: Ea060), and the labels of the tables
# that name them. MI: memory indirect, pre- or postindexed. A label of the FP table names two: "(d16,An) (d16,PC)"
EA_KINDS = ['DN', 'AN', 'AI', 'PI', 'PD', 'D16', 'D8X', 'BDX', 'MI', 'ABSW', 'ABSL', 'D16PC', 'D8PC', 'BDPC', 'MIPC',
            'IMM']
EA_LABELS = {'dn': ['DN'], 'an': ['AN'], '(an)': ['AI'], '(an)+': ['PI'], '-(an)': ['PD'], '(d16,an)': ['D16'],
             '(d8,an,xi*sf)': ['D8X'], '(bd,an,xi*sf)': ['BDX'], '([bd,an,xn],od)': ['MI'], '([bd,an],xn,od)': ['MI'],
             '(xxx).w': ['ABSW'], '(xxx).l': ['ABSL'], '(xxx).wl': ['ABSW', 'ABSL'], '(d16,pc)': ['D16PC'],
             '(d8,pc,xi*sf)': ['D8PC'], '(bd,pc,xi*sf)': ['BDPC'], '([bd,pc,xn],od)': ['MIPC'],
             '([bd,pc],xn,od)': ['MIPC'], '#<data>': ['IMM'], '#<imm>': ['IMM']}


def ea_map(labels):
    # For each kind, the index of the label that names it, or -1; None if fewer than two labels name kinds
    m = [-1] * len(EA_KINDS)
    named = 0
    for i, label in enumerate(labels):
        parts = label.lower().split()
        kinds = [k for part in parts for k in EA_LABELS[part]] if all(x in EA_LABELS for x in parts) else []
        named += bool(kinds)
        for k in kinds:
            if m[EA_KINDS.index(k)] >= 0 and k not in ('MI', 'MIPC'):  # Table 10-5 has both memory indirect modes
                sys.exit('two labels for %s: %r' % (k, labels))
            if m[EA_KINDS.index(k)] < 0:
                m[EA_KINDS.index(k)] = i
    return m if named >= 2 else None


def check_same(a, b):
    ra, rb = table(a), table(b)
    if ra != rb:
        sys.exit('tables %s and %s differ' % (a, b))


check_same('10-6', '10-7')
out = sys.stdout
out.write('// Generated by tools/timing060/gen.py from tools/timing060/um60-tables.tsv (UM60 section 10). Do not edit.\n')
out.write('// A cell: bits 12-0 clocks, bits 15-13 clocks for each register moved; NONE_060: not in the table. The\n')
out.write('// <name>RowEa and <name>ColumnEa arrays give the row or column of each kind of effective address, or -1.\n\n')
out.write('static constexpr uint16_t NONE_060 = 0x%x;\n' % NONE)
out.write('enum Ea060 { %s, EA060_COUNT };\n' % ', '.join('EA060_' + k for k in EA_KINDS))
for t, name in TABLES:
    rl, cl, grid = table(t)
    prefix = 'T60_' + name[:-3].upper()
    out.write('\n// Table %s\n' % t)
    out.write('enum %sRow060 { %s, %s_ROWS };\n' % (
        name[0].upper() + name[1:-3], ', '.join('%s_%s' % (prefix, ident(x)) for x in rl), prefix))
    if len(cl) > 1:
        out.write('enum %sColumn060 { %s, %s_COLUMNS };\n' % (
            name[0].upper() + name[1:-3], ', '.join('%s_C_%s' % (prefix, ident(x)) for x in cl), prefix))
    out.write('static const uint16_t %s[%d][%d] = {\n' % (name, len(rl), len(cl)))
    for label, g in zip(rl, grid):
        out.write('    {%s}, // %s\n' % (', '.join('NONE_060' if v == NONE else str(v) for v in g), label))
    out.write('};\n')
    for what, labels in (('Row', rl), ('Column', cl)):
        m = ea_map(labels)
        if m:
            out.write('static const int8_t %s%sEa[EA060_COUNT] = {%s};\n' % (name[:-3], what, ', '.join(map(str, m))))
