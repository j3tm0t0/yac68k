// Checks the timing tables of the MC68010 (timing_tables.h) against themselves, without a CPU: every cell has to fit
// the rules below after the corrections, and a corrected cell must not fit them as printed. So a wrong cell or a
// needless correction is found before a CPU is tested against the tables.
#include <stdio.h>
#include <string.h>

#include "timing_tables.h"

using namespace m68010;

namespace {

int failures = 0;
const Correction* undo = nullptr; // this correction is not applied
bool quiet = false;

bool is(const char* a, const char* b) { return !strcmp(a, b); }
bool ends(const char* s, const char* tail) {
    const size_t n = strlen(s), t = strlen(tail);
    return n >= t && is(s + n - t, tail);
}

void fail(const char* table, const char* row, int column, const char* rule) {
    if (!quiet) printf("  %s, %s, column %d: %s\n", table, row, column, rule);
    failures++;
}

Cost get(const char* table, const char* row, int column) {
    if (undo && undo->column == column && is(undo->table, table) && is(undo->row, row)) return parseCost(undo->printed);
    return cost(table, row, column);
}

// c is d with the given numbers added
bool differsBy(const Cost& c, const Cost& d, int clocks, int reads, int writes) {
    return c.ok && d.ok && c.clocks == d.clocks + clocks && c.reads == d.reads + reads &&
           c.writes == d.writes + writes && c.clocksN == d.clocksN && c.readsN == d.readsN && c.writesN == d.writesN;
}
bool same(const Cost& c, const Cost& d) { return differsBy(c, d, 0, 0, 0); }
bool isCost(const Cost& c, int clocks, int reads, int writes) {
    return c.ok && c.clocks == clocks && c.reads == reads && c.writes == writes;
}

// Every cell: it can be read, the clocks are even, and the bus cycles fit in them (4 clocks each).
// The breakpoint, 45(5/4), is the only odd value. No rule says what it should be, so it stays as printed here
void checkCells() {
    for (const TableRow& r : kTables) {
        for (int i = 0; i < 10; i++) {
            if (!r.cell[i]) continue;
            const Cost c = get(r.table, r.row, i);
            if (!c.ok) {
                fail(r.table, r.row, i, "not in the form clocks(reads/writes)");
                continue;
            }
            for (int n = 0; n <= 16; n++) {
                if (c.clocksFor(n) < 4 * (c.readsFor(n) + c.writesFor(n))) {
                    fail(r.table, r.row, i, "the bus cycles don't fit in the clocks");
                    break;
                }
            }
            if ((c.clocks | c.clocksN) & 1 && !is(r.row, "breakpoint")) fail(r.table, r.row, i, "odd number of clocks");
        }
    }
}

const char* const kEa[] = {"Dn",     "An",     "(An)",     "(An)+",      "-(An)", "(d16,An)", "(d8,An,Xn)",
                           "(xxx).W", "(xxx).L", "(d16,PC)", "(d8,PC,Xn)", "#"};

// 9-1: a long operand is one more read; without the operand fetch the size doesn't matter, and the reads are only
// the extension words. The PC modes cost the same as the An modes
void checkEa() {
    for (const char* ea : kEa) {
        const Cost w = get("9-1", ea, 0), wn = get("9-1", ea, 1), l = get("9-1", ea, 2), ln = get("9-1", ea, 3);
        const bool reg = is(ea, "Dn") || is(ea, "An");
        if (!differsBy(l, w, reg ? 0 : 4, reg ? 0 : 1, 0)) fail("9-1", ea, 2, "long is not word and one read");
        if (!wn.ok) continue;
        if (!same(wn, ln)) fail("9-1", ea, 1, "no fetch: word and long differ");
        if (wn.reads != w.reads - 1) fail("9-1", ea, 1, "no fetch: not one read less");
    }
    for (int i = 0; i < 4; i += 2) {
        if (!same(get("9-1", "(d16,PC)", i), get("9-1", "(d16,An)", i))) fail("9-1", "(d16,PC)", i, "not as (d16,An)");
        if (!same(get("9-1", "(d8,PC,Xn)", i), get("9-1", "(d8,An,Xn)", i)))
            fail("9-1", "(d8,PC,Xn)", i, "not as (d8,An,Xn)");
    }
}

// 9-2 and 9-4: the source address time, the opcode, and a cost that depends only on the destination. One exception,
// taken as printed: a long register to -(An) has 14 clocks, 2 more than the rule
void checkMove() {
    const int destClocks[] = {0, 0, 4, 4, 4, 8, 10, 8, 12}, destReads[] = {0, 0, 0, 0, 0, 1, 1, 1, 2};
    for (int l = 0; l < 2; l++) {
        const char* table = l ? "9-4" : "9-2";
        for (const char* ea : kEa) {
            const Cost src = get("9-1", ea, l ? 2 : 0);
            const bool reg = is(ea, "Dn") || is(ea, "An");
            for (int d = 0; d < 9; d++) {
                const int writes = d < 2 ? 0 : 1 + l;
                const int clocks = 4 + destClocks[d] + (l && d >= 2 ? 4 : 0) + (l && reg && d == 4 ? 2 : 0);
                if (!differsBy(get(table, ea, d), src, clocks, 1 + destReads[d], writes))
                    fail(table, ea, d, "not the source time and the destination time");
            }
        }
    }
}

// Loop tables: a terminated loop reads two instruction words more than a continued one, and writes the same.
// cc true costs 6 or 8 clocks more, count expired 2 or 4 less than that
void checkLoop(const char* table, const char* row, int columns) {
    for (int i = 0; i < columns; i++) {
        const Cost c = get(table, row, i), t = get(table, row, i + columns), e = get(table, row, i + 2 * columns);
        if (!c.ok && !t.ok && !e.ok) continue;
        if (!differsBy(t, c, 6, 2, 0) && !differsBy(t, c, 8, 2, 0))
            fail(table, row, i, "cc true doesn't fit the continued loop");
        if (!differsBy(e, t, -2, 0, 0) && !differsBy(e, t, -4, 0, 0))
            fail(table, row, i, "count expired doesn't fit cc true");
    }
}

// What a one-operand or two-operand instruction does with memory: the bus cycles of its operands in a loop
void checkLoopBus(const char* table, const char* row, int column, int reads, int writes) {
    const Cost c = get(table, row, column);
    if (c.ok && (c.reads != reads || c.writes != writes)) fail(table, row, column, "not the bus cycles of the operands");
}

void checkLoops() {
    for (const TableRow& r : kTables) {
        const bool move = is(r.table, "9-3") || is(r.table, "9-5");
        const int size = is(r.table, "9-5") || ends(r.row, ".L") ? 2 : 1;
        if (move || is(r.table, "9-11") || is(r.table, "9-13")) {
            checkLoop(r.table, r.row, 3);
            const bool reg = is(r.row, "Dn") || is(r.row, "An");
            const bool tst = !strncmp(r.row, "TST", 3), clr = !strncmp(r.row, "CLR", 3);
            for (int i = 0; i < 3; i++) checkLoopBus(r.table, r.row, i, reg || clr ? 0 : size, tst ? 0 : size);
            for (int phase = 0; phase < 9; phase += 3) {
                const Cost a = get(r.table, r.row, phase);
                if (!same(get(r.table, r.row, phase + 1), a)) fail(r.table, r.row, phase + 1, "(An)+ is not as (An)");
                if (!reg && !differsBy(get(r.table, r.row, phase + 2), a, 2, 0, 0))
                    fail(r.table, r.row, phase + 2, "-(An) is not (An) and 2 clocks");
            }
        }
        if (is(r.table, "9-7")) {
            checkLoop(r.table, r.row, 3);
            checkLoopBus(r.table, r.row, 0, size, 0);
            checkLoopBus(r.table, r.row, 1, size, 0);
            checkLoopBus(r.table, r.row, 2, size, size);
        }
        if (is(r.table, "9-17")) {
            const Cost n = get(r.table, r.row, 1), c = get(r.table, r.row, 2), t = get(r.table, r.row, 3),
                       e = get(r.table, r.row, 4);
            if (n.reads != c.reads + 1 || n.writes != c.writes) fail(r.table, r.row, 2, "not the reads without the opcode");
            if (!differsBy(t, c, 6, 2, 0)) fail(r.table, r.row, 3, "cc true doesn't fit the continued loop");
            if (!differsBy(e, t, -2, 0, 0) && !differsBy(e, t, -4, 0, 0))
                fail(r.table, r.row, 4, "count expired doesn't fit cc true");
        }
    }
}

// 9-6, 9-8, 9-9 and 9-14: the instruction words are read, and memory is written in one or two words. The operand
// reads are in the address time (TAS has its read in the table: it uses the no-fetch time)
void checkOperands() {
    for (const TableRow& r : kTables) {
        const bool t6 = is(r.table, "9-6"), t8 = is(r.table, "9-8"), t9 = is(r.table, "9-9"), t14 = is(r.table, "9-14");
        if (!t6 && !t8 && !t9 && !t14) continue;
        const bool noWrite = !strncmp(r.row, "CMP", 3) || !strncmp(r.row, "TST", 3) || !strncmp(r.row, "BTST", 4);
        const bool quick = !strncmp(r.row, "ADDQ", 4) || !strncmp(r.row, "SUBQ", 4) || is(r.row, "MOVEQ");
        const int size = ends(r.row, ".L") ? 2 : 1;
        for (int i = 0; i < 4; i++) {
            const Cost c = get(r.table, r.row, i);
            if (!c.ok) continue;
            const bool memory = t9 ? i == 1 : t14 ? (i & 1) != 0 : i == 2;
            int reads = 1;
            if (t8 && !quick) reads += size;
            if (t14 && i >= 2) reads++;
            if (is(r.row, "TAS") && memory) reads++;
            if (c.reads != reads) fail(r.table, r.row, i, "not the reads of the instruction words");
            if (c.writes != (memory && !noWrite ? size : 0)) fail(r.table, r.row, i, "not the writes of the operand");
        }
        if (t14) {
            for (int i = 0; i < 2; i++) {
                const Cost dynamic = get(r.table, r.row, i);
                if (dynamic.ok && !differsBy(get(r.table, r.row, i + 2), dynamic, 4, 1, 0))
                    fail(r.table, r.row, i + 2, "static is not dynamic and one word");
            }
        }
    }
    // Rows that have to be equal: one ALU operation is as fast as another
    const char* const pairs[][3] = {{"9-6", "SUB", "ADD"},   {"9-6", "AND", "ADD"},   {"9-6", "OR", "ADD"},
                                    {"9-6", "EOR", "ADD"},   {"9-8", "SUBI", "ADDI"}, {"9-8", "ANDI", "ADDI"},
                                    {"9-8", "EORI", "ADDI"}, {"9-8", "ORI", "ADDI"},  {"9-8", "SUBQ", "ADDQ"}};
    const char* const kSizes[] = {".W", ".L"};
    for (const auto& p : pairs) {
        for (const char* size : kSizes) {
            char a[16], b[16];
            snprintf(a, sizeof a, "%s%s", p[1], size);
            snprintf(b, sizeof b, "%s%s", p[2], size);
            for (int i = 0; i < 3; i++) {
                const Cost x = get(p[0], a, i), y = get(p[0], b, i);
                if (x.ok && y.ok && !same(x, y)) fail(p[0], b, i, "not as the same operation of the other kind");
            }
        }
    }
}

// 9-10: CLR writes without reading, so it is the no-fetch address time and the writes. (An) and (An)+ cost 2 and 4
// clocks less than that sum
void checkClr() {
    const char* const ea[] = {"(d16,An)", "(d8,An,Xn)", "(xxx).W", "(xxx).L"};
    for (int l = 0; l < 2; l++) {
        const char* row = l ? "CLR.L" : "CLR.W";
        for (int i = 0; i < 4; i++) {
            if (!differsBy(get("9-10", row, 5 + i), get("9-1", ea[i], 1), l ? 12 : 8, 1, 1 + l))
                fail("9-10", row, 5 + i, "not the no-fetch address time and the writes");
        }
    }
}

// 9-16: JSR is JMP and two writes, PEA is LEA and two writes; the MOVEM modes differ by the address time; long is one
// word more for MOVES
void checkControl() {
    const int column[] = {3, 4, 5, 6, 7, 8};
    const int clocks[] = {4, 6, 4, 8, 4, 6}, reads[] = {1, 1, 1, 2, 1, 1};
    for (int i = 0; i < 9; i++) {
        const Cost jmp = get("9-16", "JMP", i), lea = get("9-16", "LEA", i);
        if (jmp.ok && !differsBy(get("9-16", "JSR", i), jmp, 8, 0, 2)) fail("9-16", "JMP", i, "JSR is not JMP and 2 writes");
        if (lea.ok && !differsBy(get("9-16", "PEA", i), lea, 8, 0, 2)) fail("9-16", "PEA", i, "not LEA and 2 writes");
    }
    const char* const movem[] = {"MOVEM.W M,R", "MOVEM.L M,R", "MOVEM.W R,M", "MOVEM.L R,M"};
    for (const char* row : movem) {
        const bool load = ends(row, "M,R");
        for (int i = 0; i < 6; i++) {
            if (!load && i >= 4) break;
            if (!differsBy(get("9-16", row, column[i]), get("9-16", row, 0), clocks[i], reads[i], 0))
                fail("9-16", row, column[i], "not (An) and the address time");
        }
        const int other = load ? 1 : 2;
        if (!same(get("9-16", row, other), get("9-16", row, 0))) fail("9-16", row, other, "not as (An)");
    }
    for (int i = 0; i < 7; i++) {
        if (!differsBy(get("9-16", "MOVES.L M,R", i), get("9-16", "MOVES.W M,R", i), 4, 1, 0))
            fail("9-16", "MOVES.L M,R", i, "not word and one read");
        if (!differsBy(get("9-16", "MOVES.L R,M", i), get("9-16", "MOVES.W R,M", i), 4, 0, 1))
            fail("9-16", "MOVES.L R,M", i, "not word and one write");
        if (!differsBy(get("9-16", "MOVES.W R,M", i), get("9-16", "MOVES.W M,R", i), 0, -1, 1))
            fail("9-16", "MOVES.W R,M", i, "not a write in place of the read");
    }
}

// 9-18 and 9-19: the frames. Short: 4 words; long: 26 words written, and read by RTE
void checkFrames() {
    for (const TableRow& r : kTables) {
        if (!is(r.table, "9-19") || is(r.row, "reset")) continue;
        const bool longFrame = is(r.row, "bus error") || is(r.row, "address error");
        if (get(r.table, r.row, 0).writes != (longFrame ? 26 : 4)) fail(r.table, r.row, 0, "not the writes of the frame");
    }
    const Cost none = get("9-18", "RTE long, no retry", 0);
    if (!isCost(none, 110, 26, 0)) fail("9-18", "RTE long, no retry", 0, "not the 26 words of the frame");
    if (!differsBy(get("9-18", "RTE long, retry read", 0), none, 2, 1, 0))
        fail("9-18", "RTE long, retry read", 0, "not one read more");
    if (!differsBy(get("9-18", "RTE long, retry write", 0), none, 2, 0, 1))
        fail("9-18", "RTE long, retry write", 0, "not one write more");
}

void checkAll() {
    checkCells();
    checkEa();
    checkMove();
    checkLoops();
    checkOperands();
    checkClr();
    checkControl();
    checkFrames();
}

} // namespace

int main() {
    checkAll();
    // Each correction is for a cell that exists and is printed like that, and is needed: without it a rule fails
    for (const Correction& c : kCorrections) {
        const TableRow* r = findRow(c.table, c.row);
        if (!r || !r->cell[c.column] || !is(r->cell[c.column], c.printed))
            fail(c.table, c.row, c.column, "the correction doesn't match the table");
        const int before = failures;
        undo = &c;
        quiet = true;
        checkAll();
        quiet = false;
        undo = nullptr;
        const bool needed = failures > before;
        failures = before;
        if (!needed) fail(c.table, c.row, c.column, "no rule needs this correction");
    }
    printf("%s: timing_tables_test (%d rows, %d corrections, %d failures)\n", failures ? "FAIL" : "PASS", kTableRows,
           kCorrectionCount, failures);
    return failures ? 1 : 0;
}
