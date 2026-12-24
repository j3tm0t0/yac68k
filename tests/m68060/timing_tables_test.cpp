// Checks of timing_tables.h, the copy of the timing tables of the M68060 User's Manual, without the core:
//
// - what the rows of a table, and tables that speak of the same thing, must have in common. The exceptions are listed
//   here: each looks like a misprint of the manual or is a special case. All were read again on enlarged pages, and the
//   tables have them as printed
// - the examples of 10-8 to 10-10: the pairs by the tests 5 and 6 of 10.1, and the stall. Table 10-1 is test 2; the
//   tests 1, 3 and 4 have no numbers
// - the sums that the text gives: memory indirect addresses (10-14), the misses of 10.3 with a 2-1-1-1 memory
//
// Not found by these rules, as printed, and unclear:
// - Table 10-9 counts a read for "op <ea>", also if <ea> is a register or immediate: the row is that of memory
// - 10-10 says "a 2-clock-cycle wait may be incurred" for a base register, "the maximum"; how much less, and when, is
//   open. A load of An from memory costs 1, but nothing is said about An as an index
// - HALT and LPSTOP synchronize (10-12), but no class table has them, and HALT has no time. FNOP has no time either
// - Table 10-20 does not say for which size of MOVEM it is; Table 10-25 has FSAVE, FRESTORE and FMOVEM of control
//   registers for (An) only
// - Table 10-26: FBcc with BSUN and the FP divide by zero have three writes, but their frame is always $0 with two long
//   words (Table 6-10 on 6-19, 8-19). The other FP exceptions can have $0 as well, and the times are those of $3
// - Table 10-25: whether "all FPU operations" with long words, 3 clocks more, includes FMOVEM of control registers
// - 10.3 refers to 10.1.5 and 10.1.6 for the instruction times (10-12); it must mean 10.5 to 10.16
// - Table 10-22 has 5 clocks for ORI to SR, 12 for ANDI and EORI
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "timing_tables.h"

namespace {

using namespace m68060;

int failures = 0, checks = 0;

void check(const std::string& name, const std::string& what, int got, int want) {
    checks++;
    if (got == want) return;
    if (++failures <= 60) printf("  %s: %s: got %d, want %d\n", name.c_str(), what.c_str(), got, want);
}

// --- A cell as numbers: clocks + perRegister * n (reads + ... / writes + ...)

struct Time {
    bool printed, maximum;
    int clocks, clocksN, reads, readsN, writes, writesN;
    bool operator==(const Time& o) const {
        return printed == o.printed && maximum == o.maximum && clocks == o.clocks && clocksN == o.clocksN &&
               reads == o.reads && readsN == o.readsN && writes == o.writes && writesN == o.writesN;
    }
};

// A sum of numbers and multiples of n, up to `end`
bool sum(const char*& p, char end, int& number, int& multiple) {
    number = multiple = 0;
    for (;;) {
        char* after;
        const bool digits = *p >= '0' && *p <= '9';
        int v = digits ? (int)strtol(p, &after, 10) : 1;
        if (digits) p = after;
        if (*p == 'n') {
            multiple += v;
            p++;
        } else if (digits) {
            number += v;
        } else {
            return false;
        }
        if (*p == end) {
            p++;
            return true;
        }
        if (*p++ != '+') return false;
    }
}

Time parse(const char* s) {
    Time t = Time();
    if (!s) return t;
    t.printed = true;
    const char* p = s;
    if (!strncmp(p, "<=", 2)) {
        t.maximum = true;
        p += 2;
    }
    const bool ok = sum(p, '(', t.clocks, t.clocksN) && sum(p, '/', t.reads, t.readsN) &&
                    sum(p, ')', t.writes, t.writesN) && !*p;
    check(s, "form of a cell", ok, 1);
    return t;
}

Time plus(Time t, int clocks, int reads = 0) {
    t.clocks += clocks;
    t.reads += reads;
    return t;
}

struct Table {
    const char* name;
    int number, columns;
    const Row* rows;
    int count;
};
#define TABLE(t, number, columns) {#t, number, columns, t, (int)(sizeof t / sizeof t[0])}
const Table kTables[] = {
    TABLE(EA, 5, 1),          TABLE(MOVE_BW, 6, 9),      TABLE(MOVE_L, 7, 9),       TABLE(MOVE16, 8, 3),
    TABLE(STANDARD, 9, 3),    TABLE(IMMEDIATE, 10, 9),   TABLE(SINGLE, 11, 2),      TABLE(CLEAR, 12, 9),
    TABLE(SHIFT, 13, 2),      TABLE(BIT_DYNAMIC, 14, 2), TABLE(BIT_STATIC, 15, 9),  TABLE(BIT_FIELD, 16, 9),
    TABLE(BRANCH, 17, 7),     TABLE(JUMP, 18, 7),        TABLE(RETURN, 19, 1),      TABLE(LEA_PEA_MOVEM, 20, 10),
    TABLE(MULTIPRECISION, 21, 2), TABLE(STATUS, 22, 1),  TABLE(MOVES, 23, 7),       TABLE(MISCELLANEOUS, 24, 4),
    TABLE(FPU, 25, 10),       TABLE(EXCEPTION, 26, 1),
};
#undef TABLE

const Row* findRow(int number, const std::string& name, const char* size = nullptr) {
    for (const Table& t : kTables) {
        if (t.number != number) continue;
        for (int i = 0; i < t.count; i++) {
            if (name == t.rows[i].name && (!size || !strcmp(size, t.rows[i].size))) return &t.rows[i];
        }
    }
    check(name, "row in Table 10-" + std::to_string(number), 0, 1);
    return &EA[0];
}

Time cell(int number, const char* name, int column = 0, const char* size = nullptr) {
    return parse(findRow(number, name, size)->cells[column]);
}

// --- Rules, and the rows that are an exception

struct Exception {
    int table;
    const char *row, *column;
};
const Exception kExceptions[] = {
    // Probably misprints
    {25, "FMOVE FPy,", "(d16,An)"},   // 10-24: 1(1/0), a write as a read
    {25, "FMOVE FPCR,", "(d16,An)"},  // 10-24: 2(1/0), the same
    {20, "PEA", "(d16,An)"},          // 10-22: 2(0/1); (d16,PC) has 1(0/1), and LEA 1 for both
    {20, "PEA", "(bd,PC,Xi*SF)"},     // 10-22: 2(0/1); (bd,An,Xi*SF) has 3(0/1), (d8,PC,Xi*SF) 2(0/1)
    // 10-24: FINT and FINTRZ are a clock faster than the other instructions, but not for (bd,An,Xi*SF)
    {25, "FINT", "Dn"},
    {25, "FINT", "(d8,An,Xi*SF)"},
    {25, "FINT", "(xxx).WL"},
    {25, "FINT", "#<imm>"},
    {25, "FINTRZ", "Dn"},
    {25, "FINTRZ", "(d8,An,Xi*SF)"},
    {25, "FINTRZ", "(xxx).WL"},
    {25, "FINTRZ", "#<imm>"},
    // An immediate operand without the additional clock that FABS, FADD and so on have
    {25, "FMOVE ,FPx", "#<imm>"},
    {25, "FDMOVE ,FPx", "#<imm>"},
    {25, "FSMOVE ,FPx", "#<imm>"},
    {25, "FSUB", "#<imm>"},
    {25, "FDSUB", "#<imm>"},
    {25, "FSSUB", "#<imm>"},
    {25, "FTST", "#<imm>"},
};
bool used[sizeof kExceptions / sizeof kExceptions[0]];

// The cell is what the rule says, unless it is an exception, and then it is not
void rule(int table, const Row& r, const char* column, const Time& got, const Time& want) {
    bool exception = false;
    for (size_t i = 0; i < sizeof used; i++) {
        const Exception& e = kExceptions[i];
        if (e.table != table || strcmp(e.row, r.name) || strcmp(e.column, column)) continue;
        used[i] = exception = true;
    }
    const std::string name = "Table 10-" + std::to_string(table) + ", " + r.name + " " + r.size + ", " + column;
    if (exception) {
        check(name, "is an exception", !(got == want), 1);
        return;
    }
    check(name, "printed", got.printed, want.printed);
    if (!got.printed || !want.printed) return;
    check(name, "maximum", got.maximum, want.maximum);
    check(name, "clocks", got.clocks, want.clocks);
    check(name, "clocks for each register", got.clocksN, want.clocksN);
    check(name, "reads", got.reads, want.reads);
    check(name, "reads for each register", got.readsN, want.readsN);
    check(name, "writes", got.writes, want.writes);
    check(name, "writes for each register", got.writesN, want.writesN);
}

Time time(int clocks, int reads, int writes) {
    Time t = Time();
    t.printed = true;
    t.clocks = clocks;
    t.reads = reads;
    t.writes = writes;
    return t;
}

// The clocks of Table 10-5 for a column
int ea(const char* mode) {
    return cell(5, !strcmp(mode, "(xxx).WL") ? "(xxx).L" : mode).clocks;
}
bool isRegister(const char* mode) { return !strcmp(mode, "Dn") || !strcmp(mode, "An"); }
bool isImmediate(const char* mode) { return mode[0] == '#'; }
bool isPlain(const char* mode) { // no extension word: (An), (An)+ and -(An)
    return !strcmp(mode, "(An)") || !strcmp(mode, "(An)+") || !strcmp(mode, "-(An)");
}

void testForm() {
    int rows = 0, cells = 0;
    for (const Table& t : kTables) {
        for (int i = 0; i < t.count; i++) {
            const Row& r = t.rows[i];
            rows++;
            bool any = false;
            for (int c = 0; c < kColumns; c++) {
                const Time x = parse(r.cells[c]);
                if (x.printed) {
                    check(r.name, "column", c < t.columns, 1);
                    // What only the branch prediction hides takes no time, and Table 10-5 is what is added
                    const bool zero = t.number == 5 || t.number == 17 || t.number == 18;
                    check(r.name, "some time", x.clocks + x.clocksN > 0 || zero, 1);
                    any = true;
                    cells++;
                }
            }
            check(r.name, "has a time", any, 1);
            for (int j = 0; j < i; j++) {
                check(r.name, "is there once", !strcmp(t.rows[j].name, r.name) && !strcmp(t.rows[j].size, r.size), 0);
            }
        }
    }
    const size_t classes = sizeof INTEGER / sizeof INTEGER[0] + sizeof PRIVILEGED / sizeof PRIVILEGED[0] +
                           sizeof FLOATING_POINT / sizeof FLOATING_POINT[0];
    printf("  %d rows with %d times, %d classes\n", rows, cells, (int)classes);
}

// The size makes no difference: the rows of the same name have the same times, if both sizes have the mode
void testSizes() {
    for (const Table& t : kTables) {
        if (t.number == 9 || t.number == 16) continue; // word and long divides; bit fields of 5 bytes
        for (int i = 0; i + 1 < t.count; i++) {
            const Row &a = t.rows[i], &b = t.rows[i + 1];
            if (strcmp(a.name, b.name)) continue;
            for (int c = 0; c < t.columns; c++) {
                if (a.cells[c] && b.cells[c]) rule(t.number, b, "sizes", parse(b.cells[c]), parse(a.cells[c]));
            }
        }
    }
    for (int i = 0; i < 14; i++) {
        check(MOVE_L[i].name, "order of Table 10-6 and 10-7", strcmp(MOVE_L[i].name, MOVE_BW[i].name), 0);
        for (int c = 0; c < 9; c++) {
            rule(7, MOVE_L[i], DESTINATIONS[c], parse(MOVE_L[i].cells[c]), parse(MOVE_BW[i].cells[c]));
        }
    }
}

// Table 10-5: the full format takes a clock, and the pointer two (10-14)
void testAddresses() {
    for (const Row& r : EA) {
        const bool indirect = strchr(r.name, '[') != nullptr;
        const bool full = !strncmp(r.name, "(bd", 3);
        rule(5, r, "time", parse(r.cells[0]), indirect ? time(1 + 2, 1, 0) : time(full, 0, 0));
    }
    // "add 2(1/0) cycles to the (bd,An,Xi*SF) time": the same as Table 10-5 for the instructions with ADD_EA
    const Time direct = cell(5, "(bd,An,Xi*SF)");
    check("memory indirect", "Table 10-5 and the notes", plus(direct, 2, 1) == cell(5, "([bd,An],Xn,od)"), 1);
}

// Table 10-6, 10-10, 10-12, 10-15, 10-23: a clock for each operand in memory, and what Table 10-5 adds
void testOperands() {
    for (const Row& r : MOVE_BW) {
        for (int c = 0; c < 9; c++) {
            const char* to = DESTINATIONS[c];
            const bool read = !isRegister(r.name) && !isImmediate(r.name), write = !isRegister(to);
            // The immediate operand and the extension words of the address are two sets of extension words (10-3)
            const bool two = (read && write) || (isImmediate(r.name) && write && !isPlain(to));
            rule(6, r, to, parse(r.cells[c]), time(1 + two + ea(r.name) + ea(to), read, write));
        }
    }
    for (const Row& r : IMMEDIATE) {
        const std::string name = r.name;
        const bool quick = name[name.size() - 1] == 'Q';
        for (int c = 0; c < 9; c++) {
            const char* to = DESTINATIONS[c];
            if (name == "MOVEQ" ? c != 0 : !quick && !strcmp(to, "An")) {
                rule(10, r, to, parse(r.cells[c]), Time());
                continue;
            }
            const bool memory = !isRegister(to), two = !quick && memory && !isPlain(to);
            rule(10, r, to, parse(r.cells[c]), time(1 + two + ea(to), memory, memory && name != "CMPI"));
        }
    }
    for (const Row& r : CLEAR) {
        for (int c = 0; c < 9; c++) {
            const char* to = DESTINATIONS[c];
            rule(12, r, to, parse(r.cells[c]),
                 !strcmp(to, "An") ? Time() : time(1 + ea(to), 0, !isRegister(to)));
        }
    }
    for (const Row& r : BIT_STATIC) {
        const bool byte = !strcmp(r.size, "Byte");
        for (int c = 0; c < 9; c++) {
            const char* to = DESTINATIONS[c];
            Time want = Time();
            if (byte && !isRegister(to)) want = time(1 + !isPlain(to) + ea(to), 1, strcmp(r.name, "BTST") != 0);
            if (!byte && !strcmp(to, "Dn")) want = time(1, 0, 0);
            rule(15, r, to, parse(r.cells[c]), want);
        }
    }
    // MOVES has an extension word itself: an index or an absolute address takes a clock more, but (d16,An) does not
    for (const Row& r : MOVES) {
        const bool read = r.name[0] == 'S';
        for (int c = 0; c < 7; c++) {
            const char* mode = MOVES_COLUMNS[c];
            const bool more = !isPlain(mode) && strcmp(mode, "(d16,An)");
            rule(23, r, mode, parse(r.cells[c]), time(1 + more + ea(mode), read, !read));
        }
    }
}

// Table 10-9, 10-11, 10-13, 10-14, 10-21: single operations
void testOperations() {
    for (const Row& r : STANDARD) {
        const std::string name = r.name;
        const bool divide = name.compare(0, 3, "DIV") == 0, multiply = name.compare(0, 3, "MUL") == 0;
        const bool toAn = name == "ADD" || name == "SUB" || name == "CMP";
        const bool isLong = !strcmp(r.size, "Long");
        Time fromEa = time(divide ? (isLong ? 38 : 22) : multiply ? 2 : 1, 1, 0);
        fromEa.maximum = divide && !isLong;
        rule(9, r, "op <ea>,An", parse(r.cells[0]), toAn ? time(1, 1, 0) : Time());
        rule(9, r, "op <ea>,Dn", parse(r.cells[1]), fromEa);
        rule(9, r, "op Dn,<M>", parse(r.cells[2]), divide || multiply || name == "CMP" ? Time() : time(1, 1, 1));
        check(name, "note 1", (r.notes & SAME_REGISTER) != 0, toAn);
        check(name, "note 2", (r.notes & CONDITIONAL) != 0, divide && !isLong);
        check(name, "note 3", (r.notes & EA_PLUS_ONE) != 0, (divide || multiply) && isLong);
    }
    for (const Row& r : SINGLE) {
        const bool cas = !strcmp(r.name, "CAS");
        const int memory = cas ? 19 : !strcmp(r.name, "TAS") ? 17 : 1; // both lock the bus
        rule(11, r, "Register", parse(r.cells[0]), cas ? Time() : time(1, 0, 0));
        rule(11, r, "Memory", parse(r.cells[1]), time(memory, 1, strcmp(r.name, "TST") != 0));
    }
    for (const Row& r : SHIFT) {
        rule(13, r, "Register", parse(r.cells[0]), time(1, 0, 0));
        rule(13, r, "Memory", parse(r.cells[1]), strcmp(r.size, "Long") ? time(1, 1, 1) : Time());
    }
    for (const Row& r : BIT_DYNAMIC) {
        const bool byte = !strcmp(r.size, "Byte");
        rule(14, r, "Register", parse(r.cells[0]), byte ? Time() : time(1, 0, 0));
        rule(14, r, "Memory", parse(r.cells[1]), byte ? time(1, 1, strcmp(r.name, "BTST") != 0) : Time());
    }
    for (const Row& r : MULTIPRECISION) {
        const bool compare = !strcmp(r.name, "CMPM");
        rule(21, r, "op Dy,Dx", parse(r.cells[0]), compare ? Time() : time(1, 0, 0));
        rule(21, r, "op <ea>y,<ea>x", parse(r.cells[1]), time(2, 2, !compare));
    }
}

// Table 10-16: an index or an absolute address takes a clock more. A field in five bytes needs each access twice
void testBitFields() {
    for (int i = 0; i < 16; i++) {
        const Row& r = BIT_FIELD[i];
        const bool five = i & 1, changes = !strcmp(r.name, "BFCHG") || !strcmp(r.name, "BFCLR") ||
                                           !strcmp(r.name, "BFSET");
        const Time indirect = parse(r.cells[2]);
        check(r.name, "sizes", strcmp(r.size, five ? "= 5 Bytes" : "< 5 Bytes"), 0);
        rule(16, r, "Dn", parse(r.cells[0]), time(indirect.clocks, 0, 0));
        for (int c = 1; c < 9; c++) {
            const char* mode = DESTINATIONS[c];
            if (!strcmp(mode, "An") || !strcmp(mode, "(An)+") || !strcmp(mode, "-(An)")) {
                rule(16, r, mode, parse(r.cells[c]), Time());
                continue;
            }
            const bool more = !isPlain(mode) && strcmp(mode, "(d16,An)");
            rule(16, r, mode, parse(r.cells[c]), plus(indirect, more + ea(mode)));
        }
        if (!five) {
            check(r.name, "reads", indirect.reads, changes ? 2 : 1);
            check(r.name, "writes", indirect.writes, changes || !strcmp(r.name, "BFINS"));
            continue;
        }
        const Time four = parse(BIT_FIELD[i - 1].cells[2]);
        check(r.name, "row before", strcmp(BIT_FIELD[i - 1].name, r.name), 0);
        check(r.name, "reads of five bytes", indirect.reads, 2 * four.reads);
        check(r.name, "writes of five bytes", indirect.writes, 2 * four.writes);
        // Two clocks for each read more, but none for BFINS
        check(r.name, "clocks of five bytes", indirect.clocks,
              four.clocks + (strcmp(r.name, "BFINS") ? 2 * (indirect.reads - four.reads) : 0));
    }
}

// Table 10-17 and 10-18
void testBranches() {
    for (int number = 17; number <= 18; number++) {
        for (int i = 0; i < 6; i++) {
            const Row& r = number == 17 ? BRANCH[i] : JUMP[i];
            const std::string name = r.name;
            Time t[7];
            for (int c = 0; c < 7; c++) t[c] = parse(r.cells[c]);
            const bool conditional = name == "Bcc" || name == "DBcc" || name == "DBRA" || name == "FBcc";
            for (int c : {FORWARD_NOT_TAKEN, BACKWARD_NOT_TAKEN, PREDICTED_NOT_TAKEN, MISPREDICTED}) {
                check(name, "is conditional", t[c].printed, conditional);
            }
            const bool call = name.find("SR") != std::string::npos; // BSR and JSR
            for (const Time& x : t) {
                if (x.printed) check(name, "writes the return address", x.writes, call);
                if (x.printed) check(name, "reads", x.reads, 0);
            }
            // Only Bcc has a static prediction: backward taken, forward not taken
            if (name != "Bcc") {
                rule(number, r, "taken", t[BACKWARD_TAKEN], t[FORWARD_TAKEN]);
                rule(number, r, "not taken", t[BACKWARD_NOT_TAKEN], t[FORWARD_NOT_TAKEN]);
            } else {
                check(name, "forward, taken", t[FORWARD_TAKEN] == t[MISPREDICTED], 1);
                check(name, "backward, not taken", t[BACKWARD_NOT_TAKEN] == t[MISPREDICTED], 1);
                check(name, "forward, not taken", t[FORWARD_NOT_TAKEN] == t[PREDICTED_NOT_TAKEN], 1);
            }
            // A wrong prediction costs what the wrong guess without a prediction costs, and is the slowest case
            if (conditional) {
                const Time& wrong = name == "FBcc" ? t[FORWARD_TAKEN] : t[BACKWARD_NOT_TAKEN];
                check(name, "predicted incorrectly", t[MISPREDICTED] == wrong, 1);
                for (const Time& x : t) check(name, "slowest case", x.clocks <= t[MISPREDICTED].clocks, 1);
            }
            check(name, "prediction helps", t[PREDICTED_TAKEN].clocks <= t[FORWARD_TAKEN].clocks, 1);
        }
    }
    // The same operation in Table 10-17 and 10-18, and a write is one clock if the branch is folded
    for (int c : {FORWARD_TAKEN, BACKWARD_TAKEN, PREDICTED_TAKEN}) {
        for (const char* mode : {"(d16,PC)", "xxx.WL"}) {
            check(mode, "JMP and BRA", cell(18, (std::string("JMP ") + mode).c_str(), c) == cell(17, "BRA", c), 1);
            check(mode, "JSR and BSR", cell(18, (std::string("JSR ") + mode).c_str(), c) == cell(17, "BSR", c), 1);
        }
        check("remaining", "JMP and JSR", cell(18, "Remaining JMP", c).clocks, cell(18, "Remaining JSR", c).clocks);
    }
    check("RTS", "reads", cell(19, "RTS").reads, 1);
    check("RTD", "same as RTS", cell(19, "RTD") == cell(19, "RTS"), 1);
    check("RTR", "a read more than RTS", cell(19, "RTR") == plus(cell(19, "RTS"), 1, 1), 1);
}

// Table 10-20
void testLea() {
    for (int i = 0; i < 4; i++) {
        const Row& r = LEA_PEA_MOVEM[i];
        const std::string name = r.name;
        const bool movem = i >= 2, toMemory = i == 3;
        for (int c = 0; c < 10; c++) {
            const char* mode = LEA_COLUMNS[c];
            const bool pc = strstr(mode, "PC") != nullptr;
            const bool update = !strcmp(mode, "(An)+") || !strcmp(mode, "-(An)");
            const bool index = strchr(mode, 'X') != nullptr;
            Time want;
            if (!movem) { // PEA: a write, and a clock more than LEA with an index
                want = update ? Time() : time(1 + ea(mode) + (i == 1 && index), 0, i == 1);
            } else if ((update && !strcmp(mode, "(An)+") == toMemory) || (pc && toMemory)) {
                want = Time();
            } else {
                want = time(ea(mode) + (index || !strcmp(mode, "(xxx).WL")), 0, 0);
                want.clocksN = 1;
                (toMemory ? want.writesN : want.readsN) = 1;
            }
            rule(20, r, mode, parse(r.cells[c]), want);
        }
    }
}

// Table 10-25: Dn takes two clocks more than an FP register, an index, an absolute address or an immediate operand one,
// and what Table 10-5 adds
void testFpu() {
    for (const Row& r : FPU) {
        const std::string name = r.name;
        const Time indirect = parse(r.cells[2]);
        const bool movem = name.compare(0, 6, "FMOVEM") == 0;
        const bool onlyIndirect = name == "FSAVE" || name == "FRESTORE" || name.find("FPxR") != std::string::npos;
        const bool store = name[name.size() - 1] == ',';
        const bool control = name.find("FPCR") != std::string::npos;
        check(name, "only (An)", (r.notes & INDIRECT) == 0, onlyIndirect);
        for (int c = 0; c < 10; c++) {
            const char* mode = FPU_COLUMNS[c];
            const Time got = parse(r.cells[c]);
            if (onlyIndirect && c != 2) {
                rule(25, r, mode, got, Time());
                continue;
            }
            if (c == 2) {
                if (movem || onlyIndirect) continue;
                check(name, "one access", indirect.reads + 2 * indirect.writes, store ? 2 : 1);
                continue;
            }
            Time want = indirect;
            const bool dn = !strcmp(mode, "Dn"), fpn = !strcmp(mode, "FPn"), immediate = isImmediate(mode);
            if (dn || fpn || immediate) {
                want = time(indirect.clocks + (dn ? 2 : immediate), 0, 0);
                if (movem || (store && !dn) || (control && fpn)) want = Time();
            } else if (movem && (store ? !strcmp(mode, "(An)+") : !strcmp(mode, "-(An)"))) {
                want = Time();
            } else if (strchr(mode, 'X') || !strcmp(mode, "(xxx).WL")) {
                want = plus(indirect, 1 + ea(mode));
            }
            rule(25, r, mode, got, want);
        }
    }
    // The precision of the instruction makes no difference
    for (const Row& r : FPU) {
        const std::string name = r.name;
        if (name.size() < 5 || (name[1] != 'S' && name[1] != 'D')) continue;
        for (const Row& plain : FPU) {
            if (name[0] + name.substr(2) != plain.name) continue;
            for (int c = 0; c < 10; c++) rule(25, r, "precision", parse(r.cells[c]), parse(plain.cells[c]));
        }
    }
    check("FMOVEM", "three long words for each register", cell(25, "FMOVEM ,FPx", 2).readsN, 3);
    check("FSAVE", "a frame of three long words", cell(25, "FSAVE", 2).writes, cell(25, "FRESTORE", 2).reads);
}

// Table 10-24: CPUSH of a page has half the lines of the data cache's 512 (8 KB with 16 bytes each), for 4 KB
void testMiscellaneous() {
    check("CPUSHA", "lines of 8 KB", cell(24, "CPUSHA", 1).writes, 8192 / 16);
    check("CPUSHP", "lines of 4 KB", cell(24, "CPUSHP", 1).writes, 4096 / 16);
    check("CPUSHL", "lines", cell(24, "CPUSHL", 1).writes, 1);
    // Both groups of MOVEC take a clock more to the control register
    check("MOVEC", "to and from", cell(24, "MOVEC (SFC,DFC,USP,VBR,PCR)", 2).clocks -
                                      cell(24, "MOVEC (SFC,DFC,USP,VBR,PCR)", 3).clocks,
          cell(24, "MOVEC (CACR,TC,TTR,BUSCR,URP,SRP)", 2).clocks -
              cell(24, "MOVEC (CACR,TC,TTR,BUSCR,URP,SRP)", 3).clocks);
}

// Table 10-26: a read of the vector, and the long words of the frame. Frames: 8.4.1 to 8.4.4 (8-19 to 8-21), and Table
// 6-10 (6-19) for the FP exceptions, which can have more than one: $0 before an instruction, $3 after an FMOVE to memory,
// $2 for packed decimal
void testExceptions() {
    static const struct {
        const char *name, *formats;
        bool matches;
    } kFrames[] = {
        {"Bus Error", "4", true},
        {"Address Error", "2", true},
        {"Illegal Instruction", "0", true},
        {"Integer Divide By Zero", "2", true},
        {"CHK Instruction", "2", true},
        {"TRAPV, TRAPcc Instructions", "2", true},
        {"Privilege Violation", "0", true},
        {"Trace", "2", true},
        {"Line A Emulator", "0", true},
        {"Line F Emulator", "0", true},
        {"Unimplemented EA", "0", true},
        {"Unimplemented Integer", "0", true},
        {"Format Error", "0", true},
        {"Nonsupported FP", "2", true},
        {"Interrupt", "0", true},
        {"TRAP Instructions", "0", true},
        {"FP Branch on Unordered Condition", "0", false}, // three writes, but two long words: unclear
        {"FP Inexact Result", "03", true},
        {"FP Divide By Zero", "0", false}, // the same
        {"FP Underflow", "03", true},
        {"FP Operand Error", "03", true},
        {"FP Overflow", "03", true},
        {"FP Signaling NAN", "03", true},
        {"FP Unimplemented Data Type", "023", true},
    };
    int count = 0;
    for (const auto& f : kFrames) {
        const Time t = cell(26, f.name);
        check(f.name, "vector", t.reads, 1);
        bool matches = false;
        for (const char* p = f.formats; *p; p++) matches |= t.writes == (*p == '0' ? 2 : *p == '4' ? 4 : 3);
        check(f.name, "writes are the long words of a frame", matches, f.matches);
        if (!f.matches) check(f.name, "writes", t.writes, 3);
        // The times of the exceptions with two frames are those of the larger one
        if (strlen(f.formats) > 1) check(f.name, "writes", t.writes, 3);
        count++;
    }
    check("CPU Reset", "SSP and PC", cell(26, "CPU Reset").reads, 2);
    check("Table 10-26", "rows", (int)(sizeof EXCEPTION / sizeof EXCEPTION[0]), count + 1);
}

// --- The classes

bool contains(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }

const Classification* findClass(const std::string& name) {
    for (const Classification& c : INTEGER) {
        if (name == c.name) return &c;
    }
    for (const Classification& c : PRIVILEGED) {
        if (name == c.name) return &c;
    }
    return nullptr;
}

void testClasses() {
    int count = 0;
    for (int p = EITHER; p <= POEP_BUT_ALLOWS; p++) {
        for (int s = EITHER; s <= POEP_BUT_ALLOWS; s++) {
            const Pair& d = DISPATCH[count++];
            check("Table 10-1", "order", d.primary == p && d.secondary == s, 1);
            // Only a pOEP | sOEP instruction runs in the sOEP, and beside a pOEP-only instruction nothing does
            check("Table 10-1", "rule", d.successful, s == EITHER && p != POEP_ONLY);
        }
    }
    check("Table 10-1", "rows", (int)(sizeof DISPATCH / sizeof DISPATCH[0]), count);

    // The immediate instructions: until-last if they have two sets of extension words, and then they take two clocks
    for (const char* name : {"ADDI", "ANDI", "CMPI", "EORI", "ORI", "SUBI"}) {
        const std::string n = name;
        for (const std::string& s : {n + ",Dx", n + ",-(Ax)+", "Remaining " + n}) {
            const Classification* c = findClass(s);
            check(s, "is in Table 10-2", c != nullptr, 1);
            if (!c) continue;
            const bool rest = s[0] == 'R';
            check(s, "class", c->c, rest ? POEP_UNTIL_LAST : EITHER);
            check(s, "clocks", cell(10, name, rest ? 5 : contains(s, "Dx") ? 0 : 2).clocks, rest ? 2 : 1);
        }
    }
    // "pOEP | sOEP": "all standard single-cycle instructions" (10-3)
    static const struct {
        const char* name;
        int table;
        const char* row;
        int column;
    } kSingleCycle[] = {
        {"ADD", 9, "ADD", 1},      {"ADDA", 9, "ADD", 0},         {"ADDQ", 10, "ADDQ", 5},   {"AND", 9, "AND", 1},
        {"ASL", 13, "ASL, ASR", 0}, {"ASR", 13, "ASL, ASR", 1},   {"CLR", 12, "CLR", 5},     {"CMP", 9, "CMP", 1},
        {"CMPA", 9, "CMP", 0},     {"EOR", 9, "EOR", 2},          {"EXT", 24, "EXT", 0},     {"EXTB.L", 24, "EXTB", 0},
        {"LEA", 20, "LEA", 3},     {"LSL", 13, "LSL, LSR", 0},    {"LSR", 13, "LSL, LSR", 1},
        {"MOVE,Rx", 6, "(An)", 0},
        {"MOVE Ry,", 6, "Dn", 5},  {"MOVEA", 7, "(An)", 1},       {"MOVE to CCR", 24, "MOVE to CCR", 1},
        {"MOVEQ", 10, "MOVEQ", 0}, {"NEG", 11, "NEG", 1},         {"NOT", 11, "NOT", 1},     {"OR", 9, "OR", 1},
        {"ROL", 13, "ROL, ROR", 0}, {"ROR", 13, "ROL, ROR", 1},   {"SUB", 9, "SUB", 1},      {"SUBA", 9, "SUB", 0},
        {"SUBQ", 10, "SUBQ", 5},   {"TRAPF", 24, "TRAPF", 0},     {"TST", 11, "TST", 1},
    };
    int either = 0;
    for (const auto& s : kSingleCycle) {
        const Classification* c = findClass(s.name);
        check(s.name, "is pOEP | sOEP", c && c->c == EITHER, 1);
        check(s.name, "clocks", cell(s.table, s.row, s.column).clocks, 1);
        either++;
    }
    // ILLEGAL and TRAP are in this class although they cause an exception. The others are the 12 immediate ones
    for (const char* name : {"ILLEGAL", "TRAP"}) check(name, "is pOEP | sOEP", findClass(name)->c, EITHER), either++;
    int all = 0;
    for (const Classification& c : INTEGER) all += c.c == EITHER;
    check("Table 10-2", "all pOEP | sOEP", all, either + 12);

    for (const Classification& c : PRIVILEGED) check(c.name, "is pOEP-only", c.c, POEP_ONLY);
    for (const Classification& c : FLOATING_POINT) {
        check(c.name, "note 1", c.note == FP_NOTE, c.c == POEP_BUT_ALLOWS);
    }
    // An instruction that waits for the pipelines runs alone
    for (const char* name : SYNCHRONIZING) {
        std::string s = name;
        for (char& ch : s) ch = ch == '_' ? ' ' : (char)(ch - 'a' + 'A');
        const size_t to = s.find(" TO ");
        if (to != std::string::npos) s.replace(to, 4, " to ");
        const Classification* c = findClass(s);
        check(s, "is in a class table", c != nullptr, s != "HALT" && s != "LPSTOP");
        if (c) check(s, "is pOEP-only", c->c, POEP_ONLY);
    }
}

// --- The examples of 10-8 to 10-10, by the tests 5 and 6 with the registers of the instructions

struct Resources { // of an instruction: registers (D0 = 0, A0 = 8), or -1
    int base, index, a, b, addressResult, executeResult;
    bool moveLongToRegister, moveLongToMemory;
};

// 0 if it passes the tests 5 and 6, otherwise the test that fails
int conflict(const Resources& p, const Resources& s) {
    for (int r : {s.base, s.index}) {
        if (r >= 0 && (r == p.addressResult || r == p.executeResult)) return 5;
    }
    if (p.moveLongToRegister || s.moveLongToMemory) return 0; // the two exceptions of 10-9
    for (int r : {s.a, s.b}) {
        if (r >= 0 && r == p.executeResult) return 6;
    }
    return 0;
}

void testExamples() {
    enum { D0 = 0, D1 = 1, A0 = 8, A1 = 9, NO = -1 };
    static const Resources kPairs[][2] = {
        {{NO, NO, NO, A0, NO, A0, false, false}, {A0, NO, NO, NO, NO, D0, true, false}},
        {{NO, NO, D1, D0, NO, D0, false, false}, {A1, D0, NO, NO, NO, A0, false, false}},
        {{NO, NO, NO, D0, NO, D0, false, false}, {NO, NO, D0, D1, NO, D1, false, false}},
        {{NO, NO, NO, D1, NO, D1, false, false}, {NO, NO, D0, D1, NO, D1, false, false}},
        {{NO, NO, NO, NO, NO, D0, true, false}, {NO, NO, D0, D1, NO, D1, false, false}},
        {{NO, NO, NO, D0, NO, D0, false, false}, {NO, NO, D0, NO, NO, NO, false, true}},
    };
    check("examples", "number", (int)(sizeof PAIRS / sizeof PAIRS[0]), (int)(sizeof kPairs / sizeof kPairs[0]));
    for (size_t i = 0; i < sizeof PAIRS / sizeof PAIRS[0]; i++) {
        check(std::string(PAIRS[i].primary) + "; " + PAIRS[i].secondary, "test that fails",
              conflict(kPairs[i][0], kPairs[i][1]), PAIRS[i].failingTest);
    }

    // The stalls (10-10). MULS is not optimized, and the index is Xi.L*4
    int stall = -1;
    for (const Stall& s : STALLS) {
        if (s.writer == ANY_OTHER && s.use == INDEX_L_1_4) stall = s.clocks;
        // "If the index register used is Xi.l*2, Xi.l*8, or Xi.w, then the previously described 3 cycle stall occurs"
        if (s.use == INDEX_OTHER) check("stall", "other index", s.clocks, 3);
    }
    check("muls.l #<data>,d0; mov.l (a0,d0.l*4),d1", "stall", stall, MULS_THEN_INDEX_STALL);

    // The misses with a 2-1-1-1 memory. "3*w(3/0)": w for each access of the table search
    static const int kWant[] = {16, 28, 14, 22, 26, 5, 4, 4, 5};
    int i = 0;
    for (const Miss& m : MISSES) {
        check(m.name, "clocks with 2-1-1-1", m.clocks + 2 * m.w + 3 * m.xyz, kWant[i++]);
        if (m.reads >= 0) check(m.name, "an access costs w", m.w, m.reads + m.writes);
    }
}

} // namespace

int main() {
    testForm();
    testSizes();
    testAddresses();
    testOperands();
    testOperations();
    testBitFields();
    testBranches();
    testLea();
    testFpu();
    testMiscellaneous();
    testExceptions();
    testClasses();
    testExamples();
    for (size_t i = 0; i < sizeof used; i++) check(kExceptions[i].row, "exception is used", used[i], 1);
    printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
