// Tests of the MC68010's clocks, reads and writes outside the loop mode: tables 9-1 to 9-18 of the User's Manual, as
// corrected in timing_tables.h. Each instruction that the MC68000 also has runs on both models, and has to give the
// same registers and memory.
//
// Not taken from the tables: the clocks of values marked as a maximum are only checked not to be more. MULS/MULU has
// two lines, 42 and 40, without saying for what: 42 is the limit for both.
#include "cpu010.h"
#include "timing_tables.h"

using namespace m68010;

namespace {

Mem mem, mem000;
Cpu cpu(&mem);
m68k::Cpu cpu000(&mem000);

struct Mode {
    const char* name; // row of table 9-1
    int mode, reg;    // reg is added for An modes
    int words;        // extension words
    uint16_t ext[2];
};
// The index is D7.W
const Mode kModes[] = {
    {"Dn", 0, 0, 0, {0, 0}},          {"An", 1, 0, 0, {0, 0}},          {"(An)", 2, 0, 0, {0, 0}},
    {"(An)+", 3, 0, 0, {0, 0}},       {"-(An)", 4, 0, 0, {0, 0}},       {"(d16,An)", 5, 0, 1, {0x0008, 0}},
    {"(d8,An,Xn)", 6, 0, 1, {0x7004, 0}}, {"(xxx).W", 7, 0, 1, {DATA + 0x900, 0}}, {"(xxx).L", 7, 1, 2, {0, DATA + 0x940}},
    {"(d16,PC)", 7, 2, 1, {0x0020, 0}},   {"(d8,PC,Xn)", 7, 3, 1, {0x7020, 0}},     {"#", 7, 4, 1, {0x1234, 0x5678}},
};
enum { DN, AN, IND, POSTINC, PREDEC, DISP, INDEX, ABSW, ABSL, PCDISP, PCINDEX, IMM, MODES };

struct Code {
    uint16_t w[6];
    int n;
    explicit Code(int op) : n(1) { w[0] = (uint16_t)op; }
    Code& add(int word) {
        w[n++] = (uint16_t)word;
        return *this;
    }
    // The effective address in the low 6 bits of the opcode, and its extension words
    Code& ea(int mode, int reg, bool isLong) {
        w[0] |= (uint16_t)(kModes[mode].mode << 3 | (kModes[mode].mode < 7 ? reg : kModes[mode].reg));
        return extension(mode, isLong);
    }
    Code& extension(int mode, bool isLong) {
        const int words = mode == IMM && isLong ? 2 : kModes[mode].words;
        for (int i = 0; i < words; i++) add(kModes[mode].ext[i]);
        return *this;
    }
};

enum { MAXIMUM = 1, ONLY_010 = 2, USER = 4, CLOCKS_ONLY = 8 };
int d5 = 0;       // shift count
int d6 = 2;       // DBcc counter
uint16_t ccr = 0;

void run(const char* name, const Code& code, int clocks, int reads, int writes, int flags = 0) {
    Mem* const mems[] = {&mem, &mem000};
    m68k::Cpu* const cpus[] = {&cpu, &cpu000};
    int got = 0;
    Registers after[2];
    for (int i = 0; i < (flags & ONLY_010 ? 1 : 2); i++) {
        Mem& m = *mems[i];
        fill(m);
        m.cpu = cpus[i];
        for (int k = 0; k < code.n; k++) m.w16(CODE + 2 * (uint32_t)k, code.w[k]);
        Registers r = initial(m, (uint16_t)((flags & USER ? 0 : 0x2000) | ccr));
        r.d[0] = 0x00000123;
        r.d[5] = (uint32_t)d5;
        r.d[6] = (uint32_t)d6;
        r.d[7] = 0x10;
        r.sfc = r.dfc = 5;
        if (i) r.vbr = 0;
        cpus[i]->setIPL(0);
        setRegisters(*cpus[i], r);
        m.count = 0;
        const int cycles = cpus[i]->step();
        if (!i) got = cycles;
        after[i] = registers(*cpus[i]);
    }
    if (flags & MAXIMUM) expect(name, "more clocks than the maximum", !withClocks() || got <= clocks);
    else checkClocks(name, "clocks (hex)", (unsigned long)got, (unsigned long)clocks);
    if (!(flags & CLOCKS_ONLY)) {
        check(name, "reads", (unsigned long)mem.reads(0, mem.count), (unsigned long)reads);
        check(name, "writes", (unsigned long)mem.writes(0, mem.count), (unsigned long)writes);
    }
    if (flags & ONLY_010) return;
    if (!sameRegisters(name, after[0], after[1])) printf("    (want is the MC68000's)\n");
    expect(name, "memory is not that of the MC68000", !memcmp(mem.m, mem000.m, sizeof mem.m));
}

// The cell of the table, and the effective address time if the cell has a plus sign. n: registers or shift count
void runCell(const char* table, const char* row, int column, const Code& code, int mode = -1, int eaColumn = 0,
             int flags = 0, int n = 0) {
    char name[96];
    snprintf(name, sizeof name, "table %s, %s, column %d, %s, opcode %04x", table, row, column,
             mode < 0 ? "no address" : kModes[mode].name, code.w[0]);
    const Cost c = cost(table, row, column);
    Cost e = parseCost("0(0/0)");
    if (c.ea) e = cost("9-1", kModes[mode].name, eaColumn);
    if (!expect(name, "no such cell", c.ok && e.ok)) return;
    run(name, code, c.clocksFor(n) + e.clocks, c.readsFor(n) + e.reads, c.writesFor(n) + e.writes, flags);
}

void testMove() {
    const int sizeBits[] = {1, 3, 2};
    for (int size = 0; size < 3; size++) {
        for (int src = 0; src < MODES; src++) {
            for (int dst = 0; dst <= ABSL; dst++) {
                if (size == 0 && (src == AN || dst == AN)) continue;
                Code code(sizeBits[size] << 12);
                code.ea(src, src == DN ? 3 : 0, size == 2);
                const Mode& d = kModes[dst];
                code.w[0] |= (uint16_t)((d.mode < 7 ? 1 : d.reg) << 9 | d.mode << 6);
                code.extension(dst, false);
                runCell(size == 2 ? "9-4" : "9-2", kModes[src].name, dst, code);
            }
        }
    }
}

bool dataAlterable(int mode) { return mode != AN && mode <= ABSL; }
bool memoryAlterable(int mode) { return mode >= IND && mode <= ABSL; }

void testStandard() {
    const struct {
        const char* name;
        int op;
        bool address, store, anSource;
    } ops[] = {{"ADD", 0xd000, true, true, true},   {"AND", 0xc000, false, true, false}, {"CMP", 0xb000, true, false, true},
               {"OR", 0x8000, false, true, false}, {"SUB", 0x9000, true, true, true}};
    char row[16];
    for (const auto& o : ops) {
        for (int size = 0; size < 3; size++) {
            const bool isLong = size == 2;
            snprintf(row, sizeof row, "%s.%s", o.name, isLong ? "L" : "W");
            for (int mode = 0; mode < MODES; mode++) {
                const int reg = mode == DN ? 3 : 0;
                if (mode != AN || (o.anSource && size))
                    runCell("9-6", row, 1, Code(o.op | size << 6).ea(mode, reg, isLong), mode, isLong ? 2 : 0);
                if (o.address && size)
                    runCell("9-6", row, 0, Code(o.op | 2 << 9 | (isLong ? 0x1c0 : 0x0c0)).ea(mode, reg, isLong), mode,
                            isLong ? 2 : 0);
                if (o.store && memoryAlterable(mode))
                    runCell("9-6", row, 2, Code(o.op | 0x100 | size << 6).ea(mode, reg, isLong), mode, isLong ? 2 : 0);
            }
        }
    }
    for (int size = 0; size < 3; size++) {
        for (int mode = 0; mode <= ABSL; mode++)
            if (dataAlterable(mode))
                runCell("9-6", size == 2 ? "EOR.L" : "EOR.W", mode == DN ? 1 : 2,
                        Code(0xb100 | size << 6).ea(mode, mode == DN ? 3 : 0, false), mode, size == 2 ? 2 : 0);
    }
    for (int mode = 0; mode < MODES; mode++) {
        if (mode == AN) continue;
        const int reg = mode == DN ? 3 : 0;
        runCell("9-6", "DIVU", 1, Code(0x80c0).ea(mode, reg, false), mode);
        runCell("9-6", "DIVS", 1, Code(0x81c0).ea(mode, reg, false), mode);
        runCell("9-6", "MULS/MULU", 1, Code(0xc0c0).ea(mode, reg, false), mode, 0, MAXIMUM);
        runCell("9-6", "MULS/MULU", 1, Code(0xc1c0).ea(mode, reg, false), mode, 0, MAXIMUM);
    }
}

void testImmediate() {
    const struct {
        const char* name;
        int op;
    } ops[] = {{"ADDI", 0x0600}, {"ANDI", 0x0200}, {"CMPI", 0x0c00}, {"EORI", 0x0a00}, {"ORI", 0x0000}, {"SUBI", 0x0400}};
    char row[16];
    for (int size = 0; size < 3; size++) {
        const char* suffix = size == 2 ? "L" : "W";
        const int column = size == 2 ? 2 : 0;
        for (int mode = 0; mode <= ABSL; mode++) {
            const int reg = mode == DN ? 3 : 0;
            if (dataAlterable(mode)) {
                for (const auto& o : ops) {
                    snprintf(row, sizeof row, "%s.%s", o.name, suffix);
                    Code code(o.op | size << 6);
                    code.extension(IMM, size == 2).ea(mode, reg, false);
                    runCell("9-8", row, mode == DN ? 0 : 2, code, mode, column);
                }
            }
            if (mode == AN && !size) continue;
            snprintf(row, sizeof row, "ADDQ.%s", suffix);
            runCell("9-8", row, mode < 2 ? mode : 2, Code(0x5600 | size << 6).ea(mode, reg, false), mode, column);
            snprintf(row, sizeof row, "SUBQ.%s", suffix);
            runCell("9-8", row, mode < 2 ? mode : 2, Code(0x5700 | size << 6).ea(mode, reg, false), mode, column);
        }
    }
    runCell("9-8", "MOVEQ", 0, Code(0x7285));
}

void testSingle() {
    const struct {
        const char* name;
        int op;
    } ops[] = {{"NEG", 0x4400}, {"NEGX", 0x4000}, {"NOT", 0x4600}, {"TST", 0x4a00}};
    char row[16];
    for (int mode = 0; mode <= ABSL; mode++) {
        if (!dataAlterable(mode)) continue;
        const int reg = mode == DN ? 3 : 0, column = mode != DN;
        for (int size = 0; size < 3; size++) {
            for (const auto& o : ops) {
                snprintf(row, sizeof row, "%s.%s", o.name, size == 2 ? "L" : "W");
                runCell("9-9", row, column, Code(o.op | size << 6).ea(mode, reg, false), mode, size == 2 ? 2 : 0);
            }
            runCell("9-10", size == 2 ? "CLR.L" : "CLR.W", mode, Code(0x4200 | size << 6).ea(mode, reg, false));
        }
        // Column 1 of table 9-1: without the operand fetch
        runCell("9-9", "NBCD", column, Code(0x4800).ea(mode, reg, false), mode);
        runCell("9-9", "Scc false", column, Code(0x51c0).ea(mode, reg, false), mode, 1);
        runCell("9-9", "Scc true", column, Code(0x50c0).ea(mode, reg, false), mode, 1);
        runCell("9-9", "TAS", column, Code(0x4ac0).ea(mode, reg, false), mode, 1);
        runCell("9-18", "MOVE from SR", column, Code(0x40c0).ea(mode, reg, false), mode, 1);
        runCell("9-18", "MOVE from CCR", column, Code(0x42c0).ea(mode, reg, false), mode, 1, ONLY_010);
    }
}

void testShifts() {
    for (int type = 0; type < 4; type++) {
        for (int left = 0; left < 2; left++) {
            for (int size = 0; size < 3; size++) {
                const char* row = size == 2 ? "shift.L" : "shift.W";
                const int op = 0xe000 | left << 8 | size << 6 | type << 3 | 3;
                for (int n = 1; n <= 8; n++) runCell("9-12", row, 0, Code(op | (n & 7) << 9), -1, 0, 0, n);
                const int counts[] = {0, 1, 7, 31, 32, 63, 64, 65};
                for (int n : counts) { // modulo 64
                    d5 = n;
                    runCell("9-12", row, 0, Code(op | 5 << 9 | 0x20), -1, 0, 0, n & 63);
                }
                d5 = 0;
            }
            for (int mode = IND; mode <= ABSL; mode++)
                runCell("9-12", "shift.W", 1, Code(0xe0c0 | type << 9 | left << 8).ea(mode, 0, false), mode);
        }
    }
}

void testBits() {
    const char* const names[] = {"BTST", "BCHG", "BCLR", "BSET"};
    char row[16];
    for (int type = 0; type < 4; type++) {
        snprintf(row, sizeof row, "%s.L", names[type]);
        for (int bit = 0; bit < 32; bit++) {
            d5 = bit;
            runCell("9-14", row, 0, Code(0x0b03 | type << 6), -1, 0, MAXIMUM);
            // Only the static BTST has no "maximum" mark
            runCell("9-14", row, 2, Code(0x0803 | type << 6).add(bit), -1, 0, type ? MAXIMUM : 0);
        }
        d5 = 3;
        snprintf(row, sizeof row, "%s.B", names[type]);
        for (int mode = IND; mode <= (type ? ABSL : PCINDEX); mode++) {
            runCell("9-14", row, 1, Code(0x0b00 | type << 6).ea(mode, 0, false), mode);
            runCell("9-14", row, 3, Code(0x0800 | type << 6).add(3).ea(mode, 0, false), mode);
        }
        d5 = 0;
    }
}

void testBranches() {
    for (int cc = 0; cc < 16; cc++) {
        for (ccr = 0; ccr < 16; ccr++) {
            const bool n = ccr & 8, z = ccr & 4, v = ccr & 2, c = ccr & 1;
            const bool half[] = {true, !c && !z, !c, !z, !v, !n, n == v, n == v && !z};
            const bool taken = half[cc >> 1] != ((cc & 1) != 0);
            if (cc >= 2) {
                runCell("9-15", "Bcc.B", !taken, Code(0x6010 | cc << 8));
                runCell("9-15", "Bcc.W", !taken, Code(0x6000 | cc << 8).add(0x0010));
            }
            if (taken) {
                runCell("9-15", "DBcc cc true", 1, Code(0x50ce | cc << 8).add(0x0010));
            } else {
                runCell("9-15", "DBcc cc false", 0, Code(0x50ce | cc << 8).add(0x0010));
                d6 = 0;
                runCell("9-15", "DBcc cc false", 1, Code(0x50ce | cc << 8).add(0x0010));
                d6 = 2;
            }
        }
    }
    ccr = 0;
    runCell("9-15", "BRA.B", 0, Code(0x6010));
    runCell("9-15", "BRA.W", 0, Code(0x6000).add(0x0010));
    runCell("9-15", "BSR.B", 0, Code(0x6110));
    runCell("9-15", "BSR.W", 0, Code(0x6100).add(0x0010));
}

void testControl() {
    const struct {
        const char* name;
        int op;
    } ops[] = {{"JMP", 0x4ec0}, {"JSR", 0x4e80}, {"LEA", 0x45c0}, {"PEA", 0x4840}};
    const struct {
        int n, mask;
    } lists[] = {{1, 0x0001}, {1, 0x8000}, {6, 0x0c0f}, {8, 0x00ff}, {16, 0xffff}};
    for (int mode = IND; mode <= PCINDEX; mode++) {
        const int column = mode - IND;
        if (mode != POSTINC && mode != PREDEC)
            for (const auto& o : ops) runCell("9-16", o.name, column, Code(o.op).ea(mode, 0, false));
        for (const auto& l : lists) {
            if (mode != PREDEC) {
                runCell("9-16", "MOVEM.W M,R", column, Code(0x4c80).add(l.mask).ea(mode, 0, false), -1, 0, 0, l.n);
                runCell("9-16", "MOVEM.L M,R", column, Code(0x4cc0).add(l.mask).ea(mode, 0, false), -1, 0, 0, l.n);
            }
            if (mode != POSTINC && mode <= ABSL) {
                runCell("9-16", "MOVEM.W R,M", column, Code(0x4880).add(l.mask).ea(mode, 0, false), -1, 0, 0, l.n);
                runCell("9-16", "MOVEM.L R,M", column, Code(0x48c0).add(l.mask).ea(mode, 0, false), -1, 0, 0, l.n);
            }
        }
        if (mode > ABSL) continue;
        for (int size = 0; size < 3; size++) {
            for (int reg = 0; reg < 16; reg += 11) { // D0 and A3
                runCell("9-16", size == 2 ? "MOVES.L M,R" : "MOVES.W M,R", column,
                        Code(0x0e00 | size << 6).add(reg << 12).ea(mode, 0, false), -1, 0, ONLY_010);
                runCell("9-16", size == 2 ? "MOVES.L R,M" : "MOVES.W R,M", column,
                        Code(0x0e00 | size << 6).add(reg << 12 | 0x0800).ea(mode, 0, false), -1, 0, ONLY_010);
            }
        }
    }
}

void testMultiprecision() {
    for (int size = 0; size < 3; size++) {
        const bool isLong = size == 2;
        const int s = size << 6;
        runCell("9-17", isLong ? "ADDX.L" : "ADDX.W", 0, Code(0xd303 | s));
        runCell("9-17", isLong ? "ADDX.L" : "ADDX.W", 1, Code(0xd308 | s));
        runCell("9-17", isLong ? "SUBX.L" : "SUBX.W", 0, Code(0x9303 | s));
        runCell("9-17", isLong ? "SUBX.L" : "SUBX.W", 1, Code(0x9308 | s));
        runCell("9-17", isLong ? "CMPM.L" : "CMPM.W", 1, Code(0xb308 | s));
    }
    runCell("9-17", "ABCD", 0, Code(0xc303));
    runCell("9-17", "ABCD", 1, Code(0xc308));
    runCell("9-17", "SBCD", 0, Code(0x8303));
    runCell("9-17", "SBCD", 1, Code(0x8308));
}

void testMiscellaneous() {
    const struct {
        const char* row;
        int column, op, ext;
        int flags;
    } ops[] = {{"ANDI to CCR", 0, 0x023c, 0x0015, 0}, {"ANDI to SR", 0, 0x027c, 0x271f, 0},
               {"EORI to CCR", 0, 0x0a3c, 0x0015, 0}, {"EORI to SR", 0, 0x0a7c, 0x0700, 0},
               {"ORI to CCR", 0, 0x003c, 0x0015, 0},  {"ORI to SR", 0, 0x007c, 0x0700, 0},
               {"EXG", 0, 0xc141, -1, 0},             {"EXG", 0, 0xc149, -1, 0},
               {"EXG", 0, 0xc189, -1, 0},             {"EXT.W", 0, 0x4883, -1, 0},
               {"EXT.L", 0, 0x48c3, -1, 0},           {"LINK", 0, 0x4e50, 0xfff8, 0},
               {"MOVE from USP", 0, 0x4e6a, -1, 0},   {"MOVE to USP", 0, 0x4e62, -1, 0},
               {"MOVEC", 2, 0x4e7a, 0x0801, ONLY_010}, {"MOVEC", 3, 0x4e7b, 0x0801, ONLY_010},
               {"MOVEP.W", 2, 0x0188, 0x0008, 0},     {"MOVEP.W", 3, 0x0108, 0x0008, 0},
               {"MOVEP.L", 2, 0x01c8, 0x0008, 0},     {"MOVEP.L", 3, 0x0148, 0x0008, 0},
               {"NOP", 0, 0x4e71, -1, 0},             {"RESET", 0, 0x4e70, -1, 0},
               {"STOP", 0, 0x4e72, 0x2700, CLOCKS_ONLY}, {"SWAP", 0, 0x4843, -1, 0},
               {"TRAPV", 0, 0x4e76, -1, 0},           {"UNLK", 0, 0x4e58, -1, 0}};
    for (const auto& o : ops) {
        Code code(o.op);
        if (o.ext >= 0) code.add(o.ext);
        runCell("9-18", o.row, o.column, code, -1, 0, o.flags);
    }
    for (int mode = 0; mode < MODES; mode++) {
        if (mode == AN) continue;
        const int reg = mode == DN ? 3 : 0, column = mode != DN;
        runCell("9-18", "MOVE to CCR", column, Code(0x44c0).ea(mode, reg, false), mode);
        // CHK without a trap: D0 is 0, which is in any range that isn't negative. Memory words may be negative
        Code chk(0x4180);
        chk.ea(mode, 0, false);
        if (mode == DN || mode == IMM || mode >= PCDISP) runCell("9-18", "CHK", 0, chk, mode);
    }
    runCell("9-18", "MOVE to SR", 0, Code(0x46c5));
    runCell("9-18", "MOVE to SR", 1, Code(0x46fc).add(0x2700), IMM);
}

// The return instructions need a stack that has the address
void testReturns() {
    const struct {
        const char* row;
        int op, ext;
        uint32_t size;
        bool only010;
    } ops[] = {{"RTS", 0x4e75, -1, 4, false}, {"RTR", 0x4e77, -1, 6, false}, {"RTD", 0x4e74, 8, 4, true},
               {"RTE short", RTE, -1, 8, true}};
    for (const auto& o : ops) {
        fill(mem);
        mem.cpu = &cpu;
        mem.w16(CODE, (uint16_t)o.op);
        if (o.ext >= 0) mem.w16(CODE + 2, (uint16_t)o.ext);
        Registers r = initial(mem, 0x2000);
        r.ssp -= o.size;
        if (o.size > 4) mem.w16(r.ssp, 0x2000);
        mem.w32(r.ssp + (o.size > 4 ? 2 : 0), CODE + 0x80);
        if (o.size == 8) mem.w16(r.ssp + 6, 0);
        setRegisters(cpu, r);
        mem.count = 0;
        const Cost c = cost("9-18", o.row, 0);
        checkClocks(o.row, "clocks (hex)", (unsigned long)cpu.step(), (unsigned long)c.clocks);
        check(o.row, "reads", (unsigned long)mem.reads(0, mem.count), (unsigned long)c.reads);
        check(o.row, "PC", registers(cpu).pc, CODE + 0x80);
    }
}

} // namespace

int main(int argc, char** argv) {
    const Group groups[] = {
        {"testMove", testMove},
        {"testStandard", testStandard},
        {"testImmediate", testImmediate},
        {"testSingle", testSingle},
        {"testShifts", testShifts},
        {"testBits", testBits},
        {"testBranches", testBranches},
        {"testControl", testControl},
        {"testMultiprecision", testMultiprecision},
        {"testMiscellaneous", testMiscellaneous},
        {"testReturns", testReturns},
    };
    return runGroups("timing_test", groups, argc, argv);
}
