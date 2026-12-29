// The clocks of the MC68020, compared with the tables of its User's Manual (UM), section 8, in timing_tables.h.
//
// The manual says that exact times cannot be computed from the tables (8-1, 8-12). yac68k has a formula for them, its
// own decision (issue #42), and this test has the same one, but its own copy of the tables:
// - Everything in the cache, nothing left from the instruction before: the cache case. Each data cycle beyond those of
//   the table costs 3 clocks.
// - Each long word fetched from the bus adds its share of (worst case - cache case). Rounding is left open: 1 clock.
// - Wait states add to the bus cycles that have them.
// - An instruction whose last data cycle is a write leaves 1 clock and the waits of the write, which the next one may
//   absorb, but it is not shorter than its best case. That can be 0 clocks.
//
// Also tested: the tables themselves, the examples on 8-4 to 8-8, and that Cpu::cycles() never goes back.
//
// Choices of yac68k (README), where the tables have no row:
// - The traps of CHK, CHK2 and a division by zero take the time of the instruction and of the trap of TRAPcc.
// - A BKPT that nothing answers takes its row and that of the illegal instruction.
// - Effective addresses with an immediate that have no row, or only one whose label is misprinted, take the row without
//   the immediate and that of the immediate with Dn.
// - The format error of RTE with a format that the MC68020 does not have: 3 clocks for each bus cycle, and nothing for
//   a BKPT that gave the RTE. The same for one behind a throwaway frame, whose cycles count in the same way.
// - A coprocessor instruction: the tables of the MC68881/MC68882 User's Manual (coprocessor_clocks_test.cpp); an RTE of
//   frame $9 and the read of the response register after it share a row.
// - The row RTE (Throwaway) has a worst case of 23 clocks more, but no prefetches: they are part of what the prefetches
//   of the second frame's row share, so that the worst case of both is the manual's.
//
// Where the manual has two rows for the same thing, (d16,An,Xn) and (d16,B) with B = An + Xn, both are accepted.
//
// Not tested:
// - The worst case where the table has less than for the cache case (MOVE #,<ea> and some of MOVE to ([B],I))
// - CMPI and BTST #,<ea> with the PC: the rows of 8.2.2 contradict each other
// - RTE of the frames $A and $B, which the core does not have yet (#40)
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "timing_tables.h"
#include "yac68k/m68k.h"

using namespace m68020;

namespace {

int failures = 0, runs = 0;

bool expect(bool ok, const char* name, const char* what, long got = 0, long want = 0) {
    if (!ok && ++failures <= 60) printf("  %s: %s: got %ld, want %ld\n", name, what, got, want);
    return ok;
}

// ---- Memory. The code and the data are in different lines of the cache (64 long words) ----

const uint32_t VECTORS = 0x0000, CODE = 0x1040, TARGET = 0x1080, HANDLER = 0x10c0, STACK = 0x6000, DATA = 0x7000;
// All of the data. It is also an address in it, for the memory indirect modes, the word 1 and the long word 0x18000
const uint32_t FILL = 0x00018000;
const uint16_t NOP = 0x4e71;

class Bus : public m68k::Bus {
public:
    static uint8_t mem[0x20000];
    m68k::Cpu* cpu = nullptr;
    int program = 0, data = 0; // bus cycles
    uint64_t last = 0;         // the clock at the last call
    bool backwards = false;
    // During an instruction: cycles() is the time at its start plus the wait states so far (README). Whether those of
    // the present cycle are in it is left open. Not in the dialog with a coprocessor, whose clocks pass meanwhile
    bool timed = false, wrong = false;
    uint64_t start = 0;
    int waits = 0, done = 0; // wait states of one bus cycle, and the cycles before this one
    bool failed = false;     // one of them failed: whether it has its wait states is left open too

    uint32_t failAt = 1;    // a data call at this address ends with a bus error (1: none)
    uint32_t failFetch = 1; // the same for a read of the program
    int answer = -1;        // the word that answers a breakpoint cycle (-1: a bus error)
    int moduleStatus = 0;   // the answer to the access level cycles of CALLM and RTM
    int spaceCalls = 0;     // calls of CPU space
    bool cpuSpaceRead(uint32_t a, int, uint32_t& v) override {
        clock();
        spaceCalls++;
        if (a >= 0x10000 && a < 0x20000) { // access level control (UM figure 9-13, 9-18)
            v = (uint32_t)moduleStatus;
            return true;
        }
        if (a >= 0x20000) return coprocessorRead(a & 0x1f, v);
        v = (uint32_t)answer;
        return answer >= 0;
    }
    bool cpuSpaceWrite(uint32_t a, int, uint32_t v) override {
        clock();
        spaceCalls++;
        if (a >= 0x20000 && (a & 0x1f) == 0x06) format = v;
        return a < 0x20000 || script; // CPU space type 2 (UM 7.2)
    }

    // A coprocessor, if script is not null: it answers with these words when the response register is read, then with
    // "null, done". The save and restore registers give the format word $xx04: a state frame of one long word
    const uint16_t* script = nullptr;
    int scriptLength = 0, scriptAt = 0;
    uint32_t format = 0;
    bool coprocessorRead(uint32_t reg, uint32_t& v) {
        switch (reg) {
        case 0x00: v = scriptAt < scriptLength ? script[scriptAt++] : 0x0802u; break; // response
        case 0x04: v = 0x1804; break;                                                 // save
        case 0x06: v = format; break;                                                 // restore
        default: v = 0;
        }
        return script != nullptr;
    }

    int acknowledged = 0; // interrupt acknowledge cycles
    int interruptAck(int) override {
        clock();
        acknowledged++;
        return -1;
    }
    int spaceCycles() const { return spaceCalls + acknowledged; }

    bool pcOperands = false; // the instruction reads operands in program space
    // Instruction fetches are whole long words (UM 8-2). Operands in program space are not among the code
    bool isData(uint32_t a, int size, int fc) const {
        return (fc & 3) != 2 || size != 4 || (pcOperands && a >= STACK - 0x800);
    }
    void put16(uint32_t a, uint32_t v) {
        mem[a] = (uint8_t)(v >> 8);
        mem[a + 1] = (uint8_t)v;
    }
    void put32(uint32_t a, uint32_t v) {
        put16(a, v >> 16);
        put16(a + 2, v & 0xffff);
    }
    void clock() {
        const uint64_t now = cpu->cycles();
        if (now < last) backwards = true;
        last = now;
        const uint64_t before = start + (uint64_t)(waits * done);
        const uint64_t w = (uint64_t)waits;
        if (timed && !script && now != before && now != before + w && !(failed && now + w == before)) wrong = true;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        clock();
        done++;
        (isData(a, size, fc) ? data : program)++;
        if (a == (isData(a, size, fc) ? failAt : failFetch)) {
            failed = true;
            cpu->busError(a, false, fc);
        }
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | mem[(a + (uint32_t)i) % sizeof mem];
        return v;
    }
    void out(uint32_t a, int size, uint32_t v) {
        clock();
        done++;
        data++;
        if (a == failAt) {
            failed = true;
            cpu->busError(a, true, 5);
        }
        for (int i = 0; i < size; i++) mem[(a + (uint32_t)i) % sizeof mem] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int) override { out(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { out(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { out(a, 4, v); }
    int stackPort = 32; // the port width of the stack, for more bus cycles than the tables have
    int portWidth(uint32_t a, int) override { return a >= STACK - 0x400 && a < DATA - 0x100 ? stackPort : 32; }
};
uint8_t Bus::mem[0x20000];

Bus bus;
m68k::Cpu cpu(&bus);
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(0)];

// ---- Instructions ----

struct Code {
    uint16_t w[16];
    int n = 0;
    Code& add(uint32_t v) {
        w[n++] = (uint16_t)v;
        return *this;
    }
    Code& addLong(uint32_t v) { return add(v >> 16).add(v & 0xffff); }
};

// The index is D7 = 8, or D6 with the PC, which the test sets. variant 0: the base is An, the index is suppressed or
// comes after the pointer. 1: the base is An + Xn ("Form does not affect timing"). 2: the PC for An. 3: PC + Xn
uint32_t d6 = 0;
bool jump = false;       // the instruction goes to its effective address
bool pcRelative = false; // at another address, the operand would not be aligned
bool possible(int form, int variant) {
    if (!variant) return true;
    if (variant == 1 || variant == 3) return form >= B;
    return form == D16 || form == D8;
}
int addEa(Code& c, int form, int reg, int variant, uint32_t at) { // returns the mode and the register
    if (variant == 2) {
        const uint32_t pc = at + 2 * (uint32_t)c.n;
        if (form == D16) {
            c.add(DATA + 0x10 - pc);
            return 072;
        }
        d6 = DATA + 0x10 - pc;
        c.add(0x6800);
        return 073;
    }
    uint32_t index = variant ? 0x7000 : 0x0040;
    int field = 060 | reg;
    if (variant == 3) { // the displacement is 16 in all of them
        d6 = DATA + 0x10 - (at + 2 * (uint32_t)c.n) - (form == B || (form >= MI0 && form < MI3) ? 0 : 0x10);
        index = 0x6000;
        field = 073;
    }
    switch (form) {
    case DN: return reg;
    case AN: return 010 | reg;
    case IND: return 020 | reg;
    case POST: return 030 | reg;
    case PRE: return 040 | reg;
    case D16: c.add(0x10); return 050 | reg;
    case ABSW: c.add(DATA + 0x10); return 070;
    case ABSL: c.addLong(DATA + 0x20); return 071;
    case IMMW: c.add(1); return 074;
    case IMML: c.addLong(0x00010001); return 074;
    case D8: c.add(0x7804); return 060 | reg;
    case D16X: c.add(0x7920).add(0x10); return 060 | reg;
    case B:
    case D16B:
    case D32B: {
        const int size = form - B;
        c.add((variant ? 0x0900u | index : 0x0100u | index) | (uint32_t)(size + 1) << 4);
        if (size == 1) c.add(0x10);
        if (size == 2) c.addLong(0x10);
        return field;
    }
    }
    const int bd = (form - MI0) / 3, od = (form - MI0) % 3;
    c.add((variant ? 0x0900u | index : 0x7904u) | (uint32_t)(bd + 1) << 4 | (uint32_t)(od + 1));
    if (bd == 1) c.add(0x10);
    if (bd == 2) c.addLong(0x10);
    if (od == 1) c.add(0x10);
    if (od == 2) c.addLong(0x10);
    return field;
}

struct State {
    m68k::Registers r;
    uint32_t stack[20]; // on the stack
    int stackCount;
    uint32_t data; // all of the memory from DATA - 4 to DATA + 0x400
};

State usual() {
    State s;
    memset(&s, 0, sizeof s);
    for (int i = 0; i < 8; i++) s.r.d[i] = 1;
    s.r.d[7] = 8;
    for (int i = 0; i < 7; i++) s.r.a[i] = DATA + 0x40 * (uint32_t)i;
    s.r.ssp = STACK;
    s.r.usp = STACK - 0x400;
    s.r.sr = 0x2700;
    s.data = FILL;
    return s;
}

// ---- Measuring ----

struct Result {
    int clocks, program, data;
};

enum Before { NOTHING, WRITE }; // the instruction before

// Runs `code` at CODE + 4 + 2 x shift, with a NOP or ST (A6) before it, which leave the flags alone. With the cache, a
// first run fills it
Result measure(const char* name, const Code& code, const State& s, bool cache, int shift, Before before, int waits,
               int level = 0) { // level: of an interrupt that is requested before the instruction
    m68k::BusClass cls;
    cls.waits.read8 = cls.waits.read16 = cls.waits.read32 = (uint8_t)waits;
    cls.waits.write8 = cls.waits.write16 = cls.waits.write32 = (uint8_t)waits;
    expect(cpu.setBusClass(0, cls), name, "setBusClass()");
    bus.pcOperands = pcRelative && !jump;
    Result result = {0, 0, 0};
    m68k::ControlRegisters control;
    cpu.getControlRegisters(control);
    control.vbr = VECTORS;
    control.cacr = cache ? 9 : 8; // clear, and enable
    control.sfc = control.dfc = 5;
    expect(cpu.setControlRegisters(control), name, "setControlRegisters()");
    for (int pass = cache ? 0 : 1; pass < 2; pass++) {
        for (uint32_t a = 0; a < sizeof bus.mem; a += 4) bus.put32(a, FILL);
        for (uint32_t a = DATA - 4; a < DATA + 0x400; a += 4) bus.put32(a, s.data);
        for (uint32_t a = CODE; a < HANDLER + 0x40; a += 2) bus.put16(a, NOP);
        for (uint32_t v = 0; v < 256; v++) bus.put32(VECTORS + 4 * v, HANDLER);
        uint32_t at = CODE + 2 + 2 * (uint32_t)shift;
        if (before == WRITE) bus.put16(at, 0x50d6);
        at += 2;
        for (int i = 0; i < code.n; i++) bus.put16(at + 2 * (uint32_t)i, code.w[i]);
        m68k::Registers r = s.r;
        for (int i = 0; i < s.stackCount; i++) bus.put32(r.ssp + 4 * (uint32_t)i, s.stack[i]);
        r.d[6] = d6 ? d6 : r.d[6];
        r.pc = CODE;
        r.prefetch[0] = (uint16_t)(bus.mem[CODE] << 8 | bus.mem[CODE + 1]);
        r.prefetch[1] = (uint16_t)(bus.mem[CODE + 2] << 8 | bus.mem[CODE + 3]);
        cpu.setIPL(0);
        cpu.setRegisters(r);
        for (int i = 0; i < 2 + shift; i++) cpu.step();
        cpu.setIPL(level);
        bus.program = bus.data = bus.spaceCalls = bus.acknowledged = bus.scriptAt = 0;
        const uint64_t start = cpu.cycles();
        bus.start = start;
        bus.waits = waits;
        bus.done = 0;
        bus.failed = false;
        bus.timed = true;
        const int clocks = cpu.step();
        bus.timed = false;
        bus.clock();
        cpu.setIPL(0);
        expect((uint64_t)clocks == cpu.cycles() - start, name, "step() against cycles()", clocks,
               (long)(cpu.cycles() - start));
        result = Result{clocks, bus.program, bus.data};
        if (!pass)
            for (int i = 0; i < 4; i++) cpu.step();
    }
    return result;
}

Time sum(const Time& a, const Time& b) {
    return Time{a.clocks + b.clocks, a.reads + b.reads, a.prefetches + b.prefetches, a.writes + b.writes};
}
int larger(int a, int b) { return a > b ? a : b; }

enum {
    COUNTS_OPEN = 1, // the number of data cycles is not that of the table
};

// Compares one instruction in all situations with a row, or with the better one of two
void compare(const char* name, const Code& code, const State& s, const Line* lines, int count, int flags = 0) {
    char what[96];
    bool ok = false;
    for (int k = 0; k < count && !ok; k++) {
        const Line& l = lines[k];
        const bool report = k == count - 1;
        int bad = 0;
        const auto test = [&](bool good, const char* text, long got, long want) {
            if (good) return;
            bad++;
            if (report) expect(false, name, text, got, want);
        };
        const int cycles = l.cache.reads + l.cache.writes;
        // In the cache
        const Result r = measure(name, code, s, true, 0, NOTHING, 0);
        runs++;
        test(r.program == 0, "program cycles from the cache", r.program, 0);
        if (!(flags & COUNTS_OPEN)) test(r.data == cycles, "data cycles", r.data, cycles);
        const int extra = 3 * larger(0, r.data - cycles), cached = l.cache.clocks + extra;
        test(r.clocks == cached, "clocks, cache case", r.clocks, cached);
        // After a write
        const Result w = measure(name, code, s, true, 0, WRITE, 0);
        const int least = larger(l.best.clocks, cached - 1);
        test(w.clocks == least, "clocks after a write", w.clocks, least);
        // After a write with wait states, which are part of what it leaves: nothing may be left of a short one
        const Result late = measure(name, code, s, true, 0, WRITE, 5);
        const int left = larger(l.best.clocks, cached - 6) + 5 * late.data;
        test(late.clocks == left, "clocks after a write with 5 waits", late.clocks, left);
        // With wait states
        const Result slow = measure(name, code, s, true, 0, NOTHING, 5);
        test(slow.clocks == cached + 5 * r.data, "clocks with 5 waits", slow.clocks, cached + 5 * r.data);
        // Without the cache, at an even and at an odd word
        for (int shift = 0; shift < (pcRelative ? 1 : 2); shift++) {
            const Result u = measure(name, code, s, false, shift, NOTHING, 0);
            snprintf(what, sizeof what, "clocks without the cache, %d fetches, word %d", u.program, shift);
            const int more = l.worst.clocks - l.cache.clocks, p = l.worst.prefetches;
            if (more < 0 || !p) continue;
            const int product = more * u.program, floor = product / p, ceiling = (product + p - 1) / p;
            test(u.clocks >= cached + floor && u.clocks <= cached + ceiling, what, u.clocks, cached + floor);
        }
        ok = !bad;
    }
}

const Line* find(const char* name) {
    for (const Line& l : LINES)
        if (!strcmp(l.name, name)) return &l;
    expect(false, name, "no such row");
    return &LINES[0];
}

const unsigned MEMORY_ALTERABLE = 1u << IND | 1u << POST | 1u << PRE | 1u << D16 | 1u << ABSW | 1u << ABSL |
                                  ((1u << FORMS) - (1u << D8));
const unsigned CONTROL = MEMORY_ALTERABLE & ~(1u << POST | 1u << PRE);
const unsigned MEMORY = MEMORY_ALTERABLE;
const unsigned DATA_W = MEMORY | 1u << DN | 1u << IMMW, DATA_L = MEMORY | 1u << DN | 1u << IMML;

const Line* eaTable(EaTable t, bool longImmediate) {
    switch (t) {
    case FETCH_EA: return FETCH;
    case FETCH_IMM_EA: return longImmediate ? FETCH_IMM_L : FETCH_IMM_W;
    case CALC_EA: return CALC;
    case CALC_IMM_EA: return CALC_IMM_W;
    case JUMP_EA: return JUMP;
    default: return nullptr;
    }
}

enum { PC_RELATIVE = 4, LONG_IMMEDIATE = 8 };

// One row for all modes in `forms`. The words of `between` come before those of the mode
void testRow(const char* row, uint32_t op, unsigned forms, int flags = 0, const Code& between = Code(), int items = 0,
             State s = usual()) {
    const Line line = *find(row);
    const Line* const table = eaTable(line.ea, flags & LONG_IMMEDIATE);
    for (int form = 0; form < FORMS; form++) {
        if (!(forms >> form & 1)) continue;
        for (int variant = 0; variant < 4; variant++) {
            if (!possible(form, variant) || (variant >= 2 && !(flags & PC_RELATIVE))) continue;
            if (variant == 3 && line.ea == JUMP_EA) continue;
            Code c;
            c.add(0);
            for (int i = 0; i < between.n; i++) c.add(between.w[i]);
            d6 = 0;
            c.w[0] = (uint16_t)(op | (uint32_t)addEa(c, form, 0, variant, CODE + 4));
            pcRelative = variant >= 2;
            jump = line.ea == JUMP_EA;
            Line both[2];
            int count = 0;
            const int candidates[] = {form, form == D16B && (variant & 1) ? (int)D16X : form == D16X ? (int)D16B : -1};
            for (int f : candidates) {
                if (f < 0 || !table || (!table[f].name && f != form)) continue;
                if (!table[f].name) continue;
                Line l = line;
                l.best = sum(line.best, table[f].best);
                l.cache = sum(line.cache, table[f].cache);
                l.worst = sum(line.worst, table[f].worst);
                Time* const times[] = {&l.best, &l.cache, &l.worst};
                for (Time* t : times) {
                    t->clocks += line.perItem * items;
                    t->reads += items; // or writes: the test adds them
                }
                both[count++] = l;
            }
            if (!count) { // only this one has no row
                expect(line.ea == FETCH_IMM_EA && form == MI5, row, "no row for the address", form);
                continue;
            }
            char name[160];
            const char* const address = table[form].name ? table[form].name : "-";
            snprintf(name, sizeof name, "%s, %s, variant %d, %04x", row, address, variant, c.w[0]);
            compare(name, c, s, both, count, flags);
            d6 = 0;
            pcRelative = jump = false;
        }
    }
}

// A row without an effective address
void testPlain(const char* row, const Code& c, int flags = 0, const State& s = usual()) {
    const Line* const l = find(row);
    expect(l->ea == NONE, row, "a row without an address");
    char name[96];
    snprintf(name, sizeof name, "%s, %04x", row, c.w[0]);
    compare(name, c, s, l, 1, flags);
}
void testPlain(const char* row, uint32_t op, int flags = 0) { testPlain(row, Code().add(op), flags); }

// ---- The tables themselves ----

bool consistent(const Time& b, const Time& c, const Time& w) {
    return b.clocks <= c.clocks && c.clocks <= w.clocks && b.reads == c.reads && c.reads == w.reads &&
           b.writes == c.writes && c.writes == w.writes && !b.prefetches && !c.prefetches;
}

void testTables() {
    const Line* const tables[] = {FETCH, FETCH_IMM_W, FETCH_IMM_L, CALC, CALC_IMM_W, JUMP};
    for (const Line* t : tables)
        for (int f = 0; f < FORMS; f++)
            expect(!t[f].name || consistent(t[f].best, t[f].cache, t[f].worst), t[f].name ? t[f].name : "-", "table");
    for (const Line& l : LINES) expect(consistent(l.best, l.cache, l.worst), l.name, "table");
    // MOVE: each cell is a value of the row and one of the column, but for these misprints
    struct Misprint {
        const char* table;
        int row, column;
    };
    static const Misprint misprints[] = {
        {"best", 9, 9},    {"best", 13, 10},  {"best", 14, 10},  {"best", 15, 10}, {"best", 16, 10}, {"best", 17, 10},
        {"best", 18, 10},  {"best", 19, 10},  {"best", 20, 10},  {"best", 21, 10}, {"best", 22, 10}, {"best", 19, 21},
        {"cache", 6, 9},   {"worst", 3, 19},  {"worst", 4, 19},  {"worst", 5, 19}, {"worst", 6, 19}, {"worst", 12, 4},
    };
    const struct {
        const char* name;
        const Time (*t)[MOVE_DESTINATIONS];
    } moves[] = {{"best", MOVE_BEST}, {"cache", MOVE_CACHE}, {"worst", MOVE_WORST}};
    int found = 0;
    for (const auto& m : moves) {
        for (int row = 3; row < MOVE_SOURCES; row++) {
            for (int column = 0; column < MOVE_DESTINATIONS; column++) {
                // Compared with the row (B) and the column (An)+, which this can't check themselves
                const int row0 = 11, column0 = 3;
                const Time &a = m.t[row][column], &b = m.t[row][column0];
                const Time &c = m.t[row0][column], &d = m.t[row0][column0];
                const bool good = a.clocks - b.clocks == c.clocks - d.clocks &&
                                  a.reads - b.reads == c.reads - d.reads &&
                                  a.writes - b.writes == c.writes - d.writes &&
                                  a.prefetches - b.prefetches == c.prefetches - d.prefetches;
                bool known = false;
                for (const Misprint& p : misprints)
                    known = known || (!strcmp(p.table, m.name) && p.row == row && p.column == column);
                if (known && !good) found++;
                char name[64];
                snprintf(name, sizeof name, "MOVE, %s, row %d, column %d", m.name, row, column);
                expect(good == !known, name, "not the sum of its row and its column");
            }
        }
    }
    expect(found == (int)(sizeof misprints / sizeof misprints[0]), "MOVE", "number of misprints", found);
}

// ---- The instructions ----

void testMove() {
    static const int sources[] = {DN, IMMW, IMML, IND, POST, PRE, D16, ABSW, ABSL, D8, D16X, B, D16B, D32B,
                                  MI0, MI1, MI2, MI3, MI4, MI5, MI6, MI7, MI8};
    static const int destinations[] = {AN, DN, IND, POST, PRE, D16, ABSW, ABSL, D8, D16X, B, D16B, D32B,
                                       MI0, MI1, MI2, MI3, MI4, MI5, MI6, MI7, MI8};
    static const uint32_t sizes[] = {1, 3, 2};
    for (int size = 0; size < 3; size++) {
        for (int row = 0; row < MOVE_SOURCES; row++) {
            for (int column = 0; column < MOVE_DESTINATIONS; column++) {
                for (int variant = 0; variant < 5; variant++) {
                    const int from = sources[row], to = destinations[column];
                    if ((from == IMMW && size == 2) || (from == IMML && size != 2)) continue;
                    if (size == 0 && to == AN) continue;
                    // 4: Rn is An
                    if (variant == 4 ? from != DN || !size : !possible(from, variant)) continue;
                    Code c;
                    c.add(0);
                    d6 = 0;
                    pcRelative = variant == 2 || variant == 3;
                    const int source = addEa(c, variant == 4 ? (int)AN : from, 0, variant == 4 ? 0 : variant, CODE + 4);
                    const int destination = addEa(c, to, 1, 0, CODE + 4);
                    c.w[0] = (uint16_t)(sizes[size] << 12 | (uint32_t)(destination & 7) << 9 |
                                        (uint32_t)(destination >> 3) << 6 | (uint32_t)source);
                    char name[96];
                    snprintf(name, sizeof name, "MOVE %04x, row %d, column %d, variant %d", c.w[0], row, column,
                             variant);
                    // (d16,An,Xn) and (d16,B) with B = An + Xn: two rows or columns fit
                    const int rows[] = {row, from == D16X ? row + 2 : from == D16B && (variant & 1) ? row - 2 : row};
                    const int columns[] = {column, to == D16X ? column + 2 : column};
                    Line l[4];
                    int count = 0;
                    for (int i = 0; i < 4; i++) {
                        const int y = rows[i & 1], x = columns[i >> 1];
                        if ((i & 1 && y == row) || (i >> 1 && x == column)) continue;
                        l[count] = Line{name, NONE, 0, MOVE_BEST[y][x], MOVE_CACHE[y][x], MOVE_WORST[y][x]};
                        if (y == 6 && x == 9) l[count].cache.reads = 1; // 12(2/0/1): a misprint
                        count++;
                    }
                    compare(name, c, usual(), l, count);
                    d6 = 0;
                    pcRelative = false;
                }
            }
        }
    }
}

void testSpecialMove() {
    testPlain("EXG Ry,Rx", 0xc141);
    testPlain("EXG Ry,Rx", 0xc149);
    testPlain("EXG Ry,Rx", 0xc189);
    testPlain("MOVEC Cr,Rn", Code().add(0x4e7a).add(0x1801));
    testPlain("MOVEC Rn,Cr", Code().add(0x4e7b).add(0x1000)); // SFC
    testPlain("MOVE PSW,Rn", 0x40c0);
    testPlain("MOVE PSW,Rn", 0x42c0);
    testRow("MOVE PSW,Mem", 0x40c0, MEMORY);
    testRow("MOVE PSW,Mem", 0x42c0, MEMORY);
    testRow("MOVE EA,CCR", 0x44c0, DATA_W, PC_RELATIVE);
    State s = usual();
    for (int i = 0; i < 8; i++) s.r.d[i] = i == 7 ? 8 : 0x2700;
    s.data = 0x27002700; // no memory indirect modes, as it is no address
    testRow("MOVE EA,SR", 0x46c0, 1u << DN | (MEMORY & ((1u << MI0) - 1)), 0, Code(), 0, s);
    static const int counts[] = {1, 2, 3, 4, 5, 14};
    for (int n : counts) {
        const uint32_t list = (1u << n) - 1;
        testRow("MOVEM EA,RL", 0x4cc0, CONTROL | 1u << POST, PC_RELATIVE, Code().add(list << 1), n);
        testRow("MOVEM RL,EA", 0x48c0, CONTROL, 0, Code().add(list << 1), n);
        testRow("MOVEM EA,RL", 0x4c80, 1u << IND, COUNTS_OPEN, Code().add(1u << n), 1); // MOVEM.W
    }
    testPlain("MOVEP.W Dn,(d16,An)", Code().add(0x0188).add(0));
    testPlain("MOVEP.L Dn,(d16,An)", Code().add(0x01c8).add(0));
    testPlain("MOVEP.W (d16,An),Dn", Code().add(0x0108).add(0));
    testPlain("MOVEP.L (d16,An),Dn", Code().add(0x0148).add(0));
    testRow("MOVES EA,Rn", 0x0e80, MEMORY & ~(1u << PRE), 0, Code().add(0x1000));
    testRow("MOVES Rn,EA", 0x0e80, MEMORY & ~(1u << PRE), 0, Code().add(0x1800));
    testPlain("MOVE USP", 0x4e61);
    testPlain("MOVE USP", 0x4e69);
    testPlain("SWAP Rx,Ry", 0x4841);
}

void testArithmetic() {
    static const struct {
        const char *toDn, *toMemory, *toAn;
        uint32_t op;
    } two[] = {{"ADD EA,Dn", "ADD Dn,EA", "ADDA EA,An", 0xd000},
               {"SUB EA,Dn", "SUB Dn,EA", "SUBA EA,An", 0x9000},
               {"AND EA,Dn", "AND Dn,EA", nullptr, 0xc000},
               {"OR EA,Dn", "OR Dn,EA", nullptr, 0x8000},
               {"CMP EA,Dn", nullptr, "CMPA EA,An", 0xb000}};
    for (const auto& t : two) {
        testRow(t.toDn, t.op | 0x200, DATA_W, PC_RELATIVE);
        testRow(t.toDn, t.op | 0x240, DATA_W, PC_RELATIVE);
        testRow(t.toDn, t.op | 0x280, DATA_L, PC_RELATIVE);
        if (t.toMemory)
            for (uint32_t size = 0; size < 3; size++) testRow(t.toMemory, t.op | 0x300 | size << 6, MEMORY);
        if (!t.toAn) continue;
        testRow(t.toDn, t.op | 0x280, 1u << AN);
        testRow(t.toAn, t.op | 0x2c0, DATA_W | 1u << AN, PC_RELATIVE);
        testRow(t.toAn, t.op | 0x3c0, DATA_L | 1u << AN, PC_RELATIVE);
    }
    testRow("EOR Dn,Dn", 0xb380, 1u << DN);
    for (uint32_t size = 0; size < 3; size++) testRow("EOR Dn,Mem", 0xb300 | size << 6, MEMORY);
    for (uint32_t size = 0; size < 3; size++)
        testRow("CMP2 EA,Rn", 0x00c0 | size << 9, CONTROL, PC_RELATIVE | COUNTS_OPEN, Code().add(0x1000));
    testRow("MUL.W EA,Dn", 0xc2c0, DATA_W, PC_RELATIVE);
    testRow("MUL.W EA,Dn", 0xc3c0, DATA_W, PC_RELATIVE);
    testRow("DIVU.W EA,Dn", 0x82c0, DATA_W, PC_RELATIVE);
    testRow("DIVS.W EA,Dn", 0x83c0, DATA_W, PC_RELATIVE);
    static const uint32_t extensions[] = {0x1001, 0x1402}; // 32 and 64 bits
    for (uint32_t e : extensions) {
        testRow("MUL.L EA,Dn", 0x4c00, DATA_L, PC_RELATIVE, Code().add(e));
        testRow("MUL.L EA,Dn", 0x4c00, DATA_L, PC_RELATIVE, Code().add(e | 0x0800));
        testRow("DIVU.L EA,Dn", 0x4c40, DATA_L, PC_RELATIVE, Code().add(e));
        testRow("DIVS.L EA,Dn", 0x4c40, DATA_L, PC_RELATIVE, Code().add(e | 0x0800));
    }
}

void testImmediate() {
    testPlain("MOVEQ #,Dn", 0x7201);
    testPlain("ADDQ #,Rn", 0x5281);
    testPlain("ADDQ #,Rn", 0x5289);
    testPlain("SUBQ #,Rn", 0x5381);
    testPlain("SUBQ #,Rn", 0x5389);
    for (uint32_t size = 0; size < 3; size++) {
        testRow("ADDQ #,Mem", 0x5200 | size << 6, MEMORY);
        testRow("SUBQ #,Mem", 0x5300 | size << 6, MEMORY);
        static const struct {
            const char *dn, *memory;
            uint32_t op;
        } rows[] = {{"ORI #,Dn", "ORI #,Mem", 0x0000},   {"ANDI #,Dn", "ANDI #,Mem", 0x0200},
                    {"SUBI #,Dn", "SUBI #,Mem", 0x0400}, {"ADDI #,Dn", "ADDI #,Mem", 0x0600},
                    {"EORI #,Dn", "EORI #,Mem", 0x0a00}, {"CMPI #,EA", "CMPI #,EA", 0x0c00}};
        const int flags = size == 2 ? LONG_IMMEDIATE : 0;
        const Code immediate = size == 2 ? Code().addLong(1) : Code().add(1);
        for (const auto& r : rows) {
            testRow(r.dn, r.op | size << 6, 1u << DN, flags, immediate);
            testRow(r.memory, r.op | size << 6, MEMORY, flags, immediate);
        }
    }
}

void testDecimalAndSingle() {
    static const struct {
        const char *dn, *memory;
        uint32_t op;
    } pairs[] = {{"ABCD Dn,Dn", "ABCD -(An),-(An)", 0xc100}, {"SBCD Dn,Dn", "SBCD -(An),-(An)", 0x8100},
                 {"ADDX Dn,Dn", "ADDX -(An),-(An)", 0xd180}, {"SUBX Dn,Dn", "SUBX -(An),-(An)", 0x9180}};
    for (const auto& p : pairs) {
        testPlain(p.dn, p.op | 0x0201);
        testPlain(p.memory, p.op | 0x0208);
    }
    testPlain("CMPM (An)+,(An)+", 0xb388);
    testPlain("PACK Dn,Dn,#", Code().add(0x8340).add(0));
    testPlain("PACK -(An),-(An),#", Code().add(0x8348).add(0), COUNTS_OPEN);
    testPlain("UNPK Dn,Dn,#", Code().add(0x8380).add(0));
    testPlain("UNPK -(An),-(An),#", Code().add(0x8388).add(0), COUNTS_OPEN);
    static const struct {
        const char *dn, *memory;
        uint32_t op;
    } single[] = {{"CLR Dn", "CLR Mem", 0x4200}, {"NEG Dn", "NEG Mem", 0x4400}, {"NEGX Dn", "NEGX Mem", 0x4000},
                  {"NOT Dn", "NOT Mem", 0x4600}};
    for (const auto& i : single) {
        for (uint32_t size = 0; size < 3; size++) {
            testPlain(i.dn, i.op | size << 6 | 1);
            testRow(i.memory, i.op | size << 6, MEMORY);
        }
    }
    testPlain("EXT Dn", 0x4881);
    testPlain("EXT Dn", 0x48c1);
    testPlain("EXT Dn", 0x49c1);
    testPlain("NBCD Dn", 0x4801);
    testPlain("Scc Dn", 0x50c1);
    testPlain("Scc Dn", 0x51c1);
    testRow("Scc Mem", 0x50c0, MEMORY);
    testRow("Scc Mem", 0x51c0, MEMORY);
    testPlain("TAS Dn", 0x4ac1);
    testRow("TAS Mem", 0x4ac0, MEMORY);
    for (uint32_t size = 0; size < 3; size++)
        testRow("TST EA", 0x4a00 | size << 6, (size == 2 ? DATA_L : DATA_W) | (size ? 1u << AN : 0), PC_RELATIVE);
}

void testShifts() {
    static const char* const dn[] = {"ASR Dn", "ASL Dn", nullptr, nullptr, "ROXR Dn", "ROXL Dn", "ROR Dn", "ROL Dn"};
    static const char* const memory[] = {"ASR Mem by 1", "ASL Mem by 1", "LSR Mem by 1",  "LSL Mem by 1",
                                         "ROXd Mem by 1", "ROXd Mem by 1", "ROR Mem by 1", "ROL Mem by 1"};
    for (uint32_t kind = 0; kind < 4; kind++) {
        for (uint32_t left = 0; left < 2; left++) {
            const uint32_t k = 2 * kind + left;
            testRow(memory[k], 0xe0c0 | kind << 9 | left << 8, MEMORY);
            for (uint32_t size = 0; size < 3; size++) {
                for (uint32_t dynamic = 0; dynamic < 2; dynamic++) {
                    const char* row = dn[k];
                    if (kind == 1 && left) row = dynamic ? "LSL Dn (Dynamic)" : "LSL Dn (Static)";
                    if (kind == 1 && !left) row = dynamic ? "LSR Dn (Dynamic)" : "LSR Dn (Static)";
                    // The number of bits does not matter (8-34): by 1 and 8 (D7)
                    static const uint32_t counts[] = {1, 0};
                    for (uint32_t n : counts)
                        testPlain(row, 0xe001 | (dynamic && !n ? 7u : n) << 9 | left << 8 | size << 6 | dynamic << 5 |
                                           kind << 3);
                }
            }
        }
    }
}

void testBits() {
    static const char* const names[] = {"BTST", "BCHG", "BCLR", "BSET"};
    for (uint32_t k = 0; k < 4; k++) {
        char row[4][24];
        static const char* const ends[] = {" #,Dn", " Dn,Dn", " #,Mem", " Dn,Mem"};
        for (int i = 0; i < 4; i++) snprintf(row[i], sizeof row[i], "%s%s", names[k], ends[i]);
        const uint32_t type = k << 6;
        testPlain(row[0], Code().add(0x0801 | type).add(1));
        testPlain(row[1], 0x0301 | type);
        testRow(row[2], 0x0800 | type, MEMORY, 0, Code().add(1));
        testRow(row[3], 0x0300 | type, MEMORY, k ? 0 : PC_RELATIVE);
    }
}

void testBitFields() {
    static const char* const names[] = {"BFTST", "BFEXTU", "BFCHG", "BFEXTS", "BFCLR", "BFFFO", "BFSET", "BFINS"};
    for (uint32_t k = 0; k < 8; k++) {
        char row[3][32];
        static const char* const ends[] = {" Dn", " Mem (< 5 Bytes)", " Mem (5 Bytes)"};
        for (int i = 0; i < 3; i++) snprintf(row[i], sizeof row[i], "%s%s", names[k], ends[i]);
        const uint32_t op = 0xe8c0 | k << 8;
        testPlain(row[0], Code().add(op | 1).add(0x1085)); // {2:5}
        static const uint32_t fields[] = {0x1085, 0x1000, 0x1108}; // {2:5}, {0:32}, {4:8}
        for (uint32_t f : fields) testRow(row[1], op, CONTROL, 0, Code().add(f));
        testRow(row[2], op, CONTROL, 0, Code().add(0x1100)); // {4:32}
    }
}

void testBranches() {
    const uint32_t there = TARGET - (CODE + 6);
    static const uint32_t taken[] = {0x6000, 0x6600}, notTaken = 0x6700; // Z is clear
    for (uint32_t op : taken) {
        testPlain("Bcc (Taken)", Code().add(op | there));
        testPlain("Bcc (Taken)", Code().add(op).add(there));
        testPlain("Bcc (Taken)", Code().add(op | 0xff).addLong(there));
    }
    testPlain("Bcc.B (Not Taken)", Code().add(notTaken | there));
    testPlain("Bcc.W (Not Taken)", Code().add(notTaken).add(there));
    testPlain("Bcc.L (Not Taken)", Code().add(notTaken | 0xff).addLong(there));
    testPlain("DBcc (cc = False, Count Not Expired)", Code().add(0x51c9).add(there));
    State s = usual();
    s.r.d[1] = 0;
    testPlain("DBcc (cc = False, Count Expired)", Code().add(0x51c9).add(there), 0, s);
    testPlain("DBcc (cc = True)", Code().add(0x50c9).add(there));
}

State withStack(uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
    State s = usual();
    s.r.ssp -= 0x40;
    s.stack[0] = a;
    s.stack[1] = b;
    s.stack[2] = c;
    s.stack[3] = d;
    s.stackCount = 4;
    return s;
}

void testControl() {
    static const struct {
        const char* row;
        uint32_t op, value;
    } sr[] = {{"ANDI to SR", 0x027c, 0xffff}, {"EORI to SR", 0x0a7c, 0}, {"ORI to SR", 0x007c, 0},
              {"ANDI to CCR", 0x023c, 0xff},  {"EORI to CCR", 0x0a3c, 0}, {"ORI to CCR", 0x003c, 0}};
    for (const auto& i : sr) testPlain(i.row, Code().add(i.op).add(i.value));
    const uint32_t there = TARGET - (CODE + 6);
    testPlain("BSR", Code().add(0x6100 | there));
    testPlain("BSR", Code().add(0x6100).add(there));
    testPlain("BSR", Code().add(0x61ff).addLong(there));
    State s = usual();
    s.r.d[1] = FILL;
    s.r.d[2] = 1;
    testRow("CAS (Successful Compare)", 0x0ec0, MEMORY & ~(1u << PRE), 0, Code().add(0x0081), 0, s);
    testRow("CAS (Unsuccessful Compare)", 0x0ec0, MEMORY & ~(1u << PRE), 0, Code().add(0x0082), 0, s);
    testPlain("CAS2 (Successful Compare)", Code().add(0x0efc).add(0x8081).add(0x90c1), 0, s);
    testPlain("CAS2 (Unsuccessful Compare)", Code().add(0x0efc).add(0x8082).add(0x90c2), 0, s);
    testRow("CHK", 0x4380, DATA_W & ~(1u << PRE), PC_RELATIVE); // -(An): a bound of $8000, a trap
    testRow("CHK", 0x4300, DATA_L, PC_RELATIVE);
    for (uint32_t size = 0; size < 3; size++) {
        s.r.d[1] = size == 2 ? FILL : size;
        testRow("CHK2 EA,Rn", 0x00c0 | size << 9, CONTROL, PC_RELATIVE | COUNTS_OPEN, Code().add(0x1800), 0, s);
    }
    // FILL is also a descriptor and a frame of type $00
    // Not with the PC: the Bus could not tell the descriptor from the first instruction of the module
    testRow("CALLM (Type 0)", 0x06c0, CONTROL, COUNTS_OPEN, Code().add(0));
    testPlain("RTM (Type 0)", 0x06c1, COUNTS_OPEN);
    testRow("JMP", 0x4ec0, CONTROL, PC_RELATIVE);
    testRow("JSR", 0x4e80, CONTROL, PC_RELATIVE);
    testRow("LEA", 0x43c0, CONTROL, PC_RELATIVE);
    testRow("PEA", 0x4840, CONTROL, PC_RELATIVE);
    testPlain("LINK.W", Code().add(0x4e51).add(0xfff0));
    testPlain("LINK.L", Code().add(0x4809).addLong(0xfffffff0));
    testPlain("NOP", NOP);
    testPlain("RTD", Code().add(0x4e74).add(8), 0, withStack(TARGET, 0, 0, 0));
    testPlain("RTS", Code().add(0x4e75), 0, withStack(TARGET, 0, 0, 0));
    // The stack is aligned (8-9), so that the PC of RTR and RTE is not: one cycle more
    testPlain("RTR", Code().add(0x4e77), COUNTS_OPEN, withStack(TARGET >> 16, TARGET << 16, 0, 0));
    testPlain("RTE (Normal)", Code().add(0x4e73), COUNTS_OPEN,
              withStack(0x2700u << 16 | TARGET >> 16, TARGET << 16, 0, 0));
    testPlain("UNLK", 0x4e59);
}

void testExceptions() {
    testPlain("TRAP #n", 0x4e41, COUNTS_OPEN);
    testPlain("Illegal Instruction", 0x4afc, COUNTS_OPEN);
    testPlain("A-Line Trap", 0xa000, COUNTS_OPEN);
    State user = usual();
    user.r.sr = 0;
    testPlain("Privilege Violation", Code().add(0x4e70), COUNTS_OPEN, user);
    testPlain("TRAPcc (Trap)", 0x50fc, COUNTS_OPEN);
    testPlain("TRAPcc (No Trap)", 0x51fc);
    testPlain("TRAPcc.W (Trap)", Code().add(0x50fa).add(0), COUNTS_OPEN);
    testPlain("TRAPcc.W (No Trap)", Code().add(0x51fa).add(0));
    testPlain("TRAPcc.L (Trap)", Code().add(0x50fb).addLong(0), COUNTS_OPEN);
    testPlain("TRAPcc.L (No Trap)", Code().add(0x51fb).addLong(0));
    State overflow = usual();
    overflow.r.sr |= 2;
    testPlain("TRAPV (Trap)", Code().add(0x4e76), COUNTS_OPEN, overflow);
    testPlain("TRAPV (No Trap)", 0x4e76);
    testPlain("RESET Instruction", 0x4e70);
    testPlain("STOP", Code().add(0x4e72).add(0x2700));
}

// ---- Interrupts, trace, faults, and exceptions that an instruction takes after it started ----

// The rows that a unit adds up
struct Rows {
    Time cache, worst;
    Rows(const Line* l) : cache(l->cache), worst(l->worst) {}
    Rows(const Line& l) : cache(l.cache), worst(l.worst) {}
    Rows(const Time& c, const Time& w) : cache(c), worst(w) {}
};
Rows operator+(const Rows& a, const Rows& b) { return Rows(sum(a.cache, b.cache), sum(a.worst, b.worst)); }

// From the cache: the sum of the cells, and 3 clocks for each data cycle beyond them. The number of cycles is not
// compared. With wait states, those of every bus cycle more. Without the cache, the share of each long word
void testUnit(const char* name, const Code& code, const State& s, const Rows& rows, int level = 0) {
    const Time& t = rows.cache;
    const Result r = measure(name, code, s, true, 0, NOTHING, 0, level);
    const int data = r.data + bus.spaceCycles();
    const int want = t.clocks + 3 * larger(0, data - t.reads - t.writes);
    expect(r.program == 0, name, "program cycles from the cache", r.program);
    expect(r.clocks == want, name, "clocks, cache case", r.clocks, want);
    const Result slow = measure(name, code, s, true, 0, NOTHING, 5, level);
    expect(slow.clocks == want + 5 * slow.data, name, "clocks with 5 waits", slow.clocks, want + 5 * slow.data);
    const Result u = measure(name, code, s, false, 0, NOTHING, 0, level);
    const int p = rows.worst.prefetches, product = (rows.worst.clocks - t.clocks) * u.program;
    if (p) {
        const int least = want + product / p, most = want + (product + p - 1) / p;
        expect(u.program > 0, name, "no program cycles without the cache");
        expect(u.clocks >= least && u.clocks <= most, name, "clocks without the cache", u.clocks, least);
    }
    runs++;
}

// An instruction with a trace bit in `sr`, from the cache: after `skip` steps, its `own` clocks and, if it goes to the
// handler, the row of the trace. In the same step as the instruction or in one of its own
void testTraced(const char* name, const Code& code, uint16_t sr, int skip, int own, uint32_t pc) {
    measure(name, code, usual(), true, 0, NOTHING, 0); // sets the memory and fills the cache
    m68k::Registers now;
    int clocks = 0;
    for (int pass = 0; pass < 2; pass++) { // the first one brings the handler into the cache
        m68k::Registers r = usual().r;
        r.pc = CODE + 4;
        r.sr = sr;
        r.prefetch[0] = code.w[0];
        r.prefetch[1] = code.n > 1 ? code.w[1] : NOP;
        cpu.setRegisters(r);
        bus.scriptAt = 0;
        for (int i = 0; i < skip; i++) cpu.step();
        bus.data = bus.program = bus.spaceCalls = 0;
        clocks = cpu.step();
        cpu.getRegisters(now);
        if (pc == HANDLER && now.pc != HANDLER) clocks += cpu.step();
        cpu.getRegisters(now);
    }
    expect(now.pc == pc, name, "PC", (long)now.pc, (long)pc);
    expect(bus.program == 0, name, "program cycles from the cache", bus.program);
    const Time t = find("Trace")->cache;
    const int want = own + (pc == HANDLER ? t.clocks + 3 * larger(0, bus.data - t.reads - t.writes) : 0);
    expect(clocks == want, name, "clocks", clocks, want);
    runs++;
}

void testUnits() {
    const Code nop = Code().add(NOP);
    State s = usual();
    s.r.sr = 0x2000;
    testUnit("interrupt, I stack", nop, s, find("Interrupt (I-Stack)"), 3);
    s.r.sr = 0x3000;
    testUnit("interrupt, M stack", nop, s, find("Interrupt (M-Stack)"), 3);
    s.r.sr = 0x2700;

    const Rows trap = find("TRAPcc (Trap)");
    s.r.d[1] = 5;
    testUnit("CHK.W D2,D1, trap", Code().add(0x4382), s, Rows(find("CHK")) + trap);
    testUnit("CHK.L D2,D1, trap", Code().add(0x4302), s, Rows(find("CHK")) + trap);
    s.r.d[1] = 0xffff; // outside FILL's words 1 and $8000
    testUnit("CHK2.W (A0),D1, trap", Code().add(0x02d0).add(0x1800), s,
             Rows(find("CHK2 EA,Rn")) + FETCH_IMM_W[IND] + trap);
    // Four data cycles: the rows of CHK2 and CMP2 differ only in the number of reads
    {
        State t = usual();
        t.r.a[0] += 2;
        t.r.d[1] = 0x80000001; // both bounds, FILL from its middle
        testUnit("CHK2.L (A0),D1, not aligned", Code().add(0x04d0).add(0x1800), t,
                 Rows(find("CHK2 EA,Rn")) + FETCH_IMM_W[IND]);
        testUnit("CMP2.L (A0),D1, not aligned", Code().add(0x04d0).add(0x1000), t,
                 Rows(find("CMP2 EA,Rn")) + FETCH_IMM_W[IND]);
    }
    s.r.d[2] = 0;
    testUnit("DIVU.W D2,D1, zero", Code().add(0x82c2), s, Rows(find("DIVU.W EA,Dn")) + trap);
    testUnit("DIVS.W D2,D1, zero", Code().add(0x83c2), s, Rows(find("DIVS.W EA,Dn")) + trap);
    testUnit("DIVU.L D2,D1, zero", Code().add(0x4c42).add(0x1001), s,
             Rows(find("DIVU.L EA,Dn")) + FETCH_IMM_W[DN] + trap);
    testUnit("DIVS.L D2,D1, zero", Code().add(0x4c42).add(0x1801), s,
             Rows(find("DIVS.L EA,Dn")) + FETCH_IMM_W[DN] + trap);

    // BKPT: its own row and the illegal instruction, or the instruction that the cycle gives
    s = usual();
    testUnit("BKPT, not answered", Code().add(0x4848), s,
             Rows(find("BKPT")) + find("Illegal Instruction"));
    bus.answer = 0xd281; // ADD.L D1,D1
    testUnit("BKPT, answered with ADD.L", Code().add(0x4848), s, Rows(find("BKPT")) + find("ADD EA,Dn"));
    // ... with a Bcc or a DBcc: the row of what it did, as for these instructions alone (Z is clear, D1 is 1)
    const uint32_t there = TARGET - (CODE + 6);
    bus.answer = (int)(0x6600 | there); // BNE.B
    testUnit("BKPT, answered with BNE.B, taken", Code().add(0x4848), s, Rows(find("BKPT")) + find("Bcc (Taken)"));
    bus.answer = (int)(0x6700 | there); // BEQ.B
    testUnit("BKPT, answered with BEQ.B, not taken", Code().add(0x4848), s,
             Rows(find("BKPT")) + find("Bcc.B (Not Taken)"));
    bus.answer = 0x6700; // BEQ.W
    testUnit("BKPT, answered with BEQ.W, not taken", Code().add(0x4848).add((uint16_t)there), s,
             Rows(find("BKPT")) + find("Bcc.W (Not Taken)"));
    bus.answer = 0x67ff; // BEQ.L
    testUnit("BKPT, answered with BEQ.L, not taken", Code().add(0x4848).addLong(there), s,
             Rows(find("BKPT")) + find("Bcc.L (Not Taken)"));
    bus.answer = 0x51c9; // DBF D1
    testUnit("BKPT, answered with DBF, branch", Code().add(0x4848).add((uint16_t)there), s,
             Rows(find("BKPT")) + find("DBcc (cc = False, Count Not Expired)"));
    bus.answer = -1;

    // RTE of a format that the 68020 does not have, also as the answer to BKPT
    for (int format = 3; format < 16; format++) {
        if (format >= 9 && format <= 11) continue;
        State t = usual();
        t.r.ssp -= 0x100;
        t.stackCount = 2;
        t.stack[0] = 0x27000000;
        t.stack[1] = TARGET << 16 | (uint32_t)format << 12;
        const Time none = {0, 0, 0, 0};
        for (int bkpt = 0; bkpt < 2; bkpt++) {
            const char* const name = bkpt ? "BKPT, answered with RTE, format error" : "RTE, format error";
            bus.answer = bkpt ? 0x4e73 : -1;
            testUnit(name, Code().add(bkpt ? 0x4848 : 0x4e73), t, Rows(none, none));
            m68k::Registers now;
            cpu.getRegisters(now);
            expect(now.pc == HANDLER, name, "no exception", (long)now.pc, HANDLER);
            // Without the cache: 3 clocks for each cycle of the program too
            const Result u = measure(name, Code().add(bkpt ? 0x4848 : 0x4e73), t, false, 0, NOTHING, 0);
            const int cycles = u.data + u.program + bus.spaceCalls;
            expect(u.program > 0, name, "no program cycles without the cache");
            expect(u.clocks == 3 * cycles, name, "clocks without the cache", u.clocks, 3 * cycles);
        }
        bus.answer = -1;
    }

    // CALLM and RTM of type $01. The descriptor (UM 9-15) and the module frame (9-17) are on the stack, at (A0) too
    for (int kind = 0; kind < 4; kind++) { // no change of stack; a change, without and with a copy of 4 bytes; RTM
        static const char* const names[] = {"CALLM, type $01", "CALLM, type $01, new stack",
                                            "CALLM, type $01, new stack, 4 bytes copied", "RTM, type $01"};
        s = usual();
        s.r.ssp -= 0x100;
        s.r.a[0] = s.r.ssp;
        s.stackCount = 6;
        bus.moduleStatus = kind == 1 || kind == 2 ? 4 : 1;
        const uint32_t descriptor[6] = {kind == 1 ? 0x81000000u : 0x01000000u, TARGET, DATA, DATA + 0x200, 0, 0};
        const uint32_t frame[6] = {0x01000000, 0, 0, TARGET, DATA, STACK - 0x80};
        for (int i = 0; i < 6; i++) s.stack[i] = kind == 3 ? frame[i] : descriptor[i];
        const Line* row = find(kind == 3 ? "RTM (Type 1)" : kind == 2 ? "CALLM (Type 1), Stack Copy"
                                                                      : "CALLM (Type 1), No Stack Copy");
        if (kind == 1) row++; // the manual has two rows of this name; the second has one read more, the new pointer
        Rows want = row;
        const Time copied = {4 * row->perItem, 4, 0, 4}; // 6n (n/0/n)
        if (kind == 2) want = want + Rows(copied, copied);
        if (kind != 3) want = want + FETCH_IMM_W[IND];
        testUnit(names[kind], kind == 3 ? Code().add(0x06c1) : Code().add(0x06d0).add(4), s, want);
        expect(bus.spaceCalls == (kind == 3 ? 2 : 4), names[kind], "access level cycles", bus.spaceCalls);
    }
    s = usual();

    // A bus error ends the instruction: the long bus fault in its place (the $B frame, M10.8). Its row has one read and
    // 24 writes; frames of this size or less add nothing. An odd target is taken at the boundary after the instruction:
    // its time, then the short bus fault (the $A frame), whose row has one read and ten writes
    const int faultLong = find("Bus Cycle Fault (Long)")->cache.clocks;
    const int faultShort = find("Bus Cycle Fault (Short)")->cache.clocks;
    const int jmpAbsW = sum(find("JMP")->cache, JUMP[ABSW].cache).clocks;
    for (int kind = 0; kind < 3; kind++) {
        static const char* const names[] = {"bus error, read", "bus error, write", "address error"};
        Code c = Code().add(0x2211);                     // MOVE.L (A1),D1
        if (kind == 1) c = Code().add(0x2281);           // MOVE.L D1,(A1)
        if (kind == 2) c = Code().add(0x4ef8).add(TARGET + 1); // JMP to an odd address
        const char* const name = names[kind];
        bus.failAt = kind < 2 ? DATA + 0x40 : 1;
        // The $A frame of an odd target is a unit of its own after the JMP's, in the same step: in its bus cycles,
        // cycles() has the JMP's time too, which the check of the Bus does not expect
        const bool wrongBefore = bus.wrong;
        const Result r = measure(name, c, s, true, 0, NOTHING, 0);
        m68k::Registers now;
        cpu.getRegisters(now);
        expect(now.pc == HANDLER && !cpu.halted(), name, "no exception", (long)now.pc, HANDLER);
        // The cycle that failed is not one of the exception's
        const int fault = kind < 2 ? faultLong : jmpAbsW + faultShort;
        const int extra = 3 * larger(0, r.data - (kind < 2) - (kind < 2 ? 25 : 11));
        expect(r.clocks == fault + extra, name, "clocks", r.clocks, fault + extra);
        // Whether the cycle that fails has its wait states is left open
        const Result slow = measure(name, c, s, true, 0, NOTHING, 5);
        const int most = fault + extra + 5 * slow.data, least = most - (kind < 2 ? 5 : 0);
        expect(slow.clocks == most || slow.clocks == least, name, "clocks with 5 waits", slow.clocks, most);
        measure(name, c, s, true, 0, WRITE, 5); // cycles() does not go back
        if (kind == 2) bus.wrong = wrongBefore;
        bus.failAt = 1;
        runs++;
    }

    // A trace, after a NOP, in the same step or in one of its own
    {
        const char* const name = "trace";
        measure(name, nop, s, true, 0, NOTHING, 0); // sets the memory and fills the cache
        m68k::Registers r = s.r;
        for (int pass = 0; pass < 2; pass++) {
            r.pc = CODE;
            r.sr = 0xa700;
            r.prefetch[0] = r.prefetch[1] = NOP;
            cpu.setRegisters(r);
            bus.data = 0;
            int clocks = cpu.step();
            m68k::Registers now;
            cpu.getRegisters(now);
            if (now.pc != HANDLER) clocks += cpu.step();
            if (!pass) continue;               // the handler comes into the cache
            cpu.getRegisters(now);
            expect(now.pc == HANDLER, name, "no trace exception", (long)now.pc, HANDLER);
            const Time t = find("Trace")->cache;
            const int want = find("NOP")->cache.clocks + t.clocks + 3 * larger(0, bus.data - t.reads - t.writes);
            expect(clocks == want, name, "clocks of NOP and the trace", clocks, want);
        }
        runs++;
    }

    // An opcode whose fetch failed: the short bus fault at the boundary before it (the $A frame), without the cache,
    // after a NOP and after an instruction with a time of its own. The handler's two words are in two long words, as
    // the row has them
    for (uint16_t before : {(uint16_t)NOP, (uint16_t)0x80c1}) { // DIVU.W D1,D0
        const char* const name = "bus error on an opcode";
        const Line* const row = find("Bus Cycle Fault (Short)");
        measure(name, Code().add(NOP).add(before), s, false, 0, NOTHING, 0); // sets the memory and turns the cache off
        bus.put32(VECTORS + 4 * 2, HANDLER + 2);
        m68k::Registers r = s.r;
        r.d[0] = 100, r.d[1] = 7;
        r.pc = CODE;
        r.prefetch[0] = NOP;
        r.prefetch[1] = before;
        int clocks[2] = {0, 0};
        for (int fails = 0; fails < 2; fails++) { // less the time of the instruction before, which is in the same step
            bus.failFetch = fails ? CODE + 4 : 1;
            cpu.setRegisters(r);
            cpu.step();
            bus.data = 0;
            clocks[fails] = cpu.step();
        }
        m68k::Registers now;
        cpu.getRegisters(now);
        expect(now.pc == HANDLER + 2 && !cpu.halted(), name, "no exception", (long)now.pc, HANDLER + 2);
        const int want = row->worst.clocks + 3 * larger(0, bus.data - row->worst.reads - row->worst.writes);
        expect(clocks[1] - clocks[0] == want, name, "clocks", clocks[1] - clocks[0], want);
        bus.failFetch = 1;
        bus.put32(VECTORS + 4 * 2, HANDLER);
        runs++;
    }

    // The worst case of a trace: what a NOP takes without the cache under T1, less the same NOP without a trace. The
    // handler begins in the middle of a long word, so that its two words are in two long words of code: all that the
    // row has
    {
        const char* const name = "trace, no cache";
        const Line* const row = find("Trace");
        int clocks[2] = {0, 0}, program[2] = {0, 0};
        for (int traced = 0; traced < 2; traced++) {
            measure(name, nop, s, false, 0, NOTHING, 0); // sets the memory and turns the cache off
            bus.put32(VECTORS + 4 * 9, HANDLER + 2);
            m68k::Registers r = s.r;
            r.pc = CODE;
            r.sr = traced ? 0xa700 : 0x2700;
            r.prefetch[0] = r.prefetch[1] = NOP;
            cpu.setRegisters(r);
            bus.data = bus.program = 0;
            clocks[traced] = cpu.step();
            m68k::Registers now;
            cpu.getRegisters(now);
            if (traced && now.pc != HANDLER + 2) clocks[traced] += cpu.step();
            program[traced] = bus.program;
            cpu.getRegisters(now);
            expect(now.pc == (traced ? HANDLER + 2 : CODE + 2), name, "PC", (long)now.pc);
            // With more data cycles than the row has, 3 clocks each would come on top
            if (traced) expect(bus.data <= row->worst.reads + row->worst.writes, name, "data cycles", bus.data);
        }
        expect(program[1] - program[0] == row->worst.prefetches, name, "program cycles", program[1] - program[0],
               row->worst.prefetches);
        expect(clocks[1] - clocks[0] == row->worst.clocks, name, "clocks", clocks[1] - clocks[0],
               row->worst.clocks);
        runs++;
    }

    // T0: a trace only after a change of flow (UM 6-10)
    for (int branch = 0; branch < 2; branch++) {
        const char* const name = branch ? "BRA under T0" : "NOP under T0";
        const int own = find(branch ? "Bcc (Taken)" : "NOP")->cache.clocks;
        testTraced(name, branch ? Code().add(0x6000 | (TARGET - (CODE + 6))) : nop, 0x6700, 0, own,
                   branch ? HANDLER : CODE + 6);
    }

    // STOP, and an interrupt that ends it
    {
        const char* const name = "STOP, then an interrupt";
        measure(name, Code().add(0x4e72).add(0x2000), s, true, 0, WRITE, 5);
        cpu.setRegisters(s.r);
        measure(name, Code().add(0x4e72).add(0x2000), s, false, 0, WRITE, 5);
        expect(cpu.stopped(), name, "not stopped");
        for (int i = 0; i < 3; i++) expect(cpu.step() > 0, name, "a stopped CPU: no time passes");
        cpu.setIPL(3);
        const int clocks = cpu.step();
        bus.clock();
        cpu.setIPL(0);
        expect(!cpu.stopped() && clocks >= 26, name, "clocks of the interrupt", clocks, 26);
        runs++;
    }

    // A double bus fault halts the CPU: time goes on
    {
        const char* const name = "double bus fault";
        State odd = usual();
        odd.r.ssp = STACK;
        bus.failAt = DATA + 0x40;
        measure(name, Code().add(0x2211), odd, false, 0, WRITE, 0);
        for (uint32_t v = 0; v < 256; v++) bus.put32(VECTORS + 4 * v, HANDLER | 1); // an odd vector
        m68k::Registers r = usual().r;
        r.pc = CODE + 4;
        r.prefetch[0] = 0x2211;
        r.prefetch[1] = NOP;
        cpu.setRegisters(r);
        for (int i = 0; i < 4 && !cpu.halted(); i++) cpu.step();
        bus.failAt = 1;
        expect(cpu.halted(), name, "not halted");
        const uint64_t before = cpu.cycles();
        cpu.step();
        bus.clock();
        expect(cpu.cycles() > before, name, "a halted CPU: no time passes");
        cpu.reset();
        bus.clock();
        runs++;
    }
}

// The stack on ports of 32, 16 and 8 bits, and at an address that is not a multiple of 4: the bus cycles beyond those
// of the row, 3 clocks each. The acknowledge cycle is one of the two reads of an interrupt (UM 8-39)
void testStacking() {
    const Code nop = Code().add(NOP);
    static const uint16_t words[] = {0xf200, 0xf440, 0xf048, 0xf27a, 0xf280, 0xf2c0, 0xf310, 0xf350, // types 0 to 5
                                     0xf380, 0xf3c0, 0xf3ff, 0xf308}; // no instruction, so not even a bus cycle
    static const int ports[] = {32, 16, 8};
    for (int port : ports)
        for (uint32_t low = 0; low < 4; low += 2) {
            bus.stackPort = port;
            char name[80];
            State s = usual();
            s.r.ssp -= 0x100 - low;
            static const uint32_t levels[] = {1, 3, 7};
            for (uint32_t level : levels) {
                snprintf(name, sizeof name, "interrupt %d, I stack, %d-bit port, SP + %d", (int)level, port, (int)low);
                s.r.sr = 0x2000;
                testUnit(name, nop, s, find("Interrupt (I-Stack)"), (int)level);
                expect(bus.acknowledged == 1, name, "acknowledge cycles", bus.acknowledged, 1);
                // The master stack too: only its row and the cycles are of interest, not where it is
                snprintf(name, sizeof name, "interrupt %d, M stack, %d-bit port, SP + %d", (int)level, port, (int)low);
                s.r.sr = 0x3000;
                testUnit(name, nop, s, find("Interrupt (M-Stack)"), (int)level);
                expect(bus.acknowledged == 1, name, "acknowledge cycles", bus.acknowledged, 1);
            }
            s.r.sr = 0x2700;
            snprintf(name, sizeof name, "TRAP #1, %d-bit port, SP + %d", port, (int)low);
            testUnit(name, Code().add(0x4e41), s, find("TRAP #n"));
            // Line F without a coprocessor, whether its first access is made and not answered, or never made
            for (uint32_t w : words) {
                snprintf(name, sizeof name, "line F %04x, no answer, %d-bit port, SP + %d", (unsigned)w, port,
                         (int)low);
                testUnit(name, Code().add(w).add(0).add(0), s, find("F-Line Trap"));
                expect(bus.spaceCalls == ((w >> 6 & 7) >= 6 || w == 0xf308 ? 0 : 1), name, "cycles in CPU space",
                       bus.spaceCalls);
                m68k::Registers now;
                cpu.getRegisters(now);
                expect(now.pc == HANDLER, name, "no exception", (long)now.pc, HANDLER);
            }
        }
    bus.stackPort = 32;
}

// RTE of the frames $0, $1 and $2, one behind the other on the same stack. "RTE (Throwaway)": "*Add the time for RTE on
// second stack frame" (UM 8-40)
void testRte() {
    // A ninth throwaway frame is a format error (README)
    static const int kinds[][10] = {{0, -1}, {2, -1}, {1, 0, -1}, {1, 2, -1}, {1, 1, 0, -1}, {1, 3, -1}, {1, 15, -1},
                                    {1, 1, 1, 1, 1, 1, 1, 1, 0, -1}, {1, 1, 1, 1, 1, 1, 1, 1, 1, -1}};
    static const int ports[] = {32, 16, 8};
    for (const auto& k : kinds)
        for (int port : ports) {
            State s = usual();
            s.r.ssp -= 0x100;
            const Time none = {0, 0, 0, 0};
            Rows want(none, none);
            bool error = false;
            char name[80] = "RTE of format";
            for (int i = 0; k[i] >= 0; i++) {
                s.stack[s.stackCount++] = 0x27000000 | TARGET >> 16;
                s.stack[s.stackCount++] = TARGET << 16 | (uint32_t)k[i] << 12 | 0x20;
                if (k[i] == 2) s.stack[s.stackCount++] = CODE;
                const size_t n = strlen(name);
                snprintf(name + n, sizeof name - n, " $%x", (unsigned)k[i]);
                if (k[i] == 1) {
                    want = want + find("RTE (Throwaway)*");
                    error = i == 8;
                } else if (k[i] < 3) {
                    want = want + find(k[i] ? "RTE (Six Word)" : "RTE (Normal)");
                } else {
                    error = true;
                }
            }
            const size_t n = strlen(name);
            snprintf(name + n, sizeof name - n, ", %d-bit port", port);
            bus.stackPort = port;
            m68k::Registers now;
            if (!error) {
                testUnit(name, Code().add(0x4e73), s, want);
                cpu.getRegisters(now);
                expect(now.pc == TARGET, name, "PC", (long)now.pc, TARGET);
                continue;
            }
            const Result r = measure(name, Code().add(0x4e73), s, true, 0, NOTHING, 0);
            cpu.getRegisters(now);
            expect(now.pc == HANDLER, name, "no format error", (long)now.pc, HANDLER);
            expect(r.clocks == 3 * r.data, name, "clocks", r.clocks, 3 * r.data);
            runs++;
        }
    bus.stackPort = 32;
}

// One step() of a coprocessor instruction: `clocks` from the cache (the sums of the manual are in
// coprocessor_clocks_test.cpp), `space` bus cycles in CPU space. `pc`: where it goes on
void testCoprocessorStep(const char* name, const Code& code, const State& s, std::initializer_list<uint16_t> script,
                         int space, uint32_t pc, int clocks) {
    static uint16_t words[8];
    int n = 0;
    for (uint16_t w : script) words[n++] = w;
    bus.script = words;
    bus.scriptLength = n;
    for (int k = 0; k < 4; k++) { // from the cache; with 5 waits; without the cache, at an even and an odd word
        const Result r = measure(name, code, s, k < 2, k == 3, NOTHING, k == 1 ? 5 : 0);
        // Without the cache: the fetches between accesses 3 clocks each, those at the end at most 3
        const int want = clocks + (k == 1 ? 5 * r.data : 0), most = want + (k > 1 ? 3 * r.program : 0);
        expect(k > 1 ? r.clocks >= want && r.clocks <= most : r.clocks == want, name, k == 1 ? "clocks with 5 waits" : k ? "clocks without the cache" : "clocks",
               r.clocks, want);
        if (k < 2) expect(r.program == 0, name, "program cycles from the cache", r.program);
        expect(bus.spaceCycles() == space, name, "cycles in CPU space", bus.spaceCycles(), space);
        m68k::Registers now;
        cpu.getRegisters(now);
        const uint32_t to = pc == HANDLER ? pc : pc + (k == 3 ? 2 : 0); // a branch is relative to the PC
        expect(now.pc == to, name, "PC", (long)now.pc, (long)to);
    }
    bus.script = nullptr;
    runs++;
}

// The coprocessor interface has no rows in section 8 (README). The primitives: UM 7.4. The clocks: the start is 14
void testCoprocessor() {
    const State s = usual();
    const uint32_t at = CODE + 4, there = TARGET - (at + 2);
    testCoprocessorStep("cpGEN", Code().add(0xf200).add(0), s, {0x0802}, 2, at + 4, 14 + 4);
    testCoprocessorStep("cpGEN, (A0) to the coprocessor", Code().add(0xf210).add(0), s, {0x9504, 0x0802}, 4, at + 4, 14 + 21 + 4);
    testCoprocessorStep("cpGEN, 12 bytes from the coprocessor", Code().add(0xf210).add(0), s, {0xb20c, 0x0802}, 6,
                        at + 4, 14 + 33 + 4);
    testCoprocessorStep("cpGEN, null with CA: the step ends", Code().add(0xf200).add(0), s, {0x8900}, 2, at, 14 + 1);
    testCoprocessorStep("cpBcc, not taken", Code().add(0xf280).add(there), s, {0x0800}, 2, at + 4, 18);
    testCoprocessorStep("cpBcc, taken", Code().add(0xf280).add(there), s, {0x0801}, 2, TARGET, 20);
    testCoprocessorStep("cpBcc.L, taken", Code().add(0xf2c0).addLong(there), s, {0x0801}, 2, TARGET, 20);
    testCoprocessorStep("cpScc (A0)", Code().add(0xf250).add(0), s, {0x0801}, 2, at + 4, 22);
    testCoprocessorStep("cpDBcc, branches", Code().add(0xf249).add(0).add(there - 2), s, {0x0800}, 2, TARGET, 20);
    testCoprocessorStep("cpTRAPcc, no trap", Code().add(0xf27c).add(0), s, {0x0800}, 2, at + 4, 18);
    testCoprocessorStep("cpTRAPcc, trap", Code().add(0xf27c).add(0), s, {0x0801}, 2, HANDLER, 39);
    testCoprocessorStep("cpSAVE (A0)", Code().add(0xf310), s, {}, 2, at + 2, 15 + 2 + 6 + 1);
    // FILL has no valid format word: one of 4 bytes. The word is written and read back, then the operand is written
    State t = s;
    t.data = 0x18041804;
    testCoprocessorStep("cpRESTORE (A0)", Code().add(0xf350), t, {}, 3, at + 2, 18 + 2 + 6 + 3);
    // Exceptions: pre-instruction, with an acknowledge in the control register, and a primitive that does not exist
    // (protocol violation), without (UM 7-53)
    testCoprocessorStep("cpGEN, pre-instruction exception", Code().add(0xf200).add(0), s, {0x1c30}, 3, HANDLER, 14 + 22);
    testCoprocessorStep("cpGEN, protocol violation", Code().add(0xf200).add(0), s, {0x0000}, 2, HANDLER, 14 + 32);
    testCoprocessorStep("cpGEN, mid-instruction exception", Code().add(0xf200).add(0), s, {0x1d30}, 3, HANDLER, 14 + 32);
    testCoprocessorStep("cpGEN, post-instruction exception", Code().add(0xf200).add(0), s, {0x1e30}, 3, HANDLER, 14 + 22);
    // Not asked for by the coprocessor: a privilege violation has its row, and a bus error in a later access has the
    // row of the short bus fault
    for (uint16_t w : {0xf310, 0xf350}) {
        State user = usual();
        user.r.sr = 0;
        bus.script = nullptr;
        testUnit("cpSAVE or cpRESTORE in user mode", Code().add(w), user, find("Privilege Violation"));
        expect(bus.spaceCalls == 0, "cpSAVE or cpRESTORE in user mode", "cycles in CPU space", bus.spaceCalls);
    }
    {
        const char* const name = "cpGEN, bus error in its operand";
        static const uint16_t operand[] = {0x9504};
        bus.script = operand;
        bus.scriptLength = 1;
        bus.failAt = DATA;
        const Result f = measure(name, Code().add(0xf210).add(0), s, true, 0, NOTHING, 0);
        m68k::Registers now;
        cpu.getRegisters(now);
        expect(now.pc == HANDLER && !cpu.halted(), name, "no exception", (long)now.pc, HANDLER);
        // The cycle that failed is not one of the exception's; the long row ($B) has 25, more than there are. The start of
        // the instruction, its operand's address and the cycle that failed (3) have passed before
        const int fault = find("Bus Cycle Fault (Long)")->cache.clocks;
        const int most = 14 + 4 + 3 + fault + 3 * larger(0, f.data - 1 - 25);
        expect(f.clocks == most, name, "clocks", f.clocks, most);
        bus.failAt = 1;
        runs++;
    }
    const int stackPorts[] = {16, 8};
    for (int port : stackPorts) {
        bus.stackPort = port;
        // Table 8-24 has 5 bus cycles; here are 5 on the port of 16 bits, 9 on that of 8
        testCoprocessorStep("cpGEN, pre-instruction exception, narrow stack", Code().add(0xf200).add(0), s, {0x1c30}, 3,
                            HANDLER, 14 + 22 + (port == 8 ? 3 * 4 : 0));
    }

    // The steps after the first one. An instruction that waits reads the response register again: 9
    // clocks, and 1 more if it waits again, or the 4 of the end (and at most 3 for code from the Bus)
    static const uint16_t waiting[] = {0x8900, 0x8900, 0x0802};
    bus.script = waiting;
    bus.scriptLength = 3;
    const Code general = Code().add(0xf200).add(0);
    {
        const char* const name = "cpGEN that waits, the next steps";
        for (int cache = 0; cache < 2; cache++) {
            measure(name, general, s, cache != 0, 0, NOTHING, 0);
            m68k::Registers now;
            for (int i = 0; i < 2; i++) {
                bus.data = bus.program = bus.spaceCalls = 0;
                const int clocks = cpu.step(), want = 9 + (i ? 4 : 1);
                expect(bus.spaceCalls == 1, name, "cycles in CPU space", bus.spaceCalls, 1);
                expect(clocks >= want && clocks <= want + 3 * bus.program, name, "clocks", clocks, want);
                cpu.getRegisters(now);
                expect(now.pc == (i ? at + 4 : at), name, "PC", (long)now.pc, (long)(i ? at + 4 : at));
            }
            runs++;
        }
    }
    // Traced: the step that ends the instruction, then the trace with its row
    {
        static const uint16_t twice[] = {0x8900, 0x0802};
        bus.script = twice;
        bus.scriptLength = 2;
        testTraced("cpGEN that waits, T1", general, 0xa700, 1, 9 + 4, HANDLER);
        bus.scriptLength = 0;
        testTraced("cpGEN, T1", general, 0xa700, 0, 14 + 4, HANDLER);
        bus.script = waiting;
        bus.scriptLength = 3;
    }
    // An interrupt in between, with frame $9: the row of an interrupt and the cycles beyond it. Then the RTE, with its
    // row, which has the 5 clocks of the read of the response, and what follows it: 4 and the 4 of the end
    for (int port = 32; port >= 8; port /= 2)
        for (int throwaway = 0; throwaway < 2; throwaway++) {
            char name[80];
            snprintf(name, sizeof name, "frame $9, %d-bit port%s", port, throwaway ? ", a throwaway frame" : "");
            State u = usual();
            u.r.sr = 0x2000;
            u.r.ssp -= 0x100;
            bus.stackPort = port;
            int least = 0, clocks = 0, cycles = 0, space = 0;
            m68k::Registers now;
            for (int pass = 0; pass < 2; pass++) { // the second one has the handler in the cache
                if (!pass) {
                    measure(name, general, u, true, 0, NOTHING, 0);
                } else { // again, without clearing the cache
                    m68k::Registers r = u.r;
                    r.pc = at;
                    r.prefetch[0] = 0xf200;
                    r.prefetch[1] = 0;
                    cpu.setRegisters(r);
                    bus.scriptAt = 0;
                    cpu.step();
                }
                bus.put16(HANDLER, 0x4e73);
                bus.data = bus.program = bus.spaceCalls = bus.acknowledged = 0;
                cpu.setIPL(3);
                clocks = cpu.step();
                cpu.setIPL(0);
                cpu.getRegisters(now);
                expect(now.pc == HANDLER, name, "no interrupt", (long)now.pc, HANDLER);
                expect(bus.mem[now.ssp + 6] == 0x90, name, "not a frame $9", bus.mem[now.ssp + 6], 0x90);
                cycles = bus.data + bus.spaceCycles();
                least = find("Interrupt (I-Stack)")->cache.clocks + 3 * larger(0, cycles - 6);
                if (pass) expect(clocks == least, name, "clocks of the interrupt", clocks, least);
                if (throwaway) { // below the frame $9
                    now.ssp -= 8;
                    bus.put32(now.ssp, 0x20000000);
                    bus.put32(now.ssp + 4, 0x0000106c);
                    now.prefetch[0] = 0x4e73;
                    cpu.setRegisters(now);
                }
                bus.scriptAt = 2; // done
                bus.data = bus.program = bus.spaceCalls = 0;
                clocks = 0;
                for (int i = 0; i < 2; i++) {
                    clocks += cpu.step();
                    cpu.getRegisters(now);
                    if (now.pc == at + 4) break;
                }
                space = bus.spaceCalls;
            }
            expect(now.pc == at + 4, name, "PC after the RTE", (long)now.pc, (long)at + 4);
            expect(bus.program == 0, name, "program cycles from the cache", bus.program);
            expect(space == 1, name, "cycles in CPU space", space, 1);
            const int reads = 7 + (throwaway ? 4 : 0);
            const int want = find("RTE (Coprocessor)")->cache.clocks +
                             (throwaway ? find("RTE (Throwaway)*")->cache.clocks : 0) +
                             3 * larger(0, bus.data - reads) + 4 + 4;
            expect(clocks == want, name, "clocks of the RTE and the response", clocks, want);
            runs++;
        }
    bus.stackPort = 32;
    bus.script = nullptr;
}

// Effective addresses with an immediate that have no row of their own: ([d16,B],I,d32) (8-14, 8-15), and -(An) where
// the address is calculated (8-17). The choice of the README
void testCellsWithoutRow() {
    for (int size = 1; size < 3; size++) {
        const Rows ea = Rows(FETCH[MI5]) + (size == 2 ? FETCH_IMM_L : FETCH_IMM_W)[DN];
        Code c = Code().add(0x0600 | size << 6); // ADDI #1,([d16,A0],I,d32)
        if (size == 2) c.addLong(1);
        else c.add(1);
        const int field = addEa(c, MI5, 0, 0, 0);
        c.w[0] = (uint16_t)(c.w[0] | field);
        testUnit(size == 2 ? "ADDI.L #,([d16,B],I,d32)" : "ADDI.W #,([d16,B],I,d32)", c, usual(),
                 Rows(find("ADDI #,Mem")) + ea);
    }
    const Rows ea = Rows(CALC[PRE]) + CALC_IMM_W[DN];
    testUnit("MOVES.L -(A0),D1", Code().add(0x0ea0).add(0x1000), usual(), Rows(find("MOVES EA,Rn")) + ea);
    testUnit("MOVES.L D1,-(A0)", Code().add(0x0ea0).add(0x1800), usual(), Rows(find("MOVES Rn,EA")) + ea);
    State s = usual();
    s.r.a[0] += 4;
    s.r.d[1] = FILL;
    testUnit("CAS.L D1,D2,-(A0)", Code().add(0x0ee0).add(0x0081), s, Rows(find("CAS (Successful Compare)")) + ea);
    testUnit("CAS.L D3,D2,-(A0)", Code().add(0x0ee0).add(0x0083), s, Rows(find("CAS (Unsuccessful Compare)")) + ea);
    const Line* const movem = find("MOVEM RL,EA");
    const Time registers = {3 * movem->perItem, 0, 0, 3};
    testUnit("MOVEM.L D5-D7,-(A1)", Code().add(0x48e1).add(0x0700), usual(),
             Rows(movem) + ea + Rows(registers, registers));
}

// The time does not depend on the next instruction, also where MOVE to -(An) prefetches it before the write
void testNext() {
    static const uint16_t next[] = {NOP, 0x7000, 0xc1c1, 0x81c1, 0x4e40, 0x4e75, 0x50d6, 0xe9c1}; // MULS, DIVS, ...
    static const uint16_t moves[] = {0x1310, 0x3310, 0x2310, 0x1301, 0x3301, 0x2301}; // (A0),-(A1) and D1,-(A1)
    for (uint16_t move : moves) {
        int first = 0;
        for (uint16_t n : next) {
            const int clocks = measure("MOVE to -(An)", Code().add(move).add(n), usual(), true, 0, NOTHING, 0).clocks;
            if (n == NOP) first = clocks;
            expect(clocks == first, "MOVE to -(An)", "clocks depend on the next instruction", clocks, first);
            runs++;
        }
    }
}

// run() and the overlap: a loop in the cache whose units follow writes makes progress, and the overlap is saved
void testOverlap() {
    // ST (A6); MOVEQ #0,D0; ST (A6); BRA.B to the start
    const Code loop = Code().add(0x50d6).add(0x7000).add(0x50d6).add(0x60f8);
    for (int waits = 0; waits < 6; waits += 5) {
        measure("loop", loop, usual(), true, 0, NOTHING, waits);
        for (int i = 0; i < 64; i++) {
            const uint64_t before = cpu.cycles();
            for (int k = 0; k < 2; k++) cpu.step();
            expect(cpu.cycles() > before, "loop", "no time passes over two instructions");
        }
        const uint64_t before = cpu.cycles();
        const int64_t used = cpu.run(1000);
        expect(used >= 1000 && used < 1100 && cpu.cycles() - before == (uint64_t)used, "run(1000)", "clocks",
               (long)used, 1000);
        runs++;
    }
    // Save and load after the write: the next instruction takes the same time in another Cpu
    static const int waits[] = {0, 5, 253, 254, 255}; // the overlap is one byte, and stays at 255
    for (int w : waits) {
        measure("overlap", Code().add(0x50d6).add(0xd281).add(0xd281), usual(), true, 0, NOTHING, w);
        static m68k::CpuState state;
        cpu.saveState(state);
        const int left = w < 254 ? 1 + w : 255;
        expect(state.overlap == left, "overlap", "CpuState after a write", state.overlap, left);
        static m68k::CacheState cacheState;
        expect(cpu.saveCacheState(cacheState), "overlap", "saveCacheState()");
        const int here = cpu.step();
        m68k::Cpu other(&bus);
        bus.cpu = &other;
        bus.last = 0;
        expect(other.loadState(state) && other.loadCacheState(cacheState), "overlap", "loadState() refused");
        const int there = other.step();
        expect(there == here, "overlap", "clocks after loadState()", there, here);
        bus.cpu = &cpu;
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after an instruction without a write", state.overlap, 0);
        // A trap writes its frame, and then reads the vector: a read comes last
        measure("overlap", Code().add(0x4e40), usual(), true, 0, NOTHING, w);
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after TRAP #0", state.overlap, 0);
        // setRegisters() starts anew: no write is left from the instruction before, not even with the same registers.
        // The ADD after it takes as long as it does after a NOP
        measure("overlap", Code().add(NOP).add(0xd281), usual(), true, 0, NOTHING, w);
        const int whole = cpu.step();
        measure("overlap", Code().add(0x50d6).add(0xd281), usual(), true, 0, NOTHING, w);
        m68k::Registers same;
        cpu.getRegisters(same);
        cpu.setRegisters(same);
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after setRegisters()", state.overlap, 0);
        const int after = cpu.step();
        expect(after == whole, "overlap", "clocks after setRegisters()", after, whole);
        // A change of model ends the overlap, also for the way back
        measure("overlap", Code().add(0x50d6), usual(), true, 0, NOTHING, w);
        expect(cpu.setModel(m68k::Model::M68000) && cpu.setModel(m68k::Model::M68020), "overlap", "setModel()");
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after a change of model and back", state.overlap, 0);
        // Also directly between the 68020 and the 68EC020, both ways
        const int left0 = w < 254 ? 1 + w : 255;
        measure("overlap", Code().add(0x50d6), usual(), true, 0, NOTHING, w);
        expect(cpu.setModel(m68k::Model::M68EC020), "overlap", "setModel(M68EC020)");
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after a change to the 68EC020", state.overlap, 0);
        measure("overlap", Code().add(0x50d6), usual(), true, 0, NOTHING, w); // on the 68EC020
        cpu.saveState(state);
        expect(state.overlap == left0, "overlap", "CpuState of the 68EC020 after a write", state.overlap, left0);
        expect(cpu.setModel(m68k::Model::M68020), "overlap", "setModel(M68020)");
        cpu.saveState(state);
        expect(state.overlap == 0, "overlap", "CpuState after a change to the 68020", state.overlap, 0);
        // setModel() of the model the Cpu has is no change of model: the overlap stays
        measure("overlap", Code().add(0x50d6), usual(), true, 0, NOTHING, w);
        expect(cpu.setModel(m68k::Model::M68020), "overlap", "setModel() of the same model");
        cpu.saveState(state);
        expect(state.overlap == left0, "overlap", "CpuState after setModel() of the same model", state.overlap, left0);
        // The 68000 and 68010 have none
        static const m68k::Model others[] = {m68k::Model::M68000, m68k::Model::M68010};
        for (m68k::Model m : others) {
            if (!m68k::Cpu::modelAvailable(m)) continue;
            m68k::Cpu small(&bus);
            expect(small.setModel(m), "overlap", "setModel()");
            m68k::CpuState t;
            small.saveState(t);
            expect(t.overlap == 0, "overlap", "of a 68000 or 68010", t.overlap, 0);
            expect(small.loadState(t), "overlap", "loadState() of a 68000 or 68010 refused");
            t.overlap = 1;
            expect(!small.loadState(t), "overlap", "loadState() of a 68000 or 68010 with an overlap accepted");
        }
        runs++;
    }
}

// ---- The examples on 8-4 to 8-8 ----

void testExamples() {
    static const struct {
        bool cache;
        int shift, waits, total; // of the manual
        int each[4];             // yac68k's: this formula with the rows of the four instructions, as in the README
    } examples[] = {{false, 1, 0, 16, {4, 2, 7, 2}},
                    {false, 0, 0, 16, {5, 1, 9, 1}},
                    {true, 0, 0, 12, {4, 1, 7, 1}},
                    {true, 0, 1, 13, {5, 0, 9, 0}}};
    for (const auto& e : examples) {
        Code c;
        // MOVE.L D4,(A1)+, ADD.L D4,D5, MOVE.L (A1),-(A2), ADD.L D5,D6
        c.add(0x22c4).add(0xda84).add(0x2511).add(0xdc85);
        const char* const name = e.cache ? "example 3 or 4" : "example 1 or 2";
        int total = 0;
        for (int i = 0; i < 4; i++) {
            const int clocks = i ? cpu.step() : measure(name, c, usual(), e.cache, e.shift, NOTHING, e.waits).clocks;
            expect(clocks == e.each[i], name, "clocks of an instruction", clocks, e.each[i]);
            total += clocks;
        }
        expect(total >= e.total - 1 && total <= e.total + 1, name, "total clocks", total, e.total);
        runs++;
    }
}

} // namespace

int main() {
    bus.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68020) || !cpu.setExtension(extension, sizeof extension)) {
        printf("FAIL: no MC68020 in this build\n");
        return 1;
    }
    testTables();
    testMove();
    testSpecialMove();
    testArithmetic();
    testImmediate();
    testDecimalAndSingle();
    testShifts();
    testBits();
    testBitFields();
    testBranches();
    testControl();
    testExceptions();
    testExamples();
    testUnits();
    testStacking();
    testRte();
    testCoprocessor();
    testCellsWithoutRow();
    testNext();
    testOverlap();
    expect(!bus.backwards, "all", "cycles() went back between two calls of the Bus");
    expect(!bus.wrong, "all", "cycles() in a call of the Bus is not the start and the wait states so far");
    printf("%s: m68020 timing_test (%d instructions, %d failures)\n", failures ? "FAIL" : "PASS", runs, failures);
    return failures ? 1 : 0;
}
