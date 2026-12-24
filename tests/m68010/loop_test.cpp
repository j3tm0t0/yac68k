// Tests of the MC68010's loop mode: a one-word instruction and a DBcc that branches back to it run without fetching
// instruction words.
//
// Sources: M68000 8-/16-/32-Bit Microprocessors User's Manual, ninth edition, appendix A (conditions, instructions,
// exits) and tables 9-3, 9-5, 9-7, 9-11, 9-13 and 9-17 as corrected in timing_tables.h.
// - A table value is for the instruction and the DBcc together: a terminated loop has the two reads of the next
//   instruction words, which only the DBcc can make.
// - "The looped instruction and the first word of the DBcc instruction are each fetched twice when the loop is
//   entered. When the processor fetches the looped instruction the second time and determines that the looped
//   instruction is a loop mode instruction, the processor automatically enters the loop mode" (appendix A): the
//   branch of pass 0 reads the two words again, and pass 1 is in loop mode, with the clocks of the tables. The
//   displacement word is fetched once. The clocks of pass 0 (ordinary instructions) are not checked. That pass 1 has
//   the clocks of the tables is inferred: the tables have no value of their own for the first pass in loop mode.
// - Table A-1 has no MOVE (Ay)+,(Ax)+, but it is the manual's own example (figure A-1) and in tables 9-3 and 9-5.
// The registers and memory after each loop have to be those of the MC68000. The same MC68000 run tells which
// condition ends a loop early, so "cc true" is tested where the instruction can cause it.
#include "cpu010.h"
#include "timing_tables.h"

using namespace m68010;

namespace {

class IrqMem : public Mem {
public:
    int irqAt = -1; // raise interrupt level 3 when the log has this length
    void write16(uint32_t a, uint16_t v, int fc) override {
        if (count == irqAt) cpu->setIPL(3);
        Mem::write16(a, v, fc);
    }
};

IrqMem mem, mem000;
Cpu cpu(&mem);
m68k::Cpu cpu000(&mem000);

const uint32_t LOOP = CODE + 4, END = CODE + 10;
const int COUNT = 8, PASSES = COUNT + 1;

struct Loop {
    int op;
    const char* table;
    const char* row;
    int column, step; // of the continued loop, and from there to cc true and to count expired
    int extra;        // clocks to add
};

// Two NOPs, so that all words of the loop are read on the bus, then the instruction and DBcc D6,*-2
void load(Mem& m, m68k::Cpu& c, int op, int cc, uint32_t seed, uint16_t sr) {
    fill(m);
    m.w16(LOOP, (uint16_t)op);
    m.w16(LOOP + 2, (uint16_t)(0x50ce | cc << 8));
    m.w16(LOOP + 4, 0xfffc);
    for (uint32_t a = DATA; seed && a < DATA + 0x400; a += 2) {
        seed = seed * 1103515245 + 12345;
        m.w16(a, (uint16_t)(seed >> 16));
    }
    Registers r = initial(m, sr);
    r.d[0] = seed ? seed * 0x9e3779b1 : r.d[0];
    r.d[6] = 0x55550000 + (uint32_t)COUNT;
    if (&m != &mem) r.vbr = 0;
    m.cpu = &c;
    c.setIPL(0);
    setRegisters(c, r);
    m.count = 0;
}

struct Mark {
    uint64_t cycles;
    int log;
};

// Runs to the end of the loop. marks[i] is the end of pass i. Returns the number of passes, 0 if something is wrong
int passes(const char* name, m68k::Cpu& c, Mem& m, Mark* marks) {
    int n = 0;
    uint16_t counter = COUNT;
    for (int i = 0; i < 100; i++) {
        c.step();
        const Registers r = registers(c);
        const uint16_t now = (uint16_t)r.d[6];
        if (now != counter || r.pc == END) {
            if (!expect(name, "more than one pass in a step", now == counter || now == (uint16_t)(counter - 1))) return 0;
            if (!expect(name, "too many passes", n < PASSES)) return 0;
            const Mark k = {c.cycles(), m.count};
            marks[n++] = k;
            counter = now;
        }
        if (r.pc == END) return n;
    }
    expect(name, "the loop doesn't end", false);
    return 0;
}

void checkPass(const char* name, const char* what, const Loop& l, int column, const Mark& from, const Mark& to,
               int fetches) {
    char text[160];
    snprintf(text, sizeof text, "%s, %s", name, what);
    const Cost c = cost(l.table, l.row, column);
    if (!expect(text, "no such cell", c.ok)) return;
    checkClocks(text, "clocks (hex)", (unsigned long)(to.cycles - from.cycles), (unsigned long)(c.clocks + l.extra));
    check(text, "reads", (unsigned long)mem.reads(from.log, to.log), (unsigned long)c.reads);
    check(text, "writes", (unsigned long)mem.writes(from.log, to.log), (unsigned long)c.writes);
    check(text, "instruction words read", (unsigned long)mem.fetches(from.log, to.log, CODE, CODE + 0x40),
          (unsigned long)fetches);
}

void sameAsMc68000(const char* name) {
    sameRegisters(name, registers(cpu), registers(cpu000));
    expect(name, "memory is not that of the MC68000", !memcmp(mem.m + DATA, mem000.m + DATA, 0x1000));
}

int loops = 0, endedByCondition = 0;

void testLoop(const Loop& l) {
    char name[96];
    snprintf(name, sizeof name, "loop of %04x, table %s, %s", l.op, l.table, l.row);
    loops++;
    Mark marks[PASSES], marks000[PASSES];
    // Count expired
    load(mem000, cpu000, l.op, 1, 0, 0);
    load(mem, cpu, l.op, 1, 0, 0);
    if (!check(name, "passes of the MC68000", (unsigned long)passes(name, cpu000, mem000, marks000), PASSES)) return;
    if (!check(name, "passes", (unsigned long)passes(name, cpu, mem, marks), PASSES)) return;
    for (int i = 1; i < PASSES - 1; i++) checkPass(name, "continued", l, l.column, marks[i - 1], marks[i], 0);
    checkPass(name, "count expired", l, l.column + 2 * l.step, marks[PASSES - 2], marks[PASSES - 1], 2);
    check(name, "fetches of the instruction", (unsigned long)mem.fetches(0, mem.count, LOOP, LOOP + 2), 2);
    check(name, "fetches of the DBcc", (unsigned long)mem.fetches(0, mem.count, LOOP + 2, LOOP + 4), 2);
    check(name, "fetches of the displacement", (unsigned long)mem.fetches(0, mem.count, LOOP + 4, LOOP + 6), 1);
    sameAsMc68000(name);

    // cc true, in pass 5 to 8: search for a condition and data with the MC68000
    for (uint32_t seed = 1; seed <= 100; seed++) {
        for (int cc = 2; cc < 16; cc++) {
            load(mem000, cpu000, l.op, cc, seed, 0);
            const int n = passes(name, cpu000, mem000, marks000);
            if (n < 5 || (registers(cpu000).d[6] & 0xffff) == 0xffff) continue;
            load(mem, cpu, l.op, cc, seed, 0);
            if (!check(name, "passes with a condition", (unsigned long)passes(name, cpu, mem, marks), (unsigned long)n))
                return;
            checkPass(name, "cc true", l, l.column + l.step, marks[n - 2], marks[n - 1], 2);
            sameAsMc68000(name);
            endedByCondition++;
            return;
        }
    }
}

// Table A-1. The source register is 0 and the destination register 1
void testTable() {
    const int modes[] = {2, 3, 4}; // (An), (An)+, -(An)
    const int moveSize[] = {1, 3, 2};
    for (int size = 0; size < 3; size++) {
        const bool isLong = size == 2;
        const char* move = isLong ? "9-5" : "9-3";
        for (int d = 0; d < 3; d++) {
            const int op = moveSize[size] << 12 | 1 << 9 | modes[d] << 6;
            if (d < 2) {
                testLoop({op, move, "Dn", d, 3, 0});
                if (size) testLoop({op | 1 << 3 | 2, move, "An", d, 3, 0});
            }
            testLoop({op | 2 << 3, move, "(An)", d, 3, 0});
            testLoop({op | 3 << 3, move, "(An)+", d, 3, 0});
            testLoop({op | 4 << 3, move, "-(An)", d, 3, 0});
        }
        for (int m = 0; m < 3; m++) {
            const int ea = modes[m] << 3, s = size << 6, extra = m == 2 ? 2 : 0;
            const int toAn = (isLong ? 0x1c0 : 0x0c0) | 1 << 9;
            testLoop({0xd000 | s | ea, "9-7", isLong ? "ADD.L" : "ADD.W", 1, 3, extra});
            testLoop({0xc000 | s | ea, "9-7", isLong ? "AND.L" : "AND.W", 1, 3, extra});
            testLoop({0xb000 | s | ea, "9-7", isLong ? "CMP.L" : "CMP.W", 1, 3, extra});
            testLoop({0x8000 | s | ea, "9-7", isLong ? "OR.L" : "OR.W", 1, 3, extra});
            testLoop({0x9000 | s | ea, "9-7", isLong ? "SUB.L" : "SUB.W", 1, 3, extra});
            testLoop({0xd100 | s | ea, "9-7", isLong ? "ADD.L" : "ADD.W", 2, 3, extra});
            testLoop({0xc100 | s | ea, "9-7", isLong ? "AND.L" : "AND.W", 2, 3, extra});
            testLoop({0xb100 | s | ea, "9-7", isLong ? "EOR.L" : "EOR.W", 2, 3, extra});
            testLoop({0x8100 | s | ea, "9-7", isLong ? "OR.L" : "OR.W", 2, 3, extra});
            testLoop({0x9100 | s | ea, "9-7", isLong ? "SUB.L" : "SUB.W", 2, 3, extra});
            if (size) {
                testLoop({0xd000 | toAn | ea, "9-7", isLong ? "ADD.L" : "ADD.W", 0, 3, extra});
                testLoop({0xb000 | toAn | ea, "9-7", isLong ? "CMP.L" : "CMP.W", 0, 3, extra});
                testLoop({0x9000 | toAn | ea, "9-7", isLong ? "SUB.L" : "SUB.W", 0, 3, extra});
            }
            testLoop({0x4200 | s | ea, "9-11", isLong ? "CLR.L" : "CLR.W", m, 3, 0});
            testLoop({0x4400 | s | ea, "9-11", isLong ? "NEG.L" : "NEG.W", m, 3, 0});
            testLoop({0x4000 | s | ea, "9-11", isLong ? "NEGX.L" : "NEGX.W", m, 3, 0});
            testLoop({0x4600 | s | ea, "9-11", isLong ? "NOT.L" : "NOT.W", m, 3, 0});
            testLoop({0x4a00 | s | ea, "9-11", isLong ? "TST.L" : "TST.W", m, 3, 0});
        }
        const int s = size << 6;
        testLoop({0xd308 | s, "9-17", isLong ? "ADDX.L" : "ADDX.W", 2, 1, 0});
        testLoop({0x9308 | s, "9-17", isLong ? "SUBX.L" : "SUBX.W", 2, 1, 0});
        testLoop({0xb308 | s, "9-17", isLong ? "CMPM.L" : "CMPM.W", 2, 1, 0});
    }
    testLoop({0xc308, "9-17", "ABCD", 2, 1, 0});
    testLoop({0x8308, "9-17", "SBCD", 2, 1, 0});
    for (int m = 0; m < 3; m++) {
        testLoop({0x4800 | modes[m] << 3, "9-11", "NBCD", m, 3, 0});
        for (int type = 0; type < 8; type++) testLoop({0xe0c0 | type << 8 | modes[m] << 3, "9-13", "shift.W", m, 3, 0});
    }
}

// Not in table A-1: the instruction words are read in each pass, and the clocks are those of the instruction and of
// the DBcc that branches (10)
void testNotLoopable() {
    const struct {
        const char* name;
        int op, clocks;
    } ops[] = {{"NOP", 0x4e71, 4},
               {"MOVE.W D0,-(A1)", 0x3300, cost("9-2", "Dn", 4).clocks},
               {"MOVE.L D0,-(A1)", 0x2300, cost("9-4", "Dn", 4).clocks},
               {"MOVE.W (A0)+,D0", 0x3018, cost("9-2", "(An)+", 0).clocks},
               {"MOVEA.W (A0)+,A1", 0x3258, cost("9-2", "(An)+", 1).clocks},
               {"ADD.W D1,D0", 0xd041, cost("9-6", "ADD.W", 1).clocks},
               {"ADDQ.W #1,(A0)+", 0x5258, cost("9-8", "ADDQ.W", 2).clocks + 4},
               {"ST (A0)+", 0x50d8, cost("9-9", "Scc true", 1).clocks + 4},
               {"TAS (A0)+", 0x4ad8, cost("9-9", "TAS", 1).clocks + 4},
               {"BCHG D0,(A0)+", 0x0158, cost("9-14", "BCHG.B", 1).clocks + 4},
               {"CLR.W D0", 0x4240, cost("9-10", "CLR.W", 0).clocks},
               {"ASL.W #1,D0", 0xe340, 8}};
    Mark marks[PASSES], marks000[PASSES];
    for (const auto& o : ops) {
        load(mem000, cpu000, o.op, 1, 0, 0);
        load(mem, cpu, o.op, 1, 0, 0);
        passes(o.name, cpu000, mem000, marks000);
        if (!check(o.name, "passes", (unsigned long)passes(o.name, cpu, mem, marks), PASSES)) continue;
        for (int i = 3; i < PASSES - 1; i++) {
            checkClocks(o.name, "clocks of a pass (hex)", (unsigned long)(marks[i].cycles - marks[i - 1].cycles),
                  (unsigned long)o.clocks + 10);
            check(o.name, "instruction words read", (unsigned long)mem.fetches(marks[i - 1].log, marks[i].log, CODE, CODE + 0x40),
                  3);
        }
        sameAsMc68000(o.name);
    }
    // The displacement has to be -4: with one more NOP in the loop, all words are read
    load(mem, cpu, 0x32d8, 1, 0, 0);
    mem.w16(LOOP + 4, 0xfffa);
    if (check("displacement -6", "passes", (unsigned long)passes("displacement -6", cpu, mem, marks), PASSES))
        checkClocks("displacement -6", "clocks of a pass", (unsigned long)(marks[4].cycles - marks[3].cycles), 4 + 12 + 10);
}

// MOVE.W (A0)+,(A1)+; DBF without anything else, to compare with
uint64_t reference(Registers& r) {
    load(mem, cpu, 0x32d8, 1, 0, 0);
    const uint64_t before = cpu.cycles();
    Mark marks[PASSES];
    passes("MOVE.W (A0)+,(A1)+", cpu, mem, marks);
    r = registers(cpu);
    return cpu.cycles() - before;
}

// In loop mode an interrupt is taken after the DBcc, not between it and the looped instruction (UM appendix A); before
// loop mode (pass 0) the two are ordinary instructions, and it is taken between them. The loop goes on after RTE
void testInterrupt() {
    const char* name = "interrupt in a loop";
    Registers want;
    reference(want);
    const int length = mem.count;
    int taken = 0;
    for (int at = 0; at < length; at++) {
        load(mem, cpu, 0x32d8, 1, 0, 0);
        mem.w16(handler(24 + 3), RTE);
        mem.irqAt = at; // only a write of the MOVE raises it
        bool raised = false;
        for (int i = 0; i < 200 && registers(cpu).pc != END; i++) {
            cpu.step();
            if (registers(cpu).pc != handler(24 + 3)) continue;
            raised = true;
            mem.irqAt = -1;
            cpu.setIPL(0);
            const uint32_t pc = mem.r32(SUPER_STACK - 6);
            const bool last = (registers(cpu).d[6] & 0xffff) == 0xffff;
            const uint32_t moves = (registers(cpu).a[1] - (DATA + 0x200)) / 2;
            const bool ordinary = moves <= 1; // the MOVE of pass 0: the DBcc has not run
            check(name, "stacked PC", pc, ordinary ? LOOP + 2 : last ? END : LOOP);
            check(name, "D6 and A1 belong to the same pass", (COUNT - registers(cpu).d[6]) & 0xffff,
                  ordinary ? moves - 1 : moves);
        }
        mem.irqAt = -1;
        cpu.setIPL(0);
        taken += raised;
        sameRegisters(name, registers(cpu), want);
    }
    check(name, "interrupts taken", (unsigned long)taken, PASSES);
}

// With T set there is a trace exception after the MOVE and after the DBcc, and no loop mode
void testTrace() {
    const char* name = "trace in a loop";
    Registers want;
    reference(want);
    load(mem, cpu, 0x32d8, 1, 0, 0x8000);
    mem.w16(handler(TRACE), RTE);
    int traces = 0;
    for (int i = 0; i < 200; i++) {
        cpu.step();
        if (registers(cpu).pc != handler(TRACE)) continue;
        traces++;
        if (mem.r32(SUPER_STACK - 6) == END) break;
    }
    check(name, "trace exceptions", (unsigned long)traces, 2 + 2 * PASSES);
    expect(name, "the instruction is not read in each pass", mem.fetches(0, mem.count, LOOP, LOOP + 2) >= PASSES);
    Registers r = registers(cpu);
    check(name, "A0", r.a[0], want.a[0]);
    check(name, "A1", r.a[1], want.a[1]);
    check(name, "D6", r.d[6], want.d[6]);
}

// The state of a CPU in a loop can be saved and loaded into another one, after every step
void testSaveState() {
    const char* name = "saved state in a loop";
    Registers want;
    const uint64_t clocks = reference(want);
    const int length = mem.count;
    load(mem, cpu, 0x32d8, 1, 0, 0);
    static Cpu other(&mem);
    Cpu* now = &cpu;
    const uint64_t before = cpu.cycles();
    for (int i = 0; i < 200 && registers(*now).pc != END; i++) {
        now->step();
        Cpu* next = now == &cpu ? &other : &cpu;
        m68k::CpuState s;
        now->saveState(s);
        if (!expect(name, "loadState() refused the state", next->loadState(s))) return;
        now = next;
        mem.cpu = now;
    }
    sameRegisters(name, registers(*now), want);
    checkClocks(name, "clocks (hex)", (unsigned long)(now->cycles() - before), (unsigned long)clocks);
    check(name, "bus cycles", (unsigned long)mem.count, (unsigned long)length);
}

} // namespace

int main(int argc, char** argv) {
    const Group groups[] = {
        {"testTable", testTable},
        {"testNotLoopable", testNotLoopable},
        {"testInterrupt", testInterrupt},
        {"testTrace", testTrace},
        {"testSaveState", testSaveState},
    };
    const int status = runGroups("loop_test", groups, argc, argv);
    printf("  %d loops, %d of them also ended by a condition\n", loops, endedByCondition);
    return status;
}
