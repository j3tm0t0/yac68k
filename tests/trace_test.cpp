// Tests of the trace exception (T bit): which instructions it follows, what it stacks, and its order relative to the
// other exceptions.
//
// The expected values come from the MC68000 User's Manual: 6.2.3 (multiple exceptions), 6.3.8 (tracing), table 8-14
// (34 cycles for trace, TRAP, TRAPV, illegal instruction and privilege violation) and, for STOP, the description in
// the M68000 Family Programmer's Reference Manual. Not from SingleStepTests: its data stops before the trace exception.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

void check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return;
    printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    failures++;
}

const uint32_t PC = 0x1000, USP = 0x7000, SSP = 0x8000, DATA = 0x2000, BUS_ERROR = 0x3000;
const uint16_t NOP = 0x4e71;
const int TRACE = 9;
// Cycles: 44 in table 8-14 and 4 for VPA, an approximation (README, Differences from the manual)
const int AUTOVECTOR = 48;

uint32_t handler(int vector) { return 0x4000 + (uint32_t)vector * 0x10; }

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x10000];
    uint32_t irqOnWrite = 0; // a write to this address raises interrupt level 3
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int fc) override {
        if (a == BUS_ERROR) cpu->busError(a, false, fc);
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        if (irqOnWrite && a == irqOnWrite) cpu->setIPL(3);
        w16(a, v);
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
};

Mem mem;
m68k::Cpu cpu(&mem);

// Fills the memory with NOP, points each vector to its own handler, and starts at PC with the given SR
void start(uint16_t sr, const uint16_t* code, int words) {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.w16(a, NOP);
    for (int v = 2; v < 256; v++) mem.w32((uint32_t)v * 4, handler(v));
    for (int i = 0; i < words; i++) mem.w16(PC + 2 * (uint32_t)i, code[i]);
    mem.cpu = &cpu;
    mem.irqOnWrite = 0;
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = 5;
    r.d[1] = 3;
    r.a[0] = DATA;
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = PC;
    r.prefetch[0] = mem.r16(PC);
    r.prefetch[1] = mem.r16(PC + 2);
    cpu.setIPL(0);
    cpu.setRegisters(r);
}

m68k::Registers regs() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Frame number n on the supervisor stack, counted from the first one pushed (6 bytes each)
void checkFrame(const char* name, int n, uint16_t sr, uint32_t pc, uint16_t srMask = 0xffff) {
    const uint32_t sp = SSP - 6 * (uint32_t)(n + 1);
    check(name, "stacked SR", mem.r16(sp) & srMask, sr & srMask);
    check(name, "stacked PC", mem.r32(sp + 2), pc);
}

// The CPU is at the start of the handler, in supervisor mode with T clear, with `frames` frames on the stack. The next
// step only runs the NOP there: no further exception is pending
void checkInHandler(const char* name, int vector, int frames) {
    m68k::Registers r = regs();
    check(name, "PC", r.pc, handler(vector));
    check(name, "T and S", r.sr & 0xa000, 0x2000);
    check(name, "SSP", r.ssp, SSP - 6 * (uint32_t)frames);
    check(name, "cycles of the next step", (unsigned long)cpu.step(), 4);
    check(name, "PC after the next step", regs().pc, handler(vector) + 2);
}

// Instructions that are executed: the trace exception follows, and stacks the SR after the instruction (still with T)
// and the address of the next instruction
struct Executed {
    const char* name;
    uint16_t code[2];
    int cycles; // of the instruction
    uint32_t next;
    int ccr; // after the instruction; before it, X, V and C are set
};
const Executed kExecuted[] = {
    {"NOP", {NOP}, 4, PC + 2, 0x13},
    {"MOVEQ #0,D0", {0x7000}, 4, PC + 2, 0x14},
    {"MOVE.W D0,(A0)", {0x3080}, 8, PC + 2, 0x10},
    {"ADDI.B #1,D0", {0x0600, 0x0001}, 8, PC + 4, 0x00},
    {"BRA.S *+6", {0x6004}, 10, PC + 6, 0x13},
    {"BCC.S *+6, not taken", {0x6404}, 8, PC + 2, 0x13},
    {"DBF D0,*+6", {0x51c8, 0x0004}, 10, PC + 6, 0x13},
    {"JMP (A0)", {0x4ed0}, 8, DATA, 0x13},
    {"JSR (A0)", {0x4e90}, 16, DATA, 0x13},
    {"TRAPV, V clear", {0x4e76}, 4, PC + 2, 0x11},
};

void testExecuted() {
    for (const Executed& c : kExecuted) {
        for (int super = 0; super < 2; super++) {
            if (super && c.code[0] == 0x4e90) continue; // JSR pushes on the stack that checkFrame() looks at
            const bool trapv = c.code[0] == 0x4e76;
            const uint16_t sr = (uint16_t)((super ? 0xa200 : 0x8200) | (trapv ? 0x11 : 0x13));
            start(sr, c.code, c.code[1] ? 2 : 1);
            check(c.name, "cycles", (unsigned long)cpu.step(), (unsigned long)c.cycles + 34);
            checkFrame(c.name, 0, (uint16_t)((sr & 0xff00) | c.ccr), c.next);
            checkInHandler(c.name, TRACE, 1);
        }
    }
}

// Instructions that force an exception: its processing comes first, then the trace exception, which stacks the start
// of that exception's handler. The T bit is already clear in that second SR
struct Forced {
    const char* name;
    uint16_t code;
    int vector;
    int cycles;
    int ccr;         // stacked; before the instruction, X, V and C are set
    uint16_t srMask; // without the condition codes that are undefined after CHK and a zero divide
};
const Forced kForced[] = {
    {"TRAP #0", 0x4e40, 32, 34, 0x13, 0xffff},
    {"TRAP #15", 0x4e4f, 47, 34, 0x13, 0xffff},
    {"TRAPV, V set", 0x4e76, 7, 34, 0x13, 0xffff},
    {"CHK D1,D0", 0x4181, 6, 38, 0x10, 0xff18}, // D0 = 5 > D1 = 3; 38 instead of table 8-14's 40, from SingleStepTests
    {"DIVU D2,D0, D2 = 0", 0x80c2, 5, 38, 0x10, 0xff11},
    {"DIVS D2,D0, D2 = 0", 0x81c2, 5, 38, 0x10, 0xff11},
};

void testForced() {
    for (const Forced& c : kForced) {
        for (int super = 0; super < 2; super++) {
            const uint16_t sr = super ? 0xa213 : 0x8213;
            start(sr, &c.code, 1);
            check(c.name, "cycles", (unsigned long)cpu.step(), (unsigned long)c.cycles + 34);
            checkFrame(c.name, 0, (uint16_t)((sr & 0xff00) | c.ccr), PC + 2, c.srMask);
            checkFrame(c.name, 1, (uint16_t)(0x2200 | c.ccr), handler(c.vector), c.srMask);
            checkInHandler(c.name, TRACE, 2);
        }
    }
}

// Illegal and privileged instructions are not executed: their own exception only, with the address of the instruction
void testNotExecuted() {
    struct {
        const char* name;
        uint16_t code[2];
        int vector;
        bool userOnly;
    } const cases[] = {
        {"ILLEGAL", {0x4afc}, 4, false},          {"illegal opcode 42c0", {0x42c0}, 4, false},
        {"line A", {0xa000}, 10, false},          {"line F", {0xf000}, 11, false},
        {"MOVE #$2700,SR", {0x46fc, 0x2700}, 8, true}, {"ANDI #0,SR", {0x027c, 0x0000}, 8, true},
        {"STOP #$2700", {0x4e72, 0x2700}, 8, true},    {"RESET", {0x4e70}, 8, true},
        {"RTE", {0x4e73}, 8, true},               {"MOVE A0,USP", {0x4e60}, 8, true},
    };
    for (const auto& c : cases) {
        for (int super = 0; super < (c.userOnly ? 1 : 2); super++) {
            const uint16_t sr = super ? 0xa213 : 0x8213;
            start(sr, c.code, 2);
            check(c.name, "cycles", (unsigned long)cpu.step(), 34);
            checkFrame(c.name, 0, sr, PC);
            checkInHandler(c.name, c.vector, 1);
        }
    }
}

// An instruction aborted by an address error or a bus error: only the 14-byte group 0 frame, which holds the SR with T
void testAborted() {
    for (int bus = 0; bus < 2; bus++) {
        const char* name = bus ? "bus error" : "address error";
        const uint16_t code[] = {0x3038, (uint16_t)(bus ? BUS_ERROR : DATA + 1)}; // MOVE.W xxx.W,D0
        start(0xa213, code, 2);
        // 4 for the extension word, 58 from the faulting access on (docs/accuracy.md, Address errors)
        check(name, "cycles", (unsigned long)cpu.step(), 4 + 58);
        m68k::Registers r = regs();
        check(name, "PC", r.pc, handler(bus ? 2 : 3));
        check(name, "SSP", r.ssp, SSP - 14);
        check(name, "SR", r.sr & 0xa000, 0x2000);
        check(name, "stacked SR", mem.r16(r.ssp + 8), 0xa213);
        check(name, "stacked PC", mem.r32(r.ssp + 10), PC + 4);
        check(name, "cycles of the next step", (unsigned long)cpu.step(), 4);
    }
}

// The T bit at the beginning of the instruction decides, not the one that the instruction writes
void testChangingT() {
    const uint16_t set[] = {0x46fc, 0xa200}; // MOVE #$A200,SR
    start(0x2200, set, 2);
    check("T set by MOVE to SR", "cycles", (unsigned long)cpu.step(), 16);
    check("T set by MOVE to SR", "PC", regs().pc, PC + 4);
    check("T set by MOVE to SR", "cycles of the next instruction", (unsigned long)cpu.step(), 4 + 34);
    checkFrame("T set by MOVE to SR", 0, 0xa200, PC + 6);
    checkInHandler("T set by MOVE to SR", TRACE, 1);

    const uint16_t clear[] = {0x46fc, 0x2200}; // MOVE #$2200,SR
    start(0xa200, clear, 2);
    check("T cleared by MOVE to SR", "cycles", (unsigned long)cpu.step(), 16 + 34);
    checkFrame("T cleared by MOVE to SR", 0, 0x2200, PC + 4);
    checkInHandler("T cleared by MOVE to SR", TRACE, 1);
}

// A debugger's trace handler returns with RTE: each instruction of the program is traced exactly once
void testSingleStepping() {
    const char* name = "trace handler with RTE";
    const uint16_t code[] = {0x7001, 0x5240, 0x6002, NOP, 0x7202}; // MOVEQ #1,D0; ADDQ #1,D0; BRA.S *+4; NOP; MOVEQ #2,D1
    const uint32_t next[] = {PC + 2, PC + 4, PC + 8, PC + 10};
    start(0x8000, code, 5);
    mem.w16(handler(TRACE), 0x4e73); // RTE
    for (uint32_t pc : next) {
        cpu.step();
        check(name, "PC in the handler", regs().pc, handler(TRACE));
        checkFrame(name, 0, 0x8000, pc);
        check(name, "cycles of RTE", (unsigned long)cpu.step(), 20); // T was clear: RTE itself is not traced
        check(name, "PC after RTE", regs().pc, pc);
        check(name, "SR after RTE", regs().sr, 0x8000);
        check(name, "SSP after RTE", regs().ssp, SSP);
    }
    check(name, "D0", regs().d[0], 2);
    check(name, "D1", regs().d[1], 2);

    // The same with run(): MOVEQ and its trace exception, RTE, ADDQ and its trace exception
    start(0x8000, code, 5);
    mem.w16(handler(TRACE), 0x4e73);
    check(name, "cycles of run()", (unsigned long)cpu.run(38 + 20 + 38), 38 + 20 + 38);
    check(name, "PC after run()", regs().pc, handler(TRACE));
    checkFrame(name, 0, 0x8000, PC + 4);
}

void testInterrupts() {
    // Pending before the instruction: the interrupt is taken, the instruction is not executed and there is no trace
    const char* name = "interrupt before the instruction";
    const uint16_t moveq[] = {0x7001};
    start(0x8000, moveq, 1);
    cpu.setIPL(3);
    check(name, "cycles", (unsigned long)cpu.step(), AUTOVECTOR);
    check(name, "SR", regs().sr, 0x2300);
    check(name, "D0", regs().d[0], 5);
    checkFrame(name, 0, 0x8000, PC);
    checkInHandler(name, 24 + 3, 1);

    // Raised during the instruction: trace first, then the interrupt, which stacks the start of the trace handler.
    // Execution resumes in the interrupt handler
    name = "interrupt during the instruction";
    const uint16_t move[] = {0x3080}; // MOVE.W D0,(A0)
    start(0x8000, move, 1);
    mem.irqOnWrite = DATA;
    check(name, "cycles", (unsigned long)cpu.step(), 8 + 34);
    check(name, "PC", regs().pc, handler(TRACE));
    checkFrame(name, 0, 0x8000, PC + 2);
    check(name, "cycles of the interrupt", (unsigned long)cpu.step(), AUTOVECTOR);
    checkFrame(name, 1, 0x2000, handler(TRACE));
    checkInHandler(name, 24 + 3, 2);

    // The manual's "extreme illustration": an interrupt arrives during a TRAP while tracing
    name = "interrupt during TRAP";
    const uint16_t trap[] = {0x4e40};
    start(0x8000, trap, 1);
    mem.irqOnWrite = SSP - 6;
    check(name, "cycles", (unsigned long)cpu.step(), 34 + 34);
    checkFrame(name, 0, 0x8000, PC + 2);
    checkFrame(name, 1, 0x2000, handler(32));
    check(name, "PC", regs().pc, handler(TRACE));
    check(name, "cycles of the interrupt", (unsigned long)cpu.step(), AUTOVECTOR);
    checkFrame(name, 2, 0x2000, handler(TRACE));
    checkInHandler(name, 24 + 3, 3);
}

// STOP: a trace exception if T is set when STOP begins, whatever its operand says; it ends the stopped state
void testStop() {
    for (int t = 0; t < 2; t++) {
        const char* name = t ? "STOP with T set, operand with T" : "STOP with T set, operand without T";
        const uint16_t code[] = {0x4e72, (uint16_t)(t ? 0xa300 : 0x2300)};
        start(0xa700, code, 2);
        check(name, "cycles", (unsigned long)cpu.step(), 4 + 34);
        check(name, "stopped", cpu.stopped(), false);
        checkFrame(name, 0, code[1], PC + 4);
        checkInHandler(name, TRACE, 1);
    }

    // T set only by the operand: the CPU stops without a trace exception until an interrupt
    const char* name = "STOP with T clear, operand with T";
    const uint16_t code[] = {0x4e72, 0xa300};
    start(0x2700, code, 2);
    check(name, "cycles", (unsigned long)cpu.step(), 4);
    check(name, "cycles while stopped", (unsigned long)cpu.step(), 4);
    check(name, "stopped", cpu.stopped(), true);
    cpu.setIPL(4);
    check(name, "cycles of the interrupt", (unsigned long)cpu.step(), AUTOVECTOR);
    check(name, "stopped after the interrupt", cpu.stopped(), false);
    checkFrame(name, 0, 0xa300, PC + 4);
    checkInHandler(name, 24 + 4, 1);
}

// Reset turns tracing off. An odd supervisor stack: the frame of the trace exception takes an address error, whose own
// frame goes to the same stack: double fault
void testResetAndDoubleFault() {
    const uint16_t nop[] = {NOP};
    start(0x8000, nop, 1);
    m68k::Registers r = regs();
    r.ssp = SSP - 1;
    cpu.setRegisters(r);
    cpu.step();
    check("odd SSP", "halted", cpu.halted(), true);

    start(0xa700, nop, 1);
    mem.w32(0, SSP);
    mem.w32(4, PC);
    cpu.reset();
    check("reset", "SR", regs().sr & 0xff00, 0x2700);
    check("reset", "cycles of the first instruction", (unsigned long)cpu.step(), 4);
}

} // namespace

int main() {
    testExecuted();
    testForced();
    testNotExecuted();
    testAborted();
    testChangingT();
    testSingleStepping();
    testInterrupts();
    testStop();
    testResetAndDoubleFault();
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
