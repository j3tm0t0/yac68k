// Tests of behaviour that SingleStepTests does not cover (exceptions, interrupts, STOP, trace, RESET, bus errors)
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

// CI builds the tests once with YAC68K_SETJMP_HEADER pointing at tests/setjmp/yac68k_test_setjmp.h
#if defined(YAC68K_EXPECT_TEST_SETJMP_HEADER) && !defined(YAC68K_TEST_SETJMP_HEADER_USED)
#error "YAC68K_SETJMP_HEADER was not used"
#endif

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

class Mem : public m68k::Bus {
public:
    uint8_t m[1 << 24];
    m68k::Cpu* cpu = nullptr;
    uint32_t busErrorAddr = 0xffffffff;
    bool busErrorOnWriteOnly = false; // busErrorAddr faults only on writes
    int ackVector = -1;
    int lastAckLevel = -1;
    int resets = 0;
    int lastFc = -1;
    bool berrOnAck = false;
    int writes = 0;
    uint32_t fcProbeAddr = 0xffffffff;
    int fcProbe = -1;
    // Log of the accesses (while logging is set): "start cycle:kind and address", separated by spaces
    bool logging = false;
    uint64_t logBase = 0;
    size_t logLen = 0;
    char log[512];

    void record(char kind, uint32_t a) {
        if (!logging || logLen >= sizeof log - 40) return;
        // cycles() already includes the 4 cycles of this access
        logLen += (size_t)snprintf(log + logLen, sizeof log - logLen, "%s%d:%c%x", logLen ? " " : "",
                                   (int)(cpu->cycles() - 4 - logBase), kind, (unsigned)a);
    }

    uint8_t read8(uint32_t a, int fc) override {
        lastFc = fc;
        record('r', a);
        if (a == busErrorAddr && !busErrorOnWriteOnly) cpu->busError(a, false, fc);
        return m[a];
    }
    uint16_t read16(uint32_t a, int fc) override {
        lastFc = fc;
        record('r', a);
        if (a == fcProbeAddr) fcProbe = fc;
        if (a == busErrorAddr && !busErrorOnWriteOnly) cpu->busError(a, false, fc);
        return (uint16_t)((m[a] << 8) | m[a + 1]);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        lastFc = fc;
        record('w', a);
        if (a == busErrorAddr) cpu->busError(a, true, fc);
        m[a] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        lastFc = fc;
        record('w', a);
        writes++;
        if (a == busErrorAddr) cpu->busError(a, true, fc);
        m[a] = (uint8_t)(v >> 8);
        m[a + 1] = (uint8_t)v;
    }
    int interruptAck(int level) override {
        lastAckLevel = level;
        record('i', (uint32_t)level);
        if (berrOnAck) cpu->busError(0xfffff0 | (level << 1), false, m68k::FC_IACK);
        return ackVector;
    }
    void resetDevices() override { resets++; }

    void w16(uint32_t a, uint16_t v) {
        m[a] = (uint8_t)(v >> 8);
        m[a + 1] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a] << 8) | m[a + 1]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
};

Mem mem;

// Reset vectors at address 0 (SSP=0x8000, PC=0x1000); each exception vector n points to 0x4000 + n*0x10
m68k::Cpu& setup() {
    static m68k::Cpu* cpu = nullptr;
    memset(mem.m, 0, sizeof mem.m);
    mem.busErrorAddr = 0xffffffff;
    mem.busErrorOnWriteOnly = false;
    mem.ackVector = -1;
    mem.lastAckLevel = -1;
    mem.resets = 0;
    mem.berrOnAck = false;
    mem.writes = 0;
    mem.fcProbeAddr = 0xffffffff;
    mem.fcProbe = -1;
    mem.w32(0, 0x8000);
    mem.w32(4, 0x1000);
    for (int v = 2; v < 256; v++) {
        mem.w32(v * 4, 0x4000 + v * 0x10);
        mem.w16(0x4000 + v * 0x10, 0x4e71); // each handler is a NOP
    }
    if (!cpu) cpu = new m68k::Cpu(&mem);
    mem.cpu = cpu;
    return *cpu;
}

void startAt(m68k::Cpu& cpu, uint16_t sr, uint32_t usp = 0x7000) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.ssp = 0x8000;
    r.usp = usp;
    r.sr = sr;
    r.pc = 0x1000;
    r.prefetch[0] = mem.r16(0x1000);
    r.prefetch[1] = mem.r16(0x1002);
    cpu.setRegisters(r);
}

m68k::Registers regs(m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Checks a group 1/2 exception frame (SR, PC)
void checkFrame(uint32_t sp, uint16_t sr, uint32_t pc) {
    CHECK_EQ(mem.r16(sp), sr);
    CHECK_EQ(mem.r32(sp + 2), pc);
}

void testReset() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x7001); // MOVEQ #1,D0
    cpu.reset();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.ssp, 0x8000);
    CHECK_EQ(r.pc, 0x1000);
    CHECK_EQ(r.sr, 0x2700);
    cpu.step();
    CHECK_EQ(regs(cpu).d[0], 1);
}

void testLineAF() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0xff12); // an $FFxx opcode takes the line F exception
    startAt(cpu, 0x0015);   // user mode
    int c = cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 11 * 0x10);
    CHECK_EQ(r.sr & 0x2000, 0x2000);
    CHECK_EQ(r.ssp, 0x8000 - 6);
    CHECK_EQ(r.usp, 0x7000);
    checkFrame(r.ssp, 0x0015, 0x1000); // the stacked PC is the address of the instruction itself
    CHECK_EQ(c, 34);

    setup();
    mem.w16(0x1000, 0xa123);
    startAt(cpu, 0x2700);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 10 * 0x10);
    checkFrame(r.ssp, 0x2700, 0x1000);
}

void testIllegal() {
    m68k::Cpu& cpu = setup();
    const uint16_t ops[] = {0x4afc, 0x4e74 /* RTD (68010) */, 0x4e7a /* MOVEC */, 0x49c0 /* EXTB (68020) */};
    for (uint16_t op : ops) {
        setup();
        mem.w16(0x1000, op);
        startAt(cpu, 0x2700);
        cpu.step();
        m68k::Registers r = regs(cpu);
        CHECK_EQ(r.pc, 0x4000 + 4 * 0x10);
        checkFrame(r.ssp, 0x2700, 0x1000);
    }
}

void testPrivilege() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x46fc); // MOVE #$2000,SR
    mem.w16(0x1002, 0x2000);
    startAt(cpu, 0x0000);
    cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 8 * 0x10);
    CHECK_EQ(r.sr, 0x2000);
    checkFrame(r.ssp, 0x0000, 0x1000);

    const uint16_t privOps[] = {0x4e73 /* RTE */, 0x4e70 /* RESET */, 0x4e72 /* STOP */, 0x4e60 /* MOVE A0,USP */,
                                0x007c /* ORI to SR */};
    for (uint16_t op : privOps) {
        setup();
        mem.w16(0x1000, op);
        startAt(cpu, 0x0000);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, 0x4000 + 8 * 0x10);
    }
}

void testTrap() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e45); // TRAP #5
    startAt(cpu, 0x2004);
    int c = cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 37 * 0x10);
    checkFrame(r.ssp, 0x2004, 0x1002); // the address of the next instruction
    CHECK_EQ(c, 34);
}

void testAutovectorInterrupt() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e71);
    mem.w16(0x1002, 0x4e71);
    startAt(cpu, 0x2200);
    cpu.setIPL(2); // equal to the mask 2, so not taken
    cpu.step();
    CHECK_EQ(regs(cpu).pc, 0x1002);
    cpu.setIPL(3);
    cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(mem.lastAckLevel, 3);
    CHECK_EQ(r.pc, 0x4000 + 27 * 0x10);
    CHECK_EQ(r.sr, 0x2300);
    checkFrame(r.ssp, 0x2200, 0x1002);
    cpu.setIPL(0);

    // Cycles: the manual's 44 plus 4, an approximation of the VPA sync
    setup();
    mem.w16(0x1000, 0x4e71);
    startAt(cpu, 0x2000);
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 48);
    cpu.setIPL(0);
}

void testVectoredInterrupt() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e71);
    mem.ackVector = 0x40; // returns a vector number, as a vectored interrupt device does
    startAt(cpu, 0x0000, 0x7000);
    cpu.setIPL(6);
    CHECK_EQ(cpu.step(), 44); // as in the manual's table (with a 4-cycle IACK)
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 0x40 * 0x10);
    CHECK_EQ(r.sr, 0x2600);
    CHECK_EQ(r.usp, 0x7000);
    checkFrame(r.ssp, 0x0000, 0x1000);
    cpu.setIPL(0);
}

void testNmi() {
    m68k::Cpu& cpu = setup();
    for (int i = 0; i < 8; i++) mem.w16(0x1000 + i * 2, 0x4e71);
    startAt(cpu, 0x2700);
    cpu.setIPL(7); // level 7 is taken on its rising edge, even with mask 7
    cpu.step();
    CHECK_EQ(regs(cpu).pc, 0x4000 + 31 * 0x10);
    cpu.step(); // the handler's NOP. Level 7 held is not taken again
    CHECK_EQ(regs(cpu).pc, 0x4000 + 31 * 0x10 + 2);
    cpu.setIPL(0);
}

void testStop() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e72); // STOP #$2000
    mem.w16(0x1002, 0x2000);
    mem.w16(0x1004, 0x4e71);
    mem.busErrorAddr = 0x1004; // STOP does not read the next instruction (it would take a bus error)
    startAt(cpu, 0x2700);
    CHECK_EQ(cpu.step(), 4); // as in the manual's table. The immediate is in IRC, so no bus access
    CHECK_EQ(cpu.stopped(), true);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.sr, 0x2000);
    // While stopped, the PC is the address of the STOP and the prefetch is the STOP and its immediate (as in
    // SingleStepTests/m68000)
    CHECK_EQ(r.pc, 0x1000);
    CHECK_EQ(r.prefetch[0], 0x4e72);
    CHECK_EQ(r.prefetch[1], 0x2000);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(regs(cpu).pc, 0x1000); // does not move while stopped
    cpu.setIPL(1);
    cpu.step();
    CHECK_EQ(cpu.stopped(), false);
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 25 * 0x10);
    checkFrame(r.ssp, 0x2000, 0x1004); // resumes after the STOP
    cpu.setIPL(0);
}

// getRegisters() / setRegisters() while stopped: the CPU executes the STOP again and stops. The PC it resumes at does
// not change. An interrupt taken before the STOP runs stacks the address of the STOP (like a CPU that starts at the
// PC of the registers)
void testStopRegistersRoundTrip() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e72); // STOP #$2000
    mem.w16(0x1002, 0x2000);
    startAt(cpu, 0x2700);
    cpu.step();
    m68k::Registers r = regs(cpu);
    cpu.setRegisters(r);
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(regs(cpu).pc, 0x1000);
    cpu.setIPL(1);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 25 * 0x10);
    checkFrame(r.ssp, 0x2000, 0x1004);
    cpu.setIPL(0);

    startAt(cpu, 0x2700);
    cpu.step();
    cpu.setRegisters(regs(cpu));
    cpu.setIPL(1);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 25 * 0x10);
    checkFrame(r.ssp, 0x2000, 0x1000);
    cpu.setIPL(0);
}

void testTrace() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x7005); // MOVEQ #5,D0
    startAt(cpu, 0xa700);    // T=1
    int c = cpu.step();
    CHECK_EQ(c, 4 + 34);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.d[0], 5);
    CHECK_EQ(r.pc, 0x4000 + 9 * 0x10);
    CHECK_EQ(r.sr & 0x8000, 0);
    checkFrame(r.ssp, 0xa700, 0x1002);
}

void testTraceNotAfterLineF() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0xf000);
    startAt(cpu, 0xa700); // T=1. No trace exception after an instruction that was not executed
    cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 11 * 0x10);
    CHECK_EQ(r.ssp, 0x8000 - 6);
}

void testDivideByZero() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x80c1); // DIVU D1,D0
    startAt(cpu, 0x271f);
    m68k::Registers r = regs(cpu);
    r.d[0] = 0x80001234;
    r.d[1] = 0;
    cpu.setRegisters(r);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 5 * 0x10);
    checkFrame(r.ssp, 0x2718, 0x1002); // N=upper word<0, Z=0, V=C=0. Stacked PC: next instruction
    CHECK_EQ(r.d[0], 0x80001234);

    setup();
    mem.w16(0x1000, 0x81fc); // DIVS #0,D0
    mem.w16(0x1002, 0x0000);
    startAt(cpu, 0x271b);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 5 * 0x10);
    checkFrame(r.ssp, 0x2714, 0x1004); // Z=1, N=V=C=0
}

void testTraceStop() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e72); // STOP #$A700 (T stays 1)
    mem.w16(0x1002, 0xa700);
    startAt(cpu, 0xa700);
    CHECK_EQ(cpu.step(), 4 + 34); // the trace exception follows the STOP and leaves the stopped state
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(regs(cpu).pc, 0x4000 + 9 * 0x10);
    checkFrame(regs(cpu).ssp, 0xa700, 0x1004); // stacks the address after the STOP
    cpu.step(); // the handler's NOP runs
    CHECK_EQ(regs(cpu).pc, 0x4000 + 9 * 0x10 + 2);
}

void testResetBusError() {
    m68k::Cpu& cpu = setup();
    mem.busErrorAddr = 0x000004; // bus error on reading the reset vector (PC)
    mem.writes = 0;
    cpu.reset();
    CHECK_EQ(cpu.halted(), true);
    CHECK_EQ(mem.writes, 0); // no stack frame
}

void testSpuriousInterrupt() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e71);
    mem.berrOnAck = true;
    startAt(cpu, 0x2000);
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 44);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 24 * 0x10);
    CHECK_EQ(r.ssp, 0x8000 - 6);
    CHECK_EQ(r.sr, 0x2300);
    checkFrame(r.ssp, 0x2000, 0x1000);
    cpu.setIPL(0);
}

void testPcRelativeFc() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x303a); // MOVE.W ($0FFE,PC),D0 → $2000
    mem.w16(0x1002, 0x0ffe);
    mem.w16(0x2000, 0x1234);
    mem.fcProbeAddr = 0x2000;
    startAt(cpu, 0x2700);
    cpu.step();
    CHECK_EQ(regs(cpu).d[0] & 0xffff, 0x1234);
    CHECK_EQ(mem.fcProbe, m68k::FC_SUPER_PROG);
}

void testResetInstruction() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e70);
    startAt(cpu, 0x2700);
    int c = cpu.step();
    CHECK_EQ(mem.resets, 1);
    CHECK_EQ(c, 132);
    CHECK_EQ(regs(cpu).pc, 0x1002);
}

void testBusError() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x3039); // MOVE.W $00E80000,D0
    mem.w32(0x1002, 0x00e80000);
    mem.busErrorAddr = 0xe80000;
    startAt(cpu, 0x2700);
    // 2 extension words 8 + read 4 + group 0 exception processing 54 (the same internal cycles as an address error)
    CHECK_EQ(cpu.step(), 66);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
    CHECK_EQ(mem.r32(r.ssp + 10), 0x1006); // stacked PC: start of the instruction + 2 + the extension words read
    CHECK_EQ(r.ssp, 0x8000 - 14);
    CHECK_EQ(mem.r32(r.ssp + 2), 0xe80000); // access address
    CHECK_EQ(mem.r16(r.ssp + 6), 0x3039);   // instruction
    CHECK_EQ(mem.r16(r.ssp) & 0x1f, 0x15);  // read, supervisor data
}

// Bus error on the first fetch of an exception handler: the stacked PC is the handler's address (not the PC of the
// instruction before the exception)
void testBusErrorOnHandlerFetch() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e40); // TRAP #0
    mem.busErrorAddr = 0x4000 + 32 * 0x10;
    startAt(cpu, 0x2700);
    cpu.step();
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
    CHECK_EQ(r.ssp, 0x8000 - 6 - 14);
    CHECK_EQ(mem.r32(r.ssp + 2), 0x4000 + 32 * 0x10);  // access address
    CHECK_EQ(mem.r32(r.ssp + 10), 0x4000 + 32 * 0x10); // stacked PC
}

// Bus error on the fetch at a branch target: the stacked PC is that of an address error on an odd target (for JMP,
// the start of the instruction + 2)
void testBusErrorOnJumpTarget() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4ed0); // JMP (A0)
    mem.busErrorAddr = 0x5000;
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0x5000;
    cpu.setRegisters(r);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
    CHECK_EQ(mem.r32(r.ssp + 2), 0x5000);  // access address
    CHECK_EQ(mem.r32(r.ssp + 10), 0x1002); // stacked PC
}

void testUnlk() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e5e); // UNLK A6
    mem.w32(0x6000, 0x12345678);
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.a[6] = 0x6000;
    cpu.setRegisters(r);
    CHECK_EQ(cpu.step(), 12);
    r = regs(cpu);
    CHECK_EQ(r.ssp, 0x6004);
    CHECK_EQ(r.a[6], 0x12345678);
    CHECK_EQ(r.pc, 0x1002);
}

// UNLK An with an odd An: address error on the read of (An). A7 is not set from An, and the frame goes on the
// original SSP
void testUnlkOddAn() {
    for (int user = 0; user < 2; user++) {
        m68k::Cpu& cpu = setup();
        mem.w16(0x1000, 0x4e58); // UNLK A0
        startAt(cpu, user ? 0x0000 : 0x2700);
        m68k::Registers r = regs(cpu);
        r.a[0] = 0x3001;
        cpu.setRegisters(r);
        CHECK_EQ(cpu.step(), 58); // 4-cycle bus cycle without AS, and 54 for the exception
        CHECK_EQ(cpu.halted(), false);
        r = regs(cpu);
        CHECK_EQ(r.pc, 0x4000 + 3 * 0x10);
        CHECK_EQ(r.ssp, 0x8000 - 14);
        CHECK_EQ(r.usp, 0x7000);
        CHECK_EQ(r.a[0], 0x3001);
        CHECK_EQ(mem.r32(r.ssp + 2), 0x3001);                     // access address
        CHECK_EQ(mem.r16(r.ssp + 6), 0x4e58);                     // instruction
        CHECK_EQ(mem.r16(r.ssp) & 0x1f, user ? 0x11 : 0x15);       // read, data space
        CHECK_EQ(mem.r32(r.ssp + 10), 0x1004);                    // stacked PC: start of the instruction + 4
    }

    // UNLK A7 with an odd SSP: the exception frame also goes to the odd SSP, so it is a double fault
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e5f); // UNLK A7
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.ssp = 0x7001;
    cpu.setRegisters(r);
    cpu.step();
    CHECK_EQ(cpu.halted(), true);
}

// DBcc with the counter expired and an odd branch target, read and discarded: address error, and Dn is not
// decremented (SingleStepTests/m68000 has no such case; this follows the taken branch)
void testDbccExpiredOddTarget() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x51c8); // DBF D0,$1005
    mem.w16(0x1002, 0x0003);
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.d[0] = 0x12340000;
    cpu.setRegisters(r);
    CHECK_EQ(cpu.step(), 60); // 2 internal + address error 58
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 3 * 0x10);
    CHECK_EQ(r.d[0], 0x12340000);
    CHECK_EQ(mem.r32(r.ssp + 2), 0x1005);           // access address
    CHECK_EQ(mem.r32(r.ssp + 10), 0x1004);          // stacked PC: start of the instruction + 4
    CHECK_EQ(mem.r16(r.ssp) & 0x1f, 0x16);          // read, supervisor program, I/N = 0
}

// LINK A7: pushes A7 as it was before the decrement (as in SingleStepTests/m68000)
void testLinkA7() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e57); // LINK A7,#-8
    mem.w16(0x1002, 0xfff8);
    startAt(cpu, 0x2700);
    CHECK_EQ(cpu.step(), 16);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(mem.r32(0x7ffc), 0x8000);
    CHECK_EQ(r.ssp, 0x7ffc - 8);
    CHECK_EQ(r.pc, 0x1004);
}

// CHK D1,D0 (D0 = the value compared with the bound). The undefined N is Dn < 0; the cycles of a trap for Dn < 0
// depend on Dn - bound
void testChk() {
    struct {
        uint16_t dn, bound;
        int cycles;
        bool trap;
        uint16_t ccr;
    } const cases[] = {
        {0x0005, 0x0010, 10, false, 0x00}, // no trap: N = 0 (clears the N=1 set before)
        {0x0000, 0x0010, 10, false, 0x04}, // Z = Dn is 0
        {0x0020, 0x0010, 38, true, 0x00},  // Dn > bound
        {0xfff0, 0xffe0, 38, true, 0x08},  // Dn > bound (both negative): N = 1
        {0x7000, 0x8000, 38, true, 0x00},  // Dn > bound (Dn - bound overflows to negative)
        {0x8000, 0x7000, 38, true, 0x08},  // Dn < 0, Dn - bound = 0x1000 (positive): 38 cycles
        {0xfff0, 0x0010, 40, true, 0x08},  // Dn < 0, Dn - bound = 0xffe0 (negative): 40 cycles
        {0xfff0, 0xfff0, 40, true, 0x08},  // Dn < 0, Dn - bound = 0: 40 cycles
    };
    for (const auto& c : cases) {
        m68k::Cpu& cpu = setup();
        mem.w16(0x1000, 0x4181); // CHK D1,D0
        startAt(cpu, 0x271f);    // set all of X N Z V C first
        m68k::Registers r = regs(cpu);
        r.d[0] = 0x55550000u | c.dn;
        r.d[1] = 0xaaaa0000u | c.bound;
        cpu.setRegisters(r);
        CHECK_EQ(cpu.step(), c.cycles);
        r = regs(cpu);
        CHECK_EQ(r.sr & 0x1f, 0x10 | c.ccr); // X unchanged, V and C are 0
        CHECK_EQ(r.pc, c.trap ? 0x4000 + 6 * 0x10 : 0x1002);
        if (c.trap) checkFrame(r.ssp, 0x2710 | c.ccr, 0x1002);
    }
}

// Bus error on the first word of the target of JSR: it comes before the push of the return address
void testJsrTargetBusError() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e90); // JSR (A0)
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0x2000;
    cpu.setRegisters(r);
    mem.busErrorAddr = 0x2000;
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
    CHECK_EQ(r.ssp, 0x8000 - 14); // only the bus error frame
    CHECK_EQ(mem.r32(r.ssp + 2), 0x2000);
    CHECK_EQ(mem.r32(r.ssp + 10), 0x1002); // the return address
}

// Order and start cycles of the bus accesses of one step()
void checkBus(m68k::Cpu& cpu, const char* name, const char* want) {
    mem.logging = true;
    mem.logLen = 0;
    mem.log[0] = 0;
    mem.logBase = cpu.cycles();
    cpu.step();
    mem.logging = false;
    if (strcmp(mem.log, want) != 0) {
        printf("  %s:\n    got  %s\n    want %s\n", name, mem.log, want);
        failures++;
    }
}

// The same order as in SingleStepTests/m68000: one case of each kind, so that it is tested without that data, too
void testBusOrder() {
    struct {
        const char* name;
        uint16_t code[3];
        const char* want;
    } const cases[] = {
        {"ADD.L D0,(A0)", {0xd190}, "0:r2000 4:r2002 8:r1004 12:w2002 16:w2000"},
        {"ADDI.L #1,(A0)", {0x0690, 0, 1}, "0:r1004 4:r1006 8:r2000 12:r2002 16:r1008 20:w2002 24:w2000"},
        {"ADDQ.L #1,(A0)", {0x5290}, "0:r2000 4:r2002 8:r1004 12:w2002 16:w2000"},
        {"SUBQ.L #1,(A0)", {0x5390}, "0:r2000 4:r2002 8:r1004 12:w2002 16:w2000"},
        {"NOT.L (A0)", {0x4690}, "0:r2000 4:r2002 8:r1004 12:w2002 16:w2000"},
        {"ADDX.L -(A1),-(A0)", {0xd189}, "2:r2ffe 6:r2ffc 10:r1ffe 14:r1ffc 18:w1ffe 22:r1004 26:w1ffc"},
        {"MOVE.L D0,(A0)", {0x2080}, "0:w2000 4:w2002 8:r1004"},
        {"MOVE.L D0,-(A0)", {0x2100}, "0:r1004 4:w1ffe 8:w1ffc"},
        {"BSR *+$12", {0x6110}, "2:w7ffc 6:w7ffe 10:r1012 14:r1014"},
        {"JSR (A0)", {0x4e90}, "0:r2000 4:w7ffc 8:w7ffe 12:r2002"},
        {"JSR $3000.L", {0x4eb9, 0, 0x3000}, "0:r1004 4:r3000 8:w7ffc 12:w7ffe 16:r3002"},
        {"PEA (A0)", {0x4850}, "0:r1004 4:w7ffc 8:w7ffe"},
        {"PEA $3000.W", {0x4878, 0x3000}, "0:r1004 4:w7ffc 8:w7ffe 12:r1006"},
        {"PEA 0(A0,D0.W)", {0x4870, 0x0000}, "2:r1004 8:r1006 12:w7ffc 16:w7ffe"},
        {"LEA 0(A0,D0.W),A1", {0x43f0, 0x0000}, "2:r1004 8:r1006"},
        {"LINK A0,#0", {0x4e50, 0}, "0:r1004 4:w7ffc 8:w7ffe 12:r1006"},
        {"CHK D0,D0", {0x4180}, "6:r1004"},
    };
    for (const auto& c : cases) {
        m68k::Cpu& cpu = setup();
        for (int i = 0; i < 3; i++) mem.w16(0x1000 + 2 * (uint32_t)i, c.code[i]);
        startAt(cpu, 0x2700);
        m68k::Registers r = regs(cpu);
        r.a[0] = 0x2000;
        r.a[1] = 0x3000;
        cpu.setRegisters(r);
        checkBus(cpu, c.name, c.want);
    }

    // Interrupt: PC low is pushed, IACK gets the vector number, then SR and PC high are pushed.
    // PC low before IACK is from Figure 5-11 of the user's manual. SingleStepTests has no interrupts, so SR before PC
    // high follows the other exceptions. The places of the idle cycles are approximate; the total is 44 (Table 8-14)
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e71);
    mem.ackVector = 0x40;
    startAt(cpu, 0x2000);
    cpu.setIPL(6);
    checkBus(cpu, "interrupt", "6:w7ffe 10:i6 18:w7ffa 22:w7ffc 26:r100 30:r102 34:r4400 40:r4402");
    cpu.setIPL(0);
}

// Push to an odd stack pointer (odd USP, even SSP). SingleStepTests has no such case. The expected values follow from
// the order of the accesses that it has with an even stack pointer: the high word is written first, so the address error
// is at SP - 4, after the accesses that come before the push. Each row says which ones.
// Not derived from anything, only fixing what the core does: A7 already holds SP - 4. The stacked PC is the start + 2 +
// 2 per word fetched before the push; the push is not an access to the PEA operand, so the + 0 of the displacement and
// index modes does not apply (as MOVE.W (d16,An),-(An) in SingleStepTests; docs/accuracy.md, Address errors).
void testOddStackPush() {
    struct {
        const char* name;
        uint16_t code[3];
        uint32_t pc; // stacked PC - start of the instruction
        int cycles;  // before the faulting access
    } const cases[] = {
        {"BSR.S", {0x6110}, 2, 2},                  // idle 2
        {"BSR.W", {0x6100, 0x0010}, 2, 2},          // idle 2
        {"JSR (A0)", {0x4e90}, 2, 4},               // first word of the target
        {"JSR 16(A0)", {0x4ea8, 0x0010}, 4, 6},     // idle 2, target
        {"JSR 0(A0,D0.W)", {0x4eb0, 0}, 4, 10},     // idle 6, target
        {"JSR $3000.W", {0x4eb8, 0x3000}, 4, 6},    // idle 2, target
        {"JSR $3000.L", {0x4eb9, 0, 0x3000}, 6, 8}, // low word of the address, target
        {"PEA (A0)", {0x4850}, 4, 4},               // prefetch
        {"PEA 16(A0)", {0x4868, 0x0010}, 6, 8},     // extension word, prefetch
        {"PEA 0(A0,D0.W)", {0x4870, 0}, 6, 12},     // idle 2, extension word, idle 2, prefetch
        {"PEA 16(PC)", {0x487a, 0x0010}, 6, 8},     // extension word, prefetch
        {"PEA 0(PC,D0.W)", {0x487b, 0}, 6, 12},     // idle 2, extension word, idle 2, prefetch
        {"PEA $3000.W", {0x4878, 0x3000}, 4, 4},    // extension word; the prefetch comes after the push
        {"PEA $3000.L", {0x4879, 0, 0x3000}, 6, 8}, // two extension words; the prefetch comes after the push
        {"LINK A0,#-8", {0x4e50, 0xfff8}, 4, 4},    // extension word
        {"LINK A7,#-8", {0x4e57, 0xfff8}, 4, 4},    // extension word
    };
    for (const auto& c : cases) {
        const int before = failures;
        m68k::Cpu& cpu = setup();
        for (int i = 0; i < 3; i++) mem.w16(0x1000 + 2 * (uint32_t)i, c.code[i]);
        startAt(cpu, 0x0015, 0x7001);
        m68k::Registers r = regs(cpu);
        r.a[0] = 0x2000;
        cpu.setRegisters(r);
        mem.writes = 0;
        // 58: the faulting access and the exception (docs/accuracy.md, Address errors)
        CHECK_EQ(cpu.step(), c.cycles + 58);
        CHECK_EQ(mem.writes, 7);             // only the frame
        r = regs(cpu);
        CHECK_EQ(r.pc, 0x4000 + 3 * 0x10);
        CHECK_EQ(r.a[0], 0x2000);
        CHECK_EQ(r.usp, 0x7001 - 4);
        CHECK_EQ(r.ssp, 0x8000 - 14);
        CHECK_EQ(mem.r16(r.ssp), (c.code[0] & 0xffe0) | m68k::FC_USER_DATA); // a write
        CHECK_EQ(mem.r32(r.ssp + 2), 0x7001 - 4);
        CHECK_EQ(mem.r16(r.ssp + 6), c.code[0]);
        CHECK_EQ(mem.r16(r.ssp + 8), 0x0015);
        CHECK_EQ(mem.r32(r.ssp + 10), 0x1000 + c.pc);
        if (failures != before) printf("  in %s\n", c.name);
    }
}

void testDoubleFault() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x3010); // MOVE.W (A0),D0  A0 is odd
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0x2001;
    r.ssp = 0x7fff; // the stack is odd too, so another address error during the exception
    cpu.setRegisters(r);
    cpu.step();
    CHECK_EQ(cpu.halted(), true);
}

void testUserFunctionCodes() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x3010); // MOVE.W (A0),D0
    startAt(cpu, 0x0000);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0x2000;
    cpu.setRegisters(r);
    cpu.step();
    // the last access is the prefetch (user program)
    CHECK_EQ(mem.lastFc, m68k::FC_USER_PROG);
}

// ABCD / SBCD -(Ay),-(Ax): a bus error on either read or on the write stacks the start + 4, as ADDX / SUBX -(An).
// Byte accesses have no address errors, so SingleStepTests has no case for it. The write rows also pass with the
// default rule, since the write comes after the prefetch; the read rows test the change.
void testBcdPredecBusError() {
    struct {
        const char* name;
        uint16_t op;
        uint32_t faultAddr;
        bool write;
    } const cases[] = {
        {"ABCD source", 0xc308, 0x1fff, false},     // ABCD -(A0),-(A1)
        {"ABCD destination", 0xc308, 0x2fff, false},
        {"ABCD write", 0xc308, 0x2fff, true},
        {"SBCD source", 0x8308, 0x1fff, false},     // SBCD -(A0),-(A1)
        {"SBCD destination", 0x8308, 0x2fff, false},
        {"SBCD write", 0x8308, 0x2fff, true},
    };
    for (const auto& c : cases) {
        const int before = failures;
        m68k::Cpu& cpu = setup();
        mem.w16(0x1000, c.op);
        mem.busErrorAddr = c.faultAddr;
        mem.busErrorOnWriteOnly = c.write;
        startAt(cpu, 0x2700);
        m68k::Registers r = regs(cpu);
        r.a[0] = 0x2000;
        r.a[1] = 0x3000;
        cpu.setRegisters(r);
        cpu.step();
        r = regs(cpu);
        CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
        CHECK_EQ(r.ssp, 0x8000 - 14);
        CHECK_EQ(mem.r32(r.ssp + 2), c.faultAddr);
        CHECK_EQ(mem.r16(r.ssp) & 0x10, c.write ? 0 : 0x10);
        CHECK_EQ(mem.r32(r.ssp + 10), 0x1004);
        if (failures != before) printf("  in %s\n", c.name);
    }
}

// Bus errors that no address-error rule covers (docs/accuracy.md, the paragraph on bus errors under Address errors):
// the examples given there, and a bus error on the push of PEA with a displacement (even SP)
void testBusErrorStackedPcExamples() {
    struct {
        const char* name;
        uint16_t code[3];
        uint32_t faultAddr;
        bool write;
        uint32_t pc; // stacked PC - start of the instruction
    } const cases[] = {
        {"ADD.W D0,16(A0) write", {0xd168, 0x0010}, 0x2010, true, 2}, // the value of its (d16, An) operand
        {"ADD.W D0,(A0) write", {0xd150}, 0x2000, true, 4},            // opcode and prefetch
        {"PEA 16(A0) push", {0x4868, 0x0010}, 0x7ffc, true, 6},        // extension word and prefetch
        // the last prefetch (the first word after the instruction is fetched while reading the extension word)
        {"ADD.W 16(A0),D0 prefetch", {0xd068, 0x0010}, 0x1006, false, 2}, // the value of the (d16, An) operand
        {"ADD.W -(A0),D0 prefetch", {0xd060}, 0x1004, false, 4},          // the value of the -(An) operand
        {"PEA 16(A0) prefetch", {0x4868, 0x0010}, 0x1006, false, 2},      // the value of the (d16, An) operand
        {"ADD.W (A0),D0 prefetch", {0xd050}, 0x1004, false, 4},           // nothing set up: opcode and prefetch
        {"MOVE.B 16(A0),16(A1) write", {0x1368, 0x0010, 0x0010}, 0x3010, true, 6}, // destination starts afresh
    };
    for (const auto& c : cases) {
        const int before = failures;
        m68k::Cpu& cpu = setup();
        for (int i = 0; i < 3; i++) mem.w16(0x1000 + 2 * (uint32_t)i, c.code[i]);
        mem.busErrorAddr = c.faultAddr;
        mem.busErrorOnWriteOnly = c.write;
        startAt(cpu, 0x2700);
        m68k::Registers r = regs(cpu);
        r.a[0] = 0x2000;
        r.a[1] = 0x3000;
        cpu.setRegisters(r);
        cpu.step();
        r = regs(cpu);
        CHECK_EQ(r.pc, 0x4000 + 2 * 0x10);
        CHECK_EQ(mem.r32(r.ssp + 2), c.faultAddr);
        CHECK_EQ(mem.r32(r.ssp + 10), 0x1000 + c.pc);
        if (failures != before) printf("  in %s\n", c.name);
    }
}

// reset() forgets the stacked-PC value an instruction set up: saveState() right after it has no fault PC
void testResetClearsFaultPc() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0xd308); // ADDX.B -(A0),-(A1): sets the PC that a bus error would stack
    startAt(cpu, 0x2700);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0x2000;
    r.a[1] = 0x3000;
    cpu.setRegisters(r);
    cpu.step();
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK_EQ(s.faultPc != 0xffffffff, true); // 0xffffffff: none (CpuState)
    cpu.reset();
    cpu.saveState(s);
    CHECK_EQ(s.faultPc, 0xffffffff);
}

// Going back with loadState() to a state from saveState() gives the same result and cycles
void testSaveLoadState() {
    m68k::Cpu& cpu = setup();
    // 0x1000: MOVEQ #5,D0 / loop: ADD.L D0,D1 / SUBQ.W #1,D0 / BNE loop / STOP #$2700
    mem.w16(0x1000, 0x7005);
    mem.w16(0x1002, 0xd280);
    mem.w16(0x1004, 0x5340);
    mem.w16(0x1006, 0x66fa);
    mem.w16(0x1008, 0x4e72);
    mem.w16(0x100a, 0x2700);
    startAt(cpu, 0x2700);
    cpu.step();
    cpu.step();
    m68k::CpuState saved;
    cpu.saveState(saved);
    cpu.run(200);
    m68k::Registers first = regs(cpu);
    uint64_t firstCycles = cpu.cycles();
    CHECK_EQ(first.d[1], 15);
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(saved.version, m68k::CpuState::VERSION);
    CHECK_EQ(cpu.loadState(saved), true);
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(regs(cpu).d[1], 5);
    cpu.run(200);
    m68k::Registers second = regs(cpu);
    CHECK_EQ(second.d[1], first.d[1]);
    CHECK_EQ(second.pc, first.pc);
    CHECK_EQ(second.sr, first.sr);
    CHECK_EQ(cpu.cycles(), firstCycles);
    CHECK_EQ(cpu.stopped(), true);
}

// A state saved while stopped is still stopped after loadState(). An interrupt resumes after the STOP
void testSaveLoadStopped() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x4e72); // STOP #$2000
    mem.w16(0x1002, 0x2000);
    startAt(cpu, 0x2700);
    cpu.step();
    m68k::CpuState saved;
    cpu.saveState(saved);
    startAt(cpu, 0x2700); // change the state, then restore
    CHECK_EQ(cpu.loadState(saved), true);
    CHECK_EQ(cpu.stopped(), true);
    m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x1000);
    CHECK_EQ(r.prefetch[0], 0x4e72);
    CHECK_EQ(r.prefetch[1], 0x2000);
    CHECK_EQ(cpu.step(), 4);
    cpu.setIPL(1);
    cpu.step();
    r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + 25 * 0x10);
    checkFrame(r.ssp, 0x2000, 0x1004);
    cpu.setIPL(0);
}

// loadState() rejects a wrong version or values out of range and changes nothing. It clears the flags that are only
// set while running
void testLoadStateChecks() {
    m68k::Cpu& cpu = setup();
    mem.w16(0x1000, 0x7005); // MOVEQ #5,D0
    startAt(cpu, 0x2700);
    m68k::CpuState good;
    cpu.saveState(good);
    cpu.step();
    m68k::CpuState bad = good;
    bad.version = m68k::CpuState::VERSION + 1;
    CHECK_EQ(cpu.loadState(bad), false);
    bad = good;
    bad.flagZ = 2;
    CHECK_EQ(cpu.loadState(bad), false);
    bad = good;
    bad.imask = 8;
    CHECK_EQ(cpu.loadState(bad), false);
    bad = good;
    bad.ipl = -1;
    CHECK_EQ(cpu.loadState(bad), false);
    CHECK_EQ(regs(cpu).d[0], 5); // a rejected state changes nothing
    bad = good;
    bad.inIack = true;
    bad.inGroup0 = true;
    CHECK_EQ(cpu.loadState(bad), true);
    m68k::CpuState after;
    cpu.saveState(after);
    CHECK_EQ(after.inIack, false);
    CHECK_EQ(after.inGroup0, false);
    CHECK_EQ(regs(cpu).d[0], 0);
}

// run(): does nothing for 0 or less. Also where the counter wraps, it runs the given cycles and stops
void testRunEdges() {
    m68k::Cpu& cpu = setup();
    for (uint32_t a = 0x1000; a < 0x1100; a += 2) mem.w16(a, 0x4e71); // NOP
    startAt(cpu, 0x2700);
    uint64_t c0 = cpu.cycles();
    CHECK_EQ(cpu.run(0), 0);
    CHECK_EQ(cpu.run(-5), 0);
    CHECK_EQ(cpu.cycles(), c0);
    cpu.setCycles(~(uint64_t)0 - 5);
    CHECK_EQ(cpu.run(20), 20); // 5 NOPs
    CHECK_EQ(cpu.cycles(), 14);
    CHECK_EQ(regs(cpu).pc, 0x100a);
}

// run() stops where the counter wraps, also with a long wait added by addCycles()
class WaitBus : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    int wait = 0;
    uint8_t read8(uint32_t addr, int fc) override { return mem.read8(addr, fc); }
    uint16_t read16(uint32_t addr, int fc) override {
        if (cpu && wait) cpu->addCycles(wait);
        return mem.read16(addr, fc);
    }
    void write8(uint32_t addr, uint8_t v, int fc) override { mem.write8(addr, v, fc); }
    void write16(uint32_t addr, uint16_t v, int fc) override { mem.write16(addr, v, fc); }
};

void testRunLargeWait() {
    setup();
    for (uint32_t a = 0x1000; a < 0x1100; a += 2) mem.w16(a, 0x4e71); // NOP
    static WaitBus bus;
    static m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    startAt(cpu, 0x2700);
    bus.wait = 0x7fffffff; // 2^31 - 1 cycles for reading one NOP
    cpu.setCycles(~(uint64_t)0 - 100);
    int64_t used = cpu.run(20);
    CHECK_EQ(used, 4 + (int64_t)0x7fffffff); // stops after one instruction
    CHECK_EQ(regs(cpu).pc, 0x1002);
    // When RUN_SLACK was 65536, this took the loop that compares with the end value, the wait wrapped the counter and
    // run() did not stop
    startAt(cpu, 0x2700);
    cpu.setCycles(~(uint64_t)0 - 70000);
    used = cpu.run(20);
    CHECK_EQ(used, 4 + (int64_t)0x7fffffff);
    CHECK_EQ(regs(cpu).pc, 0x1002);
    cpu.setCycles(1000);
    used = cpu.run(20);
    CHECK_EQ(used, 4 + (int64_t)0x7fffffff);
    bus.wait = 0;
}

struct Case {
    const char* name;
    void (*fn)();
};

} // namespace

int main() {
    const Case cases[] = {
        {"reset", testReset},
        {"line A / line F", testLineAF},
        {"illegal", testIllegal},
        {"privilege violation", testPrivilege},
        {"trap", testTrap},
        {"autovector interrupt", testAutovectorInterrupt},
        {"vectored interrupt", testVectoredInterrupt},
        {"nmi", testNmi},
        {"stop", testStop},
        {"stop registers", testStopRegistersRoundTrip},
        {"trace", testTrace},
        {"trace not after line F", testTraceNotAfterLineF},
        {"divide by zero", testDivideByZero},
        {"trace STOP", testTraceStop},
        {"bus error during reset", testResetBusError},
        {"spurious interrupt", testSpuriousInterrupt},
        {"pc-relative fc", testPcRelativeFc},
        {"reset instruction", testResetInstruction},
        {"bus error", testBusError},
        {"bus error on handler fetch", testBusErrorOnHandlerFetch},
        {"bus error on jump target", testBusErrorOnJumpTarget},
        {"unlk", testUnlk},
        {"unlk odd An", testUnlkOddAn},
        {"dbcc expired odd target", testDbccExpiredOddTarget},
        {"link A7", testLinkA7},
        {"chk", testChk},
        {"bus order", testBusOrder},
        {"jsr target bus error", testJsrTargetBusError},
        {"odd stack push", testOddStackPush},
        {"double fault", testDoubleFault},
        {"user function codes", testUserFunctionCodes},
        {"ABCD/SBCD -(An) bus error", testBcdPredecBusError},
        {"bus error stacked PC examples", testBusErrorStackedPcExamples},
        {"reset clears fault PC", testResetClearsFaultPc},
        {"save / load state", testSaveLoadState},
        {"save / load in STOP", testSaveLoadStopped},
        {"load state checks", testLoadStateChecks},
        {"run edges", testRunEdges},
        {"run with a large wait", testRunLargeWait},
    };
    for (const Case& c : cases) {
        int before = failures;
        c.fn();
        printf("%-24s %s\n", c.name, failures == before ? "ok" : "FAIL");
    }
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
