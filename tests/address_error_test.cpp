// Address error tests. Each instruction runs in user and supervisor mode (RTE only in supervisor mode), with T = 0
// and 1, and all registers, the exception frame, all of memory and the cycles are compared.
// Expected values: the frame layout from chapter 6 of the MC68000 User's Manual; what the manual does not define (the
// stacked PC, the upper bits of the status word, An, the flags, the cycles) from the rules in docs/accuracy.md,
// "Address errors" (which follow SingleStepTests/m68000).
// SingleStepTests has no odd exception vector and no odd PC set by the caller.
// UNLK and DBcc with an expired counter are in cpu_test.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK_EQ(name, a, b)                                                                              \
    do {                                                                                                  \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);                 \
        if (va_ != vb_) {                                                                                 \
            printf("  %s (line %d): %s: got %llx, want %llx\n", name, __LINE__, #a, va_, vb_);           \
            failures++;                                                                                   \
        }                                                                                                 \
    } while (0)

// Memory that mirrors the 24-bit address space every 64 KB
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int) override { return r16(a); }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override { w16(a, v); }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
};

const uint32_t PC = 0x1000, USP = 0x7000, SSP = 0x8000, HANDLER = 0x4000;
const uint16_t NOP = 0x4e71;
const uint32_t ENTRY = HANDLER + 3 * 0x10;             // the address error handler
const uint16_t ENTRY0 = 0x7003, ENTRY1 = 0x7205; // its first 2 words (values found nowhere else)

// The initial CCR, and the flags that MOVE.L leaves. With D2 = 00008000 and (A2) = 00008001, each rule gives a
// different value
const int KEEP = 0x1b;     // unchanged (X N V C)
const int REG_HIGH = 0x17; // register source: N and Z from the high word (0), V and C kept
const int REG_ALL = 0x10;  // register source: set as usual (positive, not 0)
const int MEM_LOW = 0x18;  // memory source: from the low word (8001), V = C = 0
const int MEM_HIGH = 0x14; // memory source: from the high word (0), V = C = 0

enum Access { READ, WRITE, PROG };

struct Case {
    const char* name;
    uint16_t code[3];
    uint32_t a0, a1;  // before execution
    uint32_t addr;    // stacked address
    Access access;
    uint32_t pc;      // stacked PC minus the start of the instruction
    int cycles;       // cycles before the faulting access
    int a0Diff, a1Diff; // change after execution
    int ccr;
    uint32_t ret; // if not 0, the return address pushed before the error
};

const Case kCases[] = {
    // source (read)
    {"MOVE.W (A0),D0", {0x3010}, 0x2001, 0x3000, 0x2001, READ, 2, 0, 0, 0, KEEP, 0},
    {"MOVE.W (A0)+,D0", {0x3018}, 0x2001, 0x3000, 0x2001, READ, 2, 0, 2, 0, KEEP, 0},
    {"MOVE.L (A0)+,D0", {0x2018}, 0x2001, 0x3000, 0x2001, READ, 2, 0, 0, 0, KEEP, 0},
    {"MOVE.W -(A0),D0", {0x3020}, 0x2001, 0x3000, 0x1fff, READ, 4, 2, -2, 0, KEEP, 0},
    {"MOVE.L -(A0),D0", {0x2020}, 0x2001, 0x3000, 0x1ffd, READ, 2, 2, -4, 0, KEEP, 0},
    {"MOVE.W 16(A0),D0", {0x3028, 0x0010}, 0x2001, 0x3000, 0x2011, READ, 2, 4, 0, 0, KEEP, 0},
    {"MOVE.W 0(A0,D3.W),D0", {0x3030, 0x3000}, 0x2001, 0x3000, 0x2001, READ, 2, 6, 0, 0, KEEP, 0},
    // PC-relative operands are in program space
    {"MOVE.W 15(PC),D0", {0x303a, 0x000f}, 0x2000, 0x3000, 0x1011, PROG, 2, 4, 0, 0, KEEP, 0},
    {"MOVE.W 15(PC,D3.W),D0", {0x303b, 0x300f}, 0x2000, 0x3000, 0x1011, PROG, 2, 6, 0, 0, KEEP, 0},
    {"MOVE.W $2001.W,D0", {0x3038, 0x2001}, 0x2000, 0x3000, 0x2001, READ, 4, 4, 0, 0, KEEP, 0},
    {"MOVE.W $2001.L,D0", {0x3039, 0x0000, 0x2001}, 0x2000, 0x3000, 0x2001, READ, 6, 8, 0, 0, KEEP, 0},
    // MOVE.L write, register source
    {"MOVE.L D2,(A0)", {0x2082}, 0x2001, 0x3000, 0x2001, WRITE, 4, 0, 0, 0, KEEP, 0},
    {"MOVE.L D2,(A0)+", {0x20c2}, 0x2001, 0x3000, 0x2001, WRITE, 4, 0, 0, 0, KEEP, 0},
    {"MOVE.L D2,-(A0)", {0x2102}, 0x2001, 0x3000, 0x1fff, WRITE, 4, 4, 0, 0, REG_ALL, 0},
    {"MOVE.L D2,16(A0)", {0x2142, 0x0010}, 0x2001, 0x3000, 0x2011, WRITE, 4, 4, 0, 0, REG_HIGH, 0},
    {"MOVE.L D2,0(A0,D3.W)", {0x2182, 0x3000}, 0x2001, 0x3000, 0x2001, WRITE, 4, 6, 0, 0, REG_HIGH, 0},
    {"MOVE.L D2,$2001.W", {0x21c2, 0x2001}, 0x2000, 0x3000, 0x2001, WRITE, 4, 4, 0, 0, REG_ALL, 0},
    {"MOVE.L D2,$2001.L", {0x23c2, 0x0000, 0x2001}, 0x2000, 0x3000, 0x2001, WRITE, 6, 8, 0, 0, REG_ALL, 0},
    {"MOVE.L #$8000,(A0)", {0x20bc, 0x0000, 0x8000}, 0x2001, 0x3000, 0x2001, WRITE, 8, 8, 0, 0, KEEP, 0},
    // MOVE.L write, memory source
    {"MOVE.L (A2),(A0)", {0x2092}, 0x2001, 0x3000, 0x2001, WRITE, 4, 8, 0, 0, MEM_LOW, 0},
    {"MOVE.L (A2),(A0)+", {0x20d2}, 0x2001, 0x3000, 0x2001, WRITE, 4, 8, 0, 0, MEM_LOW, 0},
    {"MOVE.L (A2),-(A0)", {0x2112}, 0x2001, 0x3000, 0x1fff, WRITE, 4, 12, 0, 0, MEM_HIGH, 0},
    {"MOVE.L (A2),16(A0)", {0x2152, 0x0010}, 0x2001, 0x3000, 0x2011, WRITE, 4, 12, 0, 0, MEM_HIGH, 0},
    {"MOVE.L (A2),$2001.W", {0x21d2, 0x2001}, 0x2000, 0x3000, 0x2001, WRITE, 4, 12, 0, 0, MEM_HIGH, 0},
    {"MOVE.L (A2),$2001.L", {0x23d2, 0x0000, 0x2001}, 0x2000, 0x3000, 0x2001, WRITE, 4, 12, 0, 0, MEM_LOW, 0},
    // CMPM, ADDX, MOVEM (stacked PC: start + 4, plus the extension words read)
    {"CMPM.W (A0)+,(A1)+ Ay", {0xb348}, 0x2001, 0x3001, 0x2001, READ, 4, 0, 2, 0, KEEP, 0},
    {"CMPM.L (A0)+,(A1)+ Ay", {0xb388}, 0x2001, 0x3001, 0x2001, READ, 4, 0, 2, 0, KEEP, 0},
    {"CMPM.W (A0)+,(A1)+ Ax", {0xb348}, 0x2000, 0x3001, 0x3001, READ, 4, 4, 2, 0, KEEP, 0},
    {"CMPM.L (A0)+,(A1)+ Ax", {0xb388}, 0x2000, 0x3001, 0x3001, READ, 4, 8, 4, 0, KEEP, 0},
    {"ADDX.W -(A0),-(A1) Ay", {0xd348}, 0x2001, 0x3001, 0x1fff, READ, 4, 2, -2, 0, KEEP, 0},
    {"ADDX.L -(A0),-(A1) Ay", {0xd388}, 0x2001, 0x3001, 0x1fff, READ, 4, 2, 0, 0, KEEP, 0},
    {"ADDX.L -(A0),-(A1) Ax", {0xd388}, 0x2000, 0x3001, 0x2fff, READ, 4, 10, -4, 0, KEEP, 0},
    {"SUBX.W -(A0),-(A1) Ay", {0x9348}, 0x2001, 0x3001, 0x1fff, READ, 4, 2, -2, 0, KEEP, 0},
    {"SUBX.L -(A0),-(A1) Ay", {0x9388}, 0x2001, 0x3001, 0x1fff, READ, 4, 2, 0, 0, KEEP, 0},
    {"SUBX.L -(A0),-(A1) Ax", {0x9388}, 0x2000, 0x3001, 0x2fff, READ, 4, 10, -4, 0, KEEP, 0},
    {"MOVEM.W (A0)+,D0-D1", {0x4c98, 0x0003}, 0x2001, 0x3000, 0x2001, READ, 6, 4, 0, 0, KEEP, 0},
    {"MOVEM.L (A0)+,D0-D1", {0x4cd8, 0x0003}, 0x2001, 0x3000, 0x2001, READ, 6, 4, 0, 0, KEEP, 0},
    {"MOVEM.L D0,-(A0)", {0x48e0, 0x8000}, 0x2001, 0x3000, 0x1fff, WRITE, 6, 4, 0, 0, KEEP, 0},
    // branches
    {"BRA.S *+5", {0x6003}, 0x2000, 0x3000, 0x1005, PROG, 2, 2, 0, 0, KEEP, 0},
    {"BRA.W *+5", {0x6000, 0x0003}, 0x2000, 0x3000, 0x1005, PROG, 2, 2, 0, 0, KEEP, 0},
    {"BCS.S *+5", {0x6503}, 0x2000, 0x3000, 0x1005, PROG, 2, 2, 0, 0, KEEP, 0},
    {"BSR.S *+5", {0x6103}, 0x2000, 0x3000, 0x1005, PROG, 5, 10, 0, 0, KEEP, PC + 2},
    {"BSR.W *+5", {0x6100, 0x0003}, 0x2000, 0x3000, 0x1005, PROG, 5, 10, 0, 0, KEEP, PC + 4},
    {"DBF D0,*+5", {0x51c8, 0x0003}, 0x2000, 0x3000, 0x1005, PROG, 4, 2, 0, 0, KEEP, 0},
    {"JMP (A0)", {0x4ed0}, 0x2001, 0x3000, 0x2001, PROG, 2, 0, 0, 0, KEEP, 0},
    {"JSR (A0)", {0x4e90}, 0x2001, 0x3000, 0x2001, PROG, 2, 0, 0, 0, KEEP, 0},
    {"JSR 16(A0)", {0x4ea8, 0x0010}, 0x2001, 0x3000, 0x2011, PROG, 4, 2, 0, 0, KEEP, 0},
};

Mem mem, want;
m68k::Cpu cpu(&mem);

// Fills memory with NOP and points vector v to HANDLER + v * 0x10
void init() {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.w16(a, NOP);
    for (uint32_t v = 2; v < 256; v++) mem.w32(v * 4, HANDLER + v * 0x10);
    mem.w32(0x2800, 0x00008001); // (A2)
    mem.w16(ENTRY, ENTRY0);
    mem.w16(ENTRY + 2, ENTRY1);
}

m68k::Registers start(uint16_t sr, uint32_t pc = PC) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = 0x11220005;
    r.d[1] = 0x55667788;
    r.d[2] = 0x00008000;
    r.a[0] = 0x2000;
    r.a[1] = 0x3000;
    r.a[2] = 0x2800;
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = pc;
    r.prefetch[0] = mem.r16(pc & ~1u);
    r.prefetch[1] = mem.r16((pc & ~1u) + 2);
    return r;
}

// A group 0 frame. Status word: the upper 11 bits are IR (not defined by the manual), bit 4 = read, bit 3 = I/N,
// bits 2-0 = FC
void frame(uint32_t sp, uint16_t ir, int low, uint32_t addr, uint16_t sr, uint32_t pc) {
    want.w16(sp, (uint16_t)((ir & 0xffe0) | low));
    want.w32(sp + 2, addr);
    want.w16(sp + 6, ir);
    want.w16(sp + 8, sr);
    want.w32(sp + 10, pc);
}

void compareMemory(const char* name) {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) {
        if (mem.r16(a) != want.r16(a))
            printf("  %s: memory %04x: got %04x, want %04x\n", name, (unsigned)a, mem.r16(a), want.r16(a)), failures++;
    }
}

void compare(const char* name, const m68k::Registers& e) {
    m68k::Registers r;
    cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) CHECK_EQ(name, r.d[i], e.d[i]);
    for (int i = 0; i < 7; i++) CHECK_EQ(name, r.a[i], e.a[i]);
    CHECK_EQ(name, r.usp, e.usp);
    CHECK_EQ(name, r.ssp, e.ssp);
    CHECK_EQ(name, r.sr, e.sr);
    CHECK_EQ(name, r.pc, e.pc);
    CHECK_EQ(name, r.prefetch[0], e.prefetch[0]);
    CHECK_EQ(name, r.prefetch[1], e.prefetch[1]);
    compareMemory(name);
}

// The state on entry to the address error handler
void enterHandler(m68k::Registers& e, int ccr) {
    e.sr = (uint16_t)(0x2000 | (e.sr & 0x0700) | ccr);
    e.pc = ENTRY;
    e.prefetch[0] = ENTRY0;
    e.prefetch[1] = ENTRY1;
}

const char* label(const char* name, int mode) {
    static char buf[80];
    snprintf(buf, sizeof buf, "%s [S=%d T=%d]", name, mode & 1, mode >> 1);
    return buf;
}

// ir is the stacked instruction word
void runCase(const Case& c, uint16_t ir) {
    for (int mode = 0; mode < 4; mode++) {
        const bool super = (mode & 1) != 0;
        const uint16_t sr = (uint16_t)((super ? 0x2000 : 0) | (mode & 2 ? 0x8000 : 0) | 0x0300 | KEEP);
        init();
        for (int i = 0; i < 3; i++) mem.w16(PC + 2 * i, c.code[i]);
        const char* name = label(c.name, mode);
        m68k::Registers r = start(sr);
        r.a[0] = c.a0;
        r.a[1] = c.a1;
        cpu.setRegisters(r);
        want = mem;
        if (c.ret) {
            uint32_t& sp = super ? r.ssp : r.usp;
            sp -= 4;
            want.w32(sp, c.ret);
        }
        r.a[0] += (uint32_t)c.a0Diff;
        r.a[1] += (uint32_t)c.a1Diff;
        r.ssp -= 14;
        const int fc = (c.access == PROG ? 2 : 1) | (super ? 4 : 0);
        const uint16_t oldSr = (uint16_t)((sr & 0xff00) | c.ccr);
        frame(r.ssp, ir, (c.access == WRITE ? 0 : 0x10) | fc, c.addr, oldSr, PC + c.pc);
        CHECK_EQ(name, cpu.step(), c.cycles + 58);
        enterHandler(r, c.ccr);
        compare(name, r);
    }
}

// A MOVE.W write to -(An) stacks the next instruction, already prefetched, as IR
void testMoveWordPredecrement() {
    // flags of the word 8000: N only
    const Case c = {"MOVE.W D2,-(A0)", {0x3102, 0x5341}, 0x2001, 0x3000, 0x1fff, WRITE, 4, 4, -2, 0, 0x18, 0};
    runCase(c, 0x5341);
}

// All 256 BRA and BSR opcodes with an odd 8-bit displacement. instruction_test leaves them out
int testShortBranches() {
    int count = 0;
    for (int sub = 0; sub < 2; sub++) {
        for (int disp = -127; disp <= 127; disp += 2) {
            const uint32_t target = PC + 2 + (uint32_t)disp;
            Case c = {"", {(uint16_t)((sub ? 0x6100 : 0x6000) | (disp & 0xff))}, 0x2000, 0x3000, target, PROG,
                      sub ? target - PC : 2, sub ? 10 : 2, 0, 0, KEEP, sub ? PC + 2 : 0};
            char name[32];
            snprintf(name, sizeof name, "%s.S %d", sub ? "BSR" : "BRA", disp);
            c.name = name;
            runCase(c, c.code[0]);
            count++;
        }
    }
    return count;
}

// RTS, RTR, RTE with an odd return address: the stack moves by what was read, the stacked PC is the start + 2.
// RTR has already changed the CCR and RTE the SR
void testReturn() {
    for (int kind = 0; kind < 3; kind++) {
        for (int mode = 0; mode < 4; mode++) {
            const bool super = (mode & 1) != 0;
            if (kind == 2 && !super) continue; // RTE is privileged
            const uint16_t kCode[] = {0x4e75, 0x4e77, 0x4e73};
            const char* const kNames[] = {"RTS", "RTR", "RTE"};
            const uint16_t sr = (uint16_t)((super ? 0x2000 : 0) | (mode & 2 ? 0x8000 : 0) | 0x0300 | KEEP);
            const uint16_t popped = 0x2504;
            init();
            mem.w16(PC, kCode[kind]);
            m68k::Registers r = start(sr);
            uint32_t& sp = super ? r.ssp : r.usp;
            if (kind) mem.w16(sp, popped);
            mem.w32(sp + (kind ? 2 : 0), 0x2001);
            cpu.setRegisters(r);
            want = mem;
            sp += kind ? 6 : 4;
            r.ssp -= 14;
            const uint16_t newSr = kind == 0 ? sr : kind == 1 ? (uint16_t)((sr & 0xff00) | (popped & 0xff)) : popped;
            frame(r.ssp, kCode[kind], 0x10 | (super ? 6 : 2), 0x2001, newSr, PC + 2);
            const char* name = label(kNames[kind], mode);
            CHECK_EQ(name, cpu.step(), (kind ? 12 : 8) + 58);
            r.sr = newSr;
            enterHandler(r, newSr & 0x1f);
            compare(name, r);
        }
    }
}

// Odd exception vector: address error after the exception frame is pushed. Stacked PC = vector - 4, I/N = 1
void testOddVector() {
    for (int mode = 0; mode < 4; mode++) {
        const uint16_t sr = (uint16_t)((mode & 1 ? 0x2300 : 0x0300) | (mode & 2 ? 0x8000 : 0) | KEEP);
        const char* name = label("TRAP, odd vector", mode);
        init();
        mem.w16(PC, 0x4e40); // TRAP #0
        mem.w32(32 * 4, 0x5001);
        m68k::Registers r = start(sr);
        cpu.setRegisters(r);
        want = mem;
        r.ssp -= 6;
        want.w16(r.ssp, sr);
        want.w32(r.ssp + 2, PC + 2);
        r.ssp -= 14;
        frame(r.ssp, 0x4e40, 0x10 | 0x08 | 6, 0x5001, (uint16_t)(0x2300 | KEEP), 0x5001 - 4);
        // 24 of TRAP's 34 cycles: all but the 2 prefetches after the vector read and the 2 idle between them
        CHECK_EQ(name, cpu.step(), 24 + 58);
        enterHandler(r, KEEP);
        compare(name, r);
    }

    // Odd address error vector: a double fault after the first frame is pushed
    init();
    mem.w16(PC, 0x3010); // MOVE.W (A0),D0
    mem.w32(3 * 4, 0x5001);
    m68k::Registers r = start(0x2700);
    r.a[0] = 0x2001;
    cpu.setRegisters(r);
    want = mem;
    frame(SSP - 14, 0x3010, 0x10 | 5, 0x2001, 0x2700, PC + 2);
    cpu.step();
    CHECK_EQ("odd address error vector", cpu.halted(), true);
    cpu.getRegisters(r);
    CHECK_EQ("odd address error vector", r.ssp, SSP - 14);
    compareMemory("odd address error vector");
}

// An odd PC set by the caller: address error on the next prefetch. The stacked PC is not defined, so not checked
void testOddPc() {
    init();
    cpu.setRegisters(start(0x2700, PC + 1)); // NOP
    CHECK_EQ("odd PC", cpu.step(), 58);
    m68k::Registers r;
    cpu.getRegisters(r);
    CHECK_EQ("odd PC", r.pc, ENTRY);
    CHECK_EQ("odd PC", r.ssp, SSP - 14);
    CHECK_EQ("odd PC", mem.r16(r.ssp), (NOP & 0xffe0) | 0x16);
    CHECK_EQ("odd PC", mem.r16(r.ssp + 2), 0);
    CHECK_EQ("odd PC", mem.r16(r.ssp + 4), PC + 1 + 4); // the word that the NOP's prefetch reads
    CHECK_EQ("odd PC", mem.r16(r.ssp + 6), NOP);
    CHECK_EQ("odd PC", mem.r16(r.ssp + 8), 0x2700);
}

} // namespace

int main() {
    int cases = 0;
    for (const Case& c : kCases) {
        runCase(c, c.code[0]);
        cases++;
    }
    CHECK_EQ("BRA.S and BSR.S", testShortBranches(), 256);
    testMoveWordPredecrement();
    testReturn();
    testOddVector();
    testOddPc();
    printf("%d instructions, and all BRA.S / BSR.S to an odd address\n%s (%d failures)\n", cases + 4, failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
