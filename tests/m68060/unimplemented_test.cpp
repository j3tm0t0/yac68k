// The integer instructions that the MC68060 leaves to software (vector 61), LPSTOP (M14.2), PULSE and HALT (#299).
//
// Sources:
// - UM: M68060 User's Manual (M68060UM/AD, Rev. 1): 7-9 (misaligned operands), 7-31 (CAS2, misaligned CAS), 7-38
//   (LPSTOP broadcast cycle), 8-8 (vector 61), 8-10, 8-11 (trace of LPSTOP), Table 8-3 (priorities), C-4, C-5 (the list
//   of the instructions), D-19, D-20 (LPSTOP), 9-30 (PULSE, HALT)
// - PRM: M68000 Family Programmer's Reference Manual: encodings, addressing modes and results of the instructions
//
// Choices, where the manual is silent:
// - An addressing mode that an instruction lacks is an illegal instruction, vector 4, also for the instructions of
//   vector 61: Table 8-3 has 2.2 before 2.5.
// - LPSTOP that would clear S makes no broadcast cycle: Table 8-3 has the privilege violation "before the instruction
//   is executed" (D-19 has only: "caused by attempting to clear the S-bit").
// - $F800 without $01C0 is no instruction of the 68060: line F, vector 11, also in user mode (Table 8-3: 2.1 before
//   2.3).
// - The broadcast cycle ends the same way whether the Bus answers, does not, or calls busError() (7-38: "either TA or
//   TEA").
// - A misaligned CAS with a memory indirect mode has read the pointer: the address is known only then.
// - PULSE only drives the PSTx pins, which a Bus does not see: it does what NOP does, in both modes, in 1 clock of
//   the pOEP without NOP's synchronization (the clocks of EXG D0,D0; README). HALT in supervisor mode would wait for the debug port, which the
//   core does not have: the illegal instruction exception, vector 4.
//
// Clocks: they must not depend on the instruction before (testTime()); LPSTOP takes those that the README says.
//
// Written without reading the core.
#include "model_bus.h"

namespace {

using namespace m68060_test;

Mem mem;
m68k::Cpu cpu(&mem);
Storage storage;

uint32_t pcOf() { return cpu.pc(); }
bool sameRegisters(const Registers& a, const Registers& b) {
    return memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 && a.usp == b.usp;
}

const uint16_t kSr[] = {0x2700, 0x0015, 0xa01f, 0x900a}; // both modes, with T, M and condition codes

// One step takes the exception and changes nothing else: frame $0 with the address of the instruction, no access but
// the frame and the vector, no cycle in CPU space, no locked sequence, no interrupt before the handler
void checkUntouched(const char* name, uint16_t sr, int vector) {
    Registers before, after;
    cpu.getRegisters(before);
    mem.locks = mem.unlocks = 0;
    cpu.step();
    cpu.getRegisters(after);
    if (!checkFrame(name, cpu, mem, SSP - 8, 0, vector, sr, CODE)) return;
    checkHandlerSr(name, cpu, sr);
    checkStacking(mem, name, SSP - 8, 8, vector);
    expect(name, "D0-D7, A0-A6 or the USP changed", sameRegisters(before, after));
    check(name, "CPU space cycles", (unsigned long long)(mem.cpuReads + mem.cpuWrites), 0);
    check(name, "busLock() calls", (unsigned long long)(mem.locks + mem.unlocks), 0);
    expect(name, "an interrupt can come before the handler's first instruction", held(cpu));
}

void takes(const uint16_t* words, int n, int vector, bool odd = false) {
    for (uint16_t sr : kSr) {
        char name[96];
        snprintf(name, sizeof name, "%04x %04x %04x, SR %04x%s", words[0], words[1], n > 2 ? words[2] : 0, sr,
                 odd ? ", odd An" : "");
        program(mem, words, n);
        start(cpu, mem, sr, odd);
        checkUntouched(name, sr, vector);
        cpu.step();
        check(name, "PC after the handler's first instruction (no trace)", pcOf(), handler(vector) + 2);
        mem.undo();
    }
}
void takes(uint16_t op, uint16_t ext, uint16_t more, int vector, bool odd = false) {
    const uint16_t w[] = {op, ext, more, more, more, more};
    takes(w, 6, vector, odd);
}

// The 64 forms of an effective address
bool valid(int ea) { return ea < 0x3d; }
bool dataMode(int ea) { return valid(ea) && (ea >> 3) != 1; }
bool control(int ea) {
    const int mode = ea >> 3;
    return valid(ea) && ea != 0x3c && (mode == 2 || mode >= 5);
}

// ---- Vector 61 ----

void testForms() {
    fill(mem);
    // MOVEP: Dx, W and L, both directions, Ay
    for (unsigned op = 0x0108; op <= 0x0fcf; op++)
        if ((op & 0xf138) == 0x0108)
            for (int odd = 0; odd < 2; odd++) takes((uint16_t)op, 0x0011, NOP, 61, odd != 0);
    for (int ea = 0; ea < 64; ea++) {
        // CMP2, CHK2 (bit 11) .B .W .L with a control mode, Dn or An; the word after it is a displacement of 0, a brief
        // extension word with D0 or an address
        for (unsigned size = 0; size < 3; size++) {
            const uint16_t op = (uint16_t)(0x00c0 | size << 9 | (unsigned)ea);
            if (!control(ea)) {
                takes(op, 0x1000, 0, 4);
                continue;
            }
            const uint16_t kExt[] = {0x0000, 0x1000, 0x7800, 0x9800, 0xf000};
            for (uint16_t ext : kExt) takes(op, ext, 0, 61);
        }
        // MULU, MULS, DIVU, DIVS: bit 10 is 64 bits, also with Dh = Dl or Dr = Dq
        for (unsigned div = 0; div < 2; div++) {
            const uint16_t op = (uint16_t)(0x4c00 | div << 6 | (unsigned)ea);
            const uint16_t kExt[] = {0x1402, 0x1c02, 0x2402, 0x7c07, 0x0400};
            for (uint16_t ext : kExt) takes(op, ext, 0, dataMode(ea) ? 61 : 4); // a divisor 0 is not looked at
        }
    }
    // CAS2.W, CAS2.L: aligned or not, Dn or An, also twice the same address
    const uint16_t kCas2[][2] = {{0x8081, 0x9102}, {0x8000, 0x8000}, {0x1081, 0x2102}, {0xf1c7, 0x6083}};
    for (int odd = 0; odd < 2; odd++)
        for (const auto& e : kCas2)
            for (int l = 0; l < 2; l++) {
                const uint16_t w[] = {(uint16_t)(l ? 0x0efc : 0x0cfc), e[0], e[1], NOP};
                takes(w, 4, 61, odd != 0);
            }
}

// CAS.W and CAS.L take vector 61 if the address is no multiple of the size, CAS.B never
void testCas() {
    fill(mem);
    const struct {
        const char* name;
        int ea;          // mode and register, A1
        uint16_t ext[2]; // after the word with Dc and Du
        int32_t at;      // the operand - A1 (for the absolute modes: the operand); without -(An)'s size
        bool indirect;   // through a pointer at A1 + 8
    } kModes[] = {
        {"(A1)", 0x11, {0, 0}, 0, false},          {"(A1)+", 0x19, {0, 0}, 0, false},
        {"-(A1)", 0x21, {0, 0}, 0, false},         {"(4,A1)", 0x29, {4, 0}, 4, false},
        {"(3,A1)", 0x29, {3, 0}, 3, false},        {"(2,A1,D0.W)", 0x31, {0x0002, 0}, 0x42, false},
        {"(1,A1,D0.L)", 0x31, {0x0801, 0}, 0x41, false}, {"$3200.W", 0x38, {0x3200, 0}, 0x3200, false},
        {"$3201.W", 0x38, {0x3201, 0}, 0x3201, false},   {"$3202.L", 0x39, {0, 0x3202}, 0x3202, false},
        {"([8,A1])", 0x31, {0x0161, 8}, 0, true},
    };
    const uint32_t A1 = 0x3100;
    for (int s = 0; s < 3; s++)
        for (uint32_t low = 0; low < 4; low++)
            for (const auto& k : kModes)
                for (int match = 0; match < 2; match++)
                    for (uint16_t sr : kSr) {
                        const int size = 1 << s;
                        const uint16_t w[] = {(uint16_t)(0x08c0 | (s + 1) << 9 | k.ea), 0x0081, k.ext[0], k.ext[1]};
                        const bool post = k.ea >> 3 == 3, pre = k.ea >> 3 == 4;
                        const uint32_t a1 = A1 + (k.indirect ? 0 : low);
                        uint32_t at = k.ea >= 0x38 ? (uint32_t)k.at : a1 + (uint32_t)k.at - (pre ? (uint32_t)size : 0);
                        if (k.indirect) at = 0x3300 + low;
                        char name[96];
                        snprintf(name, sizeof name, "CAS.%c D1,D2,%s, A1 = %x, operand %x, SR %04x", "BWL"[s], k.name,
                                 (unsigned)a1, (unsigned)at, sr);
                        const uint32_t mask = size == 4 ? 0xffffffff : (1u << (8 * size)) - 1;
                        // Bits 5-3 of the extension word are 0, 8-6 Du = D2, 2-0 Dc = D1
                        program(mem, w, 4);
                        const uint32_t value = 0xa1b2c3d4 & mask;
                        mem.put(at, size, value);
                        if (k.indirect) mem.put(A1 + 8, 4, at);
                        start(cpu, mem, sr);
                        Registers r;
                        cpu.getRegisters(r);
                        r.a[1] = a1;
                        r.d[1] = match ? 0xa1b2c3d4 & mask : 0x11111111;
                        r.d[2] = 0x55667788;
                        cpu.setRegisters(r);
                        if (at & ((uint32_t)size - 1)) {
                            cpu.getRegisters(r);
                            mem.locks = mem.unlocks = 0;
                            cpu.step();
                            Registers after;
                            cpu.getRegisters(after);
                            if (checkFrame(name, cpu, mem, SSP - 8, 0, 61, sr, CODE)) {
                                checkHandlerSr(name, cpu, sr);
                                expect(name, "D0-D7, A0-A6 or the USP changed", sameRegisters(r, after));
                                check(name, "busLock() calls", (unsigned long long)(mem.locks + mem.unlocks), 0);
                                check(name, "the operand", mem.get(at, size), value);
                                int first = 0; // the pointer
                                if (k.indirect)
                                    while (first < mem.count && mem.log[first].kind == 'r' &&
                                           mem.log[first].addr >= A1 + 8 && mem.log[first].addr < A1 + 12)
                                        first++;
                                checkStacking(mem, name, SSP - 8, 8, 61, first);
                            }
                        } else if (!(sr & T)) {
                            cpu.step();
                            Registers after;
                            cpu.getRegisters(after);
                            const int words = k.ea < 0x28 ? 2 : k.ea == 0x39 || k.indirect ? 4 : 3;
                            check(name, "PC", after.pc, CODE + 2 * (uint32_t)words);
                            check(name, "the operand", mem.get(at, size), match ? 0x55667788 & mask : value);
                            check(name, "Z", after.sr & 4, match ? 4 : 0);
                            check(name, "D1", after.d[1], (r.d[1] & ~mask) | value);
                            check(name, "A1", after.a[1], a1 + (post ? (uint32_t)size : pre ? 0 - (uint32_t)size : 0));
                            expect(name, "no locked sequence", mem.locks == mem.unlocks && mem.locks > 0);
                        }
                        mem.locks = mem.unlocks = 0;
                        mem.undo();
                    }
}

// The neighbours of the 64-bit forms run
void testNeighbours() {
    fill(mem);
    const struct {
        const char* name;
        uint16_t op, ext;
        uint32_t d1, d2, source; // before; the source is at (A0)
        uint32_t r1, r2;         // D1 and D2 after
        uint8_t v;               // V after
    } kCases[] = {
        {"MULU.L (A0),D1", 0x4c10, 0x1000, 0x10000, 7, 0x1234, 0x12340000, 7, 0},
        {"MULU.L (A0),D1, overflow", 0x4c10, 0x1000, 0x10000, 7, 0x12345, 0x23450000, 7, 2},
        {"MULS.L (A0),D1", 0x4c10, 0x1800, 0xfffffffe, 7, 3, 0xfffffffa, 7, 0},
        {"DIVU.L (A0),D1", 0x4c50, 0x1001, 100, 7, 7, 14, 7, 0},
        {"DIVS.L (A0),D1", 0x4c50, 0x1801, (uint32_t)-100, 7, 7, (uint32_t)-14, 7, 0},
        {"DIVUL.L (A0),D2:D1", 0x4c50, 0x1002, 100, 7, 7, 14, 2, 0},
        {"DIVSL.L (A0),D2:D1", 0x4c50, 0x1802, (uint32_t)-100, 7, 7, (uint32_t)-14, (uint32_t)-2, 0},
    };
    for (const auto& k : kCases)
        for (int user = 0; user < 2; user++) {
            program(mem, k.op, k.ext);
            mem.put(0x3000, 4, k.source);
            start(cpu, mem, user ? 0 : 0x2000);
            Registers r;
            cpu.getRegisters(r);
            r.d[1] = k.d1;
            r.d[2] = k.d2;
            cpu.setRegisters(r);
            cpu.step();
            cpu.getRegisters(r);
            check(k.name, "PC", r.pc, CODE + 4);
            check(k.name, "D1", r.d[1], k.r1);
            check(k.name, "D2", r.d[2], k.r2);
            check(k.name, "V", r.sr & 2, k.v);
            mem.undo();
        }
    // A divisor of 0 with 32 bits: vector 5
    program(mem, 0x4c50, 0x1001);
    mem.put(0x3000, 4, 0);
    start(cpu, mem, 0x2000);
    cpu.step();
    check("DIVU.L by 0", "vector", (unsigned long long)vectorOf(pcOf()), 5);
    mem.undo();
}

// ---- LPSTOP (UM D-19, 7-38) ----

const uint32_t BROADCAST = 0xfffffffe;

void lpstop(uint16_t imm, uint16_t second = 0x01c0) {
    const uint16_t w[] = {0xf800, second, imm, NOP, NOP};
    program(mem, w, 5);
}
void checkBroadcast(const char* name, uint16_t imm) {
    check(name, "CPU space reads", (unsigned long long)mem.cpuReads, 0);
    if (!check(name, "broadcast cycles", (unsigned long long)mem.cpuWrites, 1)) return;
    check(name, "broadcast cycle: address", mem.cpuWrite.addr, BROADCAST);
    check(name, "broadcast cycle: size", (unsigned long long)mem.cpuWrite.size, 2);
    check(name, "broadcast cycle: data", mem.cpuWrite.value & 0xffff, imm);
}
// Stopped at CODE with the SR of the immediate, whose bits that the SR lacks read 0
void checkStopped(const char* name, uint16_t imm) {
    Registers r;
    cpu.getRegisters(r);
    expect(name, "not stopped", cpu.stopped());
    check(name, "SR", r.sr, imm & SR_BITS);
    check(name, "PC while stopped", r.pc, CODE);
    check(name, "prefetch words while stopped", (unsigned long long)r.prefetch[0] << 16 | r.prefetch[1], 0xf80001c0);
    check(name, "SSP", r.ssp, SSP);
}

void testStop() {
    fill(mem);
    mem.cpu = &cpu;
    const uint16_t kImm[] = {0x2000, 0x2700, 0x3315, 0xffff, 0xa000, 0x600a};
    for (uint16_t imm : kImm)
        for (int end = 0; end < 3; end++) { // the cycle is answered, is not, ends with a bus error
            char name[64];
            snprintf(name, sizeof name, "LPSTOP #$%04x, answer %d", imm, end);
            lpstop(imm);
            start(cpu, mem, 0x270a);
            mem.answer = end == 0;
            mem.fail = end == 2;
            Registers before, after;
            cpu.getRegisters(before);
            cpu.step();
            checkBroadcast(name, imm);
            checkStopped(name, imm);
            check(name, "accesses in data space", (unsigned long long)mem.count, 0);
            cpu.getRegisters(after);
            expect(name, "registers changed", sameRegisters(before, after));
            for (int i = 0; i < 3; i++) cpu.step();
            checkStopped(name, imm); // T of the immediate alone gives no trace
            checkBroadcast(name, imm);
            mem.answer = mem.fail = false;
            // An interrupt at the mask is ignored, one above it ends the stop (level 7 always)
            const int mask = imm >> 8 & 7;
            if (mask && mask < 7) {
                cpu.setIPL(mask);
                cpu.step();
                checkStopped(name, imm);
            }
            const int level = mask < 7 ? mask + 1 : 7;
            cpu.setIPL(level);
            cpu.step();
            expect(name, "still stopped", !cpu.stopped());
            checkFrame(name, cpu, mem, SSP - 8, 0, 24 + level, imm & SR_BITS, CODE + 6);
            cpu.getRegisters(after);
            check(name, "SR in the handler", after.sr, (uint16_t)(S | level << 8 | (imm & 0x1f)));
            check(name, "acknowledge cycles", (unsigned long long)mem.acks, 1);
            mem.undo();
        }
    {
        const char* name = "LPSTOP, an interrupt, RTE";
        lpstop(0x2000);
        mem.put(handler(26), 2, RTE);
        start(cpu, mem, 0x2700);
        cpu.setIPL(2); // waits already: masked until LPSTOP loads the SR
        cpu.step();
        checkBroadcast(name, 0x2000);
        for (int i = 0; i < 4 && pcOf() != CODE + 6; i++) cpu.step();
        check(name, "acknowledge cycles", (unsigned long long)mem.acks, 1);
        check(name, "PC", pcOf(), CODE + 6);
        expect(name, "stopped again", !cpu.stopped());
        checkBroadcast(name, 0x2000);
        mem.undo();
    }
    {
        // As the first instruction of a handler it runs before the interrupt (UM 8-3)
        const char* name = "LPSTOP as the first instruction of a handler";
        const uint16_t w[] = {0x4e40, NOP};
        program(mem, w, 2);
        mem.put(handler(32), 4, 0xf80001c0);
        mem.put(handler(32) + 4, 2, 0x2000);
        start(cpu, mem, 0x2700);
        cpu.setIPL(4);
        cpu.step();
        check(name, "PC", pcOf(), handler(32));
        cpu.step();
        checkBroadcast(name, 0x2000);
        if (cpu.stopped()) cpu.step();
        checkFrame(name, cpu, mem, SSP - 16, 0, 28, 0x2000, handler(32) + 6);
        mem.undo();
    }
    {
        const char* name = "LPSTOP, reset";
        lpstop(0x2000);
        start(cpu, mem, 0x2700);
        cpu.step();
        expect(name, "not stopped", cpu.stopped());
        cpu.reset();
        expect(name, "stopped after reset", !cpu.stopped());
        check(name, "PC", pcOf(), CODE);
        mem.undo();
    }
    mem.cpu = nullptr;
}

void testStopExceptions() {
    fill(mem);
    // Before the cycle: user mode, and S clear in the immediate, traced or not
    const struct {
        const char* name;
        uint16_t sr, second, imm;
        int vector;
    } kCases[] = {
        {"LPSTOP in user mode", 0x0000, 0x01c0, 0x2000, 8},
        {"LPSTOP in user mode, S clear", 0x101f, 0x01c0, 0x0000, 8},
        {"LPSTOP in user mode, traced", 0x8000, 0x01c0, 0x2700, 8},
        {"LPSTOP, S clear", 0x2715, 0x01c0, 0x0700, 8},
        {"LPSTOP, S clear, all other bits set", 0x2700, 0x01c0, 0xdfff, 8},
        {"LPSTOP, S clear, traced", 0xb000, 0x01c0, 0x0000, 8},
        {"$F800 $0000", 0x2700, 0x0000, 0x2000, 11},
        {"$F800 $01C1", 0x2700, 0x01c1, 0x2000, 11},
        {"$F800 $81C0", 0xa700, 0x81c0, 0x2000, 11},
        {"$F800 $0000 in user mode", 0x0000, 0x0000, 0x2000, 11},
        {"$F800 $01C1 in user mode", 0x8000, 0x01c1, 0x2000, 11},
    };
    for (const auto& k : kCases) {
        lpstop(k.imm, k.second);
        start(cpu, mem, k.sr);
        checkUntouched(k.name, k.sr, k.vector);
        expect(k.name, "stopped", !cpu.stopped());
        cpu.step();
        check(k.name, "PC after the handler's first instruction (no trace)", pcOf(), handler(k.vector) + 2);
        mem.undo();
    }
    // Traced: the cycle, the SR, and the trace exception in place of the stop (UM 8-11)
    const uint16_t kImm[] = {0x2000, 0xb71f};
    for (uint16_t imm : kImm) {
        const char* name = "LPSTOP, traced";
        lpstop(imm);
        start(cpu, mem, 0xa700);
        cpu.step();
        checkBroadcast(name, imm);
        expect(name, "stopped", !cpu.stopped());
        checkFrame(name, cpu, mem, SSP - 12, 2, 9, imm, CODE + 6, CODE);
        checkHandlerSr(name, cpu, imm);
        cpu.step();
        check(name, "PC", pcOf(), handler(9) + 2);
        mem.undo();
    }
}

// README, "Registers": the state of a stopped Cpu in the get and set functions
void testStopState() {
    fill(mem);
    const char* name = "the saved state of LPSTOP";
    static Mem mem2;
    static m68k::Cpu second(&mem2);
    static Storage storage2;
    fill(mem2);
    expect(name, "set68060()", second.set68060(&storage2.unit, &storage2.fpu));
    lpstop(0x3200);
    start(cpu, mem, 0x2700);
    cpu.step();
    static CpuState st;
    cpu.saveState(st);
    if (!expect(name, "loadState() refused", second.loadState(st))) return;
    Registers a, b;
    cpu.getRegisters(a);
    second.getRegisters(b);
    expect(name, "not stopped", second.stopped());
    check(name, "PC", b.pc, CODE);
    expect(name, "registers", sameRegisters(a, b) && a.sr == b.sr && a.ssp == b.ssp &&
                                  a.prefetch[0] == b.prefetch[0] && a.prefetch[1] == b.prefetch[1]);
    second.step();
    expect(name, "does not stay stopped", second.stopped());
    second.setIPL(3);
    second.step();
    checkFrame(name, second, mem2, SSP - 8, 0, 27, 0x3200, CODE + 6);
    check(name, "broadcast cycles of the second Cpu", (unsigned long long)mem2.cpuWrites, 0);

    // The registers of a stopped Cpu run the instruction again
    name = "setRegisters() with the registers of LPSTOP";
    mem.cpuWrites = 0;
    cpu.setRegisters(a);
    expect(name, "stopped", !cpu.stopped());
    cpu.step();
    checkBroadcast(name, 0x3200);
    checkStopped(name, 0x3200);
    // STOP is not confused with it: 4 bytes, no cycle
    name = "STOP";
    const uint16_t w[] = {0x4e72, 0x2000, NOP};
    program(mem, w, 3);
    start(cpu, mem, 0x2700);
    cpu.step();
    cpu.getRegisters(a);
    expect(name, "not stopped", cpu.stopped());
    check(name, "PC while stopped", a.pc, CODE);
    check(name, "CPU space writes", (unsigned long long)mem.cpuWrites, 0);
    cpu.setIPL(1);
    cpu.step();
    checkFrame(name, cpu, mem, SSP - 8, 0, 25, 0x2000, CODE + 4);
    cpu.setIPL(0);
    mem.undo();
}

// ---- Time ----

// The same word at the same address takes the same clocks after any instruction of 4 bytes without a write, and also in a
// new Cpu that has loaded the state between the two. The clocks themselves (the rows of UM60 section 10, here with the
// caches off) are those of m68060_timing_rules_test
void testTime() {
    static Mem mem2;
    static Storage storage2;
    static const struct {
        const char* name;
        uint16_t words[2];
        int steps;
    } kBefore[] = {{"NOP", {NOP, NOP}, 2},
                   {"DIVS.L D1,D2", {0x4c41, 0x2802}, 1},
                   {"DIVU.L D1,D2", {0x4c41, 0x2002}, 1},
                   {"MULU.L D1,D2", {0x4c01, 0x2002}, 1},
                   {"MOVE.L (4,A0,D0.W),D3", {0x2630, 0x0004}, 1},
                   {"MOVE.L (A0,D0.W) in the full format,D3", {0x2630, 0x0110}, 1}};
    static const struct {
        const char* name;
        uint16_t words[4];
        bool lpstop;
    } kTimed[] = {{"DIVU.L, 64 bits", {0x4c41, 0x1402, NOP, NOP}, false},
                  {"DIVS.L, 64 bits", {0x4c41, 0x1c02, NOP, NOP}, false},
                  {"DIVU.L (4,A0,D0.W), 64 bits", {0x4c70, 0x1402, 0x0004, NOP}, false},
                  {"MULU.L, 64 bits", {0x4c01, 0x1402, NOP, NOP}, false},
                  {"MULS.L (4,A0,D0.W), 64 bits", {0x4c30, 0x1c02, 0x0004, NOP}, false},
                  {"CMP2.L (4,A0,D0.W)", {0x04f0, 0x1000, 0x0004, NOP}, false},
                  {"CHK2.L (4,A0,D0.W)", {0x04f0, 0x1800, 0x0004, NOP}, false},
                  {"CAS.L at an odd address", {0x0ee8, 0x0040, 0x0001, NOP}, false},
                  {"MOVEP.L", {0x0148, 0x0000, NOP, NOP}, false},
                  {"LPSTOP", {0xf800, 0x01c0, 0x2700, NOP}, true},
                  {"LPSTOP, S clear", {0xf800, 0x01c0, 0x0700, NOP}, false}};
    for (const auto& timed : kTimed) {
        unsigned long long want = 0;
        for (const auto& before : kBefore) {
            for (int loaded = 0; loaded < 2; loaded++) {
                char name[128];
                snprintf(name, sizeof name, "%s after %s%s", timed.name, before.name, loaded ? ", in a new Cpu" : "");
                fill(mem);
                program(mem, before.words, 2);
                for (int i = 0; i < 4; i++) mem.put(CODE + 4 + 2 * (uint32_t)i, 2, timed.words[i]);
                start(cpu, mem, 0x2000);
                for (int i = 0; i < before.steps; i++) cpu.step();
                check(name, "PC before it", pcOf(), CODE + 4);
                static CpuState st;
                cpu.saveState(st);
                m68k::Cpu fresh(&mem2);
                memcpy(mem2.m, mem.m, sizeof mem.m);
                if (!expect(name, "set68060()", fresh.set68060(&storage2.unit, &storage2.fpu)) ||
                    !expect(name, "loadState() refused", fresh.loadState(st)))
                    return;
                m68k::Cpu& c = loaded ? fresh : cpu;
                const unsigned long long from = c.cycles();
                c.step();
                const unsigned long long clocks = c.cycles() - from;
                expect(name, "stopped, or not", c.stopped() == timed.lpstop);
                if (!want) want = clocks;
                check(name, "clocks", clocks, want);
                mem.undo();
            }
        }
    }
}

// ---- PULSE and HALT (UM 9-30) ----

// PULSE in both modes: the registers, the memory, the accesses and the clocks of NOP, and the step after it (a trace
// with T1) the same. HALT: a privilege violation in user mode, the illegal instruction exception in supervisor mode
// (the choice above), in the clocks of ILLEGAL. On the 68060, 68LC060 and 68EC060
void testPulseHalt() {
    const Model chips[] = {Model::M68060, Model::M68LC060, Model::M68EC060};
    const char* const names[] = {"68060", "68LC060", "68EC060"};
    static Mem other; // the run of NOP
    fill(mem);
    fill(other);
    m68k::Cpu nop(&other);
    static Storage storage2;
    if (!expect("PULSE, HALT", "set68060(), NOP", nop.set68060(&storage2.unit, &storage2.fpu))) return;
    for (int i = 0; i < 3; i++) {
        if (!expect(names[i], "setModel()", cpu.setModel(chips[i]) && nop.setModel(chips[i]))) continue;
        for (uint16_t sr : kSr) {
            char name[96];
            snprintf(name, sizeof name, "%s: PULSE, SR %04x", names[i], sr);
            // As EXG D0,D0: 1 clock in the pOEP only, no synchronization (README: UM60 9-30, no row in section 10)
            const uint16_t pulse[] = {0x4acc, NOP, NOP, NOP}, nops[] = {0xc140, NOP, NOP, NOP};
            program(mem, pulse, 4);
            program(other, nops, 4);
            start(cpu, mem, sr);
            start(nop, other, sr);
            const int j0 = mem.jN, k0 = other.jN; // the writes of the program and start()
            for (int step = 0; step < 2; step++) {
                const unsigned long long a = cpu.cycles(), b = nop.cycles();
                cpu.step();
                nop.step();
                Registers ra, rb;
                cpu.getRegisters(ra);
                nop.getRegisters(rb);
                expect(name, "registers differ from EXG's",
                       sameRegisters(ra, rb) && ra.ssp == rb.ssp && ra.sr == rb.sr);
                check(name, step ? "PC, a step later" : "PC", ra.pc, rb.pc);
                check(name, "clocks: those of EXG D0,D0", cpu.cycles() - a, nop.cycles() - b);
                check(name, "data accesses", (unsigned long long)mem.count, (unsigned long long)other.count);
                check(name, "CPU space cycles", (unsigned long long)(mem.cpuReads + mem.cpuWrites), 0);
                bool same = mem.jN - j0 == other.jN - k0;
                for (int j = j0; j < mem.jN && same; j++) same = mem.m[mem.jAddr[j]] == other.m[mem.jAddr[j]];
                expect(name, "memory differs from EXG's", same);
            }
            expect(name, "halted or stopped", !cpu.halted() && !cpu.stopped());
            mem.undo();
            other.undo();

            snprintf(name, sizeof name, "%s: HALT, SR %04x", names[i], sr);
            const int vector = sr & S ? 4 : 8;
            program(mem, 0x4ac8, NOP);
            program(other, sr & S ? 0x4afc : 0x4e72, NOP); // ILLEGAL; STOP, privileged and synchronizing as HALT
            start(cpu, mem, sr);
            start(nop, other, sr);
            const unsigned long long a = cpu.cycles(), b = nop.cycles();
            checkUntouched(name, sr, vector);
            nop.step();
            check(name, sr & S ? "clocks: those of ILLEGAL" : "clocks: those of STOP's privilege violation",
                  cpu.cycles() - a, nop.cycles() - b);
            expect(name, "halted", !cpu.halted());
            cpu.step();
            check(name, "PC after the handler's first instruction", pcOf(), handler(vector) + 2);
            mem.undo();
            other.undo();
        }
    }
    expect("PULSE, HALT", "setModel(68060)", cpu.setModel(Model::M68060));
}

} // namespace

int main() {
    if (!has(Model::M68060)) {
        printf("FAILED: this build has no 68060\n");
        return 1;
    }
    if (!cpu.set68060(&storage.unit, &storage.fpu) || !cpu.setModel(Model::M68060)) {
        printf("FAILED: set68060() or setModel()\n");
        return 1;
    }
    cpu.reset();
    testForms();
    testCas();
    testNeighbours();
    testStop();
    testStopExceptions();
    testStopState();
    testTime();
    testPulseHalt();
    return summary();
}
