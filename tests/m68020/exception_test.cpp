// Tests of the MC68020's exception processing (M10.7): the stack frames of formats $0, $1 and $2, RTE from each of them
// and the format error, the trace modes T1 / T0, interrupts with M = 1 (a frame on the master stack and a throwaway
// frame on the interrupt stack), and the stack that SR selects.
//
// The expected values come from the MC68020/MC68EC020 User's Manual (UM), section 6, and the M68000 Family
// Programmer's Reference Manual (PRM). Bus error and address error frames ($A, $B) and the coprocessor frame ($9) are
// not tested here: they belong to M10.8 and M10.12.
//
// Not compared, as the manual leaves them open: the order and the size of the writes of a frame (UM 6-26), T1 T0 = 11
// (reserved, UM table 6-2), and S in the SR copy on the master stack for an interrupt with M = 1 (UM 6-17). Nor clocks.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 400) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}
bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 400) printf("  %s: %s\n", name, what);
    return false;
}

// ---- Memory layout ----

const uint32_t CODE = 0x1000, VBR = 0x4000, DATA = 0x8000;
const uint32_t USP = 0x30000, ISP = 0x20000, MSP = 0x28000; // all multiples of 4
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const int ILLEGAL = 4, ZERO_DIVIDE = 5, CHK = 6, TRAPCC = 7, PRIVILEGE = 8, TRACE = 9, LINE_A = 10, FORMAT_ERROR = 14;
const int AUTOVECTOR_3 = 27;

uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// ---- The bus: 1 MB, mirrored, 32-bit ports (Bus::portWidth() keeps its default) ----

struct Access {
    uint32_t addr;
    int size;
    bool write;
    int fc;
};

class Mem : public m68k::Bus {
public:
    uint8_t m[0x100000];
    Access log[1024];
    int count = 0;
    int acks = 0;
    int ackResult = -1; // autovector

    uint8_t& at(uint32_t a) { return m[a & 0xfffff]; }
    uint16_t r16(uint32_t a) { return (uint16_t)(at(a) << 8 | at(a + 1)); }
    uint32_t r32(uint32_t a) { return (uint32_t)r16(a) << 16 | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        at(a) = (uint8_t)(v >> 8);
        at(a + 1) = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    void note(uint32_t a, int size, bool write, int fc) {
        if (count < 1024) log[count++] = Access{a, size, write, fc};
    }
    uint8_t read8(uint32_t a, int fc) override {
        note(a, 1, false, fc);
        return at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        note(a, 2, false, fc);
        return r16(a);
    }
    uint32_t read32(uint32_t a, int fc) override {
        note(a, 4, false, fc);
        return r32(a);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        note(a, 1, true, fc);
        at(a) = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        note(a, 2, true, fc);
        w16(a, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        note(a, 4, true, fc);
        w32(a, v);
    }
    m68k::Cpu* cpu = nullptr;
    bool ackBusError = false; // a bus error in the acknowledge cycle
    int interruptAck(int) override {
        acks++;
        if (ackBusError) cpu->busError(0xfffffff6, false, 7);
        return ackResult;
    }
    // BKPT's breakpoint acknowledge (m68k.h): if bkptValid, the word to execute in place of BKPT
    bool bkptValid = false;
    uint16_t bkptWord = 0;
    uint32_t bkptAddress = 0xffffffff; // of the last cycle
    bool cpuSpaceRead(uint32_t a, int, uint32_t& value) override {
        bkptAddress = a;
        value = bkptWord;
        return bkptValid;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);

// ---- Setting up and reading the state ----

struct State {
    m68k::Registers r;
    m68k::ControlRegisters c;
};

State state() {
    State s;
    memset(&s, 0, sizeof s);
    cpu.getRegisters(s.r);
    cpu.getControlRegisters(s.c);
    return s;
}

// Memory: a pattern, the vectors at VBR, a handler of NOPs for each vector, the code at CODE followed by NOPs.
// Registers: SR as given, PC = CODE, USP, ISP and MSP as above (Registers::ssp is the one that M selects, README
// "CPU model"), D0 = 5, D1 = 0, D2 = $FFFF8000, D3 = 5, A0 = DATA.
void load(uint16_t sr, const uint16_t* code, int words) {
    // Filled once and copied: load() runs thousands of times, and with MSVC the loop is up to 90 times slower on some
    // CPUs
    static uint8_t fill[sizeof mem.m];
    static bool filled = false;
    for (uint32_t a = 0; !filled && a < sizeof fill; a++) fill[a] = (uint8_t)(a * 13 + 0x5a + (a >> 9));
    filled = true;
    memcpy(mem.m, fill, sizeof fill);
    mem.w32(0, ISP);
    mem.w32(4, CODE);
    for (int v = 0; v < 256; v++) {
        mem.w32(VBR + (uint32_t)v * 4, handler(v));
        for (uint32_t a = 0; a < 16; a += 2) mem.w16(handler(v) + a, NOP);
    }
    for (uint32_t a = CODE; a < CODE + 0x200; a += 2) mem.w16(a, NOP);
    for (int i = 0; i < words; i++) mem.w16(CODE + 2 * (uint32_t)i, code[i]);
    mem.w32(DATA, 0);     // CHK2 bounds: 0 ...
    mem.w32(DATA + 4, 4); // ... to 4

    cpu.setIPL(0);
    cpu.reset();
    m68k::Registers r;
    cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x10101010u * (uint32_t)i;
    r.d[0] = 5;
    r.d[1] = 0;
    r.d[2] = 0xffff8000;
    r.d[3] = 5;
    r.a[0] = DATA;
    r.sr = sr;
    r.pc = CODE;
    r.usp = USP;
    r.ssp = (sr & 0x1000) ? MSP : ISP;
    r.prefetch[0] = mem.r16(CODE);
    r.prefetch[1] = mem.r16(CODE + 2);
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = VBR;
    c.isp = ISP;
    c.msp = MSP;
    if (!cpu.setControlRegisters(c)) expect("load", "setControlRegisters() refused", false);
    mem.count = 0;
    mem.acks = 0;
    mem.ackResult = -1;
    mem.ackBusError = false;
}

// ISP and MSP, after load()
void setSupervisorStacks(uint32_t isp, uint32_t msp) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.isp = isp;
    c.msp = msp;
    if (!cpu.setControlRegisters(c)) expect("setSupervisorStacks", "setControlRegisters() refused", false);
}

// The three stack pointers after the step
void checkStacks(const char* name, uint32_t usp, uint32_t isp, uint32_t msp) {
    const State s = state();
    check(name, "USP", s.r.usp, usp);
    check(name, "ISP", s.c.isp, isp);
    check(name, "MSP", s.c.msp, msp);
    // Registers::ssp is the supervisor stack pointer that M selects
    check(name, "Registers::ssp", s.r.ssp, (s.r.sr & 0x1000) ? msp : isp);
}

// A frame (UM table 6-5, page 6-27), word by word. instr: the instruction address of format $2
void checkFrame(const char* name, uint32_t at, int format, int vector, uint16_t sr, uint32_t pc, uint32_t instr = 0) {
    char what[64];
    snprintf(what, sizeof what, "frame at $%lx: stacked SR", (unsigned long)at);
    check(name, what, mem.r16(at), sr);
    snprintf(what, sizeof what, "frame at $%lx: stacked PC", (unsigned long)at);
    check(name, what, mem.r32(at + 2), pc);
    snprintf(what, sizeof what, "frame at $%lx: format / vector offset", (unsigned long)at);
    check(name, what, mem.r16(at + 6), (unsigned long)(format << 12 | vector * 4));
    if (format != 2) return;
    snprintf(what, sizeof what, "frame at $%lx: instruction address", (unsigned long)at);
    check(name, what, mem.r32(at + 8), instr);
}

// The vector was read at VBR + 4 * vector, as a long word in supervisor data space (UM table 6-1, page 6-3)
void checkVectorRead(const char* name, int vector) {
    const uint32_t a = VBR + (uint32_t)vector * 4;
    bool read = false;
    for (int i = 0; i < mem.count; i++) {
        const Access& x = mem.log[i];
        if (x.write || x.addr < VBR || x.addr >= VBR + 0x400) continue;
        if (x.addr == a && x.size == 4 && x.fc == 5) read = true;
        else expect(name, "another read in the vector table", false);
    }
    expect(name, "no long read of the vector with FC 5", read);
}

// The frame is written in supervisor data space, and nothing else is written. [lo, hi): the bytes of the frame. The
// order and the size of the writes are not compared: the manual does not fix them (UM 6.4, page 6-26)
void checkFrameWrites(const char* name, uint32_t lo, uint32_t hi) {
    for (int i = 0; i < mem.count; i++) {
        const Access& x = mem.log[i];
        if (!x.write) continue;
        char what[96];
        snprintf(what, sizeof what, "write of %d bytes at $%lx with FC %d", x.size, (unsigned long)x.addr, x.fc);
        expect(name, what, x.fc == 5 && x.addr >= lo && x.addr + (uint32_t)x.size <= hi);
    }
}

// As checkFrameWrites(), with a second range [lo2, hi2) of writes with function code fc2 (a return address pushed on
// the stack the instruction ran on)
void checkWritesTwo(const char* name, uint32_t lo, uint32_t hi, uint32_t lo2, uint32_t hi2, int fc2) {
    for (int i = 0; i < mem.count; i++) {
        const Access& x = mem.log[i];
        if (!x.write) continue;
        char what[96];
        snprintf(what, sizeof what, "write of %d bytes at $%lx with FC %d", x.size, (unsigned long)x.addr, x.fc);
        const bool frame = x.fc == 5 && x.addr >= lo && x.addr + (uint32_t)x.size <= hi;
        const bool other = x.fc == fc2 && x.addr >= lo2 && x.addr + (uint32_t)x.size <= hi2;
        expect(name, what, frame || other);
    }
}

// The SR after exception processing: S set, T1 and T0 clear, M and the mask kept (UM 6.1.4 to 6.1.6)
uint16_t afterException(uint16_t sr) { return (uint16_t)((sr & 0x17ff) | 0x2000); }

// ---- Format $0: TRAP #n, illegal and unimplemented instructions, privilege violation ----

struct Case0 {
    const char* name;
    uint16_t code[3];
    int words;
    bool user;
    int vector;
    uint32_t pc; // stacked
};

void testFormat0() {
    const Case0 cases[] = {
        // TRAP #n: the next instruction (UM 6-7)
        {"TRAP #5", {0x4e45}, 1, true, 37, CODE + 2},
        {"TRAP #15", {0x4e4f}, 1, false, 47, CODE + 2},
        // Illegal and line A: the instruction itself (UM 6-8)
        {"ILLEGAL", {0x4afc}, 1, true, ILLEGAL, CODE},
        {"line A", {0xa000}, 1, false, LINE_A, CODE},
        // MOVEC with an unknown control register is illegal (UM 6-7)
        {"MOVEC D0,$005", {0x4e7b, 0x0005}, 2, false, ILLEGAL, CODE},
        // Privilege violation: the first word of the instruction (UM 6-8)
        {"MOVE to SR in user mode", {0x46fc, 0x2000}, 2, true, PRIVILEGE, CODE},
        {"RTE in user mode", {RTE}, 1, true, PRIVILEGE, CODE},
        {"STOP in user mode", {0x4e72, 0x2000}, 2, true, PRIVILEGE, CODE},
        {"MOVEC in user mode", {0x4e7a, 0x0801}, 2, true, PRIVILEGE, CODE},
    };
    for (const Case0& c : cases) {
        // M = 0: the frame goes on the ISP; M = 1: on the MSP, and M stays (only interrupts clear it, UM 6-17)
        for (int m = 0; m < 2; m++) {
            char name[96];
            snprintf(name, sizeof name, "%s, M = %d", c.name, m);
            const uint16_t sr = (uint16_t)((c.user ? 0x0000 : 0x2000) | (m ? 0x1000 : 0) | 0x0315);
            load(sr, c.code, c.words);
            cpu.step();
            const uint32_t sp = (m ? MSP : ISP) - 8;
            checkFrame(name, sp, 0, c.vector, sr, c.pc);
            checkVectorRead(name, c.vector);
            checkFrameWrites(name, sp, sp + 8);
            const State s = state();
            check(name, "SR", s.r.sr, afterException(sr));
            check(name, "PC", s.r.pc, handler(c.vector));
            checkStacks(name, USP, m ? ISP : sp, m ? sp : MSP);
        }
    }
}

// ---- Format $2: CHK, CHK2, TRAPcc, TRAPV, zero divide ----

struct Case2 {
    const char* name;
    uint16_t code[3];
    int words;
    uint16_t ccr;     // before
    int vector;
    uint16_t defined; // the CCR bits that the PRM defines for this case ...
    uint16_t want;    // ... and their values after it
};

void testFormat2() {
    // D0 = 5, D1 = 0, D2 = $FFFF8000 (negative as a word and as a long), A0 = DATA with the bounds 0 and 4
    const Case2 cases[] = {
        // CHK: X kept, N set as Dn < 0; Z, V, C undefined (PRM 4-69)
        {"CHK.W D0,D2", {0x4580}, 1, 0x10, CHK, 0x18, 0x18},
        {"CHK.L D0,D2", {0x4500}, 1, 0x10, CHK, 0x18, 0x18},
        // Above the bound: D0 = 5 > D1 = 0, N cleared
        {"CHK.W D1,D0 above the bound", {0x4181}, 1, 0x18, CHK, 0x18, 0x10},
        // CHK2: X kept, Z clear (not equal to a bound), C set (out of bounds); N, V undefined (PRM 4-71)
        {"CHK2.L (A0),D2", {0x04d0, 0x2800}, 2, 0x14, CHK, 0x15, 0x11},
        // TRAPV, TRAPcc: the CCR is not changed (PRM 4-188 ff.)
        {"TRAPV", {0x4e76}, 1, 0x1a, TRAPCC, 0x1f, 0x1a},
        {"TRAPT", {0x50fc}, 1, 0x15, TRAPCC, 0x1f, 0x15},
        {"TRAPT.W #", {0x50fa, 0x1234}, 2, 0x09, TRAPCC, 0x1f, 0x09},
        {"TRAPT.L #", {0x50fb, 0x1234, 0x5678}, 3, 0x00, TRAPCC, 0x1f, 0x00},
        {"TRAPEQ with Z", {0x57fc}, 1, 0x14, TRAPCC, 0x1f, 0x14},
        // DIV by zero: X kept, C cleared; N, Z, V undefined (PRM 4-92, 4-96)
        {"DIVU.W D1,D0", {0x80c1}, 1, 0x11, ZERO_DIVIDE, 0x11, 0x10},
        {"DIVS.W D1,D0", {0x81c1}, 1, 0x11, ZERO_DIVIDE, 0x11, 0x10},
        {"DIVU.L D1,D0", {0x4c41, 0x0000}, 2, 0x01, ZERO_DIVIDE, 0x11, 0x00},
        {"DIVS.L D1,D0", {0x4c41, 0x0800}, 2, 0x11, ZERO_DIVIDE, 0x11, 0x10},
    };
    for (const Case2& c : cases) {
        for (int mode = 0; mode < 4; mode++) { // supervisor, user; each with M = 0 and M = 1
            const bool user = mode & 1, master = mode & 2;
            char name[96];
            snprintf(name, sizeof name, "%s, %s, M = %d", c.name, user ? "user" : "supervisor", master ? 1 : 0);
            const uint16_t sr = (uint16_t)((user ? 0x0000 : 0x2000) | (master ? 0x1000 : 0) | 0x0200 | c.ccr);
            load(sr, c.code, c.words);
            cpu.step();
            // Six words: the next instruction, and the address of this one at +$08 (UM table 6-5, 6-7), on the stack
            // that M selects
            const uint32_t sp = (master ? MSP : ISP) - 12;
            const uint32_t next = CODE + 2 * (uint32_t)c.words;
            // The CCR after the instruction: its defined bits only
            const uint16_t mask = (uint16_t)(0xff00 | c.defined);
            const uint16_t srAfter = (uint16_t)((sr & 0xff00) | c.want);
            const uint16_t stacked = mem.r16(sp);
            check(name, "stacked SR (defined bits)", stacked & mask, srAfter);
            mem.w16(sp, srAfter);
            checkFrame(name, sp, 2, c.vector, srAfter, next, CODE);
            checkVectorRead(name, c.vector);
            checkFrameWrites(name, sp, sp + 12);
            const State s = state();
            check(name, "SR (defined bits)", s.r.sr & mask, afterException(srAfter));
            check(name, "PC", s.r.pc, handler(c.vector));
            checkStacks(name, USP, master ? ISP : sp, master ? sp : MSP);
        }
    }
    // Not taken: no frame
    const uint16_t notTaken[][3] = {{0x4e76}, {0x51fc}, {0x4580}};
    const uint16_t ccr[] = {0x00, 0x00, 0x00};
    for (int i = 0; i < 3; i++) {
        load((uint16_t)(0x2000 | ccr[i]), notTaken[i], 1);
        if (i == 2) {
            m68k::Registers r;
            cpu.getRegisters(r);
            r.d[2] = 3; // within 0..D0
            cpu.setRegisters(r);
        }
        cpu.step();
        check("not trapping", "PC", state().r.pc, CODE + 2);
        checkStacks("not trapping", USP, ISP, MSP);
    }
}

// ---- Trace (UM 6.1.7, pages 6-9 and 6-10; table 6-2) ----

// A format $0 frame at `at`, built by hand
void putFrameAt(uint32_t at, uint16_t sr, uint32_t pc) {
    mem.w16(at, sr);
    mem.w32(at + 2, pc);
    mem.w16(at + 6, 0x0010);
}

struct TraceCase {
    const char* name;
    uint16_t code[3];
    int words;
    uint16_t sr; // T1 / T0 in it
    bool traced;
    uint32_t pc;    // after the instruction (stacked if traced)
    uint16_t srAfter; // SR after the instruction (stacked if traced)
};

void testTrace() {
    // A0 = DATA; D3 = 5
    const TraceCase cases[] = {
        // T1 T0 = 10: every instruction
        {"T1: NOP", {NOP}, 1, 0x8000, true, CODE + 2, 0x8000},
        {"T1: BRA.S", {0x6006}, 1, 0x8000, true, CODE + 8, 0x8000},
        {"T1: MOVEQ", {0x7001}, 1, 0x8000, true, CODE + 2, 0x8000},
        {"T1: NOP, supervisor", {NOP}, 1, 0xa700, true, CODE + 2, 0xa700},
        // T1 T0 = 01: changes of flow only (branches, jumps, returns, and instructions that can change SR)
        {"T0: NOP", {NOP}, 1, 0x4000, false, CODE + 2, 0x4000},
        {"T0: MOVEQ", {0x7001}, 1, 0x4000, false, CODE + 2, 0x4000},
        {"T0: BRA.S", {0x6006}, 1, 0x4000, true, CODE + 8, 0x4000},
        {"T0: BRA.L", {0x60ff, 0x0000, 0x0010}, 3, 0x4000, true, CODE + 0x12, 0x4000},
        {"T0: BEQ.S taken", {0x6706}, 1, 0x4004, true, CODE + 8, 0x4004},
        {"T0: JMP (A0)", {0x4ed0}, 1, 0x4000, true, DATA, 0x4000},
        {"T0: DBF taken", {0x51cb, 0x0006}, 2, 0x4000, true, CODE + 8, 0x4000},
        {"T0: BSR.S", {0x6106}, 1, 0x4000, true, CODE + 8, 0x4000},
        {"T0: JSR (A0)", {0x4e90}, 1, 0x4000, true, DATA, 0x4000},
        {"T1: JSR (A0)", {0x4e90}, 1, 0x8000, true, DATA, 0x8000},
        {"T0: RTS", {0x4e75}, 1, 0x4000, true, CODE + 0x20, 0x4000},
        // A branch not taken goes on to the next instruction as any other: no trace (UM 6-9: "instructions that
        // increment the PC normally do not take the trace exception")
        {"T0: BEQ.S not taken", {0x6706}, 1, 0x4000, false, CODE + 2, 0x4000},
        {"T0: DBF at its end", {0x51cc, 0x0006}, 2, 0x4000, false, CODE + 4, 0x4000},
        // An instruction that writes SR is traced by the T bits it began with: MOVE to SR that clears T0 is traced
        {"T0: MOVE to SR keeping T0", {0x46fc, 0x6000}, 2, 0x6000, true, CODE + 4, 0x6000},
        {"T0: MOVE to SR clearing T0", {0x46fc, 0x2000}, 2, 0x6000, true, CODE + 4, 0x2000},
        {"no trace: MOVE to SR setting T0", {0x46fc, 0x6000}, 2, 0x2000, false, CODE + 4, 0x6000},
        {"T0: ORI to SR", {0x007c, 0x0001}, 2, 0x6000, true, CODE + 4, 0x6001},
        {"T0: ANDI to SR", {0x027c, 0xfffe}, 2, 0x6001, true, CODE + 4, 0x6000},
        {"T0: EORI to SR", {0x0a7c, 0x0001}, 2, 0x6000, true, CODE + 4, 0x6001},
        // STOP and RTE write SR too (UM 6-9: "SR manipulations"; README "MC68020"): STOP takes the trace and does
        // not stop, as with T1
        {"T0: STOP", {0x4e72, 0x2000}, 2, 0x6700, true, CODE + 4, 0x2000},
        // T1 T0 = 11 is reserved (UM Table 6-2); yac68k traces every instruction, as 10 (README "MC68020")
        {"T1 T0 = 11: NOP", {NOP}, 1, 0xc000, true, CODE + 2, 0xc000},
        {"T1 T0 = 11: ORI to SR", {0x007c, 0x0001}, 2, 0xe000, true, CODE + 4, 0xe001},
        // STOP with T1 = 1 loads SR, takes the trace and does not stop (UM 6-10)
        {"T1: STOP", {0x4e72, 0xa000}, 2, 0xa700, true, CODE + 4, 0xa000},
    };
    for (const TraceCase& c : cases) {
        load(c.sr, c.code, c.words);
        mem.w32(DATA, (uint32_t)NOP << 16 | NOP);
        mem.w32(USP, CODE + 0x20); // for RTS
        if (c.code[0] == 0x51cc) {
            m68k::Registers r;
            cpu.getRegisters(r);
            r.d[4] = 0; // DBF D4 ends: D4 becomes -1
            cpu.setRegisters(r);
        }
        cpu.step();
        const State s = state();
        const bool userAfter = !(c.srAfter & 0x2000);
        if (!c.traced) {
            check(c.name, "PC", s.r.pc, c.pc);
            check(c.name, "SR", s.r.sr, c.srAfter);
            checkStacks(c.name, USP, ISP, MSP);
            for (int i = 0; i < mem.count; i++) expect(c.name, "a write", !mem.log[i].write);
            continue;
        }
        // Format $2: the next instruction and the address of the traced one (UM table 6-5)
        const uint32_t sp = (c.srAfter & 0x1000 ? MSP : ISP) - 12;
        checkFrame(c.name, sp, 2, TRACE, c.srAfter, c.pc, CODE);
        checkVectorRead(c.name, TRACE);
        check(c.name, "PC", s.r.pc, handler(TRACE));
        check(c.name, "SR", s.r.sr, (uint16_t)((c.srAfter & 0x17ff) | 0x2000));
        check(c.name, "stopped", cpu.waitingInStop(), 0);
        if (c.code[0] == 0x4e75) {
            check(c.name, "USP after RTS", s.r.usp, USP + 4);
            checkStacks(c.name, USP + 4, sp, MSP);
        } else if (c.code[0] == 0x6106 || c.code[0] == 0x4e90) {
            // BSR and JSR pushed the return address on the stack they ran on
            check(c.name, "return address", mem.r32(USP - 4), CODE + 2);
            checkStacks(c.name, USP - 4, sp, MSP);
            checkWritesTwo(c.name, sp, sp + 12, USP - 4, USP, 1);
        } else {
            checkFrameWrites(c.name, sp, sp + 12);
            checkStacks(c.name, USP, sp, MSP);
        }
        (void)userAfter;
    }

    // Illegal and unimplemented instructions are not traced (UM 6-9): one frame, that of the exception
    const uint16_t untraced[][1] = {{0x4afc}, {0xa000}};
    const int vectors[] = {ILLEGAL, LINE_A};
    for (int i = 0; i < 2; i++) {
        for (uint16_t sr : {(uint16_t)0x8000, (uint16_t)0x4000}) {
            const char* name = i ? "traced line A" : "traced ILLEGAL";
            load(sr, untraced[i], 1);
            cpu.step();
            checkFrame(name, ISP - 8, 0, vectors[i], sr, CODE);
            check(name, "PC", state().r.pc, handler(vectors[i]));
            checkStacks(name, USP, ISP - 8, MSP);
            // The handler runs untraced
            cpu.step();
            check(name, "PC in the handler", state().r.pc, handler(vectors[i]) + 2);
        }
    }

    // BKPT whose acknowledge gives a word to execute (m68k.h): T0 traces it as the instruction it is. MOVE D0,SR
    // writes the SR and is traced (format $2, instruction address = BKPT's); NOP is not
    for (int sets = 0; sets < 2; sets++) {
        const char* name = sets ? "T0: BKPT replaced by MOVE D0,SR" : "T0: BKPT replaced by NOP";
        const uint16_t bkpt[] = {0x4848}; // BKPT #0
        load(0x6000, bkpt, 1);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.d[0] = 0x6000;
        cpu.setRegisters(r);
        mem.bkptValid = true;
        mem.bkptWord = sets ? 0x46c0 : NOP;
        mem.count = 0;
        cpu.step();
        mem.bkptValid = false;
        const State s = state();
        if (!sets) {
            check(name, "PC", s.r.pc, CODE + 2);
            check(name, "SR", s.r.sr, 0x6000);
            checkStacks(name, USP, ISP, MSP);
            continue;
        }
        checkFrame(name, ISP - 12, 2, TRACE, 0x6000, CODE + 2, CODE);
        check(name, "PC", s.r.pc, handler(TRACE));
        checkFrameWrites(name, ISP - 12, ISP);
        checkStacks(name, USP, ISP - 12, MSP);
    }

    // A traced TRAP: the trap's frame, then the trace's on top of it, whose PC is the trap handler; the trace
    // handler runs first. This follows the example on UM 6-20 ("if simultaneous trap, trace, and interrupt exceptions
    // are pending, the exception processing for the trap occurs first, followed immediately by exception processing
    // for the trace"). UM 6-6 says instead that "a trace exception is taken after the RTE instruction from the trap
    // handler is executed"; we follow 6-20, and do not compare the instruction address of the trace frame
    for (uint16_t sr : {(uint16_t)0x8000, (uint16_t)0x4000}) {
        const char* name = sr == 0x8000 ? "T1: TRAP #0" : "T0: TRAP #0";
        const uint16_t trap[] = {0x4e40};
        load(sr, trap, 1);
        cpu.step();
        if (state().r.pc == handler(32)) cpu.step();
        checkFrame(name, ISP - 8, 0, 32, sr, CODE + 2);
        const uint32_t sp = ISP - 8 - 12;
        check(name, "trace frame: stacked SR", mem.r16(sp), 0x2000);
        check(name, "trace frame: stacked PC", mem.r32(sp + 2), handler(32));
        check(name, "trace frame: format / vector offset", mem.r16(sp + 6), 0x2000 | TRACE * 4);
        check(name, "PC", state().r.pc, handler(TRACE));
        checkStacks(name, USP, sp, MSP);
    }
    // The same for CHK, a trap with a format $2 frame. CHK is an instruction trap (UM 6.1.4), which T0 traces too
    for (uint16_t sr : {(uint16_t)0x8000, (uint16_t)0x4000}) {
        const char* name = sr == 0x8000 ? "T1: CHK taken" : "T0: CHK taken";
        const uint16_t chk[] = {0x4580}; // CHK.W D0,D2 with D2 < 0
        load(sr, chk, 1);
        cpu.step();
        if (state().r.pc == handler(CHK)) cpu.step();
        // X clear and kept, N set (D2 < 0); Z, V, C undefined (PRM 4-69)
        check(name, "CHK frame: stacked SR (defined bits)", mem.r16(ISP - 12) & 0xff18, sr | 0x08);
        mem.w16(ISP - 12, sr);
        checkFrame(name, ISP - 12, 2, CHK, sr, CODE + 2, CODE);
        const uint32_t sp = ISP - 12 - 12;
        check(name, "trace frame: stacked SR (defined bits)", mem.r16(sp) & 0xff18, 0x2008);
        check(name, "trace frame: stacked PC", mem.r32(sp + 2), handler(CHK));
        check(name, "trace frame: format / vector offset", mem.r16(sp + 6), 0x2000 | TRACE * 4);
        check(name, "PC", state().r.pc, handler(TRACE));
        checkStacks(name, USP, sp, MSP);
    }
    // A traced RTE that takes a format error: the format error is part of the instruction (group 2, UM 6-19), and an
    // exception forced by an instruction is processed before its trace (UM 6-9)
    {
        const char* name = "T1: RTE with a format error";
        const uint16_t rte[] = {RTE};
        load(0xa700, rte, 1);
        const uint32_t top = ISP - 16;
        mem.w16(top, 0x0000);
        mem.w32(top + 2, CODE + 0x100);
        mem.w16(top + 6, 0x3024); // format $3
        m68k::Registers r;
        cpu.getRegisters(r);
        r.ssp = top;
        cpu.setRegisters(r);
        cpu.step();
        if (state().r.pc == handler(FORMAT_ERROR)) cpu.step();
        checkFrame(name, top - 8, 0, FORMAT_ERROR, 0xa700, CODE);
        const uint32_t sp = top - 8 - 12;
        check(name, "trace frame: stacked SR", mem.r16(sp), 0x2700);
        check(name, "trace frame: stacked PC", mem.r32(sp + 2), handler(FORMAT_ERROR));
        check(name, "trace frame: format / vector offset", mem.r16(sp + 6), 0x2000 | TRACE * 4);
        check(name, "PC", state().r.pc, handler(TRACE));
        checkStacks(name, USP, sp, MSP);
    }

    // T0 decides by the instruction that runs, not by the one after it: a MOVE.W D0,-(A0) followed by a MOVE to SR is
    // not traced; the MOVE to SR is (UM 6-9)
    {
        const char* name = "T0: MOVE.W D0,-(A0) before MOVE to SR";
        const uint16_t code[] = {0x3100, 0x46fc, 0x6700}; // MOVE.W D0,-(A0); MOVE.W #$6700,SR
        load(0x6000, code, 3);
        cpu.step();
        check(name, "PC after the MOVE", state().r.pc, CODE + 2);
        check(name, "SR after the MOVE", state().r.sr, 0x6000);
        checkStacks(name, USP, ISP, MSP);
        cpu.step();
        checkFrame(name, ISP - 12, 2, TRACE, 0x6700, CODE + 6, CODE + 2);
        check(name, "PC", state().r.pc, handler(TRACE));
        checkStacks(name, USP, ISP - 12, MSP);
    }

    // RTE is a return: traced in both modes by the T bits it began with; the trace frame holds the SR that RTE loaded
    for (uint16_t sr : {(uint16_t)0xa700, (uint16_t)0x6700}) {
        const char* name = sr == 0xa700 ? "T1: RTE" : "T0: RTE";
        const uint16_t rte[] = {RTE};
        load(sr, rte, 1);
        putFrameAt(ISP - 8, 0x0004, CODE + 0x40);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.ssp = ISP - 8;
        cpu.setRegisters(r);
        cpu.step();
        checkFrame(name, ISP - 12, 2, TRACE, 0x0004, CODE + 0x40, CODE);
        check(name, "PC", state().r.pc, handler(TRACE));
        checkStacks(name, USP, ISP - 12, MSP);
    }

    // A traced instruction that lowers the mask below a pending interrupt: the trace first, then the interrupt, whose
    // handler runs first (UM 6-9, 6-20)
    {
        const char* name = "T1: MOVE to SR with an interrupt pending";
        const uint16_t move[] = {0x46fc, 0xa000};
        load(0xa700, move, 2);
        cpu.setIPL(3);
        cpu.step();
        if (state().r.pc == handler(TRACE)) cpu.step();
        checkFrame(name, ISP - 12, 2, TRACE, 0xa000, CODE + 4, CODE);
        checkFrame(name, ISP - 20, 0, AUTOVECTOR_3, 0x2000, handler(TRACE));
        check(name, "PC", state().r.pc, handler(AUTOVECTOR_3));
        check(name, "SR", state().r.sr, 0x2300);
        checkStacks(name, USP, ISP - 20, MSP);
    }
}

// ---- Trace and two instructions that end without being executed ----

void testTraceNotTaken() {
    // A reserved full extension word: the illegal instruction exception at the instruction's address (README, list of
    // choices: "A reserved full extension word is an illegal instruction exception at the instruction's address"),
    // and no trace after it (README, step(): none after an illegal instruction), with T1 and with T0
    for (uint16_t sr : {(uint16_t)0xa700, (uint16_t)0x6700}) {
        const char* name = sr == 0xa700 ? "T1: LEA, reserved extension word" : "T0: LEA, reserved extension word";
        const uint16_t lea[] = {0x43f0, 0x0108}; // LEA (bd,A0,Xn),A1 with bit 3 set and base displacement size 00
        load(sr, lea, 2);
        const uint32_t a1 = state().r.a[1];
        cpu.step();
        checkFrame(name, ISP - 8, 0, ILLEGAL, sr, CODE);
        checkFrameWrites(name, ISP - 8, ISP);
        check(name, "PC", state().r.pc, handler(ILLEGAL));
        check(name, "SR", state().r.sr, afterException(sr));
        checkStacks(name, USP, ISP - 8, MSP);
        check(name, "A1 (unchanged)", state().r.a[1], a1);
    }
    // BKPT whose breakpoint cycle gives BKPT: that BKPT runs as the next instruction, in the next step (README, time
    // of BKPT); nothing was executed, so nothing is traced. BKPT #0 gets BKPT #1, whose cycle (README: at n << 2) gives
    // NOP: NOP runs in place of it and is traced (UM 6-9: the trace follows the instruction)
    {
        const char* name = "T1: BKPT answered by BKPT";
        const uint16_t bkpt[] = {0x4848}; // BKPT #0
        load(0xa700, bkpt, 1);
        mem.bkptValid = true;
        mem.bkptWord = 0x4849; // BKPT #1
        cpu.step();
        check(name, "breakpoint cycle of BKPT #0", mem.bkptAddress, 0);
        check(name, "PC (the other BKPT runs next)", state().r.pc, CODE);
        check(name, "SR", state().r.sr, 0xa700);
        checkStacks(name, USP, ISP, MSP);
        checkFrameWrites(name, 0, 0); // no write at all
        mem.bkptWord = NOP;
        mem.count = 0;
        cpu.step();
        check(name, "breakpoint cycle of BKPT #1", mem.bkptAddress, 4);
        checkFrame("T1: BKPT answered by NOP", ISP - 12, 2, TRACE, 0xa700, CODE + 2, CODE);
        check("T1: BKPT answered by NOP", "PC", state().r.pc, handler(TRACE));
        mem.bkptValid = false;
    }
}

// ---- Interrupts (UM 6.1.9, pages 6-11 to 6-17) ----

void testInterrupts() {
    // M = 0: a format $0 frame on the ISP; the next instruction is stacked. T1 and T0 are cleared (UM 6.1.9 and 6-12:
    // the processor "suppresses tracing" for the handler), also T0 alone
    const uint16_t nop[] = {NOP};
    for (uint16_t sr : {(uint16_t)0x0015, (uint16_t)0x2015, (uint16_t)0x8015, (uint16_t)0x4015, (uint16_t)0x6015}) {
        char name[64];
        snprintf(name, sizeof name, "interrupt, M = 0, SR %04x", sr);
        load(sr, nop, 1);
        cpu.setIPL(3);
        cpu.step();
        check(name, "acknowledge cycles", (unsigned long)mem.acks, 1);
        checkFrame(name, ISP - 8, 0, AUTOVECTOR_3, sr, CODE);
        checkVectorRead(name, AUTOVECTOR_3);
        checkFrameWrites(name, ISP - 8, ISP);
        check(name, "SR", state().r.sr, 0x2315);
        check(name, "PC", state().r.pc, handler(AUTOVECTOR_3));
        checkStacks(name, USP, ISP - 8, MSP);
    }
    // A vector from the device
    {
        const char* name = "interrupt with vector $40";
        load(0x2000, nop, 1);
        mem.ackResult = 0x40;
        cpu.setIPL(5);
        cpu.step();
        checkFrame(name, ISP - 8, 0, 0x40, 0x2000, CODE);
        check(name, "PC", state().r.pc, handler(0x40));
        check(name, "SR", state().r.sr, 0x2500);
    }

    // Level 7 with the mask at 7 (non-maskable, taken on the edge)
    {
        const char* name = "level 7 interrupt with mask 7";
        load(0x2700, nop, 1);
        cpu.setIPL(7);
        cpu.step();
        checkFrame(name, ISP - 8, 0, AUTOVECTOR_3 + 4, 0x2700, CODE);
        check(name, "PC", state().r.pc, handler(AUTOVECTOR_3 + 4));
        check(name, "SR", state().r.sr, 0x2700);
        cpu.setIPL(0);
    }

    // A spurious interrupt: the device answers so (m68k.h interruptAck() returns -2), or ends the acknowledge cycle
    // with a bus error (UM 5-48, 6-17; m68k.h): vector 24, a format $0 frame
    for (int busError = 0; busError < 2; busError++) {
        const char* name = busError ? "spurious interrupt: bus error in the acknowledge cycle"
                                    : "spurious interrupt: interruptAck() -2";
        load(0x2000, nop, 1);
        mem.ackResult = busError ? 0x40 : -2;
        mem.ackBusError = busError != 0;
        cpu.setIPL(3);
        cpu.step();
        check(name, "acknowledge cycles", (unsigned long)mem.acks, 1);
        checkFrame(name, ISP - 8, 0, 24, 0x2000, CODE);
        checkVectorRead(name, 24);
        check(name, "PC", state().r.pc, handler(24));
        check(name, "SR", state().r.sr, 0x2300);
        checkStacks(name, USP, ISP - 8, MSP);
    }

    // M = 1: the frame on the master stack, then M cleared and a throwaway frame $1 on the interrupt stack with the
    // same PC and vector offset, its SR copy with S set (UM 6-17). S in the copy on the master stack may be either
    for (uint16_t sr : {(uint16_t)0x3015, (uint16_t)0x1015}) {
        char name[64];
        snprintf(name, sizeof name, "interrupt, M = 1, SR %04x", sr);
        load(sr, nop, 1);
        mem.w16(handler(AUTOVECTOR_3), RTE);
        cpu.setIPL(3);
        cpu.step();
        // The master frame's SR is compared without S, which the manual leaves open; the frame itself is left as it
        // was stacked for the RTE below
        const uint16_t master = mem.r16(MSP - 8);
        check(name, "master frame: stacked SR (S not compared)", master & 0xdfff, sr & 0xdfff);
        mem.w16(MSP - 8, sr);
        checkFrame(name, MSP - 8, 0, AUTOVECTOR_3, sr, CODE);
        mem.w16(MSP - 8, master);
        checkFrame(name, ISP - 8, 1, AUTOVECTOR_3, (uint16_t)(sr | 0x2000), CODE);
        checkVectorRead(name, AUTOVECTOR_3);
        check(name, "SR", state().r.sr, 0x2315);
        check(name, "PC", state().r.pc, handler(AUTOVECTOR_3));
        checkStacks(name, USP, ISP - 8, MSP - 8);
        // Nothing is written outside the two frames (order and size of the writes are open: UM 6-26)
        for (int i = 0; i < mem.count; i++) {
            const Access& x = mem.log[i];
            if (!x.write) continue;
            const uint32_t end = x.addr + (uint32_t)x.size;
            const bool inFrame = (x.addr >= MSP - 8 && end <= MSP) || (x.addr >= ISP - 8 && end <= ISP);
            expect(name, "a write outside the two frames, or not with FC 5", inFrame && x.fc == 5);
        }

        // RTE goes through both: $1 on the ISP loads SR (M = 1 again), then $0 on the MSP (UM 6-20, figure 6-7)
        snprintf(name, sizeof name, "RTE after an interrupt with M = 1, SR %04x", sr);
        cpu.setIPL(0);
        cpu.step();
        // The SR of the master frame as it was stacked (S in it is open, UM 6-17)
        check(name, "SR", state().r.sr, master);
        check(name, "SR without S", state().r.sr & 0xdfff, sr & 0xdfff);
        check(name, "PC", state().r.pc, CODE);
        checkStacks(name, USP, ISP, MSP);
    }
}

// ---- RTE (UM 6.1.12, pages 6-20 to 6-22) ----

// A frame at `at`, built by hand
void putFrame(uint32_t at, int format, uint16_t sr, uint32_t pc, uint16_t offset = 0x0010) {
    mem.w16(at, sr);
    mem.w32(at + 2, pc);
    mem.w16(at + 6, (uint16_t)(format << 12 | offset));
    if (format == 2) mem.w32(at + 8, 0x12345678);
}

void testRte() {
    const uint16_t rte[] = {RTE};
    const uint32_t target = CODE + 0x100;
    // $0: SP + 8; $2: SP + 12. To user mode, to supervisor mode with M = 0 and with M = 1
    for (int format : {0, 2}) {
        const uint32_t size = format == 2 ? 12 : 8;
        for (uint16_t sr : {(uint16_t)0x0015, (uint16_t)0x2715, (uint16_t)0x3715, (uint16_t)0x1004}) {
            char name[64];
            snprintf(name, sizeof name, "RTE, format $%d, to SR %04x", format, sr);
            // From the ISP (M = 0) and from the MSP (M = 1)
            for (int m = 0; m < 2; m++) {
                char full[80];
                snprintf(full, sizeof full, "%s, from the %s", name, m ? "MSP" : "ISP");
                load(m ? 0x3700 : 0x2700, rte, 1);
                putFrame((m ? MSP : ISP) - size, format, sr, target);
                setSupervisorStacks(m ? ISP : ISP - size, m ? MSP - size : MSP);
                mem.count = 0;
                cpu.step();
                check(full, "SR", state().r.sr, sr);
                check(full, "PC", state().r.pc, target);
                checkStacks(full, USP, ISP, MSP);
                for (int i = 0; i < mem.count; i++) expect(full, "a write", !mem.log[i].write);
            }
        }
    }

    // Throwaway frames in a row: at most 8, a ninth is the format error, its frame below the ninth (README "CPU
    // model": a choice, so that a forged chain ends)
    for (int n = 8; n <= 9; n++) {
        const char* name = n == 8 ? "RTE, 8 throwaway frames, then $0" : "RTE, 9 throwaway frames";
        load(0x2700, rte, 1);
        const uint32_t base = ISP - 8 * 10;
        for (int i = 0; i < n; i++) putFrame(base + 8 * (uint32_t)i, 1, (uint16_t)(0x2700 | i), 0x11111110);
        putFrame(base + 8 * (uint32_t)n, 0, 0x0004, target);
        setSupervisorStacks(base, MSP);
        cpu.step();
        if (n == 8) {
            check(name, "SR", state().r.sr, 0x0004);
            check(name, "PC", state().r.pc, target);
            checkStacks(name, USP, base + 72, MSP);
        } else {
            const uint32_t ninth = base + 64;
            check(name, "PC", state().r.pc, handler(FORMAT_ERROR));
            check(name, "SR (that of the eighth frame, supervisor)", state().r.sr, 0x2707);
            checkFrame(name, ninth - 8, 0, FORMAT_ERROR, 0x2707, CODE);
            check(name, "the ninth frame left as it was: format word", mem.r16(ninth + 6), 0x1010);
            checkStacks(name, USP, ninth - 8, MSP);
        }
    }

    // $1 with M = 1 in its SR: the next frame is read from the MSP (figure 6-7)
    {
        const char* name = "RTE, $1 on the ISP, then $0 on the MSP";
        load(0x2700, rte, 1);
        putFrame(ISP - 8, 1, 0x3700, 0x11111110);
        putFrame(MSP - 8, 0, 0x0004, target);
        setSupervisorStacks(ISP - 8, MSP - 8);
        cpu.step();
        check(name, "SR", state().r.sr, 0x0004);
        check(name, "PC", state().r.pc, target);
        checkStacks(name, USP, ISP, MSP);
    }
    // $1 with M = 1, then a bad format on the MSP: the format error frame lies below the bad frame, on the MSP that
    // the throwaway frame selected (UM 6-20, 6-22). Its stacked SR is not compared
    {
        const char* name = "RTE, $1 on the ISP, then format $3 on the MSP";
        load(0x2700, rte, 1);
        putFrame(ISP - 8, 1, 0x3215, 0x11111110);
        putFrame(MSP - 8, 3, 0x0004, target);
        setSupervisorStacks(ISP - 8, MSP - 8);
        cpu.step();
        // The throwaway frame's SR is loaded before the next frame is examined (UM 6-20, figure 6-7): the format
        // error happens with it
        check(name, "SR", state().r.sr, 0x3215);
        check(name, "stacked SR", mem.r16(MSP - 16), 0x3215);
        check(name, "PC", state().r.pc, handler(FORMAT_ERROR));
        check(name, "stacked PC", mem.r32(MSP - 14), CODE);
        check(name, "format / vector offset", mem.r16(MSP - 10), FORMAT_ERROR * 4);
        check(name, "bad frame: format word", mem.r16(MSP - 2), 0x3010);
        checkStacks(name, USP, ISP, MSP - 16);
    }
    // $1 with M = 0: the next frame is on the same stack; it may be any format
    for (int format : {0, 2}) {
        char name[64];
        snprintf(name, sizeof name, "RTE, $1 then $%d on the ISP", format);
        const uint32_t size = format == 2 ? 12 : 8;
        load(0x2700, rte, 1);
        putFrame(ISP - size, format, 0x2015, target);
        putFrame(ISP - size - 8, 1, 0x2700, 0x11111110);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.ssp = ISP - size - 8;
        cpu.setRegisters(r);
        cpu.step();
        check(name, "SR", state().r.sr, 0x2015);
        check(name, "PC", state().r.pc, target);
        checkStacks(name, USP, ISP, MSP);
    }
    // $1 with S = 0 in its SR: RTE goes on with the frame on top of the USP, now the active stack (UM 6-20: the second
    // frame "may reside on any of the three system stacks"), read in user mode
    {
        const char* name = "RTE, $1 on the ISP, then $0 on the USP";
        load(0x2700, rte, 1);
        putFrame(ISP - 8, 1, 0x0000, 0x11111110);
        putFrame(USP - 8, 0, 0x0004, target);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.ssp = ISP - 8;
        r.usp = USP - 8;
        cpu.setRegisters(r);
        mem.count = 0;
        cpu.step();
        check(name, "SR", state().r.sr, 0x0004);
        check(name, "PC", state().r.pc, target);
        checkStacks(name, USP, ISP, MSP);
        bool userRead = false;
        for (int i = 0; i < mem.count; i++) {
            const Access& x = mem.log[i];
            if (x.write || x.addr < USP - 8 || x.addr >= USP) continue;
            check(name, "FC of a read of the frame on the USP", (unsigned long)x.fc, 1);
            userRead = true;
        }
        expect(name, "the frame on the USP was not read", userRead);
    }
    // Two throwaway frames, then $0
    {
        const char* name = "RTE, $1, $1, $0";
        load(0x2700, rte, 1);
        putFrame(ISP - 8, 0, 0x0000, target);
        putFrame(ISP - 16, 1, 0x2700, 0x11111110);
        putFrame(ISP - 24, 1, 0x2700, 0x22222220);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.ssp = ISP - 24;
        cpu.setRegisters(r);
        cpu.step();
        check(name, "SR", state().r.sr, 0x0000);
        check(name, "PC", state().r.pc, target);
        checkStacks(name, USP, ISP, MSP);
    }

    // Other formats: format error, vector 14, a format $0 frame below the bad one, which stays; the stacked PC is the
    // RTE (UM 6-10, 6-22). $9, $A and $B are frames of M10.12 and M10.8, not tested here
    const int bad[] = {3, 4, 5, 6, 7, 8, 0xc, 0xd, 0xe, 0xf};
    for (int format : bad) {
        char name[64];
        snprintf(name, sizeof name, "RTE, format $%X", format);
        for (int m = 0; m < 2; m++) {
            const uint16_t sr = m ? 0x3700 : 0x2700;
            const uint32_t top = (m ? MSP : ISP) - 16;
            load(sr, rte, 1);
            putFrame(top, format, 0x0000, target, 0x0024);
            m68k::Registers r;
            cpu.getRegisters(r);
            r.ssp = top;
            cpu.setRegisters(r);
            mem.count = 0;
            cpu.step();
            checkFrame(name, top - 8, 0, FORMAT_ERROR, sr, CODE);
            check(name, "bad frame: SR", mem.r16(top), 0x0000);
            check(name, "bad frame: PC", mem.r32(top + 2), target);
            check(name, "bad frame: format word", mem.r16(top + 6), (unsigned long)(format << 12 | 0x0024));
            check(name, "PC", state().r.pc, handler(FORMAT_ERROR));
            check(name, "SR", state().r.sr, sr);
            checkFrameWrites(name, top - 8, top);
            if (m) checkStacks(name, USP, ISP, top - 8);
            else checkStacks(name, USP, top - 8, MSP);
        }
    }
}

// ---- The stack that S and M select (PRM 1-10, 1-11; README "MC68020") ----

struct SrCase {
    const char* name;
    uint16_t code[2];
    uint16_t sr;
    uint16_t srAfter;
    uint32_t push; // where MOVE.L D0,-(A7) after it writes
};

void testStackSelect() {
    const SrCase cases[] = {
        {"MOVE to SR: ISP to MSP", {0x46fc, 0x3000}, 0x2000, 0x3000, MSP - 4},
        {"MOVE to SR: MSP to ISP", {0x46fc, 0x2000}, 0x3000, 0x2000, ISP - 4},
        {"ANDI to SR: MSP to USP", {0x027c, 0xdfff}, 0x3000, 0x1000, USP - 4},
        {"ANDI to SR: ISP to USP", {0x027c, 0xdfff}, 0x2000, 0x0000, USP - 4},
        {"ORI to SR: ISP to MSP", {0x007c, 0x1000}, 0x2000, 0x3000, MSP - 4},
        {"EORI to SR: MSP to ISP", {0x0a7c, 0x1000}, 0x3000, 0x2000, ISP - 4},
    };
    for (const SrCase& c : cases) {
        const uint16_t code[] = {c.code[0], c.code[1], 0x2f00}; // MOVE.L D0,-(A7)
        load(c.sr, code, 3);
        cpu.step();
        check(c.name, "SR", state().r.sr, c.srAfter);
        checkStacks(c.name, USP, ISP, MSP);
        mem.count = 0;
        cpu.step();
        bool pushed = false;
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].write) pushed = mem.log[i].addr == c.push && mem.log[i].size == 4;
        expect(c.name, "MOVE.L D0,-(A7) did not write to the selected stack", pushed);
        check(c.name, "pushed value", mem.r32(c.push), 5);
    }
    // MOVE from SR shows M (and T0 is part of SR: PRM 1-11)
    {
        const uint16_t code[] = {0x40c1}; // MOVE SR,D1
        load(0x3015, code, 1);
        cpu.step();
        check("MOVE from SR with M = 1", "D1", state().r.d[1], 0x3015);
    }
    // An exception other than an interrupt keeps M: TRAP with M = 1 in user mode stacks on the MSP (UM 6-17)
    {
        const uint16_t code[] = {0x4e41}; // TRAP #1
        load(0x1000, code, 1);
        cpu.step();
        checkFrame("TRAP from user mode with M = 1", MSP - 8, 0, 33, 0x1000, CODE + 2);
        check("TRAP from user mode with M = 1", "SR", state().r.sr, 0x3000);
        checkStacks("TRAP from user mode with M = 1", USP, ISP, MSP - 8);
    }
}

} // namespace

int main() {
    mem.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: the library was built without the MC68020\n");
        return 1;
    }
    testFormat0();
    testFormat2();
    testTrace();
    testTraceNotTaken();
    testInterrupts();
    testRte();
    testStackSelect();
    if (failures) {
        printf("FAIL: m68020 exceptions (%d failures)\n", failures);
        return 1;
    }
    printf("PASS: m68020 exceptions\n");
    return 0;
}
