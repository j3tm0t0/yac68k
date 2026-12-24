// The 68020 with the library's own MC68881 / MC68882 and setTiming(true): interrupts and saved states at every point
// of a program, also while the CPU waits for the FPU in the middle of an instruction.
//
// 1. Interrupts. Programs of FPU instructions run once undisturbed: that is the reference. Then they run again from the
//    start for each step(), with an interrupt request before that step. The handler is a task switch to another user of
//    the FPU, and back (MC68881/MC68882 User's Manual, UM, 5.2.3.3 and Figure 6-7 on 6-38): FSAVE, FMOVEM of all
//    registers, FRESTORE of a null frame, instructions of its own, and everything back. The integer registers, the FP
//    and control registers and the memory have to be those of the reference in the end. With M = 1 the interrupt has a
//    frame on the master stack and a throwaway frame on the interrupt stack (MC68020 User's Manual, UM20, 6-17).
// 2. Saved states. After each step() the CPU, its cache, the FPU and the memory are copied to a second machine, which
//    finishes the program, by step() or by run(1). It has to end with the same results in the same clock (README,
//    "Saving and restoring state"). The same inside the handler of an interrupt that came in a waiting instruction.
//
// The programs: one without enabled exceptions, where the MC68882 overlaps instructions, and one with DZ and OPERR
// enabled. An exception that is pending when the interrupt comes is in the state frame (UM 6-31 to 6-34), so the
// program has to get it after the interrupt, once. The handlers of these exceptions set bit 27 of the BIU flags, as
// the MC68882 needs it; a handler of interrupts must not (UM 5.2.2, 5-10 and 5-11; 5.2.3.6, 5-13).
//
// The test counts what the interrupts met: mid-instruction frames ($9, UM20 7.5.2.6; UM 6.2.5) and null, idle and busy
// state frames (UM 6.4.2). It fails if a kind never came. When the FPU saves a busy frame is not checked: that depends
// on the phase of the instruction (UM 6-36), and the library lets an instruction end first (docs/fpu.md).
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

using m68k::FpuModel;
using m68k::FpuState;
using m68k::Mc68881;
using m68k::Mc68881State;

namespace {

int failures = 0;
char title[160];

bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 40) printf("  %s: %s: got %llx, want %llx\n", title, what, got, want);
    return false;
}

// ---- The machine ----

const uint32_t SIZE = 0x8000, CODE = 0x1000, SWITCH = 0x2000, TRAPS = 0x2200, OTHERS = 0x2400;
const uint32_t STACKS = 0x3000, ISP = 0x4000, MSP = 0x5000; // both stacks are between STACKS and MSP
const uint32_t DATA = 0x5000, OUT = 0x6000, LOG = 0x7000;
const uint32_t TASK = 0x7800, NULLS = 0x7900; // the results of the interrupt handler; a null frame
const int LEVEL = 3, DZ = 50, OPERR = 52;     // vectors: UM Table 6-1 (6-4)

class Board : public m68k::Bus {
public:
    uint8_t ram[SIZE];
    uint64_t last = 0; // the time of the FPU, in clocks of the CPU. The FPU has twice as many
    int acknowledged = 0;
    Mc68881* chip = nullptr;
    m68k::Cpu* cpu = nullptr;

    uint8_t read8(uint32_t a, int) override { return ram[a % SIZE]; }
    uint16_t read16(uint32_t a, int) override {
        a %= SIZE;
        return (uint16_t)(ram[a] << 8 | ram[a + 1]);
    }
    void write8(uint32_t a, uint8_t v, int) override { ram[a % SIZE] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        a %= SIZE;
        ram[a] = (uint8_t)(v >> 8);
        ram[a + 1] = (uint8_t)v;
    }
    int interruptAck(int level) override {
        check("level", (unsigned)level, LEVEL);
        acknowledged++;
        cpu->setIPL(0);
        return -1;
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        pass();
        return chip->cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        pass();
        return chip->cpuSpaceWrite(a, size, v);
    }
    void pass() {
        chip->addCycles((uint32_t)(2 * (cpu->cycles() - last)));
        last = cpu->cycles();
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % SIZE];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) ram[a + (uint32_t)i] = (uint8_t)(v >> 8 * (size - 1 - i));
    }
};

struct Machine {
    Board board;
    Mc68881 chip;
    m68k::Cpu cpu;

    explicit Machine(FpuModel model) : chip(model), cpu(&board) {
        board.chip = &chip;
        board.cpu = &cpu;
        chip.setTiming(true);
        if (!cpu.setModel(m68k::Model::M68020)) check("setModel()", 0, 1);
    }
};

// ---- Programs ----

struct Entry { // what a handler of an FP exception writes to the log
    uint32_t vector, pc, format;
};

struct Program {
    const char* name;
    uint8_t image[SIZE];
    uint32_t at, end;
    Entry expected[16];
    int exceptions;

    Program& w(uint32_t v) {
        image[at++] = (uint8_t)(v >> 8);
        image[at++] = (uint8_t)v;
        return *this;
    }
    Program& l(uint32_t v) { return w(v >> 16).w(v); }
    // FPU instructions: FPm to FPn, and with an effective address (bits 5-0 of the operation word)
    Program& reg(int m, int n, int op) { return w(0xf200).w((uint32_t)(m << 10 | n << 7 | op)); }
    Program& in(int ea, int format, int n, int op) {
        return w(0xf200u | (uint32_t)ea).w((uint32_t)(0x4000 | format << 10 | n << 7 | op));
    }
    Program& out(int ea, int format, int m, int k = 0) {
        return w(0xf200u | (uint32_t)ea).w((uint32_t)(0x6000 | format << 10 | m << 7 | (k & 0x7f)));
    }
    // The instruction that comes next takes this exception. Pre-instruction: frame $0 with its address;
    // mid-instruction, after a store: frame $9 with the address after it, `length` bytes on (UM 6-2; UM20 7.4.18,
    // 7.4.19). An MC68882 can also report an exception of the instruction before in the middle of one that overlaps it
    // (UM 6-2); the library does not overlap instructions while an exception is enabled (docs/fpu.md, "Timing")
    Program& reports(int vector, int length = 0) {
        const Entry e = {(uint32_t)vector, at + (uint32_t)length, (length ? 0x9000u : 0u) | (uint32_t)vector * 4};
        expected[exceptions++] = e;
        return *this;
    }
};

enum Ea { DN = 0, IND0 = 020, IND1 = 021, POST1 = 031, PRE1 = 041, D16A0 = 050, D16A1 = 051, IMMEDIATE = 074 };
enum Format { L, S, X, P, W, D, B, P_DN };
enum Op { FMOVE = 0x00, FSQRT = 0x04, FETOX = 0x10, FTAN = 0x0f, FSIN = 0x0e, FDIV = 0x20, FMOD = 0x21, FADD = 0x22,
          FMUL = 0x23, FREM = 0x25, FSUB = 0x28, FSINCOS = 0x30, FCMP = 0x38 };
const uint32_t FNOP = 0xf2800000, FSAVE_PUSH = 0xf327, FRESTORE_POP = 0xf35f, NOP = 0x4e71, RTE = 0x4e73;

uint32_t biu(FpuModel model) { return model == FpuModel::MC68881 ? 0x18 : 0x38; } // UM Figures 6-4 and 6-5
uint32_t idleSize(FpuModel model) { return biu(model); } // of the format word; the frame is 4 bytes longer

// Vectors, handlers and data
void common(Program& p, FpuModel model) {
    memset(p.image, 0, SIZE);
    p.exceptions = 0;
    for (uint32_t v = 0; v < 64; v++) { // an exception that should not come stays in its handler
        p.at = 4 * v;
        p.l(OTHERS + 4 * v);
        p.at = OTHERS + 4 * v;
        p.w(0x60fe).w(NOP);
    }
    p.at = 4 * (24 + (uint32_t)LEVEL);
    p.l(SWITCH);

    // The task switch. Of the frame that it saves nothing is changed
    p.at = SWITCH;
    p.w(FSAVE_PUSH);
    p.w(0xf227).w(0xe0ff);           // FMOVEM.X FP0-FP7,-(A7)
    p.w(0xf227).w(0xbc00);           // FMOVEM.L FPCR/FPSR/FPIAR,-(A7)
    p.w(0xf379).l(NULLS);            // FRESTORE (NULLS).L
    p.w(0xf239).w(0x6b80).l(TASK);   // FMOVE.X FP7,(TASK).L: a NAN, as after a reset (UM 6.4.2.1)
    p.w(0xf23c).w(0x4000).l(49);     // FMOVE.L #49,FP0
    p.w(0xf200).w(0x0004);           // FSQRT.X FP0
    p.w(0xf239).w(0x6400).l(TASK + 12); // FMOVE.S FP0,(TASK+12).L
    p.w(0xf23c).w(0x9000).l(0x0420); // FMOVE.L #DZ + round to minus infinity,FPCR
    p.w(0xf23c).w(0x4020).l(0);      // FDIV.L #0,FP0: busy, and its exception must not get to the program
    p.w(0xf21f).w(0x9c00);           // FMOVEM.L (A7)+,FPCR/FPSR/FPIAR
    p.w(0xf21f).w(0xd0ff);           // FMOVEM.X (A7)+,FP0-FP7
    p.w(FRESTORE_POP).w(RTE);

    // The exceptions: vector, stacked PC and format of the exception's frame, and the format word of the FPU's
    static const int vectors[] = {DZ, OPERR};
    for (uint32_t i = 0; i < 2; i++) {
        const uint32_t handler = TRAPS + 0x80 * i, frame = 4 + idleSize(model) + 4;
        p.at = 4 * (uint32_t)vectors[i];
        p.l(handler);
        p.at = handler;
        p.w(FSAVE_PUSH);
        p.w(0x08ef).w(3).w(biu(model));      // BSET #3,(biu,A7)
        p.w(0x2f08).w(0x2079).l(LOG);        // MOVE.L A0,-(A7); MOVEA.L (LOG).L,A0
        p.w(0x30fc).w((uint32_t)vectors[i]); // MOVE.W #vector,(A0)+
        p.w(0x20ef).w(frame + 2);            // MOVE.L (PC of the frame,A7),(A0)+
        p.w(0x30ef).w(frame + 6);            // MOVE.W (format of the frame,A7),(A0)+
        p.w(0x30ef).w(4);                    // MOVE.W (format word of the FPU,A7),(A0)+
        p.w(0x23c8).l(LOG).w(0x205f);        // MOVE.L A0,(LOG).L; MOVEA.L (A7)+,A0
        p.w(FRESTORE_POP).w(RTE);
    }
    p.at = LOG;
    p.l(LOG + 4);

    p.at = DATA; // FP0 to FP7: 0.5, 2, 3, -7.25, 0, 1e18, pi, 1
    p.l(0x3ffe0000).l(0x80000000).l(0).l(0x40000000).l(0x80000000).l(0).l(0x40000000).l(0xc0000000).l(0);
    p.l(0xc0010000).l(0xe8000000).l(0).l(0).l(0).l(0).l(0x403a0000).l(0xde0b6b3a).l(0x76400000);
    p.l(0x40000000).l(0xc90fdaa2).l(0x2168c235).l(0x3fff0000).l(0x80000000).l(0);
    p.l(0x00010001).l(0x25000000).l(0); // DATA + 96: 12.5, packed decimal
    p.l(0x3fd55555).l(0x55555555);      // DATA + 108: 0.333..., D
    p.l(0x40490fdb);                    // DATA + 116: 3.14159274, S

    p.at = CODE;
    p.w(0x207c).l(DATA).w(0x227c).l(OUT); // MOVEA.L #DATA,A0; MOVEA.L #OUT,A1
}

void store(Program& p) { // all registers of the FPU, at OUT + $180. The CPU waits for the end of the last instruction
    p.w(0xf229).w(0xf0ff).w(0x180); // FMOVEM.X FP0-FP7,(d16,A1)
    p.w(0xf229).w(0xbc00).w(0x1e0); // FMOVEM.L FPCR/FPSR/FPIAR,(d16,A1)
    p.end = p.at;
    for (int i = 0; i < 4; i++) p.w(NOP);
}

// Without exceptions. Where the comment says "waits", the FPU makes the CPU wait in the instruction
void mainProgram(Program& p, FpuModel model) {
    common(p, model);
    p.name = "main program";
    p.w(FNOP >> 16).w(FNOP);
    p.w(0xf210).w(0xd0ff);         // FMOVEM.X (A0),FP0-FP7
    p.w(0x7205).w(0x7403);         // MOVEQ #5,D1; MOVEQ #3,D2 (k-factor)
    p.reg(0, 0, FSIN);
    p.in(D16A0, D, 7, FMUL).w(108); // the MC68882 converts the operand meanwhile
    p.reg(1, 6, FMOVE);
    p.reg(1, 2, FDIV);              // FP2 = 3 / 2
    p.out(D16A1, S, 2).w(0);
    p.reg(1, 3, FMOD);              // FP3 = -7.25 mod 2 = -1.25
    p.out(D16A1, P_DN, 3, 2 << 4).w(0x10); // {D2}: waits
    p.in(D16A0, P, 5, FMOVE).w(96);
    p.out(D16A1, P, 5, 3).w(0x20);  // {#3}: waits
    p.in(DN + 1, L, 5, FADD);       // FP5 = 12.5 + 5
    p.w(0xc2fc).w(0x0123);          // MULU #$123,D1, while the FPU is busy
    p.out(DN + 3, L, 5);            // waits
    p.w(0x43e9).w(0x40);            // LEA ($40,A1),A1
    p.reg(5, 4, FSQRT);
    p.out(POST1, X, 5);
    p.out(POST1, X, 4);             // waits for FSQRT
    p.out(POST1, B, 5);
    p.out(POST1, W, 5);
    p.w(0x5249);                    // ADDQ.W #1,A1
    p.out(PRE1, D, 4);
    p.w(0x43f8).w(OUT);             // LEA (OUT).W,A1
    p.reg(1, 5, FCMP);
    p.w(0xf282).w(4);               // FBOGT.W over the next instruction: waits
    p.w(0x7aff);                    // MOVEQ #-1,D5
    p.w(0xf240 | D16A1).w(0x0005).w(0x70); // FSOLE (d16,A1)
    p.w(0x7801);                    // MOVEQ #1,D4
    const uint32_t loop = p.at;
    p.in(IMMEDIATE, L, 6, FADD).l(100000);
    p.reg(6, 6, FTAN);
    p.w(0xf24c).w(0x0008);          // FDBUN D4,loop: waits
    p.w(loop - p.at);
    p.reg(6, 7, FETOX);
    p.w(0xf27c).w(0x0008);          // FTRAPUN, not taken: waits
    p.w(0xf23c).w(0x9000).l(0x0050); // FMOVE.L #single + round to zero,FPCR
    p.reg(1, 7, FREM);
    p.w(0xf200).w(0x5c00 | 6 << 7 | 0x32); // FMOVECR #$32 (1),FP6
    p.in(D16A0, S, 6, FDIV).w(116);
    p.reg(5, 6, FSUB);
    p.w(0xf23c).w(0x9000).l(0);     // FPCR = 0: waits
    p.in(D16A0, X, 0, FSINCOS + 1).w(72); // sine to FP0, cosine to FP1
    p.w(FSAVE_PUSH).w(FRESTORE_POP); // the program's own frame; FSAVE waits
    p.reg(0, 1, FADD);
    p.w(0xf229).w(0xf060).w(0x80);  // FMOVEM.X FP1-FP2,(d16,A1): waits
    p.reg(1, 1, FSIN);
    p.out(D16A1, P, 1, 17).w(0xa0); // waits
    store(p);
}

// DZ and OPERR enabled
void trapProgram(Program& p, FpuModel model) {
    common(p, model);
    p.name = "exceptions";
    p.w(0xf210).w(0xd0ff);           // FMOVEM.X (A0),FP0-FP7. FP4 = 0
    p.w(0xf23c).w(0x9000).l(0x2400); // FMOVE.L #OPERR + DZ,FPCR
    p.reg(4, 1, FDIV);
    p.w(0x5283).w(0xc6fc).w(77);     // ADDQ.L #1,D3; MULU #77,D3
    p.reports(DZ).reg(0, 0, FSQRT);
    p.reg(4, 2, FDIV);
    p.w(0xf211).w(0xf020);           // FMOVEM.X FP2,(A1) does not report it (UM 6-37)
    p.reports(DZ).out(D16A1, D, 6).w(0x10);
    p.in(IMMEDIATE, L, 6, FDIV).l(0);
    p.reports(DZ).w(0xf28e).w(4);    // FBNE.W, taken
    p.w(0x7aff);                     // MOVEQ #-1,D5
    p.reports(OPERR, 4).out(DN + 6, W, 5); // 1e18 is too large for a word
    p.reg(6, 7, FMUL);
    p.reg(4, 7, FDIV);
    p.w(FSAVE_PUSH).w(FRESTORE_POP); // it is in the frame, and comes back
    p.reports(DZ).in(IND0, X, 3, FADD);
    p.reports(OPERR, 6).out(D16A1, L, 5).w(0x20);
    p.reg(0, 0, FSIN);
    store(p);
}

// ---- Runs ----

const uint64_t MAX_STEPS = 100000;

struct Counts {
    int runs, mid;           // interrupts: all, with frame $9
    int null, idle, busy;    // the state frame of the FPU
    int pending, midPending; // an idle frame with an exception that was not reported yet; the same in a frame $9
};
Counts counts;
int saves = 0;

void begin(Machine& m, const Program& p, bool master) {
    memcpy(m.board.ram, p.image, SIZE);
    m68k::Registers r;
    m.cpu.getRegisters(r);
    for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x11111111 * i;
    for (uint32_t i = 0; i < 7; i++) r.a[i] = 0x01010101 * i;
    r.usp = 0x1234;
    r.ssp = master ? MSP : ISP;
    r.sr = master ? 0x3000 : 0x2000; // S, and the mask 0
    r.pc = CODE;
    r.prefetch[0] = m.board.read16(CODE, 6);
    r.prefetch[1] = m.board.read16(CODE + 2, 6);
    m.cpu.setRegisters(r);
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.msp = MSP;
    c.isp = ISP;
    c.cacr = 1; // the instruction cache
    check("setControlRegisters()", m.cpu.setControlRegisters(c), true);
}

// One step(), or run(1), which can be more than one instruction. False if the program is not going on
bool go(Machine& m, bool byRun = false) {
    if (byRun) m.cpu.run(1);
    else m.cpu.step();
    const uint32_t pc = m.cpu.pc();
    if (pc < OTHERS || pc >= OTHERS + 4 * 64) return true;
    check("an unexpected exception, vector", (pc - OTHERS) / 4, 0);
    return false;
}

void finish(Machine& m, const Program& p, bool byRun = false) {
    for (uint64_t n = 0; m.cpu.pc() != p.end; n++) {
        if (!go(m, byRun)) return;
        if (n == MAX_STEPS) {
            check("the program does not end", 1, 0);
            return;
        }
    }
}

void sameMemory(const Machine& m, const Machine& ref, bool task) {
    static const uint32_t areas[][2] = {{0, STACKS}, {MSP, TASK}, {TASK, SIZE}}; // not the stacks
    for (int i = 0; i < (task ? 3 : 2); i++) {
        const uint32_t from = areas[i][0], to = areas[i][1];
        if (!memcmp(m.board.ram + from, ref.board.ram + from, to - from)) continue;
        for (uint32_t a = from; a < to; a++) {
            if (m.board.ram[a] == ref.board.ram[a]) continue;
            char where[40];
            snprintf(where, sizeof where, "memory at %x", (unsigned)a);
            check(where, m.board.ram[a], ref.board.ram[a]);
            break;
        }
    }
}

// The registers of both chips and the memory at the end of a program
void sameResults(const Machine& m, const Machine& ref) {
    m68k::Registers a, b;
    m.cpu.getRegisters(a);
    ref.cpu.getRegisters(b);
    for (int i = 0; i < 8; i++) check("Dn", a.d[i], b.d[i]);
    for (int i = 0; i < 7; i++) check("An", a.a[i], b.a[i]);
    check("A7", a.ssp, b.ssp);
    check("USP", a.usp, b.usp);
    check("SR", a.sr, b.sr);
    check("PC", a.pc, b.pc);
    m68k::ControlRegisters c, d;
    m.cpu.getControlRegisters(c);
    ref.cpu.getControlRegisters(d);
    check("MSP", c.msp, d.msp);
    check("ISP", c.isp, d.isp);
    Mc68881State s, t;
    m.chip.saveState(s);
    ref.chip.saveState(t);
    for (int i = 0; i < 8; i++) {
        check("FP register, sign and exponent", s.fpu.fp[i].signExp, t.fpu.fp[i].signExp);
        check("FP register, mantissa", s.fpu.fp[i].mant, t.fpu.fp[i].mant);
    }
    check("FPCR", s.fpu.fpcr, t.fpu.fpcr);
    check("FPSR", s.fpu.fpsr, t.fpu.fpsr);
    check("FPIAR", s.fpu.fpiar, t.fpu.fpiar);
    check("pending exception", s.fpu.pending, t.fpu.pending);
    sameMemory(m, ref, false);
}

// The same, and all else that a copy of the machine has to have in common with the original
void sameState(const Machine& m, const Machine& ref) {
    sameResults(m, ref);
    sameMemory(m, ref, true);
    check("clocks", m.cpu.cycles(), ref.cpu.cycles());
    check("time of the FPU", m.board.last, ref.board.last);
    check("interrupts", (unsigned)m.board.acknowledged, (unsigned)ref.board.acknowledged);
    Mc68881State s, t;
    m.chip.saveState(s);
    ref.chip.saveState(t);
    check("exceptional operand", s.fpu.exceptional.signExp, t.fpu.exceptional.signExp);
    check("exceptional operand, mantissa", s.fpu.exceptional.mant, t.fpu.exceptional.mant);
    check("phase", s.phase, t.phase);
    check("clocks of the FPU", s.clocks, t.clocks);
    check("clocks to wait for the FPU", s.waitClocks, t.waitClocks);
}

// The reference is right in what can be known without the FPU
void checkReference(const Machine& m, const Program& p) {
    const Board& b = m.board;
    check("the program ended", m.cpu.pc(), p.end);
    check("exceptions", (b.get(LOG, 4) - LOG - 4) / 10, (unsigned)p.exceptions);
    for (int i = 0; i < p.exceptions; i++) {
        const uint32_t at = LOG + 4 + 10 * (uint32_t)i;
        check("vector", b.get(at, 2), p.expected[i].vector);
        check("PC of the exception", b.get(at + 2, 4), p.expected[i].pc);
        check("format of the exception's frame", b.get(at + 6, 2), p.expected[i].format);
    }
    if (p.exceptions) return;
    check("3 / 2 as S", b.get(OUT, 4), 0x3fc00000);
    check("-7.25 mod 2 as P, {3}", b.get(OUT + 0x10, 4), 0x80000001); // -1.25
    check("its fraction", b.get(OUT + 0x14, 4), 0x25000000);
    check("12.5 as P, {3}", b.get(OUT + 0x20, 4), 0x00010001);
    check("its fraction", b.get(OUT + 0x24, 4), 0x25000000);
    check("12.5 + 5 as X", b.get(OUT + 0x40, 4), 0x40030000);
    check("its mantissa", b.get(OUT + 0x44, 4), 0x8c000000);
    m68k::Registers r;
    m.cpu.getRegisters(r);
    check("12.5 + 5 as L, to even", r.d[3], 18);
    check("FBOGT was taken", r.d[5], 0x55555555);
}

// In the handler after an interrupt: its frame. `before` is the PC of before the step: of the next instruction, or of
// the one that waits. Returns whether it is a frame $9
bool checkInterruptFrame(const Machine& m, uint32_t before, bool master) {
    const Board& b = m.board;
    m68k::Registers r;
    m.cpu.getRegisters(r);
    const uint32_t vector = 4 * (24 + (uint32_t)LEVEL);
    uint32_t sp = r.ssp;
    if (master) {
        check("throwaway frame", b.get(sp + 6, 2), 0x1000 | vector);
        m68k::ControlRegisters c;
        m.cpu.getControlRegisters(c);
        sp = c.msp;
    }
    const uint32_t format = b.get(sp + 6, 2);
    if (format == (0x9000 | vector)) {
        check("frame $9: address of the instruction", b.get(sp + 8, 4), before);
        return true;
    }
    check("frame of the interrupt", format, vector);
    check("stacked PC", b.get(sp + 2, 4), before);
    return false;
}

// The program with an interrupt request before step number `position`. Returns whether the FPU's frame was a busy one
bool interrupted(Machine& m, const Program& p, FpuModel model, bool master, uint64_t position) {
    begin(m, p, master);
    for (uint64_t i = 0; i < position; i++) m.cpu.step();
    m.cpu.setIPL(LEVEL);
    uint32_t before = 0;
    // The CPU takes it at once, except after the RTE of a frame $9: that instruction first reads the response again
    for (int i = 0; i < 3 && !m.board.acknowledged; i++) {
        before = m.cpu.pc();
        if (!go(m)) return false;
    }
    if (!check("the interrupt came", (unsigned)m.board.acknowledged, 1)) return false;
    if (!check("PC in the handler", m.cpu.pc(), SWITCH)) return false;
    const bool mid = checkInterruptFrame(m, before, master);
    for (uint64_t n = 0; m.cpu.pc() == SWITCH && n < MAX_STEPS; n++) m.cpu.step(); // until FSAVE is complete
    if (!check("PC after FSAVE", m.cpu.pc(), SWITCH + 2)) return false;
    m68k::Registers r;
    m.cpu.getRegisters(r);
    const uint32_t format = m.board.get(r.ssp, 2), size = format & 0xff; // UM Table 6-6
    const bool null = format >> 8 == 0, busy = !null && size != idleSize(model);
    if (busy) check("size of a busy frame", size, model == FpuModel::MC68881 ? 0xb4 : 0xd4);
    counts.runs++;
    counts.mid += mid;
    counts.null += null;
    counts.idle += !null && !busy;
    counts.busy += busy;
    // Bit 27 of the BIU flags is 0 (UM 6-32)
    const bool pending = !null && !busy && !(m.board.get(r.ssp + biu(model), 4) & 0x08000000);
    counts.pending += pending;
    counts.midPending += pending && mid;
    return busy;
}

void checkInterrupted(const Machine& m, const Machine& ref) {
    sameResults(m, ref);
    check("interrupts", (unsigned)m.board.acknowledged, 1);
    // The other task: a register after the null frame (UM 6.4.2.1: a nonsignaling NAN), and the square root of 49
    check("FP7 after the null frame", m.board.get(TASK, 4) >> 16 & 0x7fff, 0x7fff);
    check("its mantissa, not that of an infinity", m.board.get(TASK + 4, 4) >> 30, 3);
    check("7 as S", m.board.get(TASK + 12, 4), 0x40e00000);
}

// Copies the machine by its saved states, and finishes the program there
void finishCopy(const Machine& m, Machine& other, const Machine& ref, const Program& p, bool byRun) {
    m68k::CpuState cpu;
    m68k::CacheState cache;
    Mc68881State chip;
    m.cpu.saveState(cpu);
    check("saveCacheState()", m.cpu.saveCacheState(cache), true);
    m.chip.saveState(chip);
    memcpy(other.board.ram, m.board.ram, SIZE);
    other.board.last = m.board.last;
    other.board.acknowledged = m.board.acknowledged;
    if (!check("Cpu::loadState()", other.cpu.loadState(cpu), true)) return;
    if (!check("loadCacheState()", other.cpu.loadCacheState(cache), true)) return;
    if (!check("Mc68881::loadState()", other.chip.loadState(chip), true)) return;
    saves++;
    finish(other, p, byRun);
    sameState(other, ref);
}

void name(FpuModel model, const Program& p, const char* what, uint64_t position) {
    snprintf(title, sizeof title, "%s, %s, %s %llu", model == FpuModel::MC68881 ? "MC68881" : "MC68882", p.name, what,
             (unsigned long long)position);
}

void test(FpuModel model, const Program& p) {
    // With M = 1 only some positions: the FPU has the same states there, only the frames of the CPU are others
    const uint64_t masterStride = 3;
    uint64_t steps = 0;
    for (int master = 0; master < 2; master++) {
        name(model, p, "reference, M =", (uint64_t)master);
        Machine ref(model);
        begin(ref, p, master != 0);
        for (steps = 0; ref.cpu.pc() != p.end && steps < MAX_STEPS; steps++) {
            if (!go(ref)) return;
        }
        checkReference(ref, p);
        if (failures) return; // the rest would say the same many times

        uint64_t busyAt = 0;
        bool anyBusy = false;
        for (uint64_t i = 0; i < steps; i += master ? masterStride : 1) {
            name(model, p, master ? "M = 1, interrupt before step" : "interrupt before step", i);
            Machine m(model);
            if (interrupted(m, p, model, master != 0, i) && !anyBusy) {
                anyBusy = true;
                busyAt = i;
            }
            finish(m, p);
            checkInterrupted(m, ref);
        }

        Machine other(model);
        if (!master) {
            Machine m(model);
            begin(m, p, false);
            for (uint64_t i = 0; i <= steps; i++) {
                name(model, p, i % 2 ? "saved, then run(1), step" : "saved, step", i);
                finishCopy(m, other, ref, p, i % 2 != 0);
                if (i < steps) go(m);
            }
            name(model, p, "after all copies, step", steps);
            sameState(m, ref); // saving has changed nothing
        }
        // Inside the handler, after FSAVE of a busy frame, or of the first step
        Machine whole(model), m(model);
        name(model, p, "interrupt to save in, before step", busyAt);
        const Counts keep = counts;
        interrupted(whole, p, model, master != 0, busyAt);
        finish(whole, p);
        checkInterrupted(whole, ref);
        interrupted(m, p, model, master != 0, busyAt);
        counts = keep;
        for (uint64_t i = 0; m.cpu.pc() >= SWITCH && m.cpu.pc() < TRAPS && i < MAX_STEPS; i++) {
            name(model, p, "saved in the handler, step", i);
            finishCopy(m, other, whole, p, i % 2 != 0);
            go(m);
        }
    }

    name(model, p, "run(1), steps", steps);
    Machine a(model), b(model);
    begin(a, p, false);
    finish(a, p);
    begin(b, p, false);
    finish(b, p, true);
    sameState(b, a);
    printf("%s, %s: %llu steps\n", model == FpuModel::MC68881 ? "MC68881" : "MC68882", p.name,
           (unsigned long long)steps);
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020)) {
        printf("FAIL: no 68020\n");
        return 1;
    }
    static Program p;
    for (int i = 0; i < 2; i++) {
        const FpuModel model = i ? FpuModel::MC68882 : FpuModel::MC68881;
        counts = Counts();
        mainProgram(p, model);
        test(model, p);
        trapProgram(p, model);
        test(model, p);
        printf("  %d interrupts, %d with frame $9; FSAVE: %d null, %d idle, %d busy; %d with a pending exception, "
               "%d of them in a frame $9\n", counts.runs, counts.mid, counts.null, counts.idle, counts.busy,
               counts.pending, counts.midPending);
        snprintf(title, sizeof title, "%s, all interrupts", i ? "MC68882" : "MC68881");
        check("one inside a waiting instruction (frame $9)", counts.mid > 0, true);
        check("one with a null frame", counts.null > 0, true);
        check("one with an idle frame", counts.idle > 0, true);
        check("one with a busy frame", counts.busy > 0, true);
        check("one with a pending exception", counts.pending > 0, true);
        check("one with it inside a waiting instruction", counts.midPending > 0, true);
    }
    printf("%s: m68020 with the MC68881, interrupts and saved states (%d saved states, %d failures)\n",
           failures ? "FAIL" : "PASS", saves, failures);
    return failures ? 1 : 0;
}
