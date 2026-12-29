// Access errors of the MC68040 (M13.8), bus errors only: frame $7, the restart of instructions, the write-backs that
// the handler does, RTE of frame $7, failed instruction fetches and double bus faults.
//
// The main check: each data access of each instruction fails in turn. A handler that uses nothing but the frame does
// the write-backs 1, 2 and 3 (UM40 8-29) and an RTE. Registers and memory are then those of a run without the fault.
// The state inside the handler, every field of the frame, and the bus calls after the fault and after the RTE are
// compared too, so that a core that restarts too much or repeats an access doesn't pass.
//
// Sources: UM40, the M68040 User's Manual, Rev. 1: 7-6 to 7-9 (misaligned operands), 8-6 to 8-8 (access and address
// errors, double bus faults), 8-19, 8-20 (priorities), 8-24 to 8-31 (frame $7, SSW, Tables 8-5 and 8-6, RTE).
//
// Choices of yac68k (issue #165), where the manual leaves the case open or says two things:
// - The stacked PC (UM40 8-24 "next instruction", 8-7 "executing at the time the fault was detected"): after a failed
//   read the instruction itself, with An and SR as before it; after a failed write the next instruction, everything
//   else being done. MOVEM, MOVEP, FP instructions, and BSR and JSR to an odd address start again after a write too.
// - A second write that was still to come is write-back 3.
// - One access is at most a long word: a register of MOVEM, each long word of a longer FP operand or frame.
// - A bit field of 5 bytes is a long word and a byte, 3 bytes: a word and a byte (at an odd address a byte and a word).
//   UM40 10-15, 10-16: a field that spans a long-word boundary accesses two memory addresses; the sizes are open. SIZE
//   has no 3 bytes, and a frame has room for two writes, so 5 bytes at 4n + 1 cannot be split at the boundary.
// - A fault in the stacking of another exception, or of its vector: the instruction (after an interrupt the next one),
//   and the exception comes again. In that of a trace exception: CT, the address field having the traced instruction.
//   In that of an interrupt: the handler has its mask, the frame the SR before it.
// - The fault address of an instruction fetch is that of its long word, SIZE a long word.
// - Fields that have no meaning in a case are 0. The address field of MOVEM is where its transfers start: An itself for
//   (An)+ and -(An).
// - RTE: several continuation bits (undefined, UM40 8-28): the first of CP, CU, CT, CM. CP without a pending exception,
//   and CM without a MOVEM at the PC, have no effect. CM works in every addressing mode of MOVEM (UM40 8-27; 8-25 names
//   three). A fault while RTE reads its frame is an access error below that frame (UM40 8-28; 8-7 has a double fault).
//
// Written without reading the core, except testRteTraced() and testTime(). Not compared otherwise: clocks, the
// instruction fetches of a run without a fault, the order of the frame's writes and of RTE's reads.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

namespace {

using m68k::ControlRegisters;
using m68k::Registers;

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MSP = 0x9000, MASK = 0xfffff;
const uint32_t DATA = 0x3000; // A0; A1 = DATA + $100 ...
const uint32_t FRAME = 60;    // bytes of a frame $7
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const uint16_t T1 = 0x8000, T0 = 0x4000, S = 0x2000, M = 0x1000;
// The special status word (UM40 Figure 8-7) and V of a write-back status (Figure 8-8)
const uint16_t CP = 0x8000, CU = 0x4000, CT = 0x2000, CM = 0x1000, LK = 0x0200, RW = 0x0100;
const uint32_t V = 0x80;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }
uint32_t off(uint32_t a, uint32_t b) { return (a - b) & MASK; }
bool overlap(uint32_t a, uint32_t n, uint32_t b, uint32_t m) { return off(a, b) < m || off(b, a) < n; }

// ---- Messages: the case that runs is described when a check fails ----

int failures = 0;
const char* title = "";
uint16_t words[12]; // the instruction
int nWords = 0;
int failing = -1; // the number of the data call that fails

bool report(const char* what) {
    if (++failures > 80) return false;
    printf("  %s:", title);
    for (int i = 0; i < nWords; i++) printf(" %04x", words[i]);
    if (failing >= 0) printf(", data call %d fails", failing);
    printf(": %s", what);
    return true;
}
bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (report(what)) printf(": got %llx, want %llx\n", got, want);
    return false;
}
bool expect(const char* what, bool ok) {
    if (!ok && report(what)) printf("\n");
    return ok;
}

// ---- The bus: 1 MB, mirrored, with an undo journal and a log of the data calls ----

struct Call {
    char kind;
    int size;
    uint32_t addr, value;
    int fc;
    bool lock;
    bool operator==(const Call& o) const {
        return kind == o.kind && size == o.size && addr == o.addr && value == o.value && fc == o.fc && lock == o.lock;
    }
};
const int CALLS = 256;

class Mem : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    Call log[CALLS];
    int count = 0, fetches = 0;
    int failAt = -1;       // the data call that fails, once
    uint32_t badCode = 0;  // each fetch that touches this long word fails, if not 0
    int badCodeSize = 4;   // or these bytes
    uint32_t badData = 0, badSize = 0; // each data call that touches these bytes fails, if badSize is not 0
    m68k::Cpu* cpu = nullptr;
    uint32_t jAddr[8192];
    uint8_t jOld[8192];
    int jN = 0;
    bool locked = false;

    void set8(uint32_t a, uint8_t v) {
        a &= MASK;
        if (!expect("journal full", jN < 8192)) return;
        jAddr[jN] = a;
        jOld[jN++] = m[a];
        m[a] = v;
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) set8(a + (uint32_t)i, (uint8_t)(v >> (8 * (size - 1 - i))));
    }
    void undo() {
        while (jN > 0) {
            jN--;
            m[jAddr[jN]] = jOld[jN];
        }
    }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) == 2) { // an instruction fetch: operands are data accesses, also PC-relative ones (UM40 8-28)
            fetches++;
            if (badCode && overlap(a, (uint32_t)size, badCode, (uint32_t)badCodeSize)) cpu->busError(a, false, fc);
            return;
        }
        if (count < CALLS) log[count] = Call{kind, size, a, v, fc, locked};
        if (count++ == failAt || (badSize && overlap(a, (uint32_t)size, badData, badSize))) {
            failAt = -1;
            cpu->busError(a, kind == 'w', fc);
        }
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void busLock(bool on) override { locked = on; }
};

Mem mem;
m68k::Cpu cpu(&mem);
m68k::M68040Unit unit;
m68k::M68040Fpu fpu;

// NOPs everywhere; vectors at 0; an RTE at the access error handler; what RTS, RTR and RTE take from the stacks
void fill() {
    for (uint32_t a = 0; a <= MASK; a += 2) {
        mem.m[a] = (uint8_t)(NOP >> 8);
        mem.m[a + 1] = (uint8_t)NOP;
    }
    mem.jN = 0;
    for (int v = 2; v < 256; v++) mem.put(4 * (uint32_t)v, 4, handler(v));
    mem.put(0, 4, SSP);
    mem.put(4, 4, CODE);
    mem.put(handler(2), 2, RTE);
    const uint32_t stacks[] = {SSP, USP, MSP};
    for (uint32_t sp : stacks) { // SR $2700, PC $2000, format 0, for RTE
        mem.put(sp, 4, 0x27000000);
        mem.put(sp + 4, 4, 0x20000000);
    }
    mem.jN = 0;
}

// ---- The start of a case, and what is compared ----

struct Poke {
    uint32_t addr;
    int size;
    uint32_t value;
};
struct State {
    Registers r;
    ControlRegisters c;
    m68k::M68040FpuRegisters f;
};

uint16_t sr0 = 0x2700;
uint32_t offset0 = 0;     // added to A0-A6
uint32_t pc0 = CODE;      // where the program starts; the instruction is at CODE
const Poke* pokes = nullptr; // memory of a case, besides fill()
int nPokes = 0;
int dcReg = -1, dcReg2 = -1; // data registers with a value of a case
uint32_t dcValue = 0, dcValue2 = 0;
uint32_t sfc0 = 1, dfc0 = 1;
uint32_t fpcr0 = 0, fpsr0 = 0;
int irq = 0; // an interrupt request when the instruction starts

bool lineF() { return words[0] >= 0xf000; }

void getState(State& s) {
    cpu.getRegisters(s.r);
    cpu.getControlRegisters(s.c);
    if (lineF()) fpu.getRegisters(s.f);
}

void start() {
    if (cpu.halted() || cpu.stopped() || lineF()) cpu.reset(); // the FPU too: no pending exception
    cpu.setIPL(0);
    mem.failAt = -1;
    mem.badCode = mem.badSize = 0;
    mem.locked = false;
    for (int i = 0; i < nPokes; i++) mem.put(pokes[i].addr, pokes[i].size, pokes[i].value);
    for (int i = 0; i < nWords; i++) mem.put(CODE + 2 * (uint32_t)i, 2, words[i]);
    Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = DATA + 0x100 * (uint32_t)i + offset0;
    if (dcReg >= 0) r.d[dcReg] = dcValue;
    if (dcReg2 >= 0) r.d[dcReg2] = dcValue2;
    r.usp = USP;
    r.ssp = sr0 & M ? MSP : SSP;
    r.sr = sr0;
    r.pc = pc0;
    r.prefetch[0] = (uint16_t)mem.get(pc0, 2);
    r.prefetch[1] = (uint16_t)mem.get(pc0 + 2, 2);
    cpu.setRegisters(r);
    ControlRegisters c;
    c.sfc = sfc0;
    c.dfc = dfc0;
    c.isp = SSP;
    c.msp = MSP;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
    cpu.setRegisters(r);
    if (irq == 7) { // the edge to level 7 is seen between two instructions (m68k.h)
        cpu.step();
        cpu.setRegisters(r);
    }
    if (lineF()) {
        m68k::M68040FpuRegisters f;
        for (int i = 0; i < 8; i++) { // 1.5 * 2^i and so on, all different
            f.fp[i].signExp = (uint16_t)(0x3fff + i);
            f.fp[i].mant = 0xc000000000000000ull | (uint64_t)(i + 1) << 44;
        }
        f.fpcr = fpcr0;
        f.fpsr = fpsr0;
        f.fpiar = 0x1234;
        expect("setRegisters() of the FPU refused", fpu.setRegisters(f));
    }
    mem.count = mem.fetches = 0;
}

// Registers and control registers as in want, but the SP, SR and PC, which the caller gives
void checkState(const char* where, const State& want, uint32_t ssp, uint16_t sr, uint32_t pc) {
    State s;
    getState(s);
    char what[80];
    for (int i = 0; i < 8; i++) {
        snprintf(what, sizeof what, "D%d %s", i, where);
        check(what, s.r.d[i], want.r.d[i]);
    }
    for (int i = 0; i < 7; i++) {
        snprintf(what, sizeof what, "A%d %s", i, where);
        check(what, s.r.a[i], want.r.a[i]);
    }
    snprintf(what, sizeof what, "USP, SSP, SR, PC %s", where);
    check(what, s.r.usp, want.r.usp);
    check(what, s.r.ssp, ssp);
    check(what, s.r.sr, sr);
    check(what, s.r.pc, pc);
    snprintf(what, sizeof what, "the other SP, VBR, SFC, DFC or CACR %s", where);
    expect(what, s.c.vbr == want.c.vbr && s.c.sfc == want.c.sfc && s.c.dfc == want.c.dfc && s.c.cacr == want.c.cacr &&
                     (sr & M ? s.c.isp == want.c.isp : s.c.msp == want.c.msp));
    if (lineF()) {
        snprintf(what, sizeof what, "FP registers %s", where);
        bool same = s.f.fpcr == want.f.fpcr && s.f.fpsr == want.f.fpsr && s.f.fpiar == want.f.fpiar;
        for (int i = 0; i < 8; i++)
            same = same && s.f.fp[i].signExp == want.f.fp[i].signExp && s.f.fp[i].mant == want.f.fp[i].mant;
        expect(what, same);
    }
}
void checkState(const char* where, const State& want) { checkState(where, want, want.r.ssp, want.r.sr, want.r.pc); }

// ---- Frame $7 (UM40 8-24) ----

struct Frame {
    uint16_t sr = 0;
    uint32_t pc = 0, ea = 0;
    uint16_t ssw = 0;
    uint32_t s3 = 0, s1 = 0; // status of write-backs 3 and 1
    uint32_t fa = 0, a3 = 0, d3 = 0, a1 = 0, d1 = 0;
};

uint16_t sizeBits(int size) { return (uint16_t)((size == 1 ? 1 : size == 2 ? 2 : 0) << 5); } // as SIZ1, SIZ0 (UM40 5-7)
int sizeOf(uint32_t status) { return (status >> 5 & 3) == 1 ? 1 : (status >> 5 & 3) == 2 ? 2 : 4; }
// TT and TM: the function code of a normal access, or an alternate access (UM40 5-5, 5-6)
uint16_t typeBits(int fc) { return (uint16_t)(fc == 0 || fc == 3 || fc == 4 || fc == 7 ? 2 << 3 | fc : fc); }

// Table 8-5, the column of WB1D: each byte in the lane that its address has; the other lanes 0 (a choice)
uint32_t aligned(uint32_t addr, int size, uint32_t value) {
    uint32_t d = 0;
    for (int i = 0; i < size; i++)
        d |= (value >> (8 * (size - 1 - i)) & 0xff) << (24 - 8 * ((addr + (uint32_t)i) & 3));
    return d;
}

void checkFrame(uint32_t f, const Frame& w) {
    check("stacked SR", mem.get(f, 2), w.sr);
    check("stacked PC", mem.get(f + 2, 4), w.pc);
    check("format and vector offset", mem.get(f + 6, 2), 0x7008);
    check("effective address field", mem.get(f + 8, 4), w.ea);
    check("SSW", mem.get(f + 0x0c, 2), w.ssw);
    check("write-back 3 status", mem.get(f + 0x0e, 2), w.s3);
    check("write-back 2 status", mem.get(f + 0x10, 2), 0);
    check("write-back 1 status", mem.get(f + 0x12, 2), w.s1);
    check("fault address", mem.get(f + 0x14, 4), w.fa);
    check("write-back 3 address", mem.get(f + 0x18, 4), w.a3);
    check("write-back 3 data", mem.get(f + 0x1c, 4), w.d3);
    check("write-back 2 address", mem.get(f + 0x20, 4), 0);
    check("write-back 2 data", mem.get(f + 0x24, 4), 0);
    check("write-back 1 address", mem.get(f + 0x28, 4), w.a1);
    check("write-back 1 data", mem.get(f + 0x2c, 4), w.d1);
    for (uint32_t i = 0x30; i < FRAME; i += 4) check("push data", mem.get(f + i, 4), 0);
}

// What the handler does: write-backs 1, 2, 3 if they are valid (UM40 8-29), from the frame alone
void writeBacks(uint32_t f) {
    if (mem.get(f + 0x12, 2) & V) {
        const uint32_t a = mem.get(f + 0x28, 4), d = mem.get(f + 0x2c, 4);
        for (int i = 0; i < sizeOf(mem.get(f + 0x12, 2)); i++)
            mem.set8(a + (uint32_t)i, (uint8_t)(d >> (24 - 8 * ((a + (uint32_t)i) & 3))));
    }
    if (mem.get(f + 0x10, 2) & V) mem.put(mem.get(f + 0x20, 4), sizeOf(mem.get(f + 0x10, 2)), mem.get(f + 0x24, 4));
    if (mem.get(f + 0x0e, 2) & V) mem.put(mem.get(f + 0x18, 4), sizeOf(mem.get(f + 0x0e, 2)), mem.get(f + 0x1c, 4));
}

// ---- The run without a fault ----

State before, want; // at the start and at the end
Call clean[CALLS];
int cycles = 0;
uint32_t cleanAddr[8192];
uint8_t cleanVal[8192];
int cleanN = 0;
uint32_t stamp[MASK + 1], stampNow = 0;

int vectorOf(uint32_t pc) { // the vector whose handler starts at pc, or 0
    return pc >= handler(2) && pc <= handler(255) && (pc & 15) == 0 ? (int)((pc - handler(0)) >> 4) : 0;
}
void raise() {
    if (irq) cpu.setIPL(irq);
}

bool runClean() {
    failing = -1;
    start();
    getState(before);
    raise();
    cpu.step();
    cpu.setIPL(0);
    getState(want);
    cycles = mem.count;
    const bool ok = !cpu.halted() && !cpu.stopped() && cycles <= CALLS;
    if (ok) memcpy(clean, mem.log, sizeof(Call) * (size_t)cycles);
    cleanN = 0;
    for (int i = 0; i < mem.jN; i++) {
        cleanAddr[cleanN] = mem.jAddr[i];
        cleanVal[cleanN++] = mem.m[mem.jAddr[i]];
    }
    mem.undo();
    return ok;
}

// Memory after a faulted run: the bytes that the clean run wrote have its values; the others are unchanged, but for
// the frame at f
void checkMemory(uint32_t f) {
    bool same = true;
    stampNow++;
    for (int i = 0; i < cleanN; i++) {
        same = same && mem.m[cleanAddr[i]] == cleanVal[i];
        stamp[cleanAddr[i]] = stampNow;
    }
    expect("memory differs from the run without the fault", same);
    same = true;
    for (int i = 0; i < mem.jN; i++) { // the first journal entry of a byte has its value before
        const uint32_t a = mem.jAddr[i];
        if (stamp[a] == stampNow || off(a, f) < FRAME) continue;
        stamp[a] = stampNow;
        same = same && mem.m[a] == mem.jOld[i];
    }
    expect("a byte changed that the run without the fault doesn't write", same);
}

// The bus calls of one access (UM40 Table 7-3)
int split(uint32_t addr, int size, uint32_t* at, int* bytes) {
    int n = 0;
    while (size > 0) {
        const int part = (addr & 1) || size == 1 ? 1 : (addr & 2) || size < 4 ? 2 : 4;
        at[n] = addr;
        bytes[n++] = part;
        addr += (uint32_t)part;
        size -= part;
    }
    return n;
}

struct Access {
    int first, end; // calls [first, end)
    uint32_t addr, value;
    int size;
};
// Whether the clean calls from k on are one access of size at addr
bool accessAt(int k, uint32_t addr, int size, Access& a) {
    uint32_t at[4];
    int bytes[4];
    const int n = split(addr, size, at, bytes);
    if (k < 0 || k + n > cycles) return false;
    a = Access{k, k + n, addr, 0, size};
    for (int i = 0; i < n; i++) {
        const Call& c = clean[k + i];
        if (c.addr != at[i] || c.size != bytes[i] || c.kind != clean[k].kind || c.fc != clean[k].fc) return false;
        a.value = c.size == 4 ? c.value : a.value << (8 * c.size) | c.value;
    }
    return true;
}
// The access of size at addr that has clean call n
bool accessWith(int n, uint32_t addr, int size, Access& a) {
    for (int k = n; k >= 0 && k > n - 3; k--)
        if (accessAt(k, addr, size, a) && a.end > n) return true;
    return false;
}

// A bit field of 5 bytes from call k on: a long word and a byte in the frame. On the bus it is one operand of 5 bytes
// (README), so that a call can have bytes of both: that one counts as part of the long word, and hi has no call
bool fieldAt(int k, uint32_t addr, Access& lo, Access& hi) {
    uint32_t at[5];
    int bytes[5];
    const int n = split(addr, 5, at, bytes);
    if (k + n > cycles) return false;
    uint64_t v = 0;
    int second = k + n;
    for (int i = 0; i < n; i++) {
        const Call& c = clean[k + i];
        if (c.addr != at[i] || c.size != bytes[i] || c.kind != clean[k].kind || c.fc != clean[k].fc) return false;
        v = v << (8 * c.size) | c.value;
        if (c.addr == addr + 4) second = k + i;
    }
    lo = Access{k, second, addr, (uint32_t)(v >> 8), 4};
    hi = Access{second, k + n, addr + 4, (uint32_t)v & 0xff, 1};
    return true;
}

// ---- What an instruction does, by its first word (PRM) ----

struct Known { // the accesses of a case, in their order
    char kind;
    int size;
    uint32_t addr;
    int fc;
    bool lock;
};
const Known* known = nullptr;
int nKnown = 0;
Access knownAt[8];      // their calls in the run without a fault
bool continues = false; // an RTE that continues a trace exception: it is not traced itself

bool isMovem() { return (words[0] & 0xfb80) == 0x4880 && (words[0] & 0x38) >= 0x10; }
bool isMovep() { return (words[0] & 0xf138) == 0x0108; }
bool isCall() { return (words[0] & 0xff00) == 0x6100 || (words[0] & 0xffc0) == 0x4e80; } // BSR, JSR

long runs = 0, leftOut = 0;

// Everything between the call that fails and the handler: the frame and vector 2 alone, and no lock
void checkStacking(uint32_t f, int from) {
    uint32_t written = 0, vector = 0;
    bool other = false;
    for (int i = from; i < mem.count && i < CALLS; i++) {
        const Call& c = mem.log[i];
        if (c.kind == 'w' && c.fc == 5 && off(c.addr, f) + (uint32_t)c.size <= FRAME && !c.lock)
            written += (uint32_t)c.size;
        else if (c.kind == 'r' && c.fc == 5 && off(c.addr, 8) + (uint32_t)c.size <= 4 && !c.lock)
            vector += (uint32_t)c.size;
        else
            other = true;
    }
    expect("a data call between the fault and the handler that is neither the frame nor the vector", !other);
    check("bytes of the frame written", written, FRAME);
    check("bytes of the vector read", vector, 4);
    expect("the bus lock is held in the handler", !mem.locked);
}

// In the handler of vector 2 with the frame where it has to be? Otherwise reports it
bool inHandler(uint32_t f) {
    Registers r;
    cpu.getRegisters(r);
    if (!expect("halted", !cpu.halted())) return false;
    if (!check("PC (the access error handler)", r.pc, handler(2))) return false;
    return check("address of the frame", r.ssp, f);
}

// The RTE in the handler has read only the words $00 to $0D (UM40 8-30). Returns the number of its calls
int checkRteReads(uint32_t f) {
    int i = 0;
    while (i < mem.count && i < CALLS && mem.log[i].kind == 'r' && mem.log[i].fc == 5 &&
           off(mem.log[i].addr, f) + (uint32_t)mem.log[i].size <= 14)
        i++;
    expect("RTE reads nothing of its frame", i > 0);
    return i;
}
// The RTE has done nothing else
void checkOnlyRteReads(uint32_t f) {
    const int reads = checkRteReads(f);
    check("data calls of the RTE besides the words $00 to $0D of its frame", (unsigned)(mem.count - reads), 0);
}

// The calls from number i of the log on are the clean ones from n on
void checkCalls(const char* what, int i, int n) {
    bool same = mem.count - i == cycles - n;
    for (; same && i < mem.count; i++, n++) same = mem.log[i] == clean[n];
    expect(what, same);
}

// One instruction (words, at CODE): fails each of its data calls in turn
uint8_t frames[CALLS][FRAME]; // the frame of each
void sweep() {
    if (!runClean()) {
        leftOut++;
        if (cpu.halted()) cpu.reset();
        return;
    }
    const int v = vectorOf(want.r.pc);
    if (v == 2) { // cannot come: no call fails
        expect("an access error without a failed access", false);
        return;
    }
    const bool traced = v == 9 && !continues;
    // The frame of the instruction's own exception
    const uint32_t own = want.r.ssp;
    uint32_t ownSize = 0;
    State done = want; // after the instruction, before a trace exception
    if (v) {
        for (int i = 0; i < cleanN; i++) mem.set8(cleanAddr[i], cleanVal[i]);
        ownSize = mem.get(own + 6, 2) >> 12 == 0 ? 8 : 12;
        if (traced) {
            done.r.ssp += ownSize;
            done.r.sr = (uint16_t)mem.get(own, 2);
            done.r.pc = mem.get(own + 2, 4);
        }
        mem.undo();
    }
    if (known) {
        int k = 0;
        for (int i = 0; i < nKnown; i++) {
            Access& a = knownAt[i];
            const bool second = i > 0 && known[i].size == 1 && known[i - 1].size == 4 &&
                                known[i].kind == known[i - 1].kind && known[i].addr == known[i - 1].addr + 4;
            const bool field = i + 1 < nKnown && known[i].size == 4 && known[i + 1].size == 1 &&
                               known[i + 1].kind == known[i].kind && known[i + 1].addr == known[i].addr + 4;
            const bool found = second || (field ? fieldAt(k, known[i].addr, a, knownAt[i + 1])
                                                : accessAt(k, known[i].addr, known[i].size, a));
            if (!expect("accesses of the run without a fault: address or size", found)) return;
            if (a.first < a.end)
                expect("accesses of the run without a fault: direction, function code or lock",
                       clean[k].kind == known[i].kind && clean[k].fc == known[i].fc && clean[k].lock == known[i].lock);
            k = a.end;
        }
        if (!traced && !v) check("number of calls of the run without a fault", (unsigned)cycles, (unsigned)k);
    }
    // The calls of the exception itself come last: its frame and its vector
    int firstStack = cycles;
    for (int left = v ? (int)ownSize + 4 : 0; left > 0 && firstStack > 0;) left -= clean[--firstStack].size;
    // MOVEM: where its transfers start
    int firstTransfer = CALLS;
    uint32_t start0 = 0;
    const int mode = words[0] >> 3 & 7, reg = words[0] & 7;
    if (isMovem() && (v == 0 || traced)) {
        int bytes = 0;
        for (int i = 0; i < 16; i++) bytes += words[1] >> i & 1 ? (words[0] & 0x40 ? 4 : 2) : 0;
        const int end = firstStack;
        for (firstTransfer = end; bytes > 0 && firstTransfer > 0;) bytes -= clean[--firstTransfer].size;
        if (firstTransfer < end) start0 = clean[firstTransfer].addr;
        if (mode == 3 || mode == 4) start0 = reg == 7 ? (sr0 & S ? before.r.ssp : before.r.usp) : before.r.a[reg];
    }
    for (int n = 0; n < cycles; n++) {
        failing = n;
        const Call& c = clean[n];
        const bool stacking = irq || n >= firstStack;
        const bool write = c.kind == 'w' && !stacking; // of an operand: a write-back
        const bool transfer = n >= firstTransfer && !stacking;
        const bool again = isMovem() || isMovep() || lineF() || (v == 3 && isCall()); // starts again after a write
        const bool complete = stacking ? traced : write && !again;
        const State& in = complete ? done : before; // in the handler
        const uint32_t f = in.r.ssp - FRAME;

        // Left out: the instruction uses the memory below its supervisor SP where the frame lies, or it or the frame
        // overwrites vector 2, the handler, the vector of the instruction's own exception or the program
        bool uses = overlap(f, FRAME, 8, 4) || overlap(f, FRAME, handler(2), 4) || overlap(f, FRAME, CODE, 24) ||
                    (v && overlap(f, FRAME, 4 * (uint32_t)v, 4));
        for (int k = 0; k < cycles; k++) {
            if (clean[k].kind == 'w' && (complete || k <= n))
                uses = uses || overlap(clean[k].addr, (uint32_t)clean[k].size, 8, 4) ||
                       overlap(clean[k].addr, (uint32_t)clean[k].size, handler(2), 4);
            if (!overlap(clean[k].addr, (uint32_t)clean[k].size, f, FRAME)) continue;
            if (clean[k].kind == 'r') uses = uses || !complete;
            else uses = uses || (complete && k < firstStack) || (write && k <= n);
        }
        if (uses) {
            leftOut++;
            continue;
        }
        runs++;
        start();
        mem.failAt = n;
        raise();
        cpu.step();
        cpu.setIPL(0);
        if (stacking && v == 3) { // a double bus fault (UM40 8-7)
            expect("not halted after a fault in the stacking of an address error", cpu.halted());
            check("data calls after the double bus fault", (unsigned)mem.count, (unsigned)n + 1);
            mem.undo();
            continue;
        }
        if (!inHandler(f)) {
            mem.undo();
            continue;
        }
        bool same = true;
        for (int i = 0; i <= n; i++) same = same && mem.log[i] == clean[i];
        expect("the data calls up to the fault differ", same);
        checkStacking(f, n + 1);

        // The registers in the handler. MOVEM has loaded those whose transfers are complete, D0 first, but not the An
        // of (An)+ (README, a choice). A7 would be the last one, so it is never complete before a fault
        State like = in;
        if (transfer && c.kind == 'r') {
            int bytes = 0; // that were read
            for (int k = firstTransfer; k < n; k++) bytes += clean[k].size;
            for (int i = 0; i < 15; i++) {
                if (!(words[1] >> i & 1)) continue;
                bytes -= words[0] & 0x40 ? 4 : 2;
                if (bytes < 0) break;
                if (i < 8)
                    like.r.d[i] = want.r.d[i];
                else if (mode != 3 || reg != i - 8)
                    like.r.a[i - 8] = want.r.a[i - 8];
            }
        }
        uint16_t srNow = (uint16_t)((in.r.sr | S) & ~(T1 | T0));
        if (irq) srNow = (uint16_t)((srNow & ~0x0700) | irq << 8);
        checkState("in the handler", like, f, srNow, handler(2));

        // The frame. The size of the access: known, or that of the frame if it fits the calls
        Access a = Access{0, 0, 0, 0, 0};
        bool fits = false;
        const Access* next = nullptr; // the access after it
        if (known && !stacking) {
            for (int i = 0; i < nKnown && !fits; i++) {
                a = knownAt[i];
                fits = a.end > n;
                if (fits && i + 1 < nKnown) next = &knownAt[i + 1];
            }
        } else {
            fits = accessWith(n, mem.get(f + 0x14, 4), sizeOf(mem.get(f + 0x0c, 2)), a);
        }
        if (!expect("fault address and SIZE are not those of the access that failed", fits)) {
            mem.undo();
            continue;
        }
        Frame w;
        w.sr = in.r.sr;
        w.pc = in.r.pc;
        w.fa = a.addr;
        w.ssw = (uint16_t)(sizeBits(a.size) | typeBits(c.fc) | (c.kind == 'r' ? RW : 0) | (c.lock ? LK : 0));
        if (complete && traced) {
            w.ssw |= CT;
            w.ea = CODE;
        }
        if (transfer) {
            w.ssw |= CM;
            w.ea = start0;
        }
        if (write) {
            w.s1 = V | sizeBits(a.size) | typeBits(c.fc);
            w.a1 = a.addr;
            w.d1 = aligned(a.addr, a.size, a.value);
            const int end = firstStack;
            Access b;
            if (complete && next) {
                w.s3 = V | sizeBits(next->size) | typeBits(c.fc);
                w.a3 = next->addr;
                w.d3 = next->value;
            } else if (complete && a.end < end) { // the second write
                int bytes = 0;
                for (int k = a.end; k < end; k++) bytes += clean[k].size;
                if (expect("the writes after the failed one are not one access", accessAt(a.end, clean[a.end].addr,
                                                                                          bytes, b) && b.end == end)) {
                    w.s3 = V | sizeBits(b.size) | typeBits(clean[b.first].fc);
                    w.a3 = b.addr;
                    w.d3 = b.value;
                }
            }
        }
        checkFrame(f, w);
        for (uint32_t i = 0; i < FRAME; i++) frames[n][i] = mem.m[(f + i) & MASK];

        // The handler, its RTE, and the instruction again
        writeBacks(f);
        mem.count = 0;
        cpu.step();
        const int skip = checkRteReads(f);
        if (transfer) {
            checkCalls("the calls of the MOVEM after the RTE are not those from its first transfer on", skip,
                       firstTransfer);
        } else if (!complete) {
            checkState("after the RTE", before);
            check("data calls of the RTE besides its frame", (unsigned)(mem.count - skip), 0);
            mem.count = 0;
            raise();
            cpu.step();
            cpu.setIPL(0);
            checkCalls("the calls of the instruction that starts again", 0, 0);
        } else if (!traced) {
            check("data calls of the RTE besides its frame", (unsigned)(mem.count - skip), 0);
        }
        checkState("at the end", want);
        expect("halted at the end", !cpu.halted());
        checkMemory(f);
        mem.undo();
    }
    failing = -1;
}

void setWords(uint16_t op, uint16_t ext) {
    nWords = 9;
    words[0] = op;
    for (int i = 1; i < nWords; i++) words[i] = ext;
}

// ---- Every first word, with several extension words, in both modes; traced ones too ----

// $3000: a brief index word (D3.W), 2 registers of MOVEM. $2151: a full index word, memory indirect. $0000
const uint16_t kExt[] = {0x3000, 0x2151, 0x0000};

// To save time: all values of the register field in bits 11-9 only once, then three of them
bool sampled(unsigned op) {
    const unsigned line = op >> 12, field = op >> 9 & 7;
    const bool isRegister = (line >= 1 && line <= 3) || line == 8 || line == 9 || (line >= 0xb && line <= 0xd);
    return !isRegister || field == 0 || field == 2 || field == 7;
}

void testOpcodes() {
    fill();
    const struct {
        const char* title;
        uint16_t sr;
        int nExt;
    } kModes[] = {{"supervisor", 0x2715, 3}, {"user", 0x0700, 3}, {"supervisor, T1", 0xa700, 2},
                  {"user, T1", 0x8715, 1}, {"user, T0", 0x4700, 1}};
    for (const auto& m : kModes) {
        title = m.title;
        sr0 = m.sr;
        for (int e = 0; e < m.nExt; e++)
            for (offset0 = 0; offset0 < (e ? 1u : 2u); offset0++)
                for (unsigned op = 0; op < 0xf000; op++) {
                    if ((&m != kModes || e || offset0) && !sampled(op)) continue;
                    setWords((uint16_t)op, kExt[e]);
                    sweep();
                }
    }
    offset0 = 0;
}

// ---- Cases with known accesses ----

const uint32_t A0 = DATA, A1 = DATA + 0x100;

struct Case {
    const char* title;
    int nWords;
    uint16_t words[6];
    int nKnown;
    Known known[8]; // fc 0: the data space of the mode; 9: the supervisor's. Addresses at offset 0
};

// UM40 8-28: PC-relative operands are data accesses. The locks: UM40 7-26
const Case kCases[] = {
    {"MOVE.B (A0),D1", 1, {0x1210}, 1, {{'r', 1, A0, 0, false}}},
    {"MOVE.W (A0),D1", 1, {0x3210}, 1, {{'r', 2, A0, 0, false}}},
    {"MOVE.L (A0),D1", 1, {0x2210}, 1, {{'r', 4, A0, 0, false}}},
    {"MOVE.L (A0)+,D1", 1, {0x2218}, 1, {{'r', 4, A0, 0, false}}},
    {"MOVE.W -(A0),D1", 1, {0x3220}, 1, {{'r', 2, A0 - 2, 0, false}}},
    {"MOVE.B D1,(A0)", 1, {0x1081}, 1, {{'w', 1, A0, 0, false}}},
    {"MOVE.W D1,(A0)", 1, {0x3081}, 1, {{'w', 2, A0, 0, false}}},
    {"MOVE.L D1,(A0)", 1, {0x2081}, 1, {{'w', 4, A0, 0, false}}},
    {"MOVE.L D1,(A0)+", 1, {0x20c1}, 1, {{'w', 4, A0, 0, false}}},
    {"MOVE.L D1,-(A0)", 1, {0x2101}, 1, {{'w', 4, A0 - 4, 0, false}}},
    {"MOVE.L (A0)+,(A1)+", 1, {0x22d8}, 2, {{'r', 4, A0, 0, false}, {'w', 4, A1, 0, false}}},
    {"MOVE.W (A0)+,-(A1)", 1, {0x3318}, 2, {{'r', 2, A0, 0, false}, {'w', 2, A1 - 2, 0, false}}},
    {"MOVE.L (A0)+,(A0)+", 1, {0x20d8}, 2, {{'r', 4, A0, 0, false}, {'w', 4, A0 + 4, 0, false}}},
    {"ADD.L D1,(A0)", 1, {0xd390}, 2, {{'r', 4, A0, 0, false}, {'w', 4, A0, 0, false}}},
    {"NOT.B (A0)+", 1, {0x4618}, 2, {{'r', 1, A0, 0, false}, {'w', 1, A0, 0, false}}},
    {"ADDX.W -(A0),-(A1)", 1, {0xd348}, 3,
     {{'r', 2, A0 - 2, 0, false}, {'r', 2, A1 - 2, 0, false}, {'w', 2, A1 - 2, 0, false}}},
    {"CMPM.W (A0)+,(A1)+", 1, {0xb348}, 2, {{'r', 2, A0, 0, false}, {'r', 2, A1, 0, false}}},
    {"MOVEP.W D1,(4,A0)", 2, {0x0388, 4}, 2, {{'w', 1, A0 + 4, 0, false}, {'w', 1, A0 + 6, 0, false}}},
    {"MOVEP.L D1,(4,A0)", 2, {0x03c8, 4}, 4,
     {{'w', 1, A0 + 4, 0, false}, {'w', 1, A0 + 6, 0, false}, {'w', 1, A0 + 8, 0, false}, {'w', 1, A0 + 10, 0, false}}},
    {"MOVEP.W (4,A0),D1", 2, {0x0308, 4}, 2, {{'r', 1, A0 + 4, 0, false}, {'r', 1, A0 + 6, 0, false}}},
    {"TAS (A0)", 1, {0x4ad0}, 2, {{'r', 1, A0, 0, true}, {'w', 1, A0, 0, true}}},
    {"CAS.W D1,D2,(A0), no match", 2, {0x0cd0, 0x0081}, 2, {{'r', 2, A0, 0, true}, {'w', 2, A0, 0, true}}},
    {"CAS.L D1,D2,([A0]), no match", 3, {0x0ef0, 0x0081, 0x0151}, 3,
     {{'r', 4, A0, 0, false}, {'r', 4, 0x3a00, 0, true}, {'w', 4, 0x3a00, 0, true}}},
    {"MOVEM.L D0-D1/A0,(A0)", 2, {0x48d0, 0x0103}, 3,
     {{'w', 4, A0, 0, false}, {'w', 4, A0 + 4, 0, false}, {'w', 4, A0 + 8, 0, false}}},
    {"MOVEM.W D0-D1/A0,(8,A0)", 3, {0x48a8, 0x0103, 8}, 3,
     {{'w', 2, A0 + 8, 0, false}, {'w', 2, A0 + 10, 0, false}, {'w', 2, A0 + 12, 0, false}}},
    {"MOVEM.L (A0),D0-D1/A0", 2, {0x4cd0, 0x0103}, 3,
     {{'r', 4, A0, 0, false}, {'r', 4, A0 + 4, 0, false}, {'r', 4, A0 + 8, 0, false}}},
    {"MOVEM.W (A0)+,D0/A0-A1", 2, {0x4c98, 0x0301}, 3,
     {{'r', 2, A0, 0, false}, {'r', 2, A0 + 2, 0, false}, {'r', 2, A0 + 4, 0, false}}},
    {"BFINS D1,(A0){7:32}", 2, {0xefd0, 0x11c0}, 4,
     {{'r', 4, A0, 0, false}, {'r', 1, A0 + 4, 0, false}, {'w', 4, A0, 0, false}, {'w', 1, A0 + 4, 0, false}}},
    {"BFEXTU (A0){7:32},D1", 2, {0xe9d0, 0x11c0}, 2, {{'r', 4, A0, 0, false}, {'r', 1, A0 + 4, 0, false}}},
    {"TRAP #1", 1, {0x4e41}, 0, {}},
    {"PEA (A0), user", 1, {0x4850}, 1, {{'w', 4, USP - 4, 0, false}}},
};

// Accesses without an offset: PC-relative, and the supervisor's stack
const Case kFixed[] = {
    {"MOVE.L (d16,PC),D1", 2, {0x223a, 0x0100}, 1, {{'r', 4, CODE + 0x102, 0, false}}},
    {"MOVE.B (d8,PC,D0.W),D1", 2, {0x123b, 0x0010}, 1, {{'r', 1, CODE + 0x52, 0, false}}},
    {"BFEXTU (d16,PC){7:16},D1", 3, {0xe9fa, 0x11d0, 0x0100}, 2,
     {{'r', 2, CODE + 0x104, 0, false}, {'r', 1, CODE + 0x106, 0, false}}},
    {"CMPI.L #2,(d16,PC)", 4, {0x0cba, 0, 2, 0x0100}, 1, {{'r', 4, CODE + 0x106, 0, false}}},
    {"CMP2.W (d16,PC),D1", 3, {0x02fa, 0x1000, 0x0100}, 2,
     {{'r', 2, CODE + 0x104, 0, false}, {'r', 2, CODE + 0x106, 0, false}}},
    {"MOVE.L ([d16,PC]),D1", 3, {0x223b, 0x0161, 0x0100}, 2,
     {{'r', 4, CODE + 0x102, 0, false}, {'r', 4, 0x4e714e71, 0, false}}},
    {"MOVEM.L (d16,PC),D0-D1", 3, {0x4cfa, 3, 0x0100}, 2,
     {{'r', 4, CODE + 0x104, 0, false}, {'r', 4, CODE + 0x108, 0, false}}},
    {"MOVEM.L (d8,A0,D0.W),D0/A0", 3, {0x4cf0, 0x0101, 0x0010}, 2,
     {{'r', 4, A0 + 0x50, 0, false}, {'r', 4, A0 + 0x54, 0, false}}},
};
const Case kStack[] = {
    {"PEA (A0)", 1, {0x4850}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"JSR (A0)", 1, {0x4e90}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"BSR.W", 2, {0x6100, 0x0100}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"BSR.W to an odd address", 2, {0x6100, 0x0101}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"LINK A1,#-8", 2, {0x4e51, 0xfff8}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"MOVE.L D1,-(A7)", 1, {0x2f01}, 1, {{'w', 4, SSP - 4, 0, false}}},
    {"MOVEM.L D0-D2,-(A7)", 2, {0x48e7, 0xe000}, 3,
     {{'w', 4, SSP - 4, 0, false}, {'w', 4, SSP - 8, 0, false}, {'w', 4, SSP - 12, 0, false}}},
    {"RTS", 1, {0x4e75}, 1, {{'r', 4, SSP, 0, false}}},
    {"UNLK A7", 1, {0x4e5f}, 1, {{'r', 4, SSP, 0, false}}},
};

void runCase(const Case& c, uint32_t offset, int dataFc) {
    static Known k[8];
    title = c.title;
    nWords = c.nWords;
    memcpy(words, c.words, sizeof c.words);
    nKnown = c.nKnown;
    for (int i = 0; i < nKnown; i++) {
        k[i] = c.known[i];
        if (k[i].addr >= DATA - 16 && k[i].addr < DATA + 0x1000) k[i].addr += offset;
        if (k[i].fc == 0) k[i].fc = dataFc;
    }
    known = nKnown ? k : nullptr;
    offset0 = offset;
    sweep();
    known = nullptr;
    offset0 = 0;
}

void testCases() {
    fill();
    const uint16_t kSr[] = {0x2700, 0x0015, 0xa700, 0x8000, 0x3700};
    for (uint16_t sr : kSr) {
        sr0 = sr;
        for (const Case& c : kCases) {
            if (sr & S && c.words[0] == 0x4850) continue; // with the supervisor's stack: below
            for (uint32_t offset = 0; offset < 4; offset++) {
                // The pointer of CAS.L D1,D2,([A0])
                const Poke p[] = {{A0 + offset, 4, 0x3a00 + offset}};
                pokes = p;
                nPokes = 1;
                runCase(c, offset, sr & S ? 5 : 1);
            }
        }
        nPokes = 0;
        for (const Case& c : kFixed) runCase(c, 0, sr & S ? 5 : 1);
        if ((sr & (S | M)) == S)
            for (const Case& c : kStack) {
                // UNLK A7 takes the new A7 from the stack
                const Poke p[] = {{SSP, 4, c.words[0] == 0x4e5f ? 0x7800u : 0x2000u}};
                pokes = p;
                nPokes = 1;
                runCase(c, 0, 5);
                nPokes = 0;
            }
    }
    sr0 = 0x2700;
}

// CAS and CAS2 that write the update operands: both operands locked, two writes for CAS2 (write-back 3)
void testCompareAndSwap() {
    fill();
    const uint16_t kSr[] = {0x2700, 0x0000, 0xa700};
    for (uint16_t sr : kSr)
        for (uint32_t o = 0; o < 4; o++)
            for (int match = 0; match < 2; match++)
                for (int size = 2; size <= 4; size += 2) {
                    sr0 = sr;
                    const int fc = sr & S ? 5 : 1;
                    const uint32_t mask = size == 4 ? 0xffffffff : 0xffff;
                    const Poke p[] = {{A0 + o, size, 0x81828384 & mask}, {A1 + o, size, 0x91929394 & mask}};
                    pokes = p;
                    nPokes = 2;
                    dcReg = 1;
                    dcValue = 0x81828384 & mask;
                    dcReg2 = 2;
                    dcValue2 = match ? 0x91929394 & mask : 1;
                    const uint32_t a = A0 + o, b = A1 + o;
                    const Known k2[] = {{'r', size, a, fc, true}, {'r', size, b, fc, true}, {'w', size, a, fc, true},
                                        {'w', size, b, fc, true}};
                    title = match ? "CAS2 D1:D2,D3:D4,(A0):(A1), match" : "CAS2 D1:D2,D3:D4,(A0):(A1), no match";
                    nWords = 3;
                    words[0] = (uint16_t)(size == 4 ? 0x0efc : 0x0cfc);
                    words[1] = 0x80c1; // A0, Du D3, Dc D1
                    words[2] = 0x9102; // A1, Du D4, Dc D2
                    // Without a match, one operand is written back (UM40 7-26): which one is tested with M13.1
                    known = match ? k2 : nullptr;
                    nKnown = 4;
                    offset0 = o;
                    sweep();
                    const Known k1[] = {{'r', size, a, fc, true}, {'w', size, a, fc, true}};
                    title = "CAS D1,D3,(A0), match";
                    nWords = 2;
                    words[0] = (uint16_t)(size == 4 ? 0x0ed0 : 0x0cd0);
                    words[1] = 0x00c1;
                    known = k1;
                    nKnown = 2;
                    sweep();
                    known = nullptr;
                    nPokes = 0;
                    dcReg = dcReg2 = -1;
                    offset0 = 0;
                }
    sr0 = 0x2700;
}

// Bit fields with every offset in a byte and several widths, at every alignment. The access sizes for fields that need
// 3 or 5 bytes are a choice, checked where a write fails: the writes are one or two accesses, the second write-back 3
void testBitFields() {
    fill();
    const uint16_t kOps[] = {0xe8d0, 0xe9d0, 0xead0, 0xebd0, 0xecd0, 0xedd0, 0xeed0, 0xefd0};
    const int kWidth[] = {1, 8, 9, 16, 17, 24, 25, 32};
    title = "bit field";
    for (int user = 0; user < 2; user++)
        for (uint16_t op : kOps)
            for (int bit = 0; bit < 8; bit++)
                for (int width : kWidth)
                    for (uint32_t o = 0; o < 4; o++) {
                        sr0 = user ? 0 : 0x2700;
                        nWords = 2;
                        words[0] = op;
                        words[1] = (uint16_t)(0x1000 | bit << 6 | (width & 31));
                        offset0 = o;
                        const int bytes = (bit + width + 7) / 8, fc = user ? 1 : 5;
                        const bool write = op != 0xe8d0 && op != 0xe9d0 && op != 0xebd0 && op != 0xedd0;
                        const uint32_t a = A0 + o;
                        Known k[4];
                        int n = 0;
                        for (int w = 0; w < (write ? 2 : 1); w++) {
                            const char kind = w ? 'w' : 'r';
                            const int first = bytes == 5 ? 4 : bytes == 3 ? (a & 1 ? 1 : 2) : bytes;
                            k[n++] = Known{kind, first, a, fc, false};
                            if (first < bytes) k[n++] = Known{kind, bytes - first, a + (uint32_t)first, fc, false};
                        }
                        known = k;
                        nKnown = n;
                        sweep();
                        known = nullptr;
                    }
    offset0 = 0;
    sr0 = 0x2700;
}

// MOVES: TT and TM (UM40 8-28; 5-5, 5-6 for the alternate access of function codes 0, 3, 4 and 7)
void testMoves() {
    fill();
    const uint16_t kOps[] = {0x0e10, 0x0e50, 0x0e90}; // MOVES.B, .W, .L with (A0)
    title = "MOVES";
    for (int fc = 0; fc < 8; fc++)
        for (int s = 0; s < 3; s++)
            for (int write = 0; write < 2; write++)
                for (uint32_t o = 0; o < 4; o++) {
                    sfc0 = write ? 1 : (uint32_t)fc;
                    dfc0 = write ? (uint32_t)fc : 1;
                    nWords = 2;
                    words[0] = kOps[s];
                    words[1] = (uint16_t)(0x1000 | write << 11);
                    const Known k[] = {{write ? 'w' : 'r', 1 << s, A0 + o, fc == 2 ? 1 : fc == 6 ? 5 : fc, false}};
                    known = k;
                    nKnown = 1;
                    offset0 = o;
                    sweep();
                }
    known = nullptr;
    offset0 = 0;
    sfc0 = dfc0 = 1;
}

// ---- Floating-point instructions: they start again, FP registers and memory as without the fault ----

void testFpu() {
    fill();
    const uint16_t kEa[] = {0x10, 0x18, 0x20, 0x28, 0x3a}; // (A0), (A0)+, -(A0), (d16,A0), (d16,PC)
    const Poke p[] = {// normal numbers in every format around A0, by the high word of a number: 1.5 and the like
                      {A0 - 12, 4, 0x3fff0000}, {A0 - 8, 4, 0x3ff80000}, {A0 - 4, 4, 0x3fc00000},
                      {A0, 4, 0x3fff0000},      {A0 + 4, 4, 0xc0000000}, {A0 + 8, 4, 0x00000000}};
    pokes = p;
    nPokes = 6;
    const uint16_t kSr[] = {0x2700, 0x0000, 0xa700};
    for (uint16_t sr : kSr) {
        sr0 = sr;
        for (uint16_t ea : kEa)
            for (uint32_t o = 0; o < 2; o++) {
                offset0 = o;
                nWords = 3;
                words[2] = 0;
                words[0] = (uint16_t)(0xf200 | ea);
                title = "FP operand";
                for (int format = 0; format < 7; format++) {
                    const uint16_t kOp[] = {0x00, 0x22, 0x0e, 0x38}; // FMOVE, FADD, FSIN (unimplemented), FCMP
                    for (uint16_t opmode : kOp) {
                        words[1] = (uint16_t)(0x4000 | format << 10 | 2 << 7 | opmode);
                        sweep();
                    }
                    if (ea == 0x3a) continue;
                    words[1] = (uint16_t)(0x6000 | format << 10 | 2 << 7); // FMOVE FP2,<ea>
                    sweep();
                }
                title = "FMOVEM";
                for (uint16_t list = 0; list < 8; list++) { // of the control registers
                    words[1] = (uint16_t)(0x8000 | list << 10);
                    sweep();
                    words[1] = (uint16_t)(0xa000 | list << 10);
                    if (ea != 0x3a) sweep();
                }
                words[1] = 0xd048; // FMOVEM <ea>,FP1/FP4
                if (ea != 0x20) sweep();
                words[1] = ea == 0x20 ? 0xe012 : 0xf048; // FMOVEM FP1/FP4,<ea>
                if (ea != 0x18 && ea != 0x3a) sweep();
                title = "FScc";
                nWords = 3;
                words[0] = (uint16_t)(0xf240 | ea);
                words[1] = 0x000f; // ST
                if (ea != 0x3a) sweep();
            }
        title = "FTRAPcc, FBcc, FDBcc, line F";
        offset0 = 0;
        const uint16_t kOther[][3] = {{0xf27a, 0x000f, 0x1234}, {0xf27c, 0x000f, NOP}, {0xf280, 0x0000, NOP},
                                      {0xf249, 0x0000, 0x0010}, {0xf800, 0x0000, NOP}};
        for (const auto& w : kOther) {
            nWords = 3;
            memcpy(words, w, sizeof w);
            sweep();
        }
        title = "FSAVE, FRESTORE of an idle frame";
        const Poke idle[] = {{A0 - 4, 4, 0x41000000}, {A0, 4, 0x41000000}, {A0 + 4, 4, 0}, {A0 + 8, 4, 0}};
        pokes = idle;
        nPokes = 4;
        const uint16_t kSave[] = {0xf310, 0xf320, 0xf328, 0xf350, 0xf358, 0xf368};
        for (uint16_t op : kSave) {
            nWords = 2;
            words[0] = op;
            words[1] = 0;
            sweep();
        }
        pokes = p;
        nPokes = 6;
    }
    nPokes = 0;
    sr0 = 0x2700;
}

// FMOVEM with registers: each long word is an access of its own (a choice)
void testFpuAccesses() {
    fill();
    title = "FMOVEM FP1/FP4,(A0) and back";
    for (int load = 0; load < 2; load++) {
        Known k[6];
        for (int i = 0; i < 6; i++) k[i] = Known{load ? 'r' : 'w', 4, A0 + 4 * (uint32_t)i, 5, false};
        nWords = 2;
        words[0] = 0xf210;
        words[1] = load ? 0xd048 : 0xf048;
        known = k;
        nKnown = 6;
        sweep();
    }
    known = nullptr;
}

// ---- Other exceptions: they come again (choices: UM40 8-8 says that their stacking must not fail) ----

void testInterrupts() {
    fill();
    nWords = 1;
    words[0] = 0x5240; // ADDQ.W #1,D0
    const uint16_t kSr[] = {0x2000, 0x0000, 0x3000, 0x2700};
    const int kLevel[] = {4, 4, 4, 7}; // M set: the throwaway frame on the interrupt stack too
    for (int i = 0; i < 4; i++) {
        title = i == 2 ? "interrupt, M set" : "interrupt";
        sr0 = kSr[i];
        irq = kLevel[i];
        const long runs0 = runs;
        sweep();
        expect("no interrupt was taken", vectorOf(want.r.pc) == 24 + kLevel[i] && runs > runs0);
    }
    // The request stays while its stacking fails: the interrupt is taken after the RTE; but one of level 7 that came
    // with mask 7, for which the RTE makes no new edge, at once in the handler (a choice)
    for (int k = 0; k < 3; k++) {
        const bool nested = k == 2;
        title = k == 0 ? "a held interrupt of level 4" : nested ? "a held interrupt of level 7 at mask 7"
                                                                : "a held interrupt of level 7 at mask 0";
        sr0 = nested ? 0x2700 : 0x2000;
        irq = k == 0 ? 4 : 7;
        start();
        mem.failAt = 0;
        raise();
        cpu.step();
        if (inHandler(SSP - FRAME)) {
            Registers r;
            cpu.step();
            cpu.getRegisters(r);
            check("PC after a step in the handler", r.pc, nested ? handler(31) : CODE);
            if (!nested) cpu.step();
            cpu.getRegisters(r);
            check("PC", r.pc, handler(24 + irq));
            check("SSP", r.ssp, (nested ? SSP - FRAME : SSP) - 8);
            check("stacked PC", mem.get(r.ssp + 2, 4), nested ? handler(2) : CODE);
        }
        cpu.setIPL(0);
        mem.undo();
    }
    // The request of that level 7 goes away before the handler's first instruction, which is STOP #$2700. The next edge to
    // level 7 ends the stop, whatever the mask is (UM40 8-12)
    title = "level 7 at mask 7, withdrawn, then STOP";
    sr0 = 0x2700;
    irq = 7;
    const Poke stop[] = {{handler(2), 4, 0x4e722700}};
    pokes = stop;
    nPokes = 1;
    start();
    nPokes = 0;
    mem.failAt = 0;
    raise();
    cpu.step();
    if (inHandler(SSP - FRAME)) {
        cpu.setIPL(0);
        cpu.step();
        cpu.step();
        expect("not waiting in STOP", cpu.waitingInStop());
        cpu.setIPL(7);
        expect("waiting although an interrupt will be taken", !cpu.waitingInStop());
        cpu.step();
        Registers r;
        cpu.getRegisters(r);
        check("PC", r.pc, handler(31));
        check("stacked PC", mem.get(r.ssp + 2, 4), handler(2) + 4);
    }
    cpu.setIPL(0);
    mem.undo();
    irq = 0;
    sr0 = 0x2700;
}

// ---- Instruction fetches ----

// NOPs in front of the program, so that the core itself fetches its first word. k: the long word of the program whose
// fetches fail. Leaves the core before the program's first instruction
bool startFetch(uint32_t bad) {
    pc0 = CODE - 4;
    start();
    pc0 = CODE;
    mem.badCode = bad;
    cpu.step();
    cpu.step();
    Registers r;
    cpu.getRegisters(r);
    // UM40 8-6: deferred until the processor attempts to use the information
    return check("PC after the instructions before the failed fetch", r.pc, CODE);
}

// In the handler because of a fetch of the long word at bad, by the instruction at the PC of s
bool checkFetchFrame(const State& s, uint32_t bad) {
    const uint32_t f = s.r.ssp - FRAME;
    if (!inHandler(f)) return false;
    checkState("in the handler of a failed fetch", s, f, (uint16_t)((s.r.sr | S) & ~(T1 | T0)), handler(2));
    Frame w;
    w.sr = s.r.sr;
    w.pc = s.r.pc;
    w.ssw = (uint16_t)(RW | (s.r.sr & S ? 6 : 2));
    w.fa = bad;
    checkFrame(f, w);
    return true;
}

// Whether the next instruction isn't simply the one behind this one
bool changesFlow() {
    const uint16_t op = words[0];
    return (op & 0xf000) == 0x6000 || (op & 0xf0f8) == 0x50c8 || (op & 0xff80) == 0x4e80 || op == 0x4e73 ||
           op == 0x4e74 || op == 0x4e75 || op == 0x4e77 || (op & 0xff80) == 0xf280 || (op & 0xfff8) == 0xf248;
}

long fetchRuns = 0;

void sweepFetches() {
    if (!runClean()) {
        if (cpu.halted()) cpu.reset();
        return;
    }
    const bool plain = !changesFlow() && !vectorOf(want.r.pc);
    const uint32_t frame = before.r.ssp - FRAME;
    for (int k = 0; k < cycles; k++)
        if (clean[k].kind == 'r' && overlap(clean[k].addr, (uint32_t)clean[k].size, frame, FRAME)) return;
    // Up to the long word with the next opcode
    const uint32_t last = plain ? want.r.pc & ~3u : CODE + 8;
    for (uint32_t bad = CODE; bad <= last; bad += 4) {
        fetchRuns++;
        const int fetch = failures;
        if (!startFetch(bad)) {
            mem.undo();
            continue;
        }
        mem.count = 0;
        cpu.step();
        Registers r;
        cpu.getRegisters(r);
        const bool used = bad == CODE || (plain && bad < want.r.pc);
        // An exception or a branch: the manual doesn't say which words the instruction uses, so both ways are right
        const bool taken = used || (!plain && r.pc == handler(2));
        if (taken) {
            if (checkFetchFrame(before, bad)) {
                mem.badCode = 0;
                mem.count = 0;
                cpu.step();
                checkOnlyRteReads(frame);
                checkState("after the RTE of a failed fetch", before);
                mem.count = 0;
                cpu.step();
                checkCalls("the calls of the instruction that starts again after a failed fetch", 0, 0);
                checkState("at the end, after a failed fetch", want);
                checkMemory(frame);
            }
        } else {
            checkCalls("the calls of an instruction before a failed fetch", 0, 0);
            checkState("after an instruction before a failed fetch", want);
            checkMemory(CODE); // no frame: any address of the program
            if (plain && bad <= want.r.pc) { // the next opcode
                cpu.step();
                if (checkFetchFrame(want, bad)) {
                    mem.badCode = 0;
                    cpu.step();
                    checkState("after the RTE of the next opcode's fetch", want);
                }
            }
        }
        if (failures != fetch && failures <= 80) printf("    (the fetch of %lx fails)\n", (unsigned long)bad);
        mem.undo();
    }
}

void testFetches() {
    fill();
    const uint16_t kSr[] = {0x2700, 0x0015};
    title = "failed fetch";
    for (uint16_t sr : kSr) {
        sr0 = sr;
        for (uint16_t ext : kExt)
            for (unsigned op = 0; op < 0xf400; op++) {
                if ((sr != kSr[0] || ext != kExt[0]) && !sampled(op)) continue;
                setWords((uint16_t)op, ext);
                sweepFetches();
            }
    }
    sr0 = 0x2700;
}

// Words behind an instruction that leaves them: no access error (UM40 8-6). The instruction ends just before CODE, and
// the fetches at CODE fail; or, for a branch that is not taken, those at its target
void testUnusedFetches() {
    fill();
    const struct {
        const char* title;
        int n;
        uint16_t w[3];
        uint32_t bad;
        uint16_t sr;
        uint32_t pc; // 0: the handler of vector v
        int v;
    } kCases[] = {
        {"BRA.B", 1, {0x6010}, CODE, 0x2700, CODE + 0x10, 0},
        {"BRA.W", 2, {0x6000, 0x0100}, CODE, 0x2700, CODE + 0xfe, 0},
        {"BRA.L", 3, {0x60ff, 0x0000, 0x0100}, CODE, 0x2700, CODE + 0xfc, 0},
        {"BEQ.B taken", 1, {0x6710}, CODE, 0x2704, CODE + 0x10, 0},
        {"BEQ.W taken", 2, {0x6700, 0x0100}, CODE, 0x2704, CODE + 0xfe, 0},
        {"BEQ.B not taken, the target", 1, {0x6710}, CODE + 0x10, 0x2700, CODE, 0},
        {"BEQ.W not taken, the target", 2, {0x6700, 0x0100}, CODE + 0xfe - 2, 0x2700, CODE, 0},
        {"DBF taken", 2, {0x51c9, 0x0100}, CODE, 0x2700, CODE + 0xfe, 0},
        {"BSR.W", 2, {0x6100, 0x0100}, CODE, 0x2700, CODE + 0xfe, 0},
        {"JMP (A0)", 1, {0x4ed0}, CODE, 0x2700, A0, 0},
        {"JMP (d16,A0)", 2, {0x4ee8, 0x0010}, CODE, 0x2700, A0 + 0x10, 0},
        {"JSR (A0)", 1, {0x4e90}, CODE, 0x2700, A0, 0},
        {"RTS", 1, {0x4e75}, CODE, 0x2700, 0x2000, 0},
        {"RTE", 1, {0x4e73}, CODE, 0x2700, 0x2000, 0},
        {"TRAP #1", 1, {0x4e41}, CODE, 0x2700, 0, 33},
        {"TRAPV", 1, {0x4e76}, CODE, 0x2702, 0, 7},
        {"ILLEGAL", 1, {0x4afc}, CODE, 0x2700, 0, 4},
        {"line A", 1, {0xa000}, CODE, 0x2700, 0, 10},
        {"line F", 1, {0xfa00}, CODE, 0x2700, 0, 11},
        {"RTE in user mode", 1, {0x4e73}, CODE, 0x0700, 0, 8},
        {"NOP, trace", 1, {NOP}, CODE, 0xa700, 0, 9},
    };
    for (const auto& c : kCases)
        for (int saved = 0; saved < 2; saved++) { // with saveState() and loadState() in between
            title = c.title;
            nWords = 0;
            sr0 = c.sr;
            const uint32_t at = CODE - 2 * (uint32_t)c.n;
            for (int i = 0; i < c.n; i++) mem.put(at + 2 * (uint32_t)i, 2, c.w[i]);
            pc0 = at;
            start();
            pc0 = CODE;
            if (c.w[0] == 0x4e75) mem.put(SSP, 4, c.pc); // elsewhere it has the SR and half of the PC for RTE
            mem.badCode = c.bad;
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            expect("halted", !cpu.halted());
            check("PC", r.pc, c.pc ? c.pc : handler(c.v));
            if (c.v) check("stacked PC", mem.get(r.ssp + 2, 4), c.v == 33 || c.v == 7 || c.v == 9 ? CODE : at);
            // The word is needed now: by the instruction itself, if it goes on there
            if (saved) {
                static m68k::CpuState st;
                cpu.saveState(st);
                mem.badCode = 0;
                cpu.reset();
                mem.badCode = c.bad;
                expect("loadState() refused", cpu.loadState(st));
            }
            cpu.step();
            cpu.getRegisters(r);
            expect("an access error for a word that is not used", r.pc != handler(2));
            check("the next instruction", r.pc, (c.pc ? c.pc : handler(c.v)) + 2);
            mem.undo();
        }
    // Two long words in a row fail: the opcode at an odd word of the first one is needed first, and gives the address
    title = "BRA.B to an odd word, the long words there and behind it fail";
    nWords = 0;
    sr0 = 0x2700;
    mem.put(CODE - 2, 2, 0x6012);
    pc0 = CODE - 2;
    start();
    pc0 = CODE;
    mem.badCode = CODE + 0x10;
    mem.badCodeSize = 8;
    cpu.step();
    {
        State s;
        getState(s);
        check("PC", s.r.pc, CODE + 0x12);
        cpu.step();
        checkFetchFrame(s, CODE + 0x10);
    }
    mem.badCodeSize = 4;
    mem.undo();
    // The error of a fetch stays in a saved state until the word is used
    title = "saveState() after a failed fetch";
    sr0 = 0x2700;
    nWords = 1;
    words[0] = NOP;
    if (startFetch(CODE)) {
        State s;
        getState(s);
        static m68k::CpuState st, st2;
        cpu.saveState(st);
        mem.badCode = 0;
        cpu.reset();
        cpu.saveState(st2);
        mem.badCode = CODE;
        expect("loadState() refused", cpu.loadState(st));
        cpu.step();
        checkFetchFrame(s, CODE);
        expect("loadState() of the state after a reset refused", cpu.loadState(st2));
        mem.badCode = 0;
        cpu.step();
        cpu.getRegisters(s.r);
        check("PC: the failed fetch is not part of the state after a reset", s.r.pc, CODE + 2);
    }
    mem.undo();
}

// A failed fetch that waits: setRegisters(), setModel() and the values that loadState() refuses (README, m68k.h)
void testWaitingFetch() {
    fill();
    sr0 = 0x2700;
    nWords = 1;
    words[0] = 0x7255; // MOVEQ #$55,D1
    title = "setRegisters() of getRegisters() after a failed fetch";
    State s;
    if (startFetch(CODE)) {
        getState(s);
        cpu.setRegisters(s.r);
        cpu.step();
        checkFetchFrame(s, CODE);
    }
    mem.undo();
    title = "setRegisters() with another PC after a failed fetch";
    if (startFetch(CODE)) {
        getState(s);
        s.r.pc = 0x5000;
        s.r.prefetch[0] = s.r.prefetch[1] = NOP;
        cpu.setRegisters(s.r);
        cpu.step();
        cpu.getRegisters(s.r);
        check("PC", s.r.pc, 0x5002);
    }
    mem.undo();
    title = "setModel() after a failed fetch";
    if (startFetch(CODE)) {
        mem.badCode = 0;
        expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
        cpu.getRegisters(s.r);
        for (int i = 0; i < 2 && s.r.pc == CODE; i++) { // the first step may only fetch
            cpu.step();
            cpu.getRegisters(s.r);
        }
        check("PC", s.r.pc, CODE + 2);
        check("D1", s.r.d[1], 0x55);
        expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
        cpu.reset();
    }
    mem.undo();
    // The 68020 and 68030 take it as their own failed fetch: a bus error when its word is used, here at once (the
    // opcode), with the 68020's frame $A or $B
    const m68k::Model others[] = {m68k::Model::M68020, m68k::Model::M68030};
    for (m68k::Model m : others) {
        if (!m68k::Cpu::modelAvailable(m)) continue;
        title = m == m68k::Model::M68020 ? "setModel(M68020) after a failed fetch" : "setModel(M68030) after a failed fetch";
        if (startFetch(CODE)) {
            mem.badCode = 0;
            expect("setModel() refused", cpu.setModel(m));
            m68k::CpuState st;
            cpu.saveState(st);
            check("failedFetch on the new model", st.failedFetch & ~2u, CODE | 1);
            cpu.step();
            cpu.getRegisters(s.r);
            check("PC (the bus error handler)", s.r.pc, handler(2));
            const uint32_t format = mem.get(s.r.ssp + 6, 2) >> 12;
            expect("frame $A or $B", format == 0xa || format == 0xb);
            expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
            cpu.reset();
        }
        mem.undo();
    }
    // STOP with a failed fetch behind it: it stops, an interrupt ends it, and the word is needed after the RTE
    for (int change = 0; change < 2; change++) {
        title = change ? "STOP before a failed fetch, then setModel()" : "STOP before a failed fetch";
        words[0] = 0x7255;
        pc0 = CODE - 4;
        const Poke p[] = {{CODE - 4, 4, 0x4e722000}, {handler(28), 2, RTE}};
        pokes = p;
        nPokes = 2;
        start();
        nPokes = 0;
        pc0 = CODE;
        mem.badCode = CODE;
        cpu.step();
        cpu.step();
        expect("not stopped", cpu.stopped());
        if (change) {
            mem.badCode = 0;
            expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
            cpu.step();
            expect("not stopped after setModel()", cpu.stopped());
        }
        cpu.setIPL(4);
        cpu.step();
        cpu.setIPL(0);
        cpu.getRegisters(s.r);
        check("PC", s.r.pc, handler(28));
        check("stacked PC", mem.get(s.r.ssp + 2, 4), CODE);
        cpu.step();
        getState(s);
        check("PC after the RTE", s.r.pc, CODE);
        cpu.step();
        if (change) {
            cpu.getRegisters(s.r);
            check("PC", s.r.pc, CODE + 2);
            check("D1", s.r.d[1], 0x55);
            expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
            cpu.reset();
        } else {
            checkFetchFrame(s, CODE);
        }
        mem.undo();
    }
    // The same with failedFetch in the state of the stopped CPU, which loadState() accepts: a stopped CPU fetches and
    // executes nothing (PRM 6-85), and the RTE of the interrupt fetches the words behind STOP again
    for (int k = 0; k < 2; k++) {
        const bool other = k == 1; // another model
        title = other ? "a stopped MC68000 with failedFetch" : "a stopped CPU with failedFetch";
        words[0] = 0x7255;
        pc0 = CODE - 4;
        const Poke p[] = {{CODE - 4, 4, 0x4e722000}, {handler(28), 2, RTE}};
        pokes = p;
        nPokes = 2;
        start();
        nPokes = 0;
        pc0 = CODE;
        cpu.step();
        expect("not stopped", cpu.stopped());
        if (other) expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
        static m68k::CpuState stopped;
        cpu.saveState(stopped);
        stopped.failedFetch = CODE | 3; // the long word behind STOP
        expect("the state is refused", cpu.loadState(stopped));
        cpu.saveState(stopped);
        check("failedFetch after loadState()", stopped.failedFetch, CODE | 3);
        mem.count = mem.fetches = 0;
        for (int i = 0; i < 3; i++) cpu.step();
        expect("not stopped after loadState()", cpu.stopped());
        if (!other) { // the failed fetch is still there; another model may drop it (m68k.h: the next step clears it)
            cpu.saveState(stopped);
            check("failedFetch while stopped", stopped.failedFetch, CODE | 3);
        }
        check("data calls while stopped", (unsigned)mem.count, 0);
        check("fetches while stopped", (unsigned)mem.fetches, 0);
        cpu.setIPL(4);
        cpu.step();
        cpu.setIPL(0);
        cpu.getRegisters(s.r);
        check("PC", s.r.pc, handler(28));
        check("stacked PC", mem.get(s.r.ssp + 2, 4), CODE);
        cpu.step();
        cpu.step();
        cpu.getRegisters(s.r);
        check("PC", s.r.pc, CODE + 2);
        check("D1", s.r.d[1], 0x55);
        if (other) {
            expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
            cpu.reset();
        }
        mem.undo();
    }
    title = "loadState() with failedFetch";
    static m68k::CpuState st;
    cpu.saveState(st);
    check("failedFetch without a failed fetch", st.failedFetch, 0);
    st.failedFetch = CODE;
    expect("a value without bit 0 accepted", !cpu.loadState(st));
    // Only the long words of the PC and of PC + 2 are ever noted
    for (uint32_t pc = CODE; pc <= CODE + 2; pc += 2) {
        st.pc = pc;
        for (uint32_t at = CODE - 4; at <= CODE + 8; at += 4) {
            st.failedFetch = at | 1;
            const bool near = at == CODE || (at == CODE + 4 && pc == CODE + 2);
            check("loadState() of a value with bit 0", cpu.loadState(st), near);
        }
    }
    // Another model accepts it, as after a change from the 68040, and it changes nothing there
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    mem.undo();
    mem.put(CODE, 2, 0x7255);
    cpu.getRegisters(s.r);
    s.r.sr = 0x2700;
    s.r.ssp = SSP;
    s.r.pc = CODE - 2;
    s.r.prefetch[0] = NOP;
    s.r.prefetch[1] = 0x7255;
    cpu.setRegisters(s.r);
    cpu.saveState(st);
    st.failedFetch = (CODE - 4) | 3;
    expect("a value for the 68000 refused", cpu.loadState(st));
    cpu.step();
    cpu.step();
    cpu.getRegisters(s.r);
    check("PC of the 68000", s.r.pc, CODE + 2);
    check("D1 of the 68000", s.r.d[1], 0x55);
    check("SSP of the 68000", s.r.ssp, SSP);
    expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
    cpu.reset();
    mem.undo();
}

// Order against other exceptions (UM40 Table 8-4), and targets that cannot be fetched
void testFetchOrder() {
    fill();
    State s;
    // Priority 7 before 8: the access error, then the interrupt in its handler
    title = "failed fetch and an interrupt";
    nWords = 1;
    words[0] = NOP;
    sr0 = 0x2000;
    if (startFetch(CODE)) {
        getState(s);
        cpu.setIPL(4);
        cpu.step();
        Registers r;
        cpu.getRegisters(r);
        if (r.pc == handler(28)) { // both in one step: the frame of the interrupt lies below that of the access error
            check("SSP", r.ssp, SSP - FRAME - 8);
            check("the interrupt's stacked PC", mem.get(r.ssp + 2, 4), handler(2));
        } else if (checkFetchFrame(s, CODE)) {
            cpu.step();
            cpu.getRegisters(r);
            check("the interrupt after the access error", r.pc, handler(28));
            check("SSP", r.ssp, SSP - FRAME - 8);
            check("the interrupt's stacked PC", mem.get(r.ssp + 2, 4), handler(2));
        }
    }
    cpu.setIPL(0);
    mem.undo();
    // Priority 6 before 7: the trace, whose handler is not disturbed; the access error when the handler returns
    title = "trace and a failed fetch of the next opcode";
    sr0 = 0xa700;
    mem.put(CODE + 0, 2, NOP);
    pc0 = CODE - 2;
    nWords = 0;
    start();
    pc0 = CODE;
    mem.badCode = CODE;
    mem.put(handler(9), 2, RTE);
    cpu.step();
    getState(s);
    check("PC", s.r.pc, handler(9));
    check("stacked PC", mem.get(s.r.ssp + 2, 4), CODE);
    cpu.step();
    getState(s);
    check("PC after the RTE", s.r.pc, CODE);
    cpu.step();
    checkFetchFrame(s, CODE);
    mem.undo();
    // The target of a jump, of a TRAP and of an RTE
    sr0 = 0x2700;
    const struct {
        const char* title;
        uint16_t op, sr;
        uint32_t target;
    } kJumps[] = {{"JMP (A0) to a bad address", 0x4ed0, 0x2700, A0},
                  {"JMP (A0) to a bad address, user", 0x4ed0, 0x0700, A0},
                  {"RTE to a bad address", RTE, 0x2700, 0x2000},
                  {"TRAP #0, its handler", 0x4e40, 0x0700, handler(32)}};
    for (const auto& c : kJumps) {
        title = c.title;
        sr0 = c.sr;
        nWords = 1;
        words[0] = c.op;
        start();
        mem.badCode = c.target;
        cpu.step();
        getState(s);
        if (check("PC", s.r.pc, c.target)) {
            cpu.step();
            if (checkFetchFrame(s, c.target)) {
                mem.badCode = 0;
                cpu.step();
                checkState("after the RTE", s);
            }
        }
        mem.undo();
    }
    // BSUN before the third word of FSOGT (16,A0) is needed (issue #165, with the order of #161)
    title = "FSOGT with BSUN enabled, its displacement cannot be fetched";
    sr0 = 0x2700;
    fpcr0 = 0x8000;
    fpsr0 = 0x01000000; // NAN
    mem.put(CODE - 4, 4, 0xf2680012);
    mem.put(CODE, 2, 0x0010);
    nWords = 1;
    words[0] = 0xf268; // for start(): the FPU
    pc0 = CODE - 4;
    start();
    mem.put(CODE, 2, 0x0010);
    pc0 = CODE;
    mem.badCode = CODE;
    cpu.step();
    getState(s);
    check("PC", s.r.pc, handler(48));
    check("stacked PC", mem.get(s.r.ssp + 2, 4), CODE - 4);
    check("format and vector offset", mem.get(s.r.ssp + 6, 2), 48 * 4);
    mem.undo();
    fpcr0 = fpsr0 = 0;
}

// ---- RTE of frame $7 ----

// A frame at SSP - 60 with garbage, valid write-backs among it, in all that RTE does not use (UM40 8-30)
const uint32_t F = SSP - FRAME;
void putFrame(uint16_t sr, uint32_t pc, uint32_t ea, uint16_t ssw) {
    mem.put(F, 2, sr);
    mem.put(F + 2, 4, pc);
    mem.put(F + 6, 2, 0x7008);
    mem.put(F + 8, 4, ea);
    mem.put(F + 0x0c, 2, ssw);
    for (uint32_t i = 0x0e; i < 0x14; i += 2) mem.put(F + i, 2, 0x0081);
    for (uint32_t i = 0x14; i < FRAME; i += 4) mem.put(F + i, 4, 0x00003a00 + i);
}
void startRte(uint16_t sr, uint32_t pc, uint32_t ea, uint16_t ssw) {
    nWords = 1;
    words[0] = RTE;
    sr0 = 0x2700;
    start();
    putFrame(sr, pc, ea, ssw);
    Registers r;
    cpu.getRegisters(r);
    r.ssp = F;
    cpu.setRegisters(r);
    mem.count = 0;
}

void testRte() {
    fill();
    State s0, s;
    const uint16_t kSr[] = {0x2015, 0x0000, 0x3700, 0xa700, 0x8004};
    // Bits besides the continuation bits change nothing
    const uint16_t kSsw[] = {0, 0x0fff, CP | 0x0105, CT, CU, CT | 0x0fff, CT | CM, CU | CT, CU | CM, CP | CM,
                             CM, CM | 0x0fff};
    for (uint16_t sr : kSr)
        for (uint16_t ssw : kSsw) {
            // A continued exception whose SR selects the other supervisor stack than the frame's: no manual says where
            // its frame goes, and no access error makes such a frame
            if ((sr & M) && (ssw & (CU | CT))) continue;
            title = "RTE of a frame $7";
            startRte(sr, 0x5000, 0x00123457, ssw);
            getState(s0);
            uint8_t old[14];
            for (uint32_t i = 0; i < 14; i++) old[i] = mem.m[F + i];
            cpu.step();
            char what[64];
            snprintf(what, sizeof what, "with SR %04x, SSW %04x", sr, ssw);
            // CP alone or with CM and no exception pending: nothing of the CP. With CM the MOVEM is missing: a NOP
            const int v = ssw & CP ? 0 : ssw & CU ? 11 : ssw & CT ? 9 : 0;
            if (!v) {
                getState(s);
                check(what, s.r.pc, 0x5000);
                check(what, s.r.sr, sr);
                check(what, s.c.isp, SSP);
                check(what, s.c.msp, MSP);
                check(what, s.r.usp, USP);
                expect("RTE changes a register", memcmp(s.r.d, s0.r.d, sizeof s.r.d) == 0 &&
                                                     memcmp(s.r.a, s0.r.a, sizeof s.r.a) == 0);
                checkOnlyRteReads(F);
            } else {
                // UM40 8-25: the words at $00 to $08 move to $30 to $38, the format becomes $2
                getState(s);
                check(what, s.r.pc, handler(v));
                check(what, s.c.isp, SSP - 12);
                check(what, s.r.sr, (sr | S) & ~(T1 | T0));
                check("stacked SR of the continued exception", mem.get(SSP - 12, 2), sr);
                check("stacked PC of the continued exception", mem.get(SSP - 10, 4), 0x5000);
                check("format and vector of the continued exception", mem.get(SSP - 6, 2), 0x2000u | 4u * (unsigned)v);
                check("address of the continued exception", mem.get(SSP - 4, 4), 0x00123457);
            }
            bool same = true;
            for (uint32_t i = 0; i < 14; i++) same = same && mem.m[F + i] == old[i];
            expect("RTE changes its frame", same);
            mem.undo();
        }
}

// A frame $7 after a throwaway frame, on "any of the three system stacks" (UM40 8-21). The frame of a continued trace
// is on the supervisor stack; a frame $7 on the user stack is given up for that (a choice)
void testRteThrowaway() {
    fill();
    const struct {
        const char* title;
        uint16_t sr1, sr; // in the throwaway frame and in the frame $7
        uint32_t top;     // of the stack with the frame $7
    } kStacks[] = {{"RTE of frames $1 and $7, interrupt stack", 0x2700, 0x2015, SSP},
                   {"RTE of frames $1 and $7, master stack", 0x3700, 0x3015, MSP},
                   {"RTE of frames $1 and $7, user stack", 0x0700, 0x0015, USP}};
    for (const auto& c : kStacks)
        for (int trace = 0; trace < 2; trace++) {
            const uint16_t ssw = trace ? CT : 0;
            startRte(0x2700, 0, 0, 0);
            title = c.title;
            const uint32_t f = c.top - FRAME, f1 = (c.top == SSP ? f : SSP) - 8;
            mem.put(f1, 2, c.sr1);
            mem.put(f1 + 2, 4, 0x6000);
            mem.put(f1 + 6, 2, 0x1000);
            mem.put(f, 2, c.sr);
            mem.put(f + 2, 4, 0x5000);
            mem.put(f + 6, 2, 0x7008);
            mem.put(f + 8, 4, 0x00123456);
            mem.put(f + 0x0c, 2, ssw);
            ControlRegisters cr;
            cpu.getControlRegisters(cr);
            cr.isp = f1;
            cr.msp = c.top == MSP ? f : MSP;
            expect("setControlRegisters() refused", cpu.setControlRegisters(cr));
            Registers r;
            cpu.getRegisters(r);
            r.ssp = f1;
            r.usp = c.top == USP ? f : USP;
            cpu.setRegisters(r);
            cpu.step();
            State s;
            getState(s);
            check("PC", s.r.pc, ssw ? handler(9) : 0x5000);
            check("SR", s.r.sr, ssw ? c.sr | S : c.sr);
            check("USP", s.r.usp, USP);
            check("ISP", s.c.isp, ssw && c.top != MSP ? SSP - 12 : SSP);
            check("MSP", s.c.msp, ssw && c.top == MSP ? MSP - 12 : MSP);
            if (ssw) {
                const uint32_t t = (c.top == MSP ? MSP : SSP) - 12;
                check("stacked SR of the trace", mem.get(t, 2), c.sr);
                check("stacked PC of the trace", mem.get(t + 2, 4), 0x5000);
                check("format and vector of the trace", mem.get(t + 6, 2), 0x2024);
                check("address of the trace", mem.get(t + 8, 4), 0x00123456);
            }
            mem.undo();
        }
}

// CP: the exception that is pending in the FPU, with frame $3 (UM40 8-23, 8-25)
void testRteFpu() {
    fill();
    const uint16_t kSsw[] = {CP, CP | CU, CP | CT, CP | CM, CP | CU | CT | CM};
    for (uint16_t ssw : kSsw)
        for (int pending = 0; pending < 2; pending++) {
            // The only post-instruction exceptions are those of FMOVE to memory (UM40 8-19). One that is not saved
            // with FSAVE is still pending in the handler (8-23)
            title = pending ? "RTE with CP, an exception pending" : "RTE with CP";
            nWords = 2;
            words[0] = 0xf210; // FMOVE.B FP7,(A0), too large, or of FP0
            words[1] = pending ? 0x7b80 : 0x7800;
            fpcr0 = pending ? 0x2000 : 0; // OPERR
            sr0 = 0x2700;
            start();
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            check("PC after the FMOVE", r.pc, pending ? handler(52) : CODE + 4);
            mem.put(r.pc, 2, RTE);
            putFrame(0x2015, 0x5000, 0x00123456, ssw);
            r.ssp = F;
            r.prefetch[0] = RTE;
            r.prefetch[1] = NOP;
            cpu.setRegisters(r);
            cpu.step();
            cpu.getRegisters(r);
            if (pending) {
                check("PC", r.pc, handler(52));
                check("SSP", r.ssp, SSP - 12);
                check("SR", r.sr, 0x2015);
                check("stacked SR", mem.get(SSP - 12, 2), 0x2015);
                check("stacked PC", mem.get(SSP - 10, 4), 0x5000);
                check("format and vector offset", mem.get(SSP - 6, 2), 0x3000 | 208);
                check("address", mem.get(SSP - 4, 4), 0x00123456);
            } else if (ssw == CP || ssw == (CP | CM)) { // a choice; with CU or CT too it is undefined twice
                check("PC", r.pc, 0x5000);
                check("SSP", r.ssp, SSP);
                check("SR", r.sr, 0x2015);
            }
            mem.undo();
        }
    fpcr0 = 0;
    cpu.reset(); // nothing pending any more
    mem.undo();
}

// CM: the MOVEM at the PC runs with the address of the frame, not with its own (UM40 8-25, 8-27), in the same step
void testRteMovem() {
    fill();
    const struct {
        const char* title;
        int n;
        uint16_t w[7];
        uint32_t ea, first; // the address in the frame, and where the lowest long word lies
        bool load;
        uint32_t a0; // A0 afterwards
    } kMovem[] = {
        {"MOVEM.L (A0),D1-D2", 2, {0x4cd0, 0x0006}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L (8,A0),D1-D2", 3, {0x4ce8, 0x0006, 8}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L (8,A0,D0.W),D1-D2", 3, {0x4cf0, 0x0006, 8}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L (d16,PC),D1-D2", 3, {0x4cfa, 0x0006, 0x100}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L (d8,PC,D0.W),D1-D2", 3, {0x4cfb, 0x0006, 8}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L ($10,A0,D0.W),D1-D2", 4, {0x4cf0, 0x0006, 0x0120, 0x10}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L ([$10.W,A0,D0.W],$20.W),D1-D2", 5, {0x4cf0, 0x0006, 0x0122, 0x10, 0x20}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L ([$10.L,PC],D0.W,$20.L),D1-D2", 7, {0x4cfb, 0x0006, 0x0137, 0, 0x10, 0, 0x20}, 0x3a00, 0x3a00, true,
         A0},
        {"MOVEM.L ([A0,D0.W]),D1-D2", 3, {0x4cf0, 0x0006, 0x0111}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L (xxx).W,D1-D2", 3, {0x4cf8, 0x0006, 0x3000}, 0x3a00, 0x3a00, true, A0},
        {"MOVEM.L D1-D2,(xxx).L", 4, {0x48f9, 0x0006, 0, 0x3000}, 0x3a00, 0x3a00, false, A0},
        {"MOVEM.L (A0)+,D1-D2", 2, {0x4cd8, 0x0006}, A0, A0, true, A0 + 8},
        {"MOVEM.L D1-D2,(A0)", 2, {0x48d0, 0x0006}, 0x3a00, 0x3a00, false, A0},
        {"MOVEM.L D1-D2,(8,A0,D0.W)", 3, {0x48f0, 0x0006, 8}, 0x3a00, 0x3a00, false, A0},
        {"MOVEM.L D1-D2,-(A0)", 2, {0x48e0, 0x6000}, A0, A0 - 8, false, A0 - 8},
    };
    const uint16_t kSr[] = {0x2015, 0x0000, 0xa700, 0x6000}; // T0 alone does not trace MOVEM to and from An and Dn
    for (const auto& c : kMovem)
        for (int k = 0; k < 3 * 4; k++) {
            const uint16_t sr = kSr[k % 4];
            // k >= 4: the long word with the first word, or with the second one, cannot be fetched. The address in the
            // frame must not get lost (how the second frame keeps it is not checked)
            const uint32_t at = k < 8 ? 0x5000 : 0x5002;
            startRte(sr, at, c.ea, CM);
            title = c.title;
            for (int i = 0; i < c.n; i++) mem.put(at + 2 * (uint32_t)i, 2, c.w[i]);
            mem.put(c.first, 4, 0x81828384);
            mem.put(c.first + 4, 4, 0x91929394);
            Registers r;
            cpu.getRegisters(r);
            const uint32_t d1 = c.load ? 0x81828384 : r.d[1], d2 = c.load ? 0x91929394 : r.d[2];
            mem.count = 0;
            if (k >= 4) {
                mem.badCode = k < 8 ? 0x5000 : 0x5004;
                cpu.step();
                if (inHandler(F)) {
                    check("stacked PC", mem.get(F + 2, 4), at);
                    check("fault address", mem.get(F + 0x14, 4), mem.badCode);
                    check("SIZE, TT and TM", mem.get(F + 0x0c, 2) & 0x7f, sr & S ? 6 : 2);
                }
                mem.badCode = 0;
            }
            cpu.step();
            cpu.getRegisters(r);
            check("D1", r.d[1], d1);
            check("D2", r.d[2], d2);
            check("A0", r.a[0], c.a0);
            check("memory", mem.get(c.first, 4), d1);
            check("memory", mem.get(c.first + 4, 4), d2);
            const uint32_t next = at + 2 * (uint32_t)c.n;
            if (sr & T1) { // traced as the SR of the frame says
                check("PC", r.pc, handler(9));
                check("SSP", r.ssp, SSP - 12);
                check("stacked SR", mem.get(SSP - 12, 2), sr);
                check("stacked PC", mem.get(SSP - 10, 4), next);
                check("format and vector offset", mem.get(SSP - 6, 2), 0x2024);
                check("address", mem.get(SSP - 4, 4), at);
            } else {
                check("PC", r.pc, next);
                check("SR", r.sr, sr);
                check("SSP", r.ssp, SSP);
            }
            mem.undo();
        }
}

// A handler that traces itself: its RTE is traced, also with CM and no MOVEM at the PC. With one, that MOVEM belongs to
// the RTE, and the SR of the frame says whether it is traced (a choice)
void testRteTraced() {
    fill();
    title = "RTE of a frame $7 in a traced handler";
    for (int k = 0; k < 3; k++) {
        startRte(0x2015, 0x5000, 0x3a00, k ? CM : 0);
        if (k == 2) mem.put(0x5000, 4, 0x4cd00006); // MOVEM.L (A0),D1-D2
        Registers r;
        cpu.getRegisters(r);
        r.sr |= T1;
        cpu.setRegisters(r);
        cpu.step();
        cpu.getRegisters(r);
        check("PC", r.pc, k == 2 ? 0x5004 : handler(9));
        if (k < 2) check("stacked PC", mem.get(SSP - 10, 4), 0x5000);
        mem.undo();
    }
}

// Clocks: an access error takes its own time. It replaces the time of an instruction that starts again, and comes after
// that of an instruction whose write failed. The bus is idle at the start: writes of the test before could be left
unsigned long clocks(uint16_t op, int failAt) {
    nWords = 1;
    words[0] = op;
    sr0 = 0x2700;
    start();
    mem.failAt = failAt;
    cpu.addCycles(100);
    const uint64_t before = cpu.cycles();
    cpu.step();
    expect("no access error", failAt < 0 || inHandler(SSP - FRAME));
    const unsigned long n = (unsigned long)(cpu.cycles() - before);
    mem.undo();
    return n;
}
void testTime() {
    fill();
    title = "time";
    const unsigned long read = clocks(0x2010, 0); // MOVE.L (A0),D0
    check("ADD.L (A0),D0 as MOVE.L (A0),D0", clocks(0xd090, 0), read);
    const unsigned long done = clocks(0x2080, -1), write = clocks(0x2080, 0); // MOVE.L D0,(A0)
    // 3 clocks more: the bus cycles of the write and of a fetch, less the one that the MOVE took
    check("MOVE.L D0,(A0) and its access error", write, done + 3 + read);
    unsigned long rte[2];
    for (int k = 0; k < 2; k++) {
        startRte(0x2015, 0x5000, 0x3a00, k ? CM : 0);
        mem.put(0x5000, 4, 0x4cd00006); // MOVEM.L (A0),D1-D2
        cpu.addCycles(100);
        const uint64_t before = cpu.cycles();
        cpu.step();
        rte[k] = (unsigned long)(cpu.cycles() - before);
        mem.undo();
    }
    expect("RTE of a frame $7 is shorter than its time in the manual", rte[0] >= 23);
    expect("the time of the MOVEM after RTE with CM is missing", rte[1] >= rte[0] + 8);
}

// Each read of RTE fails: an access error below the frame, which stays as it is
void testRteFaults() {
    fill();
    const uint16_t kSsw[] = {0, CT, CU};
    const uint32_t kFormat[] = {0x00000000, 0x20000000, 0x30000000, 0x70080000};
    for (uint32_t format : kFormat)
        for (uint16_t ssw : kSsw) {
            const bool seven = format >> 28 == 7;
            if (!seven && ssw) continue;
            title = "RTE that cannot read its frame";
            const Poke p[] = {{SSP, 4, 0x27000000}, {SSP + 4, 4, 0x50000000 | format >> 16},
                              {SSP + 8, 4, 0x3a00}, {SSP + 12, 4, (uint32_t)ssw << 16}};
            pokes = p;
            nPokes = 4;
            nWords = 1;
            words[0] = RTE;
            const long runs0 = runs;
            continues = ssw == CT;
            sweep();
            continues = false;
            expect("nothing was tested", runs > runs0);
        }
    nPokes = 0;
}

// RTE of a frame $3 while the exception of the FMOVE is still pending: it comes again at once (UM40 8-23), and a fault
// on the way makes the RTE start again
void testRtePending() {
    fill();
    title = "RTE of a frame $3 with the exception still pending";
    int calls = 1;
    for (int n = -1; n < calls; n++) {
        nWords = 2;
        words[0] = 0xf210; // FMOVE.B FP7,(A0) with OPERR
        words[1] = 0x7b80;
        fpcr0 = 0x2000;
        failing = -1;
        start();
        mem.put(handler(52), 2, RTE);
        cpu.step();
        State s;
        getState(s);
        check("PC", s.r.pc, handler(52));
        check("SSP", s.r.ssp, SSP - 12);
        failing = n;
        mem.count = 0;
        mem.failAt = n;
        cpu.step();
        if (n < 0) {
            calls = mem.count;
            expect("calls of the RTE and the exception", calls >= 6 && calls < 12);
        } else if (inHandler(SSP - 12 - FRAME)) {
            check("stacked PC", mem.get(SSP - 12 - FRAME + 2, 4), handler(52));
            check("write-backs", mem.get(SSP - 12 - FRAME + 0x0e, 2) | mem.get(SSP - 12 - FRAME + 0x12, 2), 0);
            cpu.step();
            checkState("after the RTE of the frame $7", s);
            cpu.step();
        }
        checkState("in the handler again", s);
        check("stacked PC of the FMOVE's exception", mem.get(SSP - 10, 4), CODE + 4);
        check("its format and vector offset", mem.get(SSP - 6, 2), 0x30d0);
        check("its address", mem.get(SSP - 4, 4), A0);
        mem.undo();
    }
    failing = -1;
    fpcr0 = 0;
    cpu.reset();
    mem.undo();
}

// MOVEM.L D1-D2,-(A7): the failed write goes to where the frame $7 is. A write-back by the handler would destroy the
// frame, and the MOVEM repeats the write: none in the frame (a choice)
void testMovemStack() {
    fill();
    title = "MOVEM.L D1-D2,-(A7)";
    sr0 = 0x2700;
    nWords = 2;
    words[0] = 0x48e7;
    words[1] = 0x6000;
    for (int n = 0; n < 2; n++) {
        failing = n;
        start();
        mem.failAt = n;
        cpu.step();
        if (inHandler(SSP - FRAME)) {
            check("write-back statuses", mem.get(F + 0x0e, 2) | mem.get(F + 0x10, 2) | mem.get(F + 0x12, 2), 0);
            check("SSW", mem.get(F + 0x0c, 2), CM | 5);
            check("effective address field", mem.get(F + 8, 4), SSP);
            check("fault address", mem.get(F + 0x14, 4), SSP - 4 - 4 * (uint32_t)n);
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            check("PC", r.pc, CODE + 4);
            check("SSP", r.ssp, SSP - 8);
            check("D1 in memory", mem.get(SSP - 8, 4), r.d[1]);
            check("D2 in memory", mem.get(SSP - 4, 4), r.d[2]);
        }
        mem.undo();
    }
    failing = -1;
}

// A second fault while the RTE runs the MOVEM again: the same frame as if only that access had failed
void testMovemTwice() {
    fill();
    const uint16_t kMovem[][3] = {{0x4cd0, 0x0307, 0}, {0x4cd8, 0x0307, 0}, {0x48d0, 0x0307, 0},
                                  {0x48e0, 0xe0c0, 0}, {0x4cf0, 0x0303, 0x0008}, {0x4cba, 0x0307, 0x0101}};
    title = "MOVEM, a second fault after the RTE";
    const uint16_t kSr[] = {0x2700, 0x0000};
    for (uint16_t sr : kSr)
        for (const auto& w : kMovem) {
            sr0 = sr;
            nWords = 3;
            memcpy(words, w, sizeof w);
            sweep();
            static uint8_t one[CALLS][FRAME];
            memcpy(one, frames, sizeof one);
            for (int n = 0; n < cycles; n++)
                for (int k = 0; k < cycles; k++) {
                    failing = n;
                    start();
                    mem.failAt = n;
                    cpu.step();
                    const uint32_t f = SSP - FRAME;
                    if (inHandler(f)) {
                        writeBacks(f);
                        // The RTE's reads of its frame come first; their number is found with a run on a copy
                        static m68k::CpuState st;
                        cpu.saveState(st);
                        const int j = mem.jN;
                        mem.count = 0;
                        cpu.step();
                        const int skip = checkRteReads(f);
                        while (mem.jN > j) {
                            mem.jN--;
                            mem.m[mem.jAddr[mem.jN]] = mem.jOld[mem.jN];
                        }
                        expect("loadState() refused", cpu.loadState(st));
                        mem.count = 0;
                        mem.failAt = skip + k;
                        cpu.step();
                        if (inHandler(f)) {
                            bool same = true;
                            for (uint32_t i = 0; i < FRAME; i++) same = same && mem.m[f + i] == one[k][i];
                            expect("the frame of the second fault", same);
                            writeBacks(f);
                            cpu.step();
                            checkState("after the second RTE", want);
                            checkMemory(f);
                        }
                    }
                    mem.undo();
                }
            failing = -1;
        }
    sr0 = 0x2700;
}

// FSAVE of a pending exception: the state is still in the FPU after a failed write, so the frame in memory is that of a
// run without a fault. An FMOVE to memory whose operand traps takes its exception once, after the last write
void testFpuState() {
    fill();
    static uint8_t ref[128];
    int calls = 1;
    for (int n = -1; n < calls; n++) {
        title = "FSAVE (A0) of a pending exception";
        failing = n;
        nWords = 3;
        words[0] = 0xf200; // FDIV.X FP1,FP0
        words[1] = 0x0420;
        words[2] = 0xf310;
        fpcr0 = 0x0400;
        start();
        m68k::M68040FpuRegisters f;
        fpu.getRegisters(f);
        f.fp[1].signExp = 0;
        f.fp[1].mant = 0;
        expect("setRegisters() of the FPU refused", fpu.setRegisters(f));
        cpu.step();
        mem.count = 0;
        mem.failAt = n;
        cpu.step();
        if (n < 0) {
            calls = mem.count;
            expect("FSAVE writes no frame", calls > 0 && 4 * calls <= (int)sizeof ref);
            for (uint32_t i = 0; i < sizeof ref; i++) ref[i] = mem.m[A0 + i];
        } else if (inHandler(SSP - FRAME)) {
            check("stacked PC", mem.get(SSP - FRAME + 2, 4), CODE + 4);
            writeBacks(SSP - FRAME);
            cpu.step();
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            check("PC", r.pc, CODE + 6);
            bool same = true;
            for (uint32_t i = 0; i < sizeof ref; i++) same = same && ref[i] == mem.m[A0 + i];
            expect("the frame of FSAVE differs from that of the run without a fault", same);
        }
        mem.undo();
    }
    failing = -1;
    fpcr0 = 0x2000; // OPERR enabled: FMOVE.B of a number that is too large
    title = "FMOVE.B FP7,(A0) with OPERR enabled";
    nWords = 2;
    words[0] = 0xf210;
    words[1] = 0x7b80;
    sweep();
    expect("no post-instruction exception", vectorOf(want.r.pc) == 52);
    fpcr0 = 0;
}

// ---- Fast pages (README): the first bytes of an operand or instruction are in one, the rest fails on the Bus ----

// The same frame, registers and memory as when all of it goes over the Bus, which the tests above check
void testFastPages() {
    fill();
    static uint8_t base[MASK + 1], fault[MASK + 1], end[MASK + 1];
    memcpy(base, mem.m, sizeof base);
    const struct {
        const char* title;
        uint16_t w[2];
    } kCases[] = {{"fast page: MOVE.B (A0),D1", {0x1210, NOP}},     {"fast page: MOVE.W (A0),D1", {0x3210, NOP}},
                  {"fast page: MOVE.L (A0),D1", {0x2210, NOP}},     {"fast page: MOVE.B D1,(A0)", {0x1081, NOP}},
                  {"fast page: MOVE.W D1,(A0)", {0x3081, NOP}},     {"fast page: MOVE.L D1,(A0)", {0x2081, NOP}},
                  {"fast page: MOVE.L D1,-(A0)", {0x2101, NOP}},    {"fast page: ADDQ.L #1,(A0)", {0x5290, NOP}},
                  {"fast page: BFINS D1,(A0){7:32}", {0xefd0, 0x11c0}},
                  {"fast page: BFINS D1,(A0){7:17}", {0xefd0, 0x11d1}},
                  {"fast page: BFEXTU (A0){7:32},D1", {0xe9d0, 0x11c0}},
                  {"fast page: MOVEM.L D0-D3,(A0)", {0x48d0, 0x000f}},
                  {"fast page: MOVEM.L (A0)+,D0-D3", {0x4cd8, 0x000f}},
                  {"fast page: MOVES.L D1,(A0)", {0x0e90, 0x1800}},
                  {"fast page: MOVES.L (A0),D1", {0x0e90, 0x1000}}};
    nWords = 2;
    int faults = 0;
    for (const auto& c : kCases)
        for (uint32_t a0 = 0xfff4; a0 < 0x10006; a0++)
            for (int user = 0; user < 2; user++) {
                title = c.title;
                sr0 = user ? 0 : 0x2700;
                sfc0 = dfc0 = user ? 1 : 5;
                memcpy(words, c.w, sizeof c.w);
                offset0 = a0 - DATA;
                State atFault, atEnd;
                for (int fast = 0; fast < 2; fast++) {
                    memcpy(mem.m, base, sizeof base);
                    cpu.setFastPage(user == 0, 0, fast ? mem.m : nullptr, fast ? mem.m : nullptr);
                    start();
                    mem.badData = 0x10000;
                    mem.badSize = 4;
                    cpu.step();
                    mem.badSize = 0;
                    State s;
                    getState(s);
                    const bool same = fast == 0 || (memcmp(fault, mem.m, sizeof fault) == 0 && s.r.pc == atFault.r.pc);
                    expect("the frame or the memory at the fault", same);
                    if (fast == 0) {
                        memcpy(fault, mem.m, sizeof fault);
                        atFault = s;
                    }
                    if (s.r.pc == handler(2)) {
                        faults++;
                        writeBacks(SSP - FRAME);
                        cpu.step();
                        cpu.getRegisters(s.r);
                        if (s.r.pc == CODE) cpu.step();
                    }
                    getState(s);
                    if (fast) {
                        checkState("at the end", atEnd);
                        expect("the memory at the end", memcmp(end, mem.m, sizeof end) == 0);
                    } else {
                        atEnd = s;
                        memcpy(end, mem.m, sizeof end);
                    }
                    mem.jN = 0;
                }
                cpu.setFastPage(user == 0, 0, nullptr, nullptr);
            }
    check("faults with fast pages: as many as without them, and some", faults > 100 && faults % 2 == 0, 1);
    offset0 = 0;
    sr0 = 0x2700;
    sfc0 = dfc0 = 1;
    // MOVE.W #$1234,D1 with its second word in the next page
    title = "fast page: MOVE.W #,D1 across the end";
    const Poke p[] = {{0xfffe, 2, 0x323c}, {0x10000, 2, 0x1234}};
    pokes = p;
    nPokes = 2;
    nWords = 0;
    pc0 = 0xfffc; // a NOP first: setRegisters() gives two words
    memcpy(mem.m, base, sizeof base);
    cpu.setFastPage(true, 0, mem.m, mem.m);
    start();
    mem.badCode = 0x10000;
    cpu.step();
    State s;
    getState(s);
    check("PC", s.r.pc, 0xfffe);
    cpu.step();
    checkFetchFrame(s, 0x10000);
    mem.badCode = 0;
    cpu.step();
    checkState("after the RTE", s);
    cpu.step();
    cpu.getRegisters(s.r);
    check("PC", s.r.pc, 0x10002);
    check("D1", s.r.d[1] & 0xffff, 0x1234);
    cpu.setFastPage(true, 0, nullptr, nullptr);
    pc0 = CODE;
    nPokes = 0;
    fill();
}

// ---- Double bus faults: the processor halts (UM40 8-7, 8-8) ----

void checkHalted(uint32_t lo, uint32_t n) {
    if (!expect("not halted", cpu.halted())) return;
    static m68k::CpuState state; // loadState() accepts it
    cpu.saveState(state);
    expect("loadState() refuses the state of a halted CPU", cpu.loadState(state));
    Registers r;
    cpu.getRegisters(r);
    cpu.setRegisters(r); // it runs again
    cpu.saveState(state);
    expect("loadState() refuses the state after setRegisters()", cpu.loadState(state));
    state.halted = true;
    expect("loadState() refuses a halted state", cpu.loadState(state));
    const int count = mem.count, fetches = mem.fetches;
    cpu.step();
    check("bus calls while halted", (unsigned)(mem.count - count + mem.fetches - fetches), 0);
    bool same = true; // "does not attempt to alter the current state of memory", but for what was stacked before
    for (int i = 0; i < mem.jN; i++) {
        bool program = false; // written by start()
        program = off(mem.jAddr[i], CODE) < 32 || mem.jAddr[i] < 1024;
        same = same && (program || off(mem.jAddr[i], lo) < n || mem.m[mem.jAddr[i]] == mem.jOld[i]);
    }
    expect("memory changed", same);
}

void testDoubleFaults() {
    fill();
    // The frame of an access error, its vector, and the first word of its handler
    for (int user = 0; user < 2; user++)
        for (int write = 0; write < 2; write++) {
            title = "double fault: a data fault, then the frame or vector 2";
            sr0 = user ? 0 : 0x2700;
            nWords = 1;
            words[0] = write ? 0x2081 : 0x2210;
            for (uint32_t i = 0; i < FRAME + 4; i += 4) {
                start();
                mem.failAt = 0;
                mem.badData = i < FRAME ? SSP - FRAME + i : 8;
                mem.badSize = 4;
                cpu.step();
                checkHalted(SSP - FRAME, FRAME);
                mem.undo();
            }
            title = "double fault: the first word of the access error handler";
            start();
            mem.failAt = 0;
            mem.badCode = handler(2);
            cpu.step();
            checkHalted(SSP - FRAME, FRAME);
            mem.undo();
            title = "double fault: vector 2 is odd";
            start();
            mem.put(8, 4, handler(2) + 1);
            mem.failAt = 0;
            cpu.step();
            checkHalted(SSP - FRAME, FRAME);
            mem.undo();
        }
    // An address error
    sr0 = 0x2700;
    nWords = 1;
    words[0] = 0x6001; // BRA to an odd address
    for (uint32_t i = 0; i < 16; i += 4) {
        title = "double fault: an address error, then its frame or vector";
        start();
        mem.badData = i < 12 ? SSP - 12 + i : 12;
        mem.badSize = 4;
        cpu.step();
        checkHalted(SSP - 12, 12);
        mem.undo();
    }
    title = "double fault: the first word of the address error handler";
    start();
    mem.badCode = handler(3);
    cpu.step();
    checkHalted(SSP - 12, 12);
    mem.undo();
    title = "double fault: vector 3 is odd";
    start();
    mem.put(12, 4, handler(3) + 1);
    cpu.step();
    checkHalted(SSP - 12, 12);
    mem.undo();
    // A failed fetch, then the frame
    title = "double fault: a failed fetch, then the frame";
    words[0] = NOP;
    if (startFetch(CODE)) {
        mem.badData = SSP - 4;
        mem.badSize = 4;
        cpu.step();
        checkHalted(SSP - FRAME, FRAME);
    }
    mem.undo();
    nWords = 3;
    words[0] = 0x60ff; // BRA.L: its last word is fetched only by the instruction
    words[1] = 0;
    words[2] = 0x100;
    start();
    mem.badCode = CODE + 4;
    mem.badData = SSP - 4;
    mem.badSize = 4;
    cpu.step();
    checkHalted(SSP - FRAME, FRAME);
    nWords = 1;
    mem.undo();
    // Reset: its vectors and its first instruction
    for (uint32_t i = 0; i < 3; i++) {
        title = i < 2 ? "double fault: a vector of the reset" : "double fault: the first word after the reset";
        start();
        if (i < 2) {
            mem.badData = 4 * i;
            mem.badSize = 4;
        } else {
            mem.badCode = CODE;
        }
        cpu.reset();
        if (!cpu.halted()) cpu.step(); // if reset() leaves the fetches to the first step
        checkHalted(0, 0);
        mem.undo();
    }
    // One word further: no double fault, but an access error in the handler
    title = "the third word of the access error handler";
    words[0] = 0x2210;
    start();
    mem.put(handler(2), 4, 0x4e714e71);
    mem.failAt = 0;
    mem.badCode = handler(2) + 4;
    for (int i = 0; i < 4; i++) cpu.step(); // the MOVE, two NOPs, and the word that is missing
    State s;
    getState(s);
    expect("halted", !cpu.halted());
    State h = s;
    h.r.sr = 0x2700;
    h.r.pc = handler(2) + 4;
    h.r.ssp = SSP - FRAME;
    checkFetchFrame(h, handler(2) + 4);
    mem.undo();
}

// A write fails, and then the frame: nothing of the write is left. After setRegisters() the CPU runs on, without an access
// error of it
void testAfterDoubleFault() {
    fill();
    title = "after a double fault: a write, then the frame";
    // MOVE.L D1,(A0); MOVE.L (A1),(A0); MOVEM.L D0-D3,(A0); MOVE16 (A1)+,(A0)+; BFINS D1,(A0){4:32};
    // UNPK -(A1),-(A0),#0; TAS (A0)
    const uint16_t kWrites[][3] = {{0x2081, NOP, NOP}, {0x2091, NOP, NOP}, {0x48d0, 0x000f, NOP}, {0xf621, 0x8000, NOP},
                                   {0xefd0, 0x1100, NOP}, {0x8189, 0, NOP}, {0x4ad0, NOP, NOP}};
    for (const uint16_t(&w)[3] : kWrites) {
        int halted = 0;
        for (int user = 0; user < 2; user++)
            for (int at = 0; at < 6; at++) {
                sr0 = user ? 0 : 0x2700;
                nWords = 3;
                for (int i = 0; i < 3; i++) words[i] = w[i];
                start();
                mem.failAt = at;
                mem.badData = SSP - FRAME;
                mem.badSize = FRAME;
                cpu.step();
                if (!cpu.halted()) { // not so many data calls
                    mem.undo();
                    continue;
                }
                halted++;
                mem.undo();
                mem.failAt = -1;
                mem.badSize = 0;
                for (uint32_t i = 0; i < 8; i += 2) mem.put(CODE + i, 2, NOP);
                Registers r;
                cpu.getRegisters(r);
                r.sr = 0x2700;
                r.ssp = SSP;
                r.pc = CODE;
                r.prefetch[0] = r.prefetch[1] = NOP;
                cpu.setRegisters(r);
                const int count = mem.count;
                for (int i = 0; i < 2; i++) cpu.step();
                cpu.getRegisters(r);
                check("PC", r.pc, CODE + 4);
                check("SSP", r.ssp, SSP);
                check("data calls", (unsigned)(mem.count - count), 0);
                mem.undo();
            }
        expect("no double fault in user or supervisor mode", halted >= 2);
    }
    sr0 = 0x2700;
    nWords = 1;
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68040)) {
        printf("SKIP: this build has no 68040\n");
        return 0;
    }
    mem.cpu = &cpu;
    fill();
    if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) {
        printf("FAIL: setModel(68040)\n");
        return 1;
    }
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {{"cases", testCases},
                  {"CAS, CAS2", testCompareAndSwap},
                  {"bit fields", testBitFields},
                  {"MOVES", testMoves},
                  {"FPU", testFpu},
                  {"FPU accesses", testFpuAccesses},
                  {"FPU state", testFpuState},
                  {"interrupts", testInterrupts},
                  {"opcodes", testOpcodes},
                  {"fetches", testFetches},
                  {"unused fetches", testUnusedFetches},
                  {"waiting fetch", testWaitingFetch},
                  {"fetch order", testFetchOrder},
                  {"RTE", testRte},
                  {"RTE after a frame $1", testRteThrowaway},
                  {"RTE with CP", testRteFpu},
                  {"RTE with CM", testRteMovem},
                  {"RTE, traced handler", testRteTraced},
                  {"time", testTime},
                  {"RTE that fails", testRteFaults},
                  {"RTE, an exception pending", testRtePending},
                  {"MOVEM to the stack", testMovemStack},
                  {"MOVEM twice", testMovemTwice},
                  {"fast pages", testFastPages},
                  {"double faults", testDoubleFaults},
                  {"after a double fault", testAfterDoubleFault}};
    for (const auto& t : kTests) {
        const int f0 = failures;
        const long r0 = runs, l0 = leftOut, i0 = fetchRuns;
        t.run();
        printf("  %s: %ld accesses failed, %ld left out, %ld fetches failed, %d failures\n", t.name, runs - r0,
               leftOut - l0, fetchRuns - i0, failures - f0);
    }
    printf("%s: m68040 access errors (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
