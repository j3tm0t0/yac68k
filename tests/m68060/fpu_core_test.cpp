// The FP instructions of the MC68060 in the core (M14.5), against the model in fpu_core_model.h and with cases written
// by hand from the M68060 User's Manual (UM) and the M68000 Family Programmer's Reference Manual (PRM).
//
// - literal cases: each row of the table of exceptions with its vector, frame, stacked PC, address field, FPIAR, FPSR
//   and An, traced and not; the same instructions with the FPU disabled by PCR; all 128 operations
// - the order of the checks; what a pending exception holds up, and for how long
// - FSAVE and FRESTORE, the NULL state, resets, RTE from each frame, PCR.DFP
// - a bus error at every byte of the operands, one after the other, and in the fetch of extension words
// - a long random program on one Cpu whose FPU keeps its state, compared after each instruction: registers, memory, and
//   which bytes were read and written in data space; with bus errors, changes of tasks and the FPU disabled at random.
//   The results are those of tests/fpu_060_model.h, which has no code of the library
//
// "Choice" marks what the manuals leave open; those rules are from the design on yac68k issue #18, and docs/fpu.md. Not
// compared: clocks, instruction fetches, the size and order of the accesses (but the order of FSAVE and FMOVEM), what
// RTE reads, the contents of the frame of a bus error (#193), and FMOVEM with a list of the other direction than its
// addressing mode, which the PRM does not describe.
//
// Written without reading the core.
#include <stdio.h>
#include <string.h>

#include <algorithm>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

#include "../m68040/fpu_core_tools.h"
#include "fpu_core_model.h"

namespace {

using fpucore::Access;
using fpucore::Bus;
using fpucore::Generator;
using fpucore::kSizes;
using fpucore::Memory;
using fpucore::Program;
using fpucore060::kM;
using fpucore060::kS;
using fpucore060::kSrBits;
using fpucore060::kT;
using fpucore060::Machine;
using m68k::M68060FpuRegisters;
using m68k::fpu::Extended;

int failures = 0;
unsigned long cases = 0;

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}

const uint32_t kCode = 0x1000, kSsp = 0x8000, kUsp = 0x7000, kData = 0x3000;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }

// --- The Cpu and the model side by side

Memory modelMemory;

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    Machine m;

    Tester() : cpu(&bus) {
        bus.cpu = &cpu;
        memset(static_cast<void*>(&m), 0, sizeof m);
        m.mem = &modelMemory;
        m.oneStack = true;
        for (uint32_t a = 0; a <= fpucore::kMask; a++) {
            const uint32_t h = (a + 77) * 2654435761u;
            bus.memory.m[a] = modelMemory.m[a] = (uint8_t)(h >> 23);
        }
        for (int v = 0; v < 256; v++) {
            both(4 * (uint32_t)v, 4, v == 0 ? kSsp : v == 1 ? kCode : handler(v));
            for (uint32_t i = 0; i < 16; i += 2) both(handler(v) + i, 2, 0x4e71);
        }
        settle();
        if (!cpu.set68060(&unit, &fpu) || !cpu.setModel(m68k::Model::M68060)) {
            printf("FAIL: no MC68060\n");
            failures++;
        }
        reset();
    }
    void both(uint32_t a, int size, uint32_t v) {
        if (bus.memory.count + size > Memory::kJournal || modelMemory.count + size > Memory::kJournal) settle();
        bus.memory.put(a, size, v);
        modelMemory.put(a, size, v);
    }
    void settle() { bus.memory.count = modelMemory.count = 0; } // keeps the contents
    void reset() {
        cpu.reset();
        m.state = model060::resetState();
        m.disabled = false;
        m.sr = 0x2700;
        m.pc = kCode;
        m.isp = kSsp;
        m.usp = kUsp;
        for (int i = 0; i < 8; i++) m.d[i] = 0x11110000u + (uint32_t)i;
        for (int i = 0; i < 7; i++) m.a[i] = kData + 0x100 * (uint32_t)i;
    }
    // The registers of the model into the Cpu, and PCR.DFP
    void load() {
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        memcpy(r.d, m.d, sizeof r.d);
        memcpy(r.a, m.a, sizeof r.a);
        r.usp = m.usp;
        r.ssp = m.isp;
        r.sr = m.sr;
        r.pc = m.pc;
        r.prefetch[0] = (uint16_t)bus.memory.get(m.pc, 2);
        r.prefetch[1] = (uint16_t)bus.memory.get(m.pc + 2, 2);
        cpu.setRegisters(r);
        m68k::Control060Registers c;
        cpu.getControl060Registers(c);
        c.pcr = (c.pcr & ~(uint32_t)2) | (m.disabled ? 2 : 0);
        check("load", "setControl060Registers()", cpu.setControl060Registers(c), 1);
        bus.count = bus.writes = bus.programCount = 0;
    }
    // FP registers from outside. With new values the frame is no NULL frame any more (choice)
    void setFpu(const Extended fp[8], uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
        M68060FpuRegisters r;
        bool same = m.state.fpcr == fpcr && m.state.fpsr == fpsr && m.state.fpiar == fpiar;
        for (int i = 0; i < 8; i++) {
            r.fp[i] = fp[i];
            same = same && fp[i].signExp == m.state.fp[i].signExp && fp[i].mant == m.state.fp[i].mant;
            m.state.fp[i] = fp[i];
        }
        r.fpcr = m.state.fpcr = fpcr;
        r.fpsr = m.state.fpsr = fpsr;
        r.fpiar = m.state.fpiar = fpiar;
        check("load", "setRegisters() of the FPU", fpu.setRegisters(r), 1);
        if (!same) m.state.used = true;
    }
    void code(const uint16_t* w, int n) {
        for (int i = 0; i < n; i++) both(kCode + 2 * (uint32_t)i, 2, w[i]);
    }

    bool compareFpu(const char* name, const model060::State& s) {
        M68060FpuRegisters r;
        fpu.getRegisters(r);
        bool ok = true;
        for (int i = 0; i < 8; i++) {
            ok = check(name, "FP register, sign and exponent", r.fp[i].signExp, s.fp[i].signExp) && ok;
            ok = check(name, "FP register, mantissa", r.fp[i].mant, s.fp[i].mant) && ok;
        }
        ok = check(name, "FPCR", r.fpcr, s.fpcr) && ok;
        ok = check(name, "FPSR", r.fpsr, s.fpsr) && ok;
        ok = check(name, "pendingException()", (unsigned)fpu.pendingException(), (unsigned)s.pending) && ok;
        return check(name, "FPIAR", r.fpiar, s.fpiar) && ok;
    }
    // After a step of both
    bool compare(const char* name) {
        const int before = failures;
        m68k::Registers r;
        cpu.getRegisters(r);
        for (int i = 0; i < 8; i++) check(name, "Dn", r.d[i], m.d[i]);
        for (int i = 0; i < 7; i++) check(name, "An", r.a[i], m.a[i]);
        check(name, "USP", r.usp, m.usp);
        check(name, "SSP", r.ssp, m.isp);
        check(name, "SR", r.sr, m.sr);
        check(name, "PC", r.pc, m.pc);
        check(name, "halted", cpu.halted(), 0);
        compareFpu(name, m.state);
        const Memory* const sides[] = {&bus.memory, &modelMemory};
        for (const Memory* s : sides) {
            for (int i = 0; i < s->count; i++) {
                const uint32_t a = s->addr[i];
                if (bus.memory.m[a] == modelMemory.m[a]) continue;
                check(name, "address of a byte in memory that differs", a, 0xffffffff);
                check(name, "that byte", bus.memory.m[a], modelMemory.m[a]);
                break;
            }
        }
        if (!m.looseAccesses) compareAccesses(name);
        return failures == before;
    }
    // Whether the core may read here because of the instruction words, those after the instruction or of the handler
    bool isFetch(const Access& x) const {
        const uint32_t kLong = 0xfffffffc;
        if (x.write || (x.fc & 3) != 2) return false;
        return x.addr - kCode < 64 || x.addr - (m.pc & kLong) < 16 || x.addr - (m.flowPc & kLong) < 16;
    }
    // Takes the reads near instruction words out of the Cpu's lists, and puts the others together
    void prepareLists() {
        for (int i = 0; i < bus.programCount && bus.count < Bus::kLog; i++) {
            if (!isFetch(bus.program[i])) bus.log[bus.count++] = bus.program[i];
        }
    }
    void compareAccesses(const char* name) {
        prepareLists();
        std::sort(bus.log, bus.log + bus.count);
        std::sort(m.touched, m.touched + m.touches);
        for (int i = 0; i < bus.count || i < m.touches; i++) {
            if (i < bus.count && i < m.touches && bus.log[i] == m.touched[i]) continue;
            const bool extra = i >= m.touches || (i < bus.count && bus.log[i] < m.touched[i]);
            const Access& x = extra ? bus.log[i] : m.touched[i];
            if (++failures <= 60) {
                printf("  %s: byte at %08x is %s %s with FC %d (%02x)\n", name, (unsigned)x.addr,
                    extra ? "also" : "not",
                       x.write ? "written" : "read", x.fc, x.value);
            }
            return;
        }
    }
    // After a bus error: before it the Cpu has made only accesses that belong to the instruction, and after it only
    // those of the exception: a frame $4 (UM 8-21) and the vector. `before`: the state of the model before the
    // instruction, which it has executed since
    void compareFailed(const char* name, const Machine& before, uint32_t ssp) {
        check(name, "length of the frame", before.isp - ssp, 16);
        check(name, "format and vector offset", bus.memory.get(ssp + 6, 2), 0x4008);
        for (int i = bus.atFailure; i < bus.count; i++) {
            const Access& x = bus.log[i];
            const bool good = x.write ? x.addr - ssp < 16 : x.addr - 8 < 4;
            if (!good) check(name, "address of an access after the bus error", x.addr, 0);
        }
        bus.count = bus.atFailure;
        bus.programCount = bus.programAtFailure;
        prepareLists();
        std::sort(bus.log, bus.log + bus.count);
        std::sort(m.touched, m.touched + m.body);
        const bool own = std::includes(m.touched, m.touched + m.body, bus.log, bus.log + bus.count);
        check(name, "only accesses of the instruction before the bus error", own, 1);
    }
    // FSAVE (A6) in supervisor mode with the FPU enabled, on both
    bool compareFrames(const char* name) {
        const uint16_t words[] = {0xf316};
        code(words, 1);
        m.sr = 0x2700;
        m.disabled = false;
        m.pc = kCode;
        m.isp = kSsp;
        m.a[6] = 0x5000;
        load();
        m.step();
        cpu.step();
        return compare(name);
    }
};

Tester t;

struct Step { // one instruction of a short program
    const char* name;
    uint16_t words[8];
    int length;
};

const uint16_t kFsaveA6 = 0xf316, kFrestoreA6 = 0xf356;

// Another program runs in between, on the Cpu alone, as an operating system does it: FSAVE; if the frame is not NULL,
// FMOVEM of all registers; FRESTORE of a NULL frame; the other program, which leaves an exception pending; and the
// same back. All with instructions, in memory whose contents come back afterwards
void changeTask(const char* name) {
    const Machine before = t.m;
    t.settle();
    t.m.sr = 0x2700;
    t.m.isp = kSsp;
    t.m.a[6] = 0x6000;
    t.m.a[5] = 0x6010;
    t.m.disabled = false;
    t.bus.memory.put(0x6000, 4, 0); // a NULL frame
    t.bus.memory.put(0x6010, 4, 0x7fff0000);
    t.bus.memory.put(0x6014, 4, 0x80000000);
    t.bus.memory.put(0x6018, 4, 1); // a signaling NAN
    static const struct {
        uint16_t w[4];
        int length;
        bool registers; // not with a NULL frame
    } kSteps[] = {
        {{0xf327}, 1, false},                 // FSAVE -(A7)
        {{0xf227, 0xe0ff}, 2, true},          // FMOVEM.X FP0-FP7,-(A7)
        {{0xf227, 0xbc00}, 2, true},          // FMOVEM.L FPCR/FPSR/FPIAR,-(A7)
        {{kFrestoreA6}, 1, false},
        {{0xf23c, 0x9000, 0, 0xff00}, 4, false}, // FMOVE.L #$FF00,FPCR
        {{0xf215, 0xd0ff}, 2, false},         // FMOVEM.X (A5),FP0-FP7
        {{0xf215, 0x4822}, 2, false},         // FADD.X (A5),FP0: SNAN is pending
        {{kFrestoreA6}, 1, false},
        {{0xf21f, 0x9c00}, 2, true},          // FMOVEM.L (A7)+,FPCR/FPSR/FPIAR
        {{0xf21f, 0xd0ff}, 2, true},          // FMOVEM.X (A7)+,FP0-FP7
        {{0xf35f}, 1, false},                 // FRESTORE (A7)+
    };
    bool null = false;
    for (const auto& s : kSteps) {
        if (s.registers && null) continue;
        for (int i = 0; i < s.length; i++) t.bus.memory.put(kCode + 2 * (uint32_t)i, 2, s.w[i]);
        t.m.pc = kCode;
        t.load();
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check(name, "PC after an instruction of the task change", r.pc, kCode + 2 * (uint32_t)s.length);
        t.m.isp = r.ssp;
        if (&s == kSteps) null = t.bus.memory.get(r.ssp + 2, 1) == 0; // bits 15-8 of the first long word (UM 6-35)
    }
    check(name, "SSP after the task change", t.m.isp, kSsp);
    t.bus.memory.undo();
    t.m = before;
    if (t.m.state.pending) t.m.state.waits = t.m.state.pending == 48 || t.m.state.pending == 50; // choice: FRESTORE
}

// Runs the words at kCode on the Cpu alone, with A0 = $3000, A6 = $5000 and D1 = 5; returns the vector or 0
int runWords(const uint16_t* words, int length, uint16_t sr, m68k::Registers& r, bool disabled = false) {
    t.code(words, length);
    t.m.sr = sr;
    t.m.disabled = disabled;
    t.m.pc = kCode;
    t.m.isp = kSsp;
    t.m.a[0] = 0x3000;
    t.m.a[6] = 0x5000;
    t.m.d[1] = 5;
    t.load();
    t.cpu.step();
    t.cpu.getRegisters(r);
    return r.pc >= handler(2) && r.pc < handler(256) ? (int)((r.pc - handler(0)) / 16) : 0;
}
int run(const Step& s, uint16_t sr, bool disabled = false) {
    m68k::Registers r;
    return runWords(s.words, s.length, sr, r, disabled);
}
uint32_t frameWord() { // FSAVE (A6): the first long word
    m68k::Registers r;
    t.both(0x5000, 4, 0xdeadbeef);
    check("FSAVE (A6)", "vector", (unsigned)runWords(&kFsaveA6, 1, 0x2700, r), 0);
    return t.bus.memory.get(0x5000, 4);
}

// --- Literal cases

const uint64_t kOne = 0x8000000000000000ULL;
const Extended kX0 = {0, 0}, kX1 = {0x3fff, kOne}, kX15 = {0x3fff, 0xc000000000000000ULL}; // 0, 1, 1.5
const Extended kSn = {0x7fff, 0x8000000000000001ULL}, kInf = {0x7fff, 0}, kDen = {0, 1};

// The lower half of the first long word of a state frame (UM Figure 6-11)
const uint32_t kNull = 0, kIdle = 0x6000, kExcp = 0xe000;
const uint32_t kBsun = kExcp, kInex = kExcp | 1, kDz = kExcp | 2, kUnfl = kExcp | 3, kOperr = kExcp | 4,
               kOvfl = kExcp | 5, kSnan = kExcp | 6, kUnsupported = kExcp | 7;

struct Case {
    const char* name;
    uint16_t sr;
    uint32_t fpcr, fpsr;
    Extended fp0, fp1;
    uint16_t words[8];
    int length;       // words of the instruction
    uint32_t data[3]; // at $3000 = (A0). A1 = $300C, D1 = 5
    // Wanted. An exception of the instruction itself
    int vector, format;
    uint32_t pc;      // stacked, from the start of the instruction
    uint32_t address; // field of the frames $2, $3 and $4
    // Wanted afterwards
    uint32_t fpsrAfter;
    bool fpiar;       // has the address of the instruction
    uint32_t a0, a1;
    uint32_t frame;   // the lower half of the first long word that FSAVE writes
};

void runCase(const Case& c, bool trace, bool disabled) {
    cases++;
    const int before = failures;
    t.reset();
    Extended fp[8];
    for (Extended& x : fp) x = kX1;
    fp[0] = c.fp0;
    fp[1] = c.fp1;
    const uint32_t marker = 0x00abcdef;
    t.setFpu(fp, c.fpcr, c.fpsr, marker);
    for (int i = 0; i < 3; i++) t.both(0x3000 + 4 * (uint32_t)i, 4, c.data[i]);
    const uint16_t nop[] = {0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71};
    t.code(nop, 9);
    t.code(c.words, c.length);
    const uint16_t sr = (uint16_t)(c.sr | (trace ? kT : 0));
    t.m.sr = sr;
    t.m.disabled = disabled;
    t.m.pc = kCode;
    t.m.a[1] = 0x300c;
    t.m.d[1] = 5;
    t.load();
    t.cpu.step();
    m68k::Registers r;
    t.cpu.getRegisters(r);
    const Memory& mem = t.bus.memory;
    const bool traced = !c.vector && trace;
    const int vector = traced ? 9 : c.vector, format = traced ? 2 : c.format;
    const uint32_t next = kCode + 2 * (uint32_t)c.length;
    if (vector) {
        check(c.name, "PC", r.pc, handler(vector));
        const uint32_t sp = r.ssp;
        check(c.name, "length of the frame", kSsp - sp, format == 4 ? 16 : format ? 12 : 8);
        check(c.name, "stacked SR", mem.get(sp, 2), sr);
        check(c.name, "stacked PC", mem.get(sp + 2, 4), traced ? next : kCode + c.pc);
        check(c.name, "format and vector offset", mem.get(sp + 6, 2), (uint32_t)(format << 12 | vector * 4));
        if (format) check(c.name, "address field", mem.get(sp + 8, 4), traced ? kCode : c.address);
        if (format == 4) check(c.name, "PC of the instruction", mem.get(sp + 12, 4), kCode);
        check(c.name, "SR", r.sr, (c.sr | kS));
    } else {
        check(c.name, "PC", r.pc, next);
        check(c.name, "SR", r.sr, sr);
    }
    check(c.name, "A0", r.a[0], c.a0);
    check(c.name, "A1", r.a[1], c.a1);
    check(c.name, "D1", r.d[1], 5);
    M68060FpuRegisters f;
    t.fpu.getRegisters(f);
    check(c.name, "FPCR", f.fpcr, c.fpcr);
    check(c.name, "FPSR", f.fpsr, c.fpsrAfter);
    check(c.name, "FPIAR", f.fpiar, c.fpiar ? kCode : marker);
    check(c.name, "FP0, exponent", f.fp[0].signExp, c.fp0.signExp);
    check(c.name, "FP0, mantissa", f.fp[0].mant, c.fp0.mant);
    // What FSAVE of the handler writes
    check(c.name, "format word of FSAVE", frameWord() & 0xffff, c.frame);
    if (failures != before) printf("  in \"%s\"%s\n", c.name, trace ? ", traced" : "");
    t.settle();
}

// In a table: the state before with FP0, FP1; and "nothing has changed"
#define PLAIN 0, 0, kX0, kX0
#define LINE_F 11, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle
#define ADDRESS_60 60, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle

void testLiteral() {
    static const Case kCases[] = {
        // Unimplemented instructions: vector 11, frame $2, the next instruction and the effective address (UM 6-20,
        // 8-20). An does not change, and the address for -(An) is that of the operand (choice)
        {"FSIN.X (A0),FP0", 0x2700, PLAIN, {0xf210, 0x480e}, 2, {0x3fff0000, 0x80000000, 0}, 11, 2, 4, 0x3000, 0, true,
         0x3000, 0x300c, kIdle},
        {"FSIN.S (A0)+,FP0", 0x2000, PLAIN, {0xf218, 0x440e}, 2, {0x3f800000, 0, 0}, 11, 2, 4, 0x3000, 0, true, 0x3000,
         0x300c, kIdle},
        {"FSIN.X -(A1),FP0 in user mode", 0x0000, PLAIN, {0xf221, 0x480e}, 2, {0x3fff0000, 0x80000000, 0}, 11, 2, 4,
         0x3000, 0, true, 0x3000, 0x300c, kIdle},
        {"FSIN.D -(A1),FP0", 0x2000, PLAIN, {0xf221, 0x540e}, 2, {0, 0, 0}, 11, 2, 4, 0x3004, 0, true, 0x3000, 0x300c,
         kIdle},
        {"FSIN.P -(A1),FP0", 0x2000, PLAIN, {0xf221, 0x4c0e}, 2, {0, 0, 0}, 11, 2, 4, 0x3000, 0, true, 0x3000, 0x300c,
         kIdle},
        {"FSIN.W ($10,A0),FP0", 0x2000, PLAIN, {0xf228, 0x500e, 0x0010}, 3, {0, 0, 0}, 11, 2, 6, 0x3010, 0, true,
         0x3000, 0x300c, kIdle},
        {"FETOX.X ([4,A0]),FP0", 0x2000, PLAIN, {0xf230, 0x4810, 0x0161, 0x0004}, 4, {0, 0x12345678, 0}, 11, 2, 8,
         0x12345678, 0, true, 0x3000, 0x300c, kIdle},
        {"FSIN.L D1,FP0: address 0 (choice)", 0x2000, PLAIN, {0xf201, 0x400e}, 2, {0, 0, 0}, 11, 2, 4, 0, 0, true,
         0x3000, 0x300c, kIdle},
        {"FSIN.X FP1,FP0: address 0 (choice)", 0x2000, 0, 0x0400ff00, kX0, kDen, {0xf200, 0x040e}, 2, {0, 0, 0}, 11,
         2, 4, 0, 0x04000000, true, 0x3000, 0x300c, kIdle},
        {"FMOVECR #0,FP0: address 0 (choice)", 0x2000, PLAIN, {0xf200, 0x5c00}, 2, {0, 0, 0}, 11, 2, 4, 0, 0, true,
         0x3000, 0x300c, kIdle},
        {"FSIN.S #1,FP0: address of the operand (choice)", 0x2000, PLAIN, {0xf23c, 0x440e, 0x3f80, 0x0000}, 4, {0, 0,
         0}, 11, 2, 8, 0x1004, 0, true, 0x3000, 0x300c, kIdle},
        // FScc, FDBcc, FTRAPcc (UM Table 6-11); nothing is written, and BSUN is a matter of the software (UM 6-24)
        {"FST (A0)", 0x2000, PLAIN, {0xf250, 0x000f}, 2, {1, 2, 3}, 11, 2, 4, 0x3000, 0, true, 0x3000, 0x300c, kIdle},
        {"FST (A0)+", 0x2000, PLAIN, {0xf258, 0x000f}, 2, {1, 2, 3}, 11, 2, 4, 0x3000, 0, true, 0x3000, 0x300c, kIdle},
        {"FSF -(A1)", 0x0000, PLAIN, {0xf261, 0x0000}, 2, {1, 2, 3}, 11, 2, 4, 0x300b, 0, true, 0x3000, 0x300c, kIdle},
        {"FST -(A7)", 0x2000, PLAIN, {0xf267, 0x000f}, 2, {1, 2, 3}, 11, 2, 4, kSsp - 2, 0, true, 0x3000, 0x300c,
         kIdle},
        {"FST D1", 0x2000, PLAIN, {0xf241, 0x000f}, 2, {0, 0, 0}, 11, 2, 4, 0, 0, true, 0x3000, 0x300c, kIdle},
        {"FST ($00012344).L", 0x2000, PLAIN, {0xf279, 0x000f, 0x0001, 0x2344}, 4, {0, 0, 0}, 11, 2, 8, 0x12344, 0, true,
         0x3000, 0x300c, kIdle},
        {"FSGT D1, NAN, BSUN enabled", 0x2000, 0x8000, 0x01000000, kX0, kX0, {0xf241, 0x0012}, 2, {0, 0, 0}, 11, 2,
         4, 0, 0x01000000, true, 0x3000, 0x300c, kIdle},
        {"FDBF D1", 0x2000, PLAIN, {0xf249, 0x0000, 0x0010}, 3, {0, 0, 0}, 11, 2, 6, 0, 0, true, 0x3000, 0x300c, kIdle},
        {"FDBF D1, odd", 0x0000, PLAIN, {0xf249, 0x0000, 0x0011}, 3, {0, 0, 0}, 11, 2, 6, 0, 0, true, 0x3000, 0x300c,
         kIdle},
        {"FTRAPF", 0x2000, PLAIN, {0xf27c, 0x0000}, 2, {0, 0, 0}, 11, 2, 4, 0, 0, true, 0x3000, 0x300c, kIdle},
        {"FTRAPT.W", 0x0000, PLAIN, {0xf27a, 0x000f, 0x1234}, 3, {0, 0, 0}, 11, 2, 6, 0, 0, true, 0x3000, 0x300c,
         kIdle},
        {"FTRAPT.L", 0x2000, PLAIN, {0xf27b, 0x000f, 0x1234, 0x5678}, 4, {0, 0, 0}, 11, 2, 8, 0, 0, true, 0x3000,
         0x300c, kIdle},
        // Vector 11 with frame $0: the instruction itself, and nothing changes (UM 8-9)
        {"opmode $05", 0x2000, 0, 0x04001100, kX0, kX0, {0xf210, 0x4805}, 2, {0, 0, 0}, 11, 0, 0, 0, 0x04001100, false,
         0x3000, 0x300c, kIdle},
        {"opclass 1", 0x2000, PLAIN, {0xf210, 0x2000}, 2, {0, 0, 0}, LINE_F},
        {"FADD.X D0,FP0", 0x2000, PLAIN, {0xf200, 0x4822}, 2, {0, 0, 0}, LINE_F},
        {"FADD.L A0,FP0", 0x2000, PLAIN, {0xf208, 0x4022}, 2, {0, 0, 0}, LINE_F},
        {"FSIN.D D0,FP0", 0x2000, PLAIN, {0xf200, 0x540e}, 2, {0, 0, 0}, LINE_F},
        {"FMOVE.X FP0,(d16,PC)", 0x2000, PLAIN, {0xf23a, 0x6800, 0x0010}, 3, {0, 0, 0}, LINE_F},
        {"FMOVE.P FP0,#", 0x2000, PLAIN, {0xf23c, 0x6c00}, 2, {0, 0, 0}, LINE_F},
        {"FMOVEM.X FP0,(A0)+", 0x2000, PLAIN, {0xf218, 0xf080}, 2, {0, 0, 0}, LINE_F},
        {"FMOVEM.X D1,(A0)+", 0x2000, PLAIN, {0xf218, 0xf810}, 2, {0, 0, 0}, LINE_F},
        {"FMOVEM.X -(A1),FP0", 0x2000, PLAIN, {0xf221, 0xd080}, 2, {0, 0, 0}, LINE_F},
        {"FMOVEM.X #,FP0", 0x2000, PLAIN, {0xf23c, 0xd080}, 2, {0, 0, 0}, LINE_F},
        {"FMOVE.L A0,FPCR", 0x2000, PLAIN, {0xf208, 0x9000}, 2, {0, 0, 0}, LINE_F},
        {"FMOVEM.L D1,FPCR/FPSR", 0x2000, PLAIN, {0xf201, 0x9800}, 2, {0, 0, 0}, LINE_F},
        {"FScc with mode 7, register 5", 0x2000, PLAIN, {0xf27d, 0x0000}, 2, {0, 0, 0}, LINE_F},
        {"$F380", 0x2000, PLAIN, {0xf380, 0x0000}, 1, {0, 0, 0}, LINE_F},
        {"FSAVE (A0)+", 0x2000, PLAIN, {0xf318}, 1, {0, 0, 0}, LINE_F},
        {"FSAVE (d16,PC), user", 0x0000, PLAIN, {0xf33a, 0}, 2, {0, 0, 0}, LINE_F},
        {"FRESTORE -(A0) in user mode", 0x0000, PLAIN, {0xf360}, 1, {0, 0, 0}, LINE_F},
        {"FRESTORE #", 0x2000, PLAIN, {0xf37c, 0}, 2, {0, 0, 0}, LINE_F},
        // Vector 60 with frame $0: the instruction itself; FPIAR stays (UM 6-22, 8-8)
        {"FADD.X #,FP0", 0x2000, PLAIN, {0xf23c, 0x4822, 0x3fff, 0, 0x8000, 0, 0, 0}, 8, {0, 0, 0}, ADDRESS_60},
        {"FADD.P #,FP0", 0x0000, PLAIN, {0xf23c, 0x4c22, 0, 1, 0, 0, 0, 0}, 8, {0, 0, 0}, ADDRESS_60},
        {"FSIN.X #,FP0 (Table 8-3: 2.4 before 2.6)", 0x2000, PLAIN, {0xf23c, 0x480e, 0x3fff, 0, 0x8000, 0, 0, 0}, 8,
         {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.L #,FPCR/FPSR", 0x2000, PLAIN, {0xf23c, 0x9800, 0, 0x10, 0, 0}, 6, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.L #,FPSR/FPIAR", 0x2000, PLAIN, {0xf23c, 0x8c00, 0, 0x10, 0, 0}, 6, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.L #,FPCR/FPSR/FPIAR", 0x0000, PLAIN, {0xf23c, 0x9c00, 0, 0, 0, 0, 0, 0}, 8, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.X D1,(A0)", 0x2000, PLAIN, {0xf210, 0xf810}, 2, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.X D1,-(A1)", 0x2000, PLAIN, {0xf221, 0xe810}, 2, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.X (A0)+,D1", 0x0000, PLAIN, {0xf218, 0xd810}, 2, {0, 0, 0}, ADDRESS_60},
        {"FMOVEM.X (A0),D1", 0x2000, PLAIN, {0xf210, 0xd810}, 2, {0, 0, 0}, ADDRESS_60},
        // Packed decimal: vector 55, frame $2, not read and not written, An stays (UM 6-21; choice)
        {"FMOVE.P (A0),FP0", 0x2000, 0, 0, kX1, kX0, {0xf210, 0x4c00}, 2, {0, 1, 0}, 55, 2, 4, 0x3000, 0, true, 0x3000,
         0x300c, kUnsupported},
        {"FADD.P (A0)+,FP0", 0x0000, 0, 0, kX1, kX0, {0xf218, 0x4c22}, 2, {0, 1, 0}, 55, 2, 4, 0x3000, 0, true, 0x3000,
         0x300c, kUnsupported},
        {"FADD.P -(A1),FP0", 0x2000, 0, 0, kX1, kX0, {0xf221, 0x4c22}, 2, {0, 1, 0}, 55, 2, 4, 0x3000, 0, true, 0x3000,
         0x300c, kUnsupported},
        {"FMOVE.P FP0,(A0)+", 0x2000, 0, 0, kX1, kX0, {0xf218, 0x6c11}, 2, {5, 6, 7}, 55, 2, 4, 0x3000, 0, true, 0x3000,
         0x300c, kUnsupported},
        {"FMOVE.P FP0,-(A1){D1}", 0x2000, 0, 0, kX1, kX0, {0xf221, 0x7c10}, 2, {5, 6, 7}, 55, 2, 4, 0x3000, 0, true,
         0x3000, 0x300c, kUnsupported},
        // FMOVE to memory and Dn with frame $3 (UM 6-21, 8-20)
        {"FMOVE.X FP0,(A0), denormalized", 0x2000, 0, 0, kDen, kX0, {0xf210, 0x6800}, 2, {7, 8, 9}, 55, 3, 4, 0x3000, 0,
         true, 0x3000, 0x300c, kUnsupported},
        {"FMOVE.X FP0,-(A1), denormalized: A1 counts (choice)", 0x2000, 0, 0, kDen, kX0, {0xf221, 0x6800}, 2, {7, 8, 9},
         55, 3, 4, 0x3000, 0, true, 0x3000, 0x3000, kUnsupported},
        {"FMOVE.L FP0,D1, denormalized: address 0 (choice)", 0x2000, 0, 0, kDen, kX0, {0xf201, 0x6000}, 2, {0, 0, 0},
         55, 3, 4, 0, 0, true, 0x3000, 0x300c, kUnsupported},
        {"FMOVE.S FP0,(A0)+: OVFL, not enabled", 0x2000, 0, 0, {0x43ff, kOne}, kX0, {0xf218, 0x6400}, 2, {0, 0, 0},
         53, 3, 4, 0x3000, 0x00001048, true, 0x3004, 0x300c, kOvfl},
        {"FMOVE.D FP0,-(A1): UNFL, not enabled, inexact", 0x0000, 0, 0, {0x3000, kOne}, kX0, {0xf221, 0x7400}, 2,
         {0, 0, 0}, 51, 3, 4, 0x3004, 0x00000a28, true, 0x3000, 0x3004, kUnfl},
        {"FMOVE.D FP0,(A0): UNFL, not enabled, exact", 0x0000, 0, 0, {0x3c00, kOne}, kX0, {0xf210, 0x7400}, 2, {0, 0,
         0}, 51, 3, 4, 0x3000, 0x00000800, true, 0x3000, 0x300c, kUnfl},
        {"FMOVE.L FP0,(A0): OPERR enabled", 0x2000, 0x2000, 0, kInf, kX0, {0xf210, 0x6000}, 2, {0, 0, 0}, 52, 3, 4,
         0x3000, 0x00002080, true, 0x3000, 0x300c, kOperr},
        {"FMOVE.W FP0,($20,A0): SNAN enabled", 0x2000, 0x4000, 0, kSn, kX0, {0xf228, 0x7000, 0x0020}, 3, {0, 0, 0},
         54, 3, 6, 0x3020, 0x00004080, true, 0x3000, 0x300c, kSnan},
        {"FMOVE.L FP0,(A0): INEX2 enabled", 0x2000, 0x0200, 0, kX15, kX0, {0xf210, 0x6000}, 2, {0, 0, 0}, 49, 3, 4,
         0x3000, 0x00000208, true, 0x3000, 0x300c, kInex},
        // These are maskable for every format, unlike on the MC68040 (UM C-17)
        {"FMOVE.L FP0,(A0): OPERR, not enabled", 0x2000, 0, 0, kInf, kX0, {0xf210, 0x6000}, 2, {0, 0, 0}, 0, 0, 0, 0,
         0x00002080, true, 0x3000, 0x300c, kIdle},
        {"FMOVE.B FP0,(A0)+: SNAN, not enabled", 0x2000, 0, 0, kSn, kX0, {0xf218, 0x7800}, 2, {0, 0, 0}, 0, 0, 0, 0,
         0x00004080, true, 0x3001, 0x300c, kIdle},
        // A result in a register: nothing at once, the exception waits for the next FP instruction (UM 6-21, 6-26)
        {"FADD.X (A0)+,FP0, denormalized", 0x2000, 0, 0, kX1, kX0, {0xf218, 0x4822}, 2, {0, 0, 1}, 0, 0, 0, 0, 0, true,
         0x300c, 0x300c, kUnsupported},
        {"FMOVE.X (A0),FP0, unnormalized", 0x2000, 0, 0, kX1, kX0, {0xf210, 0x4800}, 2, {0x3fff0000, 1, 0}, 0, 0, 0,
         0, 0, true, 0x3000, 0x300c, kUnsupported},
        {"FMOVE.S #,FP0, denormalized", 0x2000, 0, 0, kX1, kX0, {0xf23c, 0x4400, 0, 1}, 4, {0, 0, 0}, 0, 0, 0, 0, 0,
         true, 0x3000, 0x300c, kUnsupported},
        {"FADD.X FP1,FP0, denormalized", 0x2000, 0, 0, kX1, kDen, {0xf200, 0x0422}, 2, {0, 0, 0}, 0, 0, 0, 0, 0, true,
         0x3000, 0x300c, kUnsupported},
        {"FDIV.L (A0),FP0, by zero, DZ enabled", 0x2000, 0x0400, 0, kX1, kX0, {0xf210, 0x4020}, 2, {0, 0, 0}, 0, 0, 0,
         0, 0x02000410, true, 0x3000, 0x300c, kDz},
        // The condition codes are those of the result without the trap, also if INEX keeps it out of the register (UM
        // 6-5). Choice: they stay with OVFL and UNFL
        {"FDIV.X FP1,FP0, -1 / 0, DZ enabled", 0x2000, 0x0400, 0x05000000, {0xbfff, kOne}, kX0, {0xf200, 0x0420}, 2,
         {0, 0, 0}, 0, 0, 0, 0, 0x0a000410, true, 0x3000, 0x300c, kDz},
        {"FADD.X FP1,FP0, SNAN enabled", 0x2000, 0x4000, 0, kX1, kSn, {0xf200, 0x0422}, 2, {0, 0, 0}, 0, 0, 0, 0,
         0x01004080, true, 0x3000, 0x300c, kSnan},
        {"FADD.X FP1,FP0, negative NAN, SNAN enabled", 0x2000, 0x4000, 0x06000000, kX1, {0xffff, kOne | 1},
         {0xf200, 0x0422}, 2, {0, 0, 0}, 0, 0, 0, 0, 0x09004080, true, 0x3000, 0x300c, kSnan},
        {"FCMP.X FP1,FP0, SNAN enabled", 0x2000, 0x4000, 0x0e000000, kX1, kSn, {0xf200, 0x0438}, 2, {0, 0, 0}, 0, 0, 0,
         0, 0x01004080, true, 0x3000, 0x300c, kSnan},
        {"FTST.S (A0), negative NAN, SNAN enabled", 0x2000, 0x4000, 0x06000000, kX1, kX0, {0xf210, 0x443a}, 2,
         {0xff800001, 0, 0}, 0, 0, 0, 0, 0x09004080, true, 0x3000, 0x300c, kSnan},
        {"FSQRT.X FP1,FP0, OPERR enabled", 0x2000, 0x2000, 0x0e000000, kX1, {0xbfff, kOne}, {0xf200, 0x0404}, 2,
         {0, 0, 0}, 0, 0, 0, 0, 0x01002080, true, 0x3000, 0x300c, kOperr},
        {"FMUL.X FP1,FP0, -2^16384: OVFL", 0x2000, 0, 0x05000000, {0x7ffe, kOne}, {0xc000, kOne}, {0xf200, 0x0423}, 2,
         {0, 0, 0}, 0, 0, 0, 0, 0x05001048, true, 0x3000, 0x300c, kOvfl},
        {"FMUL.X FP1,FP0, -2^-16392: UNFL", 0x2000, 0, 0x07000000, {0x0001, kOne}, {0xbfff - 10, kOne},
         {0xf200, 0x0423}, 2, {0, 0, 0}, 0, 0, 0, 0, 0x07000800, true, 0x3000, 0x300c, kUnfl},
        {"FDIV.L (A0),FP0, -1 / 3: INEX2 enabled, not stored (UM C-19)", 0x2000, 0x0200, 0x07000000, {0xbfff, kOne},
         kX0, {0xf210, 0x4020}, 2, {3, 0, 0}, 0, 0, 0, 0, 0x08000208, true, 0x3000, 0x300c, kInex},
        {"FMUL.X FP1,FP0: OVFL, not enabled", 0x2000, 0, 0, {0x7ffe, kOne}, {0x7ffe, kOne}, {0xf200, 0x0423}, 2,
         {0, 0, 0}, 0, 0, 0, 0, 0x00001048, true, 0x3000, 0x300c, kOvfl},
        {"FDIV.L (A0),FP0: INEX2 enabled, not stored (UM C-19)", 0x2000, 0x0200, 0, kX1, kX0, {0xf210, 0x4020}, 2,
         {3, 0, 0}, 0, 0, 0, 0, 0x00000208, true, 0x3000, 0x300c, kInex},
        // FBcc (UM 6-24): BSUN with frame $0 before the instruction. It loads FPIAR (UM 6-7); without BSUN it stays
        {"FBGT.W, NAN, BSUN enabled", 0x2000, 0x8000, 0x01000000, kX0, kX0, {0xf292, 0x0100}, 2, {0, 0, 0}, 48, 0, 0,
         0, 0x01008080, true, 0x3000, 0x300c, kBsun},
        {"FBGT.L, odd, NAN, BSUN enabled: BSUN first (choice)", 0x0000, 0x8000, 0x01000000, kX0, kX0,
         {0xf2d2, 0, 0x0101}, 3, {0, 0, 0}, 48, 0, 0, 0, 0x01008080, true, 0x3000, 0x300c, kBsun},
        {"FBGT.W, NAN, BSUN not enabled: not taken", 0x2000, 0, 0x01000000, kX0, kX0, {0xf292, 0x0100}, 2, {0, 0, 0},
         0, 0, 0, 0, 0x01008080, false, 0x3000, 0x300c, kIdle},
        {"FBF.L", 0x2000, PLAIN, {0xf2c0, 0, 0x0100}, 3, {0, 0, 0}, 0, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        {"FNOP", 0x0000, PLAIN, {0xf280, 0}, 2, {0, 0, 0}, 0, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        // Odd branch targets, also if the branch is not taken: the address with bit 0 clear (UM 8-7, 8-20)
        {"FBT.W, odd", 0x2000, PLAIN, {0xf28f, 0x0101}, 2, {0, 0, 0}, 3, 2, 0, 0x1102, 0, false, 0x3000, 0x300c, kIdle},
        {"FBF.L, odd", 0x0000, PLAIN, {0xf2c0, 0x0001, 0x0001}, 3, {0, 0, 0}, 3, 2, 0, 0x11002, 0, false, 0x3000,
         0x300c, kIdle},
        // Privilege and format errors (UM 8-10, 8-11)
        {"FSAVE -(A1) in user mode", 0x0000, PLAIN, {0xf321}, 1, {0, 0, 0}, 8, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FRESTORE (A0)+ in user mode", 0x0000, PLAIN, {0xf358}, 1, {0, 0, 0}, 8, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FRESTORE (A0)+, an IDLE frame of the MC68040", 0x2000, 0, 0x04000000, kX1, kX0, {0xf358}, 1,
         {0x41004100, 0, 0}, 14, 0, 0, 0, 0x04000000, false, 0x3000, 0x300c, kIdle},
        {"FRESTORE (A0), format $61", 0x2000, 0, 0x04000000, kX1, kX0, {0xf350}, 1, {0x00006100, 0, 0}, 14, 0, 0, 0,
         0x04000000, false, 0x3000, 0x300c, kIdle},
        {"FRESTORE (A0)+, IDLE", 0x2000, 0, 0x04000000, kX1, kX0, {0xf358}, 1, {0xffff60ff, 1, 2}, 0, 0, 0, 0,
         0x04000000, false, 0x300c, 0x300c, kIdle},
        {"FRESTORE (A0)+, EXCP with DZ", 0x2000, 0, 0x04000000, kX1, kX0, {0xf358}, 1, {0x4000e002, 1, 2}, 0, 0, 0, 0,
         0x04000000, false, 0x300c, 0x300c, kDz},
        {"FSAVE (A0)", 0x2000, PLAIN, {0xf310}, 1, {1, 2, 3}, 0, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        {"FSAVE -(A1): 12 bytes", 0x2000, PLAIN, {0xf321}, 1, {1, 2, 3}, 0, 0, 0, 0, 0, false, 0x3000, 0x3000, kIdle},
    };
    for (int trace = 0; trace < 2; trace++) {
        for (const Case& c : kCases) runCase(c, trace != 0, false);
    }
}

// PCR.DFP: vector 11, frame $4, the next instruction, the address of the operand and the PC of the instruction (UM 8-9,
// 8-21). An does not change; the FPU does not see it
void testDisabled() {
#define DISABLED(next, address) 11, 4, next, address, 0x01000000, false, 0x3000, 0x300c, kIdle
#define NAN_BSUN 0x8000, 0x01000000, kX0, kDen
    static const Case kCases[] = {
        {"FADD.X FP1,FP0", 0x2000, NAN_BSUN, {0xf200, 0x0422}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FSIN.X FP1,FP0", 0x0000, NAN_BSUN, {0xf200, 0x040e}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FMOVECR #0,FP0", 0x2000, NAN_BSUN, {0xf200, 0x5c00}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FADD.L D1,FP0", 0x2000, NAN_BSUN, {0xf201, 0x4022}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FMOVE.S FP0,D1", 0x2000, NAN_BSUN, {0xf201, 0x6400}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FMOVE.L A0,FPIAR", 0x2000, NAN_BSUN, {0xf208, 0x8400}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FADD.X (A0),FP0", 0x2000, NAN_BSUN, {0xf210, 0x4822}, 2, {0, 0, 1}, DISABLED(4, 0x3000)},
        {"FADD.X (A0)+,FP0", 0x0000, NAN_BSUN, {0xf218, 0x4822}, 2, {0, 0, 1}, DISABLED(4, 0x3000)},
        {"FMOVE.X FP1,(A0)+", 0x2000, NAN_BSUN, {0xf218, 0x6880}, 2, {5, 6, 7}, DISABLED(4, 0x3000)},
        // -(An): the address of the operand, but An - 4 for extended precision
        {"FADD.B -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x5822}, 2, {0, 0, 0}, DISABLED(4, 0x300b)},
        {"FADD.W -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x5022}, 2, {0, 0, 0}, DISABLED(4, 0x300a)},
        {"FADD.S -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x4422}, 2, {0, 0, 0}, DISABLED(4, 0x3008)},
        {"FADD.D -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x5422}, 2, {0, 0, 0}, DISABLED(4, 0x3004)},
        {"FADD.X -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x4822}, 2, {0, 0, 0}, DISABLED(4, 0x3008)},
        {"FMOVE.X FP0,-(A1)", 0x0000, NAN_BSUN, {0xf221, 0x6800}, 2, {0, 0, 0}, DISABLED(4, 0x3008)},
        {"FADD.P -(A1),FP0", 0x2000, NAN_BSUN, {0xf221, 0x4c22}, 2, {0, 0, 0}, DISABLED(4, 0x3000)},
        {"FMOVEM.X FP0/FP1,-(A1) (choice)", 0x2000, NAN_BSUN, {0xf221, 0xe003}, 2, {0, 0, 0}, DISABLED(4, 0x3008)},
        {"FMOVEM.L FPCR/FPSR,-(A1)", 0x2000, NAN_BSUN, {0xf221, 0xb800}, 2, {0, 0, 0}, DISABLED(4, 0x3004)},
        {"FMOVEM.X (A0)+,FP0", 0x2000, NAN_BSUN, {0xf218, 0xd080}, 2, {0, 0, 0}, DISABLED(4, 0x3000)},
        {"FADD.D ($10,A0),FP0", 0x2000, NAN_BSUN, {0xf228, 0x5422, 0x0010}, 3, {0, 0, 0}, DISABLED(6, 0x3010)},
        {"FADD.D ([4,A0]),FP0", 0x2000, NAN_BSUN, {0xf230, 0x5422, 0x0161, 0x0004}, 4, {0, 0x12345678, 0},
         DISABLED(8, 0x12345678)},
        {"FADD.S #,FP0: address 0 (choice)", 0x2000, NAN_BSUN, {0xf23c, 0x4422, 0, 1}, 4, {0, 0, 0}, DISABLED(8, 0)},
        // Before vector 60 (choice)
        {"FADD.X #,FP0", 0x2000, NAN_BSUN, {0xf23c, 0x4822, 0, 1, 2, 3, 4, 5}, 8, {0, 0, 0}, DISABLED(16, 0)},
        {"FMOVEM.L #,FPCR/FPSR", 0x2000, NAN_BSUN, {0xf23c, 0x9800, 0, 1, 2, 3}, 6, {0, 0, 0}, DISABLED(12, 0)},
        {"FMOVEM.X D1,(A0)", 0x2000, NAN_BSUN, {0xf210, 0xf810}, 2, {0, 0, 0}, DISABLED(4, 0x3000)},
        // Conditions: no BSUN, no address error
        {"FBGT.W, odd", 0x2000, NAN_BSUN, {0xf292, 0x0101}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FBT.L", 0x0000, NAN_BSUN, {0xf2cf, 0, 0x0100}, 3, {0, 0, 0}, DISABLED(6, 0)},
        {"FNOP", 0x2000, NAN_BSUN, {0xf280, 0}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FST -(A1)", 0x2000, NAN_BSUN, {0xf261, 0x000f}, 2, {0, 0, 0}, DISABLED(4, 0x300b)},
        {"FSGT D1", 0x2000, NAN_BSUN, {0xf241, 0x0012}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FDBF D1", 0x2000, NAN_BSUN, {0xf249, 0, 0x0011}, 3, {0, 0, 0}, DISABLED(6, 0)},
        {"FTRAPT", 0x2000, NAN_BSUN, {0xf27c, 0x000f}, 2, {0, 0, 0}, DISABLED(4, 0)},
        {"FTRAPT.W", 0x2000, NAN_BSUN, {0xf27a, 0x000f, 0}, 3, {0, 0, 0}, DISABLED(6, 0)},
        {"FTRAPT.L", 0x0000, NAN_BSUN, {0xf27b, 0x000f, 0, 0}, 4, {0, 0, 0}, DISABLED(8, 0)},
        // FSAVE and FRESTORE (UM 3-5: "any attempt to execute a floating-point instruction"). In user mode a choice:
        // 8-10 has the privilege violation without a condition, and Table 8-3 does not have the disabled FPU
        {"FSAVE (A0)", 0x2000, NAN_BSUN, {0xf310}, 1, {1, 2, 3}, DISABLED(2, 0x3000)},
        {"FSAVE -(A1)", 0x2000, NAN_BSUN, {0xf321}, 1, {1, 2, 3}, DISABLED(2, 0x3000)},
        {"FRESTORE (A0)+", 0x2000, NAN_BSUN, {0xf358}, 1, {0, 0, 0}, DISABLED(2, 0x3000)},
        {"FRESTORE ($10,A0), user (choice)", 0x0000, NAN_BSUN, {0xf368, 0x0010}, 2, {0, 0, 0}, DISABLED(4, 0x3010)},
        {"FSAVE -(A1), user (choice)", 0x0000, NAN_BSUN, {0xf321}, 1, {0, 0, 0}, DISABLED(2, 0x3000)},
        // Not an FP instruction: frame $0 as before (UM 8-9)
        {"opmode $05", 0x2000, NAN_BSUN, {0xf200, 0x0005}, 2, {0, 0, 0}, 11, 0, 0, 0, 0x01000000, false, 0x3000, 0x300c,
         kIdle},
        {"FADD.X D1,FP0", 0x2000, NAN_BSUN, {0xf201, 0x4822}, 2, {0, 0, 0}, 11, 0, 0, 0, 0x01000000, false, 0x3000,
         0x300c, kIdle},
        {"FSAVE (A0)+", 0x0000, NAN_BSUN, {0xf318}, 1, {0, 0, 0}, 11, 0, 0, 0, 0x01000000, false, 0x3000, 0x300c,
         kIdle},
    };
    for (int trace = 0; trace < 2; trace++) {
        for (const Case& c : kCases) runCase(c, trace != 0, true);
    }
}

// Every operation (UM Table 6-11; PRM 5-73): vector 11 with frame $2 or $0, or none
void testOperations() {
    static const uint8_t kHardware[] = {0x00, 0x01, 0x03, 0x04, 0x18, 0x1a, 0x20, 0x22, 0x23, 0x24, 0x27, 0x28,
                                        0x38, 0x3a, 0x40, 0x41, 0x44, 0x45, 0x58, 0x5a, 0x5c, 0x5e, 0x60, 0x62,
                                        0x63, 0x64, 0x66, 0x67, 0x68, 0x6c};
    static const uint8_t kSoftware[] = {0x02, 0x06, 0x08, 0x09, 0x0a, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12,
                                        0x14, 0x15, 0x16, 0x19, 0x1c, 0x1d, 0x1e, 0x1f, 0x21, 0x25, 0x26, 0x30,
                                        0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37};
    for (int code = 0; code < 128; code++) {
        int kind = 0;
        for (uint8_t h : kHardware) kind = h == code ? 1 : kind;
        for (uint8_t s : kSoftware) kind = s == code ? 2 : kind;
        for (int memory = 0; memory < 2; memory++) {
            cases++;
            char name[32];
            snprintf(name, sizeof name, "opmode $%02x%s", code, memory ? ", (A0)" : "");
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX1;
            t.setFpu(fp, 0, 0, 7);
            t.both(0x3000, 4, 0x3f800000);
            m68k::Registers r;
            const uint16_t words[] = {(uint16_t)(memory ? 0xf210 : 0xf200), (uint16_t)((memory ? 0x4400 : 0) | code)};
            const int v = runWords(words, 2, 0x2000, r);
            check(name, "vector", (unsigned)v, kind == 1 ? 0 : 11);
            check(name, "PC", v ? t.bus.memory.get(r.ssp + 2, 4) : r.pc, kind ? kCode + 4 : kCode);
            if (v) check(name, "format", t.bus.memory.get(r.ssp + 6, 2), kind == 2 ? 0x202c : 0x002c);
            t.settle();
        }
    }
}

// All FP instructions but FSAVE and FRESTORE
const Step kReporting[] = {
    {"FMOVE.X FP0,FP1", {0xf200, 0x0080}, 2},          {"FSIN.X (A0),FP0", {0xf210, 0x480e}, 2},
    {"FADD.X (A0)+,FP0", {0xf218, 0x4822}, 2},         {"FMOVE.L FP0,D1", {0xf201, 0x6000}, 2},
    {"FMOVE.X FP0,(A0)+", {0xf218, 0x6800}, 2},        {"FMOVE.P FP0,(A0)+", {0xf218, 0x6c00}, 2},
    {"FMOVE.P (A0),FP0", {0xf210, 0x4c00}, 2},         {"FMOVE.L FPCR,D1", {0xf201, 0xb000}, 2},
    {"FMOVE.L D1,FPSR", {0xf201, 0x8800}, 2},          {"FMOVEM.X FP0-FP7,(A0)", {0xf210, 0xf0ff}, 2},
    {"FMOVEM.X (A0)+,FP0-FP7", {0xf218, 0xd0ff}, 2},   {"FNOP", {0xf280, 0x0000}, 2},
    {"FBT.W, odd", {0xf28f, 0x0101}, 2},               {"FDBF D1", {0xf249, 0x0000, 0x0010}, 3},
    {"FST D1", {0xf241, 0x000f}, 2},                   {"FTRAPT", {0xf27c, 0x000f}, 2},
    {"FST ([A0])", {0xf270, 0x000f, 0x0151}, 3},       {"FMOVEM.X (A0)+, empty list", {0xf218, 0xd000}, 2},
    // Vector 60 comes later
    {"FMOVEM.X D1,(A0)", {0xf210, 0xf810}, 2},         {"FMOVEM.L #,FPCR/FPSR", {0xf23c, 0x9800, 0, 0, 0, 0}, 6},
    {"FADD.X #,FP0", {0xf23c, 0x4822, 0, 0, 0, 0, 0, 0}, 8}, {"FMOVECR #0,FP0", {0xf200, 0x5c00}, 2},
};

// What a pending exception holds up, and what comes before it (UM 6-20, 6-35, D-14)
void testPending() {
    static const Step kFirst[] = { // no FP instructions, so vector 11 comes first (UM 8-9)
        {"opmode $05", {0xf200, 0x0005}, 2},
        {"FADD.X D0,FP0", {0xf200, 0x4822}, 2},
        {"FScc, mode 7, register 5", {0xf27d, 0}, 2},
        {"FSAVE (A0)+", {0xf318}, 1},
    };
    for (int reporting = 1; reporting >= 0; reporting--) {
        const Step* const from = reporting ? kReporting : kFirst;
        const int n = (int)(reporting ? sizeof kReporting / sizeof *kReporting : sizeof kFirst / sizeof *kFirst);
        for (const Step* s = from; s < from + n; s++) {
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX1;
            fp[1] = kX0;
            t.setFpu(fp, 0x0400, 0, 7);
            m68k::Registers r;
            const uint16_t divide[] = {0xf200, 0x0420}; // FDIV.X FP1,FP0
            check(s->name, "vector of the FDIV", (unsigned)runWords(divide, 2, 0x2000, r), 0);
            const uint16_t integer[] = {0x7203}; // MOVEQ #3,D1: no FP instruction
            check(s->name, "vector of MOVEQ", (unsigned)runWords(integer, 1, 0x2000, r), 0);
            check(s->name, "D1 after MOVEQ", r.d[1], 3);
            for (int again = 0; again < 3; again++) { // until FSAVE
                // PCR.DFP holds the exception back (UM 3-5: it comes when the FPU is enabled again)
                const bool disabled = again == 1;
                const int v = runWords(s->words, s->length, 0x0000, r, disabled);
                const bool frame4 = disabled && reporting;
                check(s->name, "vector", (unsigned)v, reporting && !disabled ? 50 : 11);
                if (!disabled) check(s->name, "accesses: the frame and its vector", (unsigned)t.bus.count, 12);
                check(s->name, "stacked PC", t.bus.memory.get(r.ssp + 2, 4),
                    frame4 ? kCode + 2 * (uint32_t)s->length : kCode);
                check(s->name, "format", t.bus.memory.get(r.ssp + 6, 2), frame4 ? 0x402c : reporting ? 200 : 44);
                check(s->name, "A0", r.a[0], 0x3000);
                check(s->name, "D1", r.d[1], 5);
                check(s->name, "pendingException()", (unsigned)t.fpu.pendingException(), 50);
                M68060FpuRegisters f;
                t.fpu.getRegisters(f);
                check(s->name, "FPSR", f.fpsr, 0x02000410); // +infinity, as without the trap (UM 6-5)
                check(s->name, "FPIAR", f.fpiar, kCode);
            }
            // Privilege violation and format error leave it pending
            const uint16_t save[] = {kFsaveA6};
            check(s->name, "vector of FSAVE in user mode", (unsigned)runWords(save, 1, 0, r), 8);
            t.both(0x5000, 4, 0x41004100);
            const uint16_t restore[] = {kFrestoreA6};
            check(s->name, "vector of FRESTORE, bad format", (unsigned)runWords(restore, 1, 0x2000, r), 14);
            check(s->name, "frame", frameWord(), kDz); // with the operand 0
            check(s->name, "operand", t.bus.memory.get(0x5004, 4) | t.bus.memory.get(0x5008, 4), 0);
            check(s->name, "frame after FSAVE", frameWord(), kIdle);
            const uint16_t fnop[] = {0xf280, 0x0000};
            check(s->name, "vector of FNOP after FSAVE", (unsigned)runWords(fnop, 2, 0x2000, r), 0);
            check(s->name, "PC after FNOP", r.pc, kCode + 4);
            t.settle();
        }
    }
}

// FRESTORE makes the exception given by V pending, whatever FPCR and FPSR contain, and FSAVE gives the frame back (UM
// 6-35, 6-36, D-14)
void testFrames() {
    for (uint32_t v = 0; v < 8; v++) {
        for (int bits = 0; bits < 2; bits++) {
            cases++;
            char name[32];
            snprintf(name, sizeof name, "FRESTORE of EXCP, V = %u", (unsigned)v);
            t.reset();
            t.both(0x5000, 4, 0xc123e000 | v);
            t.both(0x5004, 4, 0x89abcdef);
            t.both(0x5008, 4, 0x01234567);
            m68k::Registers r;
            check(name, "vector", (unsigned)runWords(&kFrestoreA6, 1, 0x2000, r), 0);
            check(name, "pendingException()", (unsigned)t.fpu.pendingException(), 48 + v);
            const uint16_t fnop[] = {0xf280, 0};
            check(name, "vector of FNOP", (unsigned)runWords(fnop, 2, 0x2000, r), 48 + v);
            check(name, "format", t.bus.memory.get(r.ssp + 6, 2), 4 * (48 + v));
            if (bits) { // FRESTORE replaces it
                t.both(0x5000, 4, 0x00006000);
                check(name, "vector of FRESTORE", (unsigned)runWords(&kFrestoreA6, 1, 0x2000, r), 0);
                check(name, "vector of FNOP after IDLE", (unsigned)runWords(fnop, 2, 0x2000, r), 0);
            } else {
                check(name, "FSAVE", frameWord(), 0xc123e000 | v);
                check(name, "FSAVE, 2nd long word", t.bus.memory.get(0x5004, 4), 0x89abcdef);
                check(name, "FSAVE, 3rd long word", t.bus.memory.get(0x5008, 4), 0x01234567);
            }
            check(name, "frame afterwards", frameWord(), kIdle);
            t.settle();
        }
    }
    // Every format: only $00, $60 and $E0. The other bits do not count
    for (uint32_t format = 0; format < 256; format++) {
        cases++;
        const bool known = format == 0 || format == 0x60 || format == 0xe0;
        t.reset();
        t.both(0x5000, 4, 0x41000000 | format << 8);
        m68k::Registers r;
        const int v = runWords(&kFrestoreA6, 1, 0x2000, r);
        check("FRESTORE", "vector", (unsigned)v, known ? 0 : 14);
        check("FRESTORE", "bytes read, and those of an exception", (unsigned)t.bus.count, known ? 12 : 4 + 8 + 4);
        t.settle();
    }
}

// The NULL frame: which instructions end it (UM 6-36), also if they fail
void testNull() {
    static const struct {
        Step s;
        bool ends;
    } kCases[] = {
        {{"FNOP (choice)", {0xf280, 0}, 2}, true},
        {{"FBT.W (choice)", {0xf28f, 0x0010}, 2}, true},
        {{"FSIN.X FP0,FP0 (choice)", {0xf200, 0x000e}, 2}, true},
        {{"FSF (A0) (choice)", {0xf250, 0}, 2}, true},
        {{"line F", {0xf200, 0x0005}, 2}, false},
        {{"FMOVEM.X D1,(A0): vector 60", {0xf210, 0xf810}, 2}, false},
        {{"FSAVE (A0)", {0xf310}, 1}, false},
        {{"MOVEQ #1,D1", {0x7201}, 1}, false},
        {{"FMOVE.X FP0,(A0)", {0xf210, 0x6800}, 2}, true},
        {{"FMOVE.L FPIAR,(A0)", {0xf210, 0xa400}, 2}, true},
        {{"FMOVEM.L FPCR/FPSR/FPIAR,(A0)", {0xf210, 0xbc00}, 2}, true},
        {{"FMOVEM.X FP0,(A0)", {0xf210, 0xf080}, 2}, true},
        {{"FMOVEM.X (A0),FP0/FP1", {0xf210, 0xd0c0}, 2}, true},
        {{"FMOVE.L (A0),FPIAR", {0xf210, 0x8400}, 2}, true},
        {{"FTST.X (A0)", {0xf210, 0x483a}, 2}, true},
    };
    for (const auto& c : kCases) {
        const bool operand = c.s.words[1] >= 0x4000 && c.ends;
        for (int fail = 0; fail < 4; fail++) {
            if (fail && !operand) continue;
            cases++;
            t.reset();
            check(c.s.name, "frame after a reset", frameWord(), kNull);
            t.bus.fail = fail != 0;
            t.bus.failAt = 0x3000 + (fail == 2 ? 3u : 0u);
            if (fail == 3) t.bus.failAt = 0x3000 + (c.s.words[1] == 0xbc00 || c.s.words[1] == 0xd0c0 ? 11 : 1);
            const int v = run(c.s, 0x2000);
            check(c.s.name, "bus error taken", t.bus.fail, 0);
            t.bus.fail = false;
            if (fail) check(c.s.name, "vector", (unsigned)v, 2);
            if (fail) t.compareFpu(c.s.name, model060::resetState());
            check(c.s.name, "first long word of FSAVE", frameWord(), c.ends && !fail ? kIdle : kNull);
            t.settle();
        }
    }
    // With the FPU disabled nothing ends it
    for (const Step& s : kReporting) {
        cases++;
        t.reset();
        check(s.name, "vector while disabled", (unsigned)run(s, 0x2000, true), 11);
        check(s.name, "frame", frameWord(), kNull);
        t.settle();
    }
    // FRESTORE of a NULL frame is a reset of the FPU (UM D-14), and so are Cpu::reset() and a change of the model. The
    // latter two also clear the PCR (UM Figure 8-5)
    for (int how = 0; how < 3; how++) {
        static const char* const kNames[] = {"FRESTORE of NULL", "reset()", "setModel()"};
        const char* const name = kNames[how];
        cases++;
        t.reset();
        Extended fp[8];
        for (Extended& x : fp) x = kX0;
        t.setFpu(fp, 0xff00, 0x01000000, 7);
        m68k::Registers r;
        const uint16_t bsun[] = {0xf292, 0x0010};
        check(name, "vector of FBGT", (unsigned)runWords(bsun, 2, 0x2000, r), 48);
        if (how == 0) {
            const uint16_t restore[] = {0xf358};
            t.both(0x3000, 4, 0x123400ff);
            check(name, "vector", (unsigned)runWords(restore, 1, 0x2000, r), 0);
            check(name, "A0", r.a[0], 0x300c);
        } else {
            t.m.disabled = true;
            t.load();
            if (how == 1) {
                t.cpu.reset();
            } else {
                check(name, "M68000", t.cpu.setModel(m68k::Model::M68000), 1);
                check(name, "M68060", t.cpu.setModel(m68k::Model::M68060), 1);
            }
            m68k::Control060Registers c;
            t.cpu.getControl060Registers(c);
            check(name, "PCR", c.pcr, 0x04300000);
        }
        t.compareFpu(name, model060::resetState());
        check(name, "FSAVE", frameWord(), kNull);
        t.settle();
    }
}

// Exceptions of the instruction itself, with BSUN and OPERR enabled, FP0 infinite, FP1 denormalized and NAN set
static const struct {
    Step s;
    int vector, format;
} kFrames[] = {
    {{"FMOVE.P (A0),FP0", {0xf210, 0x4c00}, 2}, 55, 2},
    {{"FMOVE.P FP0,(A0)", {0xf210, 0x6c00}, 2}, 55, 2},
    {{"FMOVE.L FP0,(A0)+", {0xf218, 0x6000}, 2}, 52, 3},
    {{"FMOVE.L FP0,D0", {0xf200, 0x6000}, 2}, 52, 3},
    {{"FMOVE.X FP1,(A0)", {0xf210, 0x6880}, 2}, 55, 3},
    {{"FSIN.X FP0,FP1", {0xf200, 0x008e}, 2}, 11, 2},
    {{"FMOVECR #0,FP0", {0xf200, 0x5c00}, 2}, 11, 2},
    {{"FST (A0)", {0xf250, 0x000f}, 2}, 11, 2},
    {{"FDBF D1,*+2", {0xf249, 0x0000, 0x0000}, 3}, 11, 2},
    {{"FTRAPT", {0xf27c, 0x000f}, 2}, 11, 2},
    {{"FBGT.W", {0xf292, 0x0010}, 2}, 48, 0},
    {{"FBGT.L", {0xf2d2, 0x0000, 0x0010}, 3}, 48, 0},
};

// A bus error in the exception of an FP instruction itself: at each byte of its frame, in the read of the vector and at
// the handler. The stacked PC is that of the instruction, which starts again, "the remaining exceptions are
// regenerated" (UM 8-17); so the FPU must be as before it, and the second time gives what an undisturbed run gives. An
// and SSP are not compared, only set again for the second run: a handler cannot continue from an access error yet
// (#193). An exception that was pending before stays pending, and with the FPU disabled nothing changes.
void testFrameFaults() {
    const Extended fp[8] = {kInf, kDen, kX1, kX1, kX1, kX1, kX1, kX1};
    for (const auto& c : kFrames) {
        const int size = c.format ? 12 : 8;
        for (int null = 0; null < 2; null++) {
            // From the NULL state (after a reset FP0 and FP1 are NANs) without enabled exceptions some cases have none
            if (null && c.vector != 11 && c.s.words[1] != 0x4c00 && c.s.words[1] != 0x6c00) continue;
            m68k::Registers r;
            const auto prepare = [&] {
                t.reset();
                if (!null) t.setFpu(fp, 0xa000, 0x01000000, 7); // BSUN and OPERR enabled, NAN set
            };
            prepare();
            check(c.s.name, "vector", (unsigned)runWords(c.s.words, c.s.length, 0x2000, r), (unsigned)c.vector);
            M68060FpuRegisters want;
            t.fpu.getRegisters(want);
            const uint32_t frame[] = {t.bus.memory.get(r.ssp, 4), t.bus.memory.get(r.ssp + 4, 4),
                                      t.bus.memory.get(r.ssp + 8, 4)};
            check(c.s.name, "format word", frame[1] & 0xffff, (unsigned)(c.format << 12 | c.vector * 4));
            const uint32_t first = frameWord();
            for (int at = 0; at <= size; at++) { // the frame, the vector
                cases++;
                prepare();
                const model060::State before = t.m.state;
                t.bus.fail = true;
                t.bus.failAt = at < size ? kSsp - (uint32_t)size + (uint32_t)at : 4 * (uint32_t)c.vector + 1;
                const int v = runWords(c.s.words, c.s.length, 0x2000, r);
                check(c.s.name, "bus error in the exception taken", t.bus.fail, 0);
                t.bus.fail = false;
                check(c.s.name, "vector after the bus error", (unsigned)v, 2);
                check(c.s.name, "format of the access error", t.bus.memory.get(r.ssp + 6, 2), 0x4008);
                check(c.s.name, "PC of the access error", t.bus.memory.get(r.ssp + 2, 4), kCode);
                t.compareFpu(c.s.name, before);
                if (at & 1) { // the handler of the access error saves the FPU
                    check(c.s.name, "FSAVE after the bus error", frameWord(), null ? kNull : kIdle);
                    t.settle();
                    continue;
                }
                check(c.s.name, "vector again", (unsigned)runWords(c.s.words, c.s.length, 0x2000, r),
                      (unsigned)c.vector);
                for (uint32_t i = 0; i < (uint32_t)size / 4; i++) {
                    check(c.s.name, "frame again", t.bus.memory.get(r.ssp + 4 * i, 4), frame[i]);
                }
                M68060FpuRegisters got;
                t.fpu.getRegisters(got);
                check(c.s.name, "FPSR again", got.fpsr, want.fpsr);
                check(c.s.name, "FPIAR again", got.fpiar, want.fpiar);
                check(c.s.name, "FSAVE again", frameWord(), first);
                t.settle();
            }
            // The exception has been taken, also with an odd vector (an address error at once): a bus error of a later
            // instruction does not undo it
            for (int odd = 0; odd < 2; odd++) {
                cases++;
                prepare();
                if (odd) t.both(4 * (uint32_t)c.vector, 4, handler(c.vector) + 1);
                check(c.s.name, "vector, or address error", (unsigned)runWords(c.s.words, c.s.length, 0x2000, r),
                      odd ? 3u : (unsigned)c.vector);
                if (odd) t.both(4 * (uint32_t)c.vector, 4, handler(c.vector));
                const uint16_t move[] = {0x2010}; // MOVE.L (A0),D0
                t.bus.fail = true;
                t.bus.failAt = 0x3000;
                check(c.s.name, "bus error later", (unsigned)runWords(move, 1, 0x2000, r), 2);
                t.bus.fail = false;
                M68060FpuRegisters got;
                t.fpu.getRegisters(got);
                check(c.s.name, "FPSR later", got.fpsr, want.fpsr);
                check(c.s.name, "FPIAR later", got.fpiar, want.fpiar);
                check(c.s.name, "FSAVE later", frameWord(), first);
                t.settle();
            }
        }
    }
    // Exceptions that are not of the instruction: vector 55 is pending
    static const struct {
        Step s;
        bool disabled;
        int size;
    } kOthers[] = {
        {{"FNOP, pending", {0xf280, 0}, 2}, false, 8},
        {{"FSIN.X FP0,FP1, pending", {0xf200, 0x008e}, 2}, false, 8},
        {{"FNOP, disabled", {0xf280, 0}, 2}, true, 16},
        {{"FSIN.X FP0,FP1, disabled", {0xf200, 0x008e}, 2}, true, 16},
        {{"FMOVE.P FP0,(A0), disabled", {0xf210, 0x6c00}, 2}, true, 16},
        {{"FST (A0), disabled", {0xf250, 0x000f}, 2}, true, 16},
    };
    const uint16_t packed[] = {0xf210, 0x6c00};
    for (const auto& c : kOthers) {
        for (int at = 0; at < c.size; at += 2) {
            cases++;
            m68k::Registers r;
            t.reset();
            t.setFpu(fp, 0xa000, 0x01000000, 7);
            check(c.s.name, "FMOVE.P FP0,(A0)", (unsigned)runWords(packed, 2, 0x2000, r), 55);
            model060::State before = t.m.state;
            before.pending = 55;
            before.fpiar = kCode;
            M68060FpuRegisters now;
            t.fpu.getRegisters(now);
            before.fpsr = now.fpsr;
            t.bus.fail = true;
            t.bus.failAt = kSsp - (uint32_t)c.size + (uint32_t)at;
            check(c.s.name, "vector", (unsigned)runWords(c.s.words, c.s.length, 0x2000, r, c.disabled), 2);
            check(c.s.name, "bus error taken", t.bus.fail, 0);
            t.bus.fail = false;
            t.compareFpu(c.s.name, before);
            t.settle();
        }
    }
}

// The same bus errors in a program that goes on: the frame of the access error has the SR and the address of the
// instruction, the stack pointers and registers are those of before it, and after the handler's RTE the instruction
// runs again and takes its exception (UM 8-17, 8-21 to 8-25)
void testFrameRestart() {
    const Extended fp[8] = {kInf, kDen, kX1, kX1, kX1, kX1, kX1, kX1};
    const uint16_t kRte = 0x4e73;
    for (const auto& c : kFrames) {
        const uint32_t size = c.format ? 12 : 8;
        for (int user = 0; user < 2; user++) {
            const uint16_t sr = user ? 0x0015 : 0x2015;
            for (uint32_t at = 0; at <= size; at++) { // the frame, the vector
                cases++;
                const char* const name = c.s.name;
                t.reset();
                t.setFpu(fp, 0xa000, 0x01000000, 7);
                const model060::State before = t.m.state;
                const uint32_t a0 = c.s.words[0] == 0xf218 ? 0x3004 : 0x3000, d0 = t.m.d[0];
                t.both(handler(2), 2, kRte);
                t.bus.fail = true;
                t.bus.failAt = at < size ? kSsp - size + at : 4 * (uint32_t)c.vector;
                m68k::Registers r;
                check(name, "restart: vector", (unsigned)runWords(c.s.words, c.s.length, sr, r), 2);
                check(name, "restart: bus error taken", t.bus.fail, 0);
                t.bus.fail = false;
                check(name, "restart: SR", r.sr, 0x2015);
                check(name, "restart: SSP", r.ssp, kSsp - 16);
                check(name, "restart: USP", r.usp, kUsp);
                check(name, "restart: A0", r.a[0], 0x3000);
                check(name, "restart: D0", r.d[0], d0);
                check(name, "restart: stacked SR", t.bus.memory.get(kSsp - 16, 2), sr);
                check(name, "restart: stacked PC", t.bus.memory.get(kSsp - 14, 4), kCode);
                check(name, "restart: format word", t.bus.memory.get(kSsp - 10, 2), 0x4008);
                t.compareFpu(name, before);
                t.cpu.step(); // RTE
                t.cpu.getRegisters(r);
                check(name, "RTE: PC", r.pc, kCode);
                check(name, "RTE: SR", r.sr, sr);
                check(name, "RTE: SSP", r.ssp, kSsp);
                check(name, "RTE: USP", r.usp, kUsp);
                t.cpu.step();
                t.cpu.getRegisters(r);
                check(name, "again: PC", r.pc, handler(c.vector));
                check(name, "again: SSP", r.ssp, kSsp - size);
                check(name, "again: USP", r.usp, kUsp);
                check(name, "again: A0", r.a[0], a0);
                check(name, "again: stacked SR", t.bus.memory.get(kSsp - size, 2), sr);
                check(name, "again: format word", t.bus.memory.get(kSsp - size + 6, 2),
                      (unsigned)(c.format << 12 | c.vector * 4));
                t.both(handler(2), 2, 0x4e71);
                t.settle();
            }
        }
    }
}

// The same for the exception that RTE from a frame $3 takes (UM 8-20): the RTE starts again
void testReturnRestart() {
    const char* const name = "RTE with an exception pending, bus error on its frame";
    const uint16_t kRte = 0x4e73;
    for (uint32_t at = 0; at <= 12; at++) {
        cases++;
        t.reset();
        Extended fp[8];
        for (Extended& x : fp) x = kInf;
        t.setFpu(fp, 0x2000, 0, 0);
        m68k::Registers r;
        const uint16_t store[] = {0xf210, 0x6000}; // FMOVE.L FP0,(A0): OPERR
        check(name, "vector of the store", (unsigned)runWords(store, 2, 0x2000, r), 52);
        const uint32_t sp = kSsp - 0x40; // the frame, for a user program
        t.both(sp, 2, 0x0015);
        t.both(sp + 2, 4, 0x2000);
        t.both(sp + 6, 2, 0x3000 | 53 * 4);
        t.both(sp + 8, 4, 0x12345678);
        t.both(handler(2), 2, kRte);
        t.code(&kRte, 1);
        t.m.sr = 0x2700;
        t.m.pc = kCode;
        t.m.isp = sp;
        t.load();
        t.bus.fail = true;
        t.bus.failWrites = at < 12; // RTE reads the same addresses before
        t.bus.failAt = at < 12 ? sp + at : 4 * 52;
        t.cpu.step();
        check(name, "bus error taken", t.bus.fail, 0);
        t.bus.fail = t.bus.failWrites = false;
        t.cpu.getRegisters(r);
        check(name, "PC", r.pc, handler(2));
        check(name, "SR", r.sr, 0x2700);
        check(name, "SSP", r.ssp, sp - 16);
        check(name, "USP", r.usp, kUsp);
        check(name, "stacked SR", t.bus.memory.get(sp - 16, 2), 0x2700);
        check(name, "stacked PC", t.bus.memory.get(sp - 14, 4), kCode);
        check(name, "still pending", (unsigned)t.fpu.pendingException(), 52);
        t.both(handler(2), 2, 0x4e71);
        t.settle();
    }
}

// FMOVE to memory with the store buffer (ESB of the CACR), a bus error on the store and an exception of its own. The
// access error comes first, with SBE and the address of the FMOVE, which starts again: then its exception comes (a
// choice, as for every other trap; README)
void testStoreBuffer() {
    const Extended fp[8] = {kInf, kDen, kX1, kX1, kX1, kX1, kX1, kX1};
    const Step k = {"FMOVE.L FP0,(A0)+, ESB, bus error on the store", {0xf218, 0x6000}, 2};
    for (int user = 0; user < 2; user++) {
        cases++;
        const uint16_t sr = user ? 0x0015 : 0x2015;
        t.reset();
        m68k::ControlRegisters c;
        t.cpu.getControlRegisters(c);
        c.cacr = 0x20000000;
        check(k.name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        t.setFpu(fp, 0x2000, 0, 7);
        const model060::State before = t.m.state;
        t.both(handler(2), 2, 0x4e73);
        t.bus.fail = true;
        t.bus.failAt = 0x3000;
        m68k::Registers r;
        check(k.name, "vector", (unsigned)runWords(k.words, k.length, sr, r), 2);
        check(k.name, "bus error taken", t.bus.fail, 0);
        t.bus.fail = false;
        check(k.name, "A0", r.a[0], 0x3000);
        check(k.name, "SSP", r.ssp, kSsp - 16);
        check(k.name, "USP", r.usp, kUsp);
        check(k.name, "stacked SR", t.bus.memory.get(kSsp - 16, 2), sr);
        check(k.name, "stacked PC", t.bus.memory.get(kSsp - 14, 4), kCode);
        check(k.name, "address", t.bus.memory.get(kSsp - 8, 4), 0x3000);
        check(k.name, "SBE and WE", t.bus.memory.get(kSsp - 4, 4) & 0x2030, 0x2010);
        t.compareFpu(k.name, before);
        t.cpu.step(); // RTE
        t.cpu.step();
        t.cpu.getRegisters(r);
        check(k.name, "again: PC", r.pc, handler(52));
        check(k.name, "again: A0", r.a[0], 0x3004);
        check(k.name, "again: the store", t.bus.memory.get(0x3000, 4), 0x7fffffff);
        t.both(handler(2), 2, 0x4e71);
        t.settle();
    }
}

// Operands over two pages of which one is not there (UM 4-19, 8-21): the access error has PF, the address of the
// instruction, and the registers and the FPU of before it. The handler makes the page resident; then the instruction
// runs again and does the same as without the fault. FSAVE in the handler shows that a NULL state stays NULL
void testPageFaults() {
    const uint32_t kRoot = 0xa0000, kPointer = 0xa0200, kPages = 0xa0400; // 1 MB mapped to itself, pages of 4 KB
    static const struct {
        Step s;
        uint32_t a0;
        bool supervisor, isStore;
    } kCases[] = {
        {{"FMOVE.D (A0)+,FP1", {0xf218, 0x5480}, 2}, 0x2ffc, false, false},
        {{"FMOVE.X (A0),FP1", {0xf210, 0x4880}, 2}, 0x2ff8, false, false},
        {{"FADD.D -(A0),FP2", {0xf220, 0x5522}, 2}, 0x3004, false, false},
        {{"FMOVE.D FP2,(A0)+", {0xf218, 0x7500}, 2}, 0x2ffc, false, true},
        {{"FMOVE.X FP2,-(A0)", {0xf220, 0x6900}, 2}, 0x3004, false, true},
        {{"FMOVEM.X (A0)+,FP0-FP3", {0xf218, 0xd0f0}, 2}, 0x2ff0, false, false},
        {{"FMOVEM.X FP0-FP3,-(A0)", {0xf220, 0xe00f}, 2}, 0x3010, false, true},
        {{"FMOVEM.L (A0)+,FPCR/FPSR/FPIAR", {0xf218, 0x9c00}, 2}, 0x2ffc, false, false},
        {{"FMOVEM.L FPCR/FPSR/FPIAR,-(A0)", {0xf220, 0xbc00}, 2}, 0x3004, false, true},
        {{"FSAVE -(A0)", {0xf320}, 1}, 0x3004, true, true},
        {{"FRESTORE (A0)+", {0xf358}, 1}, 0x2ffc, true, false},
    };
    const Extended fp[8] = {kX1, kX15, kX1, kX15, kX1, kX15, kX1, kX15};
    const auto pageOf = [&](uint32_t a) { return kPages + 4 * (a >> 12); };
    for (const auto& c : kCases) {
        const char* const name = c.s.name;
        const uint16_t sr = c.supervisor ? 0x2000 : 0x0000;
        for (int null = 0; null < 2; null++) {
            const auto prepare = [&](uint32_t absent) {
                t.reset();
                if (!null) t.setFpu(fp, 0, 0x01000000, 7);
                for (uint32_t i = 0; i < 128; i++) t.both(kRoot + 4 * i, 4, i ? 0 : kPointer | 3);
                for (uint32_t i = 0; i < 128; i++) t.both(kPointer + 4 * i, 4, i < 4 ? (kPages + 0x100 * i) | 3 : 0);
                t.settle();
                for (uint32_t i = 0; i < 256; i++) t.both(kPages + 4 * i, 4, i << 12 | 0x19);
                if (absent) t.both(pageOf(absent), 4, 0);
                // Operands: 1.0 in each format, small values for the control registers, or an IDLE frame
                static const uint32_t kValues[4] = {0x3ff00000, 0, 0x80000000, 0};
                for (uint32_t i = 0; i < 16; i++) t.both(0x2fe0 + 4 * i, 4, 0x00010000 * i);
                if (c.s.words[1] == 0x5480 || c.s.words[1] == 0x5522) {
                    for (uint32_t i = 0; i < 2; i++) t.both(0x2ffc + 4 * i, 4, kValues[i]);
                } else if (c.s.words[1] == 0x4880 || c.s.words[1] == 0xd0f0) {
                    for (uint32_t i = 0; i < 12; i++) t.both(0x2ff0 + 4 * i, 4, i % 3 == 0 ? 0x3fff0000 : 0x80000000);
                } else if (c.s.words[1] == 0x9c00) {
                    const uint32_t v[] = {0x10, 0x04000000, 0x1234};
                    for (uint32_t i = 0; i < 3; i++) t.both(0x2ffc + 4 * i, 4, v[i]);
                } else if (c.s.words[0] == 0xf358) {
                    for (uint32_t i = 0; i < 3; i++) t.both(0x2ffc + 4 * i, 4, i ? 0 : kIdle);
                }
                m68k::Mmu060Registers m;
                memset(&m, 0, sizeof m);
                m.tc = 0x8000;
                m.urp = m.srp = kRoot;
                check(name, "setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
            };
            m68k::Registers r;
            const auto go = [&] {
                t.m.a[0] = c.a0;
                t.code(c.s.words, c.s.length);
                t.m.sr = sr;
                t.m.pc = kCode;
                t.m.isp = kSsp;
                t.load();
                t.cpu.step();
                t.cpu.getRegisters(r);
            };
            prepare(0);
            go();
            check(name, "PC without a fault", r.pc, kCode + 2 * (uint32_t)c.s.length);
            const uint32_t wantA0 = r.a[0];
            M68060FpuRegisters want;
            t.fpu.getRegisters(want);
            uint32_t memory[16];
            for (uint32_t i = 0; i < 16; i++) memory[i] = t.bus.memory.get(0x2fe0 + 4 * i, 4);
            for (uint32_t absent = 0x2000; absent <= 0x3000; absent += 0x1000) {
                for (int save = 0; save < 2; save++) { // FSAVE in the handler
                    cases++;
                    prepare(absent);
                    const model060::State before = t.m.state;
                    t.both(handler(2), 2, 0x4e73);
                    go();
                    check(name, "page fault: PC", r.pc, handler(2));
                    check(name, "page fault: A0", r.a[0], c.a0);
                    check(name, "page fault: SSP", r.ssp, kSsp - 16);
                    check(name, "page fault: USP", r.usp, kUsp);
                    check(name, "page fault: stacked SR", t.bus.memory.get(kSsp - 16, 2), sr);
                    check(name, "page fault: stacked PC", t.bus.memory.get(kSsp - 14, 4), kCode);
                    check(name, "page fault: format word", t.bus.memory.get(kSsp - 10, 2), 0x4008);
                    const uint32_t fslw = t.bus.memory.get(kSsp - 4, 4);
                    check(name, "page fault: PF alone", fslw & 0xffff, 0x200);
                    check(name, "page fault: RW", fslw >> 23 & 3, c.isStore ? 1 : 2);
                    t.compareFpu(name, before);
                    if (save) {
                        check(name, "FSAVE in the handler", frameWord() & 0xffff, null ? kNull : kIdle);
                        t.both(handler(2), 2, 0x4e71);
                        continue;
                    }
                    t.both(pageOf(absent), 4, absent | 0x19); // the failed search has made no entry (UM 4-22)
                    t.cpu.step(); // RTE
                    t.cpu.step();
                    t.cpu.getRegisters(r);
                    check(name, "again: PC", r.pc, kCode + 2 * (uint32_t)c.s.length);
                    check(name, "again: A0", r.a[0], wantA0);
                    M68060FpuRegisters got;
                    t.fpu.getRegisters(got);
                    for (int i = 0; i < 8; i++) {
                        check(name, "again: FP register, exponent", got.fp[i].signExp, want.fp[i].signExp);
                        check(name, "again: FP register, mantissa", got.fp[i].mant, want.fp[i].mant);
                    }
                    check(name, "again: FPCR", got.fpcr, want.fpcr);
                    check(name, "again: FPSR", got.fpsr, want.fpsr);
                    check(name, "again: FPIAR", got.fpiar, want.fpiar);
                    for (uint32_t i = 0; i < 16; i++)
                        check(name, "again: memory", t.bus.memory.get(0x2fe0 + 4 * i, 4), memory[i]);
                    t.both(handler(2), 2, 0x4e71);
                }
            }
            t.settle();
        }
    }
    t.reset();
    t.settle();
}

// MOVEC to the PCR turns the FPU off and on; EDEBUG and ESS do not (UM 3-5)
void testMovec() {
    const char* const name = "MOVEC D1,PCR";
    t.reset();
    static const struct {
        uint32_t value;
        int vector;
    } kValues[] = {{0x81, 0}, {0x02, 11}, {0x83, 11}, {0xfffffffd, 0}, {0, 0}};
    for (const auto& k : kValues) {
        cases++;
        const uint16_t words[] = {0x4e7b, 0x1808, 0xf280, 0x0000}; // and FNOP
        t.code(words, 4);
        t.m.sr = 0x2700;
        t.m.disabled = false;
        t.m.pc = kCode;
        t.m.isp = kSsp;
        t.m.d[1] = k.value;
        t.load();
        t.cpu.step();
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check(name, "PC after FNOP", r.pc, k.vector ? handler(k.vector) : kCode + 8);
        if (k.vector) check(name, "PC of the FNOP", t.bus.memory.get(kSsp - 4, 4), kCode + 4);
    }
    t.settle();
}

// A bus error in the fetch of the last extension word: the state is as before the instruction
void testFetch() {
    static const Step kCases[] = {
        {"FMOVE.X FP0,(xxx).L", {0xf239, 0x6800, 0, 0x3000}, 4},   {"FMOVEM.X FP0-FP7,(xxx).L", {0xf239, 0xf0ff, 0,
         0x3000}, 4},
        {"FMOVEM.L FPCR/FPSR,(xxx).L", {0xf239, 0xb800, 0, 0x3000}, 4}, {"FMOVE.L #$10,FPCR", {0xf23c, 0x9000, 0,
         0x10}, 4},
        {"FADD.S #1,FP0", {0xf23c, 0x4422, 0x3f80, 0}, 4},         {"FSIN.X (xxx).L,FP0", {0xf239, 0x480e, 0, 0x3000},
         4},
        {"FSSEQ (xxx).L", {0xf279, 0x0011, 0, 0x3000}, 4},         {"FTRAPSEQ.L", {0xf27b, 0x0011, 0, 0}, 4},
        {"FBSEQ.L", {0xf2d1, 0, 0x0010}, 3},                       {"FSAVE (xxx).L", {0xf339, 0, 0x3000}, 3},
        {"FRESTORE (xxx).L", {0xf379, 0, 0x3000}, 3},
    };
    for (const Step& s : kCases) {
        for (int disabled = 0; disabled < 2; disabled++) {
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX1;
            t.setFpu(fp, 0, 0x01000000, 7); // NAN, so that some conditions set BSUN
            const model060::State want = t.m.state;
            t.bus.fail = t.bus.failProgram = true;
            t.bus.failAt = kCode + 2 * (uint32_t)s.length - 1;
            m68k::Registers r;
            check(s.name, "vector", (unsigned)runWords(s.words, s.length, 0x2000, r, disabled != 0), 2);
            check(s.name, "bus error taken", t.bus.fail, 0);
            t.bus.fail = t.bus.failProgram = false;
            t.compareFpu(s.name, want);
            check(s.name, "D1", r.d[1], 5);
            check(s.name, "FSAVE", frameWord(), kIdle);
            t.settle();
        }
    }
}

// setRegisters() with a bit that does not exist changes nothing
void testBadRegisters() {
    for (int i = 0; i < 2; i++) {
        cases++;
        t.reset();
        M68060FpuRegisters f;
        t.fpu.getRegisters(f);
        f.fp[3] = kX1;
        f.fpiar = 0x1234;
        (i ? f.fpsr : f.fpcr) = 1;
        check("setRegisters()", "accepted", t.fpu.setRegisters(f), 0);
        t.compareFpu("setRegisters()", model060::resetState());
        check("setRegisters()", "frame", frameWord(), kNull);
        t.settle();
    }
    // Good values, with an exception pending: it stays
    cases++;
    t.reset();
    t.both(0x5000, 4, kSnan);
    m68k::Registers r;
    runWords(&kFrestoreA6, 1, 0x2000, r);
    M68060FpuRegisters f;
    t.fpu.getRegisters(f);
    f.fp[7] = kX15;
    f.fpcr = 0xfff0;
    f.fpsr = 0x0ffffff8;
    f.fpiar = 0x1234;
    check("setRegisters()", "good values refused", t.fpu.setRegisters(f), 1);
    M68060FpuRegisters g;
    t.fpu.getRegisters(g);
    check("setRegisters()", "FP7", g.fp[7].mant, kX15.mant);
    check("setRegisters()", "FPCR", g.fpcr, 0xfff0);
    check("setRegisters()", "FPSR", g.fpsr, 0x0ffffff8);
    check("setRegisters()", "FPIAR", g.fpiar, 0x1234);
    check("setRegisters()", "pending", frameWord() & 0xffff, kSnan);
    t.settle();
}

// The order in which FSAVE writes: from the lowest address up, also for -(An) (choice)
void testSaveOrder() {
    const uint16_t kWords[] = {0xf310, 0xf320};
    for (uint16_t word : kWords) {
        cases++;
        const char* const name = word == 0xf310 ? "order of FSAVE (A0)" : "order of FSAVE -(A0)";
        t.reset();
        m68k::Registers r;
        check(name, "vector", (unsigned)runWords(&word, 1, 0x2000, r), 0);
        const uint32_t from = word == 0xf310 ? 0x3000 : 0x3000 - 12;
        check(name, "A0", r.a[0], from);
        check(name, "bytes", (unsigned)t.bus.count, 12);
        check(name, "first address", t.bus.order[0], from);
        for (int i = 1; i < t.bus.writes; i++) check(name, "ascending", t.bus.order[i] > t.bus.order[i - 1], 1);
        t.settle();
    }
}

// RTE from each frame while an exception is pending: from a frame $3 a new one at once (UM 8-20)
void testReturn() {
    const char* const name = "RTE with an exception pending";
    static const int kFormats[] = {0, 2, 3, 4};
    for (int format : kFormats) {
        for (int how = 0; how < 6; how++) {
            // 0: pending after FMOVE to memory, 1: the same after FSAVE and FRESTORE, 2: after FSAVE alone, 3: pending
            // from an instruction with its result in a register, which waits for the next FP instruction (UM 6-28), 4:
            // as 0, with the FPU disabled (choice), 5: as 3 after FSAVE and FRESTORE (choice: it counts, as the frame
            // of FSAVE is the same as in 1)
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kInf;
            t.setFpu(fp, 0x2000, 0, 0);
            m68k::Registers r;
            const uint16_t store[] = {0xf210, 0x6000}; // FMOVE.L FP0,(A0): OPERR
            const uint16_t subtract[] = {0xf200, 0x0028}; // FSUB.X FP0,FP0: OPERR
            const bool result = how == 3 || how == 5;
            const uint16_t* const first = result ? subtract : store;
            check(name, "vector of the first instruction", (unsigned)runWords(first, 2, 0x2000, r), result ? 0 : 52);
            if (how == 1 || how == 2 || how == 5) check(name, "FSAVE", frameWord() & 0xffff, kOperr);
            if (how == 1 || how == 5) check(name, "FRESTORE", (unsigned)runWords(&kFrestoreA6, 1, 0x2700, r), 0);
            // The frame, for a user program
            const uint32_t sp = kSsp - 0x40;
            t.both(sp, 2, 0x8015);
            t.both(sp + 2, 4, 0x2000);
            t.both(sp + 6, 2, (uint32_t)format << 12 | 53 * 4); // another vector than the pending one
            t.both(sp + 8, 4, 0x12345678);
            const uint16_t rte[] = {0x4e73};
            t.code(rte, 1);
            t.m.sr = 0x2700;
            t.m.disabled = how == 4;
            t.m.pc = kCode;
            t.m.isp = sp;
            t.load();
            t.cpu.step();
            t.cpu.getRegisters(r);
            if (format == 3 && how != 2 && how != 3 && how != 4) {
                const Memory& mem = t.bus.memory;
                int written = 0;
                for (int i = 0; i < t.bus.count; i++) written += t.bus.log[i].write && t.bus.log[i].addr - sp < 12;
                check(name, "bytes of the new frame", (unsigned)written, 12);
                check(name, "PC", r.pc, handler(52));
                check(name, "SR", r.sr, 0x2015);
                check(name, "SSP", r.ssp, sp);
                check(name, "stacked SR", mem.get(sp, 2), 0x8015);
                check(name, "stacked PC", mem.get(sp + 2, 4), 0x2000);
                check(name, "format", mem.get(sp + 6, 2), 0x30d0);
                check(name, "address field (choice)", mem.get(sp + 8, 4), 0x12345678);
            } else {
                check(name, "PC without a new exception", r.pc, 0x2000);
                check(name, "SR without a new exception", r.sr, 0x8015);
                check(name, "SSP without a new exception", r.ssp, sp + (format == 0 ? 8 : format == 4 ? 16 : 12));
            }
            check(name, "still pending", (unsigned)t.fpu.pendingException(), how == 2 ? 0 : 52);
            t.settle();
        }
    }
}

// BSUN and divide by zero have only a frame $0 (UM Table 6-10), so RTE from a frame $3 leaves them for the next FP
// instruction
void testReturnWaits() {
    static const struct {
        Step s;
        int vector, first; // first: taken by the instruction itself
    } kCases[] = {
        {{"RTE with BSUN pending", {0xf292, 0x0010}, 2}, 48, 48},             // FBGT
        {{"RTE with a divide by zero pending", {0xf200, 0x00a0}, 2}, 50, 0}, // FDIV.X FP0,FP1
    };
    for (const auto& c : kCases) {
        for (int restored = 0; restored < 2; restored++) { // after FSAVE and FRESTORE
            cases++;
            const char* const name = c.s.name;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX0;
            fp[1] = kX1;
            t.setFpu(fp, 0x8400, 0x01000000, 0);
            m68k::Registers r;
            check(name, "vector of the first instruction", (unsigned)run(c.s, 0x2000), (unsigned)c.first);
            check(name, "pending", (unsigned)t.fpu.pendingException(), (unsigned)c.vector);
            if (restored) {
                check(name, "FSAVE", frameWord() & 0xffff, c.first ? kBsun : kDz);
                check(name, "FRESTORE", (unsigned)runWords(&kFrestoreA6, 1, 0x2700, r), 0);
            }
            const uint32_t sp = kSsp - 0x40;
            t.both(sp, 2, 0x0015);
            t.both(sp + 2, 4, kCode + 2);
            t.both(sp + 6, 2, 0x30d4);
            t.both(sp + 8, 4, 0x12345678);
            const uint16_t program[] = {0x4e73, 0xf280, 0}; // RTE, FNOP
            t.code(program, 3);
            t.m.sr = 0x2700;
            t.m.disabled = false;
            t.m.pc = kCode;
            t.m.isp = sp;
            t.load();
            t.cpu.step();
            t.cpu.getRegisters(r);
            check(name, "PC after RTE", r.pc, kCode + 2);
            check(name, "SR after RTE", r.sr, 0x0015);
            check(name, "SSP after RTE", r.ssp, sp + 12);
            check(name, "still pending", (unsigned)t.fpu.pendingException(), (unsigned)c.vector);
            t.cpu.step();
            t.cpu.getRegisters(r);
            check(name, "PC after FNOP", r.pc, handler(c.vector));
            check(name, "SSP after FNOP", r.ssp, sp + 4);
            check(name, "PC in the frame", t.bus.memory.get(r.ssp + 2, 4), kCode + 2);
            check(name, "format word", t.bus.memory.get(r.ssp + 6, 2), (unsigned)c.vector * 4);
            t.settle();
        }
    }
}

// A program with a change of tasks at every step: the same exceptions, registers and results as without one
void testTasks() {
    static const Step kProgram[] = {
        {"FNOP", {0xf280, 0}, 2},                         {"FMOVE.L #2,FP0", {0xf23c, 0x4000, 0, 2}, 4},
        {"FMOVE.L #$0400,FPCR", {0xf23c, 0x9000, 0, 0x0400}, 4}, {"FMOVE.L #0,FP1", {0xf23c, 0x4080, 0, 0}, 4},
        {"FDIV.X FP1,FP0", {0xf200, 0x0420}, 2},          {"FMOVE.X FP0,FP2", {0xf200, 0x0100}, 2},
        {"FSAVE (A0)", {0xf310}, 1},                      {"FSIN.X FP0,FP3", {0xf200, 0x018e}, 2},
        {"FSAVE (A0)", {0xf310}, 1},                      {"FSQRT.X FP0,FP4", {0xf200, 0x0204}, 2},
        {"FMOVE.P FP4,(A0)", {0xf210, 0x6e00}, 2},        {"FTST.X FP0", {0xf200, 0x003a}, 2},
        {"FSAVE (A0)", {0xf310}, 1},                      {"FADD.X FP0,FP4", {0xf200, 0x0222}, 2},
        {"FMOVE.S #denormalized,FP5", {0xf23c, 0x4680, 0, 1}, 4}, {"FBT.W", {0xf28f, 0x0010}, 2},
        {"FRESTORE (A6), NULL", {0xf356}, 1},             {"FSAVE (A0)", {0xf310}, 1},
    };
    const int kCount = (int)(sizeof kProgram / sizeof kProgram[0]);
    static int vectors[32];
    static M68060FpuRegisters registers[32];
    static uint32_t frames[32];
    for (int change = -1; change < kCount; change++) {
        cases++;
        t.reset();
        for (int i = 0; i < kCount; i++) {
            const char* const name = kProgram[i].name;
            if (i == change) changeTask(name);
            t.both(0x5000, 4, 0); // (A6): NULL
            t.both(0x3000, 4, 0);
            const int v = run(kProgram[i], 0x2000);
            M68060FpuRegisters f;
            t.fpu.getRegisters(f);
            const uint32_t frame = t.bus.memory.get(0x3000, 4);
            if (change < 0) {
                vectors[i] = v;
                registers[i] = f;
                frames[i] = frame;
                continue;
            }
            check(name, "vector after a task change", (unsigned)v, (unsigned)vectors[i]);
            check(name, "frame after a task change", frame, frames[i]);
            const M68060FpuRegisters& w = registers[i];
            bool same = f.fpcr == w.fpcr && f.fpsr == w.fpsr && f.fpiar == w.fpiar;

                           for (int n = 0; n < 8; n++) {
                same = same && f.fp[n].signExp == w.fp[n].signExp && f.fp[n].mant == w.fp[n].mant;
            }
            check(name, "same FP registers after a task change", same, 1);
        }
    }
    check("tasks", "vector of the instruction after the division", (unsigned)vectors[5], 50);
    check("tasks", "FSAVE of EXCP", frames[6] & 0xffff, kDz);
    check("tasks", "vector of FSIN", (unsigned)vectors[7], 11);
    check("tasks", "FSAVE after FSIN", frames[8], kIdle);
    check("tasks", "vector of FMOVE.P", (unsigned)vectors[10], 55);
    check("tasks", "vector of FTST after it", (unsigned)vectors[11], 55);
    check("tasks", "vector of FBT after a denormalized operand", (unsigned)vectors[15], 55);
    check("tasks", "FSAVE of NULL", frames[17], kNull);
    t.settle();
}

// --- Bus errors and random programs

unsigned long vectorCount[64], formatCount[5], frameCount[3], failCount, failRelativeCount, replacedCount,
    disabledCount, rteCount;

// The words of one instruction, and the bytes that its operand should have in memory
void makeInstruction(Generator& g, Program& p, bool pending, uint32_t w[3], int& longs) {
    using namespace fpucore;
    p.n = 0;
    longs = 0;
    const uint32_t kind = pending && g.below(2) ? 26 : g.below(32);
    if (kind < 14) { // operations
        p.add(0xf200);
        uint32_t code = g.below(128);
        while (model060::kindOf((int)code) != model060::kHardware && !g.chance(12)) code = g.below(128);
        const uint32_t format = g.below(8), n = g.below(8);
        if (kind < 5) {
            p.w[0] = (uint16_t)(p.w[0] | (g.chance(4) ? g.below(64) : 0)); // choice: the mode is ignored
            p.add(format << 10 | n << 7 | code);
            return;
        }
        p.add(0x4000 | format << 10 | n << 7 | code);
        const int size = kSizes[format];
        const int col = format == 7 ? 0 : pick(g, kMemoryModes | (size <= 4 ? 1u : 0u));
        addMode(g, p, col, size);
        const Extended x = g.operand();
        if (format == 2 && col != kNumber) {
            w[0] = (uint32_t)x.signExp << 16;
            w[1] = (uint32_t)(x.mant >> 32);
            w[2] = (uint32_t)x.mant;
            longs = 3;
        }
    } else if (kind < 18) { // FMOVE to memory
        p.add(0xf200);
        const uint32_t format = g.below(8);
        p.add(0x6000 | format << 10 | g.below(8) << 7 | (format == 3 || format == 7 ? g.below(128) : 0));
        addMode(g, p, pick(g, kMemoryAlterable | (kSizes[format] <= 4 ? 1u : 0u)), kSizes[format]);
    } else if (kind < 21) { // control registers
        p.add(0xf200);
        const uint32_t out = g.below(2), list = g.below(8);
        const uint32_t count = list ? (list & 1) + (list >> 1 & 1) + (list >> 2) : 1;
        p.add(0x8000 | out << 13 | list << 10);
        const unsigned registers = count > 1 ? 0 : list < 2 ? 3 : 1;
        const int col = pick(g, (out ? kMemoryAlterable : kMemoryModes) | registers);
        addMode(g, p, col, 4 * (int)count);
        if (list & 4 && !out) { // FPCR with few exceptions enabled
            w[0] = (g.chance(3) ? g.word() & 0xff00 : 0) | (g.word() & 0xb0);
            longs = 1;
            if (col == kNumber) p.w[2] = 0, p.w[3] = (uint16_t)w[0];
        }
    } else if (kind < 24) { // FMOVEM
        p.add(0xf200);
        const bool out = g.below(2) != 0;
        const int col = pick(g, out ? kControlAlterable | 1u << kPredecrement : kControlModes | 1u << kPostincrement);
        const uint32_t dynamic = g.chance(4), list = dynamic ? g.below(8) << 4 : g.below(256);
        p.add(0xc000 | (out ? 0x2000 : 0) | (col == kPredecrement ? 0 : 0x1000) | dynamic << 11 | list);
        addMode(g, p, col, 12);
    } else if (kind < 26) { // FBcc, FScc, FDBcc, FTRAPcc
        const uint32_t type = 1 + g.below(3), predicate = g.below(32) | (g.chance(8) ? 0x20 : 0);
        const bool odd = g.chance(10);
        if (type > 1) {
            p.add(0xf200 | type << 6 | predicate);
            if (type == 3) p.add(g.word() & 0xff);
            p.add((g.word() & 0xfffe) | (odd ? 1 : 0));
        } else {
            p.add(0xf240);
            p.add(predicate | (g.chance(8) ? g.word() & 0xffc0 : 0)); // choice: ignored
            const uint32_t form = g.below(4);
            if (form == 0) {
                p.w[0] = (uint16_t)(p.w[0] | 8 | g.below(8));
                p.add(g.word());
            } else if (form == 1) {
                p.w[0] = (uint16_t)(p.w[0] | 0x38 | (2 + g.below(3)));
                p.add(g.word());
                p.add(g.word());
            } else {
                int col = pick(g, kMemoryAlterable | 1);
                if (col == kAn || (col > kLong && col < kNoMode)) col = kIndirect; // other instructions
                addMode(g, p, col, 1);
            }
        }
    } else if (kind < 31) { // FSAVE, FRESTORE
        const bool save = g.below(pending ? 3 : 2) != 0; // FRESTORE also replaces a pending exception
        p.add(save ? 0xf300 : 0xf340);
        addMode(g, p, pick(g, save ? kControlAlterable | 1u << kPredecrement : kControlModes | 1u << kPostincrement),
            4);
        if (!save) {
            for (int i = 0; i < 3; i++) w[i] = g.word();
            const uint32_t form = g.below(16);
            const uint32_t format = form < 2 ? g.below(256) : form < 4 ? 0 : form < 7 ? 0x60 : 0xe0;
            w[0] = (w[0] & 0xffff00ff) | format << 8;
            longs = 3;
        }
    } else {
        if (g.below(2)) p.add(0x4e73);
        else p.add(0xf200 | g.below(512)); // anything
        if (p.w[0] != 0x4e73) p.add(g.word());
        for (int i = 0; i < 6; i++) p.add(g.word() & 0x00fe);
    }
}

bool reserved(uint32_t a) { return a < 0x400 || (a >= kCode - 16 && a < kCode + 64); }

// The model alone. False if the case is left out: it writes to the code or the vectors, or is not documented
bool tryModel(Machine& m) {
    m.step();
    bool ok = !m.undocumented && !(m.pc & 1);
    for (int i = 0; i < m.touches; i++) {
        if (m.touched[i].write && reserved(m.touched[i].addr & fpucore::kMask)) ok = false;
    }
    return ok;
}

void print(const Program& p, const Machine& before) {
    printf("    code");
    for (int i = 0; i < p.n; i++) printf(" %04x", p.w[i]);
    printf(", SR %04x, pending %d, FPCR %x FPSR %x%s\n", before.sr, before.state.pending, (unsigned)before.state.fpcr,
           (unsigned)before.state.fpsr, before.disabled ? ", disabled" : "");
}

// The instruction transfers groups of bytes (registers, or the long words of a state frame) one after the other:
// `group` bytes each, from the lowest address up, or if negative from the highest down; 0: the order is not known. The
// first `count` accesses of the Cpu must be in this order. With a bus error in one group, all of those before it are
// complete
void checkOrder(const char* name, int group, int count, const Access* failed) {
    if (!group) return;
    const int size = group < 0 ? -group : group;
    uint32_t low = 0xffffffff;
    for (int i = 0; i < t.m.body; i++) low = std::min(low, t.m.touched[i].addr);
    const int groups = t.m.body / size;
    int last = 0;
    static int bytes[32];
    memset(bytes, 0, sizeof bytes);
    for (int i = 0; i < count; i++) {
        const uint32_t offset = t.bus.log[i].addr - low;
        if (offset >= (uint32_t)t.m.body) continue; // compareAccesses() reports it
        const int up = (int)offset / size, now = group < 0 ? groups - 1 - up : up;
        check(name, "group of a transfer, not before the last one", now >= last, 1);
        last = now;
        bytes[now]++;
    }
    int complete = groups;
    if (failed) {
        const int up = (int)(failed->addr - low) / size;
        complete = group < 0 ? groups - 1 - up : up;
        for (int i = complete + 1; i < groups; i++) check(name, "bytes of a later group", (unsigned)bytes[i], 0);
    }
    for (int i = 0; i < complete; i++) check(name, "bytes of an earlier group", (unsigned)bytes[i], (unsigned)size);
}

// The Cpu and the model are ready for an instruction, and the model has executed it from `before` on. The Cpu does it
// with a bus error at the byte `at`, which must change nothing. Afterwards either FSAVE, as a handler does it, or
// everything is ready for the instruction to run again on the Cpu. `group`: see checkOrder()
void stepFails(const Machine& before, const Access& at, bool save, int group) {
    const Machine after = t.m;
    t.bus.fail = true;
    t.bus.failProgram = (at.fc & 3) == 2;
    t.bus.failAt = at.addr;
    t.cpu.step();
    check("bus error", "taken", t.bus.fail, 0);
    t.bus.fail = t.bus.failProgram = false;
    m68k::Registers r;
    t.cpu.getRegisters(r);
    check("bus error", "PC", r.pc, handler(2));
    for (int n = 0; n < 8; n++) check("bus error", "Dn", r.d[n], before.d[n]);
    for (int n = 0; n < 7; n++) check("bus error", "An", r.a[n], before.a[n]);
    if (!(before.sr & kS)) check("bus error", "USP", r.usp, before.usp);
    t.compareFpu("bus error", before.state);
    checkOrder("order before a bus error", group, t.bus.atFailure, &at);
    t.compareFailed("bus error", before, r.ssp);
    t.bus.memory.undo();
    t.m = before;
    if (save) {
        modelMemory.undo();
        t.compareFrames("FSAVE after a bus error");
    } else {
        t.load();
        t.m = after;
    }
}

// A bus error at every byte of the operands, one after the other, with each kind of state frame inside
void testEveryAccess() {
    // The order of FMOVEM of FP registers is in PRM 5-86, of control registers in PRM 5-92; of FSAVE a choice
    static const struct {
        Step s;
        int group; // of checkOrder()
    } kSteps[] = {
        {{"FMOVE.X (A0)+,FP2", {0xf218, 0x4900}, 2}, 0},
        {{"FMOVE.D -(A0),FP2", {0xf220, 0x5500}, 2}, 0},
        {{"FMOVE.X FP1,(A0)+", {0xf218, 0x6880}, 2}, 0},
        {{"FMOVE.D FP1,-(A0)", {0xf220, 0x7480}, 2}, 0},
        {{"FMOVE.S FP1,([$10,A0])", {0xf230, 0x6480, 0x0161, 0x0010}, 4}, 0},
        {{"FMOVE.L (A0)+,FPCR", {0xf218, 0x9000}, 2}, 0},
        {{"FMOVE.L FPSR,-(A0)", {0xf220, 0xa800}, 2}, 0},
        {{"FMOVEM.L (A0)+,FPCR/FPSR/FPIAR", {0xf218, 0x9c00}, 2}, 4},
        {{"FMOVEM.L FPCR/FPSR/FPIAR,-(A0)", {0xf220, 0xbc00}, 2}, 4},
        {{"FMOVEM.X (A0)+,FP0-FP7", {0xf218, 0xd0ff}, 2}, 12},
        {{"FMOVEM.X FP0-FP7,-(A0)", {0xf220, 0xe0ff}, 2}, -12},
        {{"FMOVEM.X FP0-FP7,($10,A0)", {0xf228, 0xf0ff, 0x0010}, 3}, 12},
        {{"FMOVEM.X (A0),FP0-FP7", {0xf210, 0xd0ff}, 2}, 12},
        {{"FMOVEM.L FPCR/FPIAR,(A0)", {0xf210, 0xb400}, 2}, 4},
        {{"FSAVE (A0)", {0xf310}, 1}, 4},
        {{"FSAVE -(A0)", {0xf320}, 1}, 4},
        {{"FRESTORE (A0)", {0xf350}, 1}, 0},
        {{"FRESTORE (A0)+", {0xf358}, 1}, 0},
    };
    // The state before: NULL, IDLE, and EXCP, which only FSAVE and FRESTORE do not report
    static const Step kStates[] = {
        {"MOVEQ #0,D0", {0x7000}, 1},
        {"FMOVE.X FP0,FP0", {0xf200, 0x0000}, 2},
        {"FMOVE.P FP0,(A0)", {0xf210, 0x6c00}, 2},
    };
    static const uint32_t kFrames[] = {kNull, kIdle, 0x40010000 | kUnfl};
    memcpy(modelMemory.m, t.bus.memory.m, sizeof modelMemory.m); // the cases above ran on the Cpu alone
    Machine& m = t.m;
    for (const auto& c : kSteps) {
        const Step& s = c.s;
        const bool frames = (s.words[0] & 0xff00) == 0xf300, restores = (s.words[0] & 0xffc0) == 0xf340;
        for (int state = 0; state < (frames ? 3 : 2); state++) {
            for (int source = 0; source < (restores ? 3 : 1); source++) { // frame to restore
                int length = 1;
                for (int k = 0; k < length; k++) {
                    for (int save = 0; save < 2; save++) {
                        cases++;
                        t.settle();
                        t.reset();
                        for (uint32_t a = 0; a < 0x68; a += 4) t.both(0x3000 + a, 4, 0x3f000000 + a);
                        t.both(0x3010, 4, 0x3800); // the pointer
                        if (restores) t.both(0x3000, 4, kFrames[source]);
                        for (int second = 0; second < 2; second++) {
                            const Step& now = second ? s : kStates[state];
                            t.code(now.words, now.length);
                            m.sr = 0x2000;
                            m.disabled = false;
                            m.pc = kCode;
                            m.isp = kSsp;
                            m.a[0] = second ? 0x3000 : 0x5000;
                            t.settle();
                            const Machine before = m;
                            t.load();
                            if (!second && !state) { // no FP instruction: the model does not know it
                                t.cpu.step();
                                m.d[0] = 0;
                                continue;
                            }
                            check(s.name, "documented", tryModel(m), 1);
                            if (second) {
                                check(s.name, "vector of the model", (unsigned)m.vector, 0);
                                length = m.body;
                                stepFails(before, m.touched[k], save != 0, c.group);
                                if (save) break;
                            }
                            t.cpu.step();
                            if (second) checkOrder(s.name, c.group, t.bus.count, nullptr);
                            t.compare(now.name);
                        }
                    }
                }
                check(s.name, "bytes with a bus error: at least 4", length >= 4, 1);
                if (failures > 40) return;
            }
        }
    }
    t.settle();
}

void testRandom() {
    Generator g(190);
    memcpy(modelMemory.m, t.bus.memory.m, sizeof modelMemory.m); // the cases above ran on the Cpu alone
    t.reset();
    long left = 0;
    const long kSteps = 600000;
    for (long i = 0; i < kSteps && failures < 40; i++) {
        t.settle();
        const int stage = failures;
        if (g.chance(100)) t.reset(); // back to the NULL state
        // FP registers, on both sides through the interface for debuggers
        if (g.chance(3)) {
            Extended fp[8];
            for (int n = 0; n < 8; n++) fp[n] = g.chance(3) ? g.operand() : t.m.state.fp[n];
            uint32_t fpcr = t.m.state.fpcr;
            if (g.chance(3)) fpcr = (g.chance(2) ? g.word() & 0xff00 : 0) | (g.word() & 0xb0);
            const uint32_t fpsr = g.chance(3) ? g.word() & 0x0ffffff8 : t.m.state.fpsr;
            t.setFpu(fp, fpcr, fpsr, t.m.state.fpiar);
        }
        if (g.chance(8)) changeTask("random");
        Program p = Program();
        uint32_t w[3];
        int longs;
        makeInstruction(g, p, t.m.state.pending != 0, w, longs);
        const bool rte = p.w[0] == 0x4e73;
        Machine& m = t.m;
        for (uint32_t& v : m.d) v = g.word();
        for (uint32_t& v : m.a) v = g.word();
        m.usp = g.word();
        m.isp = g.word();
        m.sr = (uint16_t)(g.word() & 0x171f);
        if (rte || g.below(4)) m.sr = (uint16_t)(m.sr | kS);
        if (g.chance(4)) m.sr = (uint16_t)(m.sr | kT);
        m.disabled = g.chance(10);
        m.pc = kCode;
        t.code(p.w, p.n);
        if (rte) {
            static const uint32_t kFormats[] = {0, 2, 3, 3, 3, 4};
            const uint32_t sp = m.sp();
            t.both(sp, 2, g.word() & 0xffff);
            t.both(sp + 2, 4, g.word() & 0xfffffffe);
            t.both(sp + 6, 2, kFormats[g.below(6)] << 12 | (g.word() & 0x3fc));
        }
        const int col = fpucore::column(p.w[0]);
        // the operand where the instruction finds it
        if (longs && col >= fpucore::kIndirect && col < fpucore::kNumber) {
            Machine probe = m;
            probe.pc += p.w[0] >= 0xf300 ? 2 : 4;
            probe.touches = 0;
            // -(An) with a list of control registers: by the length of the list
            const uint32_t list = longs == 1 ? p.w[1] >> 10 & 7 : 0;
            const int size = longs == 1 ? 4 * (int)((list & 1) + (list >> 1 & 1) + (list >> 2)) : 12;
            const uint32_t at = probe.ea(p.w[0], size).addr;
            for (int k = 0; k < longs; k++) t.both(at + 4 * (uint32_t)k, 4, w[k]);
        }
        bool intact = true; // the operand has not hit the code or the vectors
        for (int k = 0; k < p.n; k++) intact = intact && modelMemory.get(kCode + 2 * (uint32_t)k, 2) == p.w[k];
        for (int k = 2; k < 64; k++) intact = intact && modelMemory.get(4 * (uint32_t)k, 4) == handler(k);
        if (!intact) {
            t.bus.memory.undo();
            modelMemory.undo();
            left++;
            continue;
        }
        t.settle();
        const Machine before = m;
        t.load();
        if (!tryModel(m)) {
            modelMemory.undo();
            m = before;
            left++;
            continue;
        }
        cases++;
        // A bus error at one of the bytes that the instruction itself reads or writes (not with a frame that could
        // reach the vectors)
        const bool fits = !m.looseAccesses && !(before.sr & kT) && (before.isp & fpucore::kMask) > 0x800;
        if (m.body > 0 && fits && g.chance(3)) {
            const Access at = m.touched[g.below((uint32_t)m.body)];
            if (!t.isFetch(at)) {
                failCount++;
                if (m.relative) failRelativeCount++;
                const bool save = g.below(2) != 0;
                stepFails(before, at, save, 0);
                if (failures != stage) print(p, before);
                if (save) continue;
            }
        }
        t.cpu.step();
        if (!t.compare("random")) print(p, before);
        vectorCount[m.vector & 63]++;
        if (m.vector) formatCount[modelMemory.get(m.isp + 6, 1) >> 4]++;
        if (before.disabled) disabledCount++;
        if (m.returned && m.vector >= 48) rteCount++;
        if (before.state.pending && !m.vector && (p.w[0] & 0xffc0) == 0xf340) replacedCount++;
        if (m.savedLength) frameCount[!before.state.used && !before.state.pending ? 0 : before.state.pending ? 2 : 1]++;
    }
    check("random", "cases left out", (unsigned long)left < (unsigned long)kSteps / 50, 1);
    static const int kVectors[] = {0, 3, 8, 9, 11, 14, 48, 49, 50, 51, 52, 53, 54, 55, 60};
    for (int v : kVectors) check("random", "exceptions of a vector: at least 100", vectorCount[v] >= 100, 1);
    static const int kFormats[] = {0, 2, 3, 4};
    for (int f : kFormats) check("random", "frames of a format: at least 1000", formatCount[f] >= 1000, 1);
    for (unsigned long n : frameCount) check("random", "state frames of a kind: at least 200", n >= 200, 1);
    check("random", "bus errors relative to the PC: at least 500", failRelativeCount >= 500, 1);
    check("random", "FRESTORE with an exception pending: at least 500", replacedCount >= 500, 1);
    check("random", "exceptions at RTE: at least 300", rteCount >= 300, 1);
    check("random", "instructions with the FPU disabled: at least 10000", disabledCount >= 10000, 1);
    printf("  random: %ld left out, %lu bus errors, %lu disabled, %lu at RTE, frames %lu %lu %lu; vectors", left,
        failCount,
           disabledCount, rteCount, frameCount[0], frameCount[1], frameCount[2]);
    for (int v : kVectors) printf(" %d:%lu", v, vectorCount[v]);
    printf("\n");
}

} // namespace

int main() {
    testLiteral();
    testDisabled();
    testOperations();
    testPending();
    testFrames();
    testNull();
    testFrameFaults();
    testFrameRestart();
    testReturnRestart();
    testStoreBuffer();
    testPageFaults();
    testMovec();
    testFetch();
    testBadRegisters();
    testSaveOrder();
    testReturn();
    testReturnWaits();
    testTasks();
    testEveryAccess();
    if (!failures) testRandom();
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
