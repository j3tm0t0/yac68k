// The FP instructions of the MC68040 in the core (M13.4), against the model in fpu_core_model.h and with cases written
// by hand from the M68040 User's Manual (UM) and the M68000 Family Programmer's Reference Manual (PRM).
//
// - literal cases: each kind of exception with its frame, the stacked PC, the address field, FPIAR and the registers
// - a long random program on one Cpu whose FPU keeps its state: all command words, addressing modes, conditions, FSAVE
//   and FRESTORE, RTE and trace; compared after each instruction: registers, memory, and which bytes were read and
//   written in data space
// - the same with a bus error in one of the accesses: FP registers, FPCR, FPSR, FPIAR, Dn, An and what FSAVE writes are
//   as before the instruction. The frame of the bus error itself is not looked at (M13.8)
//
// "Choice" marks what the manuals leave open; those rules are from yac68k issue #161. Not compared: clocks, instruction
// fetches, the size and order of the accesses (but the order of FSAVE), the function code of operands relative to the
// PC, and FMOVEM with a list of the other direction than its addressing mode, which the PRM does not describe.
#include <stdio.h>
#include <string.h>

#include <algorithm>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

#include "fpu_core_model.h"

namespace {

using fpucore::Access;
using fpucore::Machine;
using fpucore::Memory;
using m68k::M68040FpuRegisters;
using m68k::fpu::Extended;
using fpucore::kM;
using fpucore::kS;
using fpucore::kT0;
using fpucore::kT1;

int failures = 0;
unsigned long cases = 0;

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}

const uint32_t kCode = 0x1000, kIsp = 0x8000, kMsp = 0x9000, kUsp = 0x7000, kData = 0x3000;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }

// --- The bus

class Bus : public m68k::Bus {
public:
    Memory memory;
    m68k::Cpu* cpu = nullptr;
    static const int kLog = 1024;
    Access log[kLog];
    int count = 0;
    uint32_t order[64]; // the addresses of the writes
    int writes = 0;
    bool fail = false;  // a bus error at the access to the byte at failAt
    uint32_t failAt = 0;
    bool failFetch = false; // the same for an instruction word

    void access(uint32_t a, int size, bool write, int fc) {
        if ((fc & 3) == 2) { // program space
            if (failFetch && failAt >= a && failAt < a + (uint32_t)size) {
                failFetch = false;
                cpu->busError(a, write, fc);
            }
            return;
        }
        for (int i = 0; i < size; i++) {
            if (fail && a + (uint32_t)i == failAt) {
                fail = false;
                cpu->busError(a, write, fc);
            }
        }
        for (int i = 0; i < size && count < kLog; i++) log[count++] = Access{a + (uint32_t)i, write, fc};
        if (write && writes < 64) order[writes++] = a;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        access(a, size, false, fc);
        return memory.get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        access(a, size, true, fc);
        memory.put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

// --- The Cpu and the model side by side

Memory modelMemory;

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
    Machine m;

    Tester() : cpu(&bus) {
        bus.cpu = &cpu;
        memset(&m, 0, sizeof m);
        m.mem = &modelMemory;
        for (uint32_t a = 0; a <= fpucore::kMask; a++) {
            const uint32_t h = (a + 77) * 2654435761u;
            bus.memory.m[a] = modelMemory.m[a] = (uint8_t)(h >> 23);
        }
        for (int v = 0; v < 256; v++) {
            both(4 * (uint32_t)v, 4, v == 0 ? kIsp : v == 1 ? kCode : handler(v));
            for (uint32_t i = 0; i < 16; i += 2) both(handler(v) + i, 2, 0x4e71);
        }
        settle();
        if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) {
            printf("FAIL: no MC68040\n");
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
        m.fpu = model040::resetState();
        m.sr = 0x2700;
        m.pc = kCode;
        m.isp = kIsp;
        m.msp = kMsp;
        m.usp = kUsp;
        for (int i = 0; i < 8; i++) m.d[i] = 0x11110000u + (uint32_t)i;
        for (int i = 0; i < 7; i++) m.a[i] = kData + 0x100 * (uint32_t)i;
    }
    // The registers of the model into the Cpu
    void load() {
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        memcpy(r.d, m.d, sizeof r.d);
        memcpy(r.a, m.a, sizeof r.a);
        r.usp = m.usp;
        r.ssp = m.sr & kM ? m.msp : m.isp;
        r.sr = m.sr;
        r.pc = m.pc;
        r.prefetch[0] = (uint16_t)bus.memory.get(m.pc, 2);
        r.prefetch[1] = (uint16_t)bus.memory.get(m.pc + 2, 2);
        cpu.setRegisters(r);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.isp = m.isp;
        c.msp = m.msp;
        check("load", "setControlRegisters()", cpu.setControlRegisters(c), 1);
        cpu.setRegisters(r);
        bus.count = bus.writes = 0;
    }
    // FP registers from outside. With new values the frame is no NULL frame any more, and one with nothing pending is
    // dropped (choice)
    void setFpu(const Extended fp[8], uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
        M68040FpuRegisters r;
        bool same = m.fpu.fpcr == fpcr && m.fpu.fpsr == fpsr && m.fpu.fpiar == fpiar;
        for (int i = 0; i < 8; i++) {
            r.fp[i] = fp[i];
            same = same && fp[i].signExp == m.fpu.fp[i].signExp && fp[i].mant == m.fpu.fp[i].mant;
            m.fpu.fp[i] = fp[i];
        }
        r.fpcr = m.fpu.fpcr = fpcr;
        r.fpsr = m.fpu.fpsr = fpsr;
        r.fpiar = m.fpu.fpiar = fpiar;
        check("load", "setRegisters() of the FPU", fpu.setRegisters(r), 1);
        if (same) return;
        m.fpu.used = true;
        if (!m.fpu.pending) m.fpu.frameSaved();
    }
    void code(const uint16_t* w, int n) {
        for (int i = 0; i < n; i++) both(kCode + 2 * (uint32_t)i, 2, w[i]);
    }

    bool compareFpu(const char* name, const model040::State& s) {
        M68040FpuRegisters r;
        fpu.getRegisters(r);
        bool ok = true;
        for (int i = 0; i < 8; i++) {
            ok = check(name, "FP register, sign and exponent", r.fp[i].signExp, s.fp[i].signExp) && ok;
            ok = check(name, "FP register, mantissa", r.fp[i].mant, s.fp[i].mant) && ok;
        }
        ok = check(name, "FPCR", r.fpcr, s.fpcr) && ok;
        ok = check(name, "FPSR", r.fpsr, s.fpsr) && ok;
        return check(name, "FPIAR", r.fpiar, s.fpiar) && ok;
    }
    // After a step of both
    bool compare(const char* name) {
        const int before = failures;
        m68k::Registers r;
        cpu.getRegisters(r);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        for (int i = 0; i < 8; i++) check(name, "Dn", r.d[i], m.d[i]);
        for (int i = 0; i < 7; i++) check(name, "An", r.a[i], m.a[i]);
        check(name, "USP", r.usp, m.usp);
        check(name, "ISP", c.isp, m.isp);
        check(name, "MSP", c.msp, m.msp);
        check(name, "SR", r.sr, m.sr);
        check(name, "PC", r.pc, m.pc);
        check(name, "halted", cpu.halted(), 0);
        compareFpu(name, m.fpu);
        if (m.savedPacked) takeUndefined();
        const Memory* const sides[] = {&bus.memory, &modelMemory};
        for (const Memory* s : sides) {
            for (int i = 0; i < s->count; i++) {
                const uint32_t a = s->addr[i];
                if (bus.memory.m[a] == modelMemory.m[a]) continue;
                check(name, "address of a byte in memory that differs", a, ~0u);
                check(name, "that byte", bus.memory.m[a], modelMemory.m[a]);
                break;
            }
        }
        if (!m.looseAccesses) compareAccesses(name);
        return failures == before;
    }
    // FSAVE with a packed source: the upper halves of the words with the signs and exponents and the first long word
    // of the mantissa of FPTEMP are undefined (UM 9-42, 9-43)
    void takeUndefined() {
        const uint32_t etemp = m.savedAt + 4 * (uint32_t)(m.savedLength - 3), fptemp = etemp - 12;
        const uint32_t undefined[] = {etemp, etemp + 1, fptemp, fptemp + 1, fptemp + 4, fptemp + 5, fptemp + 6, fptemp + 7};
        for (uint32_t a : undefined) modelMemory.put(a, 1, bus.memory.get(a, 1));
    }
    void compareAccesses(const char* name) {
        std::sort(bus.log, bus.log + bus.count);
        std::sort(m.touched, m.touched + m.touches);
        for (int i = 0; i < bus.count || i < m.touches; i++) {
            if (i < bus.count && i < m.touches && bus.log[i] == m.touched[i]) continue;
            const bool extra = i >= m.touches || (i < bus.count && bus.log[i] < m.touched[i]);
            const Access& x = extra ? bus.log[i] : m.touched[i];
            if (++failures <= 60) {
                printf("  %s: byte at %08x is %s %s with FC %d\n", name, (unsigned)x.addr, extra ? "also" : "not",
                       x.write ? "written" : "read", x.fc);
            }
            return;
        }
    }
    // FSAVE (A6) in supervisor mode, on both
    bool compareFrames(const char* name) {
        const uint16_t words[] = {0xf316};
        code(words, 1);
        m.sr = 0x2700;
        m.pc = kCode;
        m.isp = kIsp;
        m.a[6] = 0x5000;
        load();
        m.step();
        cpu.step();
        return compare(name);
    }
};

Tester t;

// --- Literal cases

const uint64_t kOne = 0x8000000000000000ULL;
const Extended kX0 = {0, 0}, kX1 = {0x3fff, kOne}, kX3 = {0x4000, 0xc000000000000000ULL};
const Extended kSn = {0x7fff, 0x8000000000000001ULL}, kInf = {0x7fff, 0}, kDen = {0, 1};
const Extended kLarge = {0x7ffe, kOne}, kSmall = {1, kOne};

const int kIdle = 1, kUnimp = 13, kBusy = 25; // long words of the state frame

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
    uint32_t address; // field of the frames $2 and $3
    // Wanted afterwards
    uint32_t fpsrAfter;
    bool fpiar;       // has the address of the instruction
    uint32_t a0, a1;
    int frame;        // long words that FSAVE writes
};

// (A0) is $3000, 0 (A0) with FSAVE of an IDLE frame before
void testLiteral() {
    static const Case kCases[] = {
        // Vector 11 with frame $2: the next instruction and the effective address (UM 8-22, 9-21)
        {"FSIN.X (A0),FP0", 0x2700, 0, 0, kX0, kX0, {0xf210, 0x480e}, 2, {0x3fff0000, 0x80000000, 0}, 11, 2, 4, 0x3000, 0,
         true, 0x3000, 0x300c, kUnimp},
        {"FSIN.S (A0)+,FP0", 0x2000, 0, 0, kX0, kX0, {0xf218, 0x440e}, 2, {0x3f800000, 0, 0}, 11, 2, 4, 0x3000, 0, true,
         0x3004, 0x300c, kUnimp},
        {"FSIN.X -(A1),FP0 in user mode", 0x0000, 0, 0, kX0, kX0, {0xf221, 0x480e}, 2, {0x3fff0000, 0x80000000, 0}, 11,
         2, 4, 0x3000, 0, true, 0x3000, 0x3000, kUnimp},
        {"FSIN.W ($10,A0),FP0", 0x2000, 0, 0, kX0, kX0, {0xf228, 0x500e, 0x0010}, 3, {0, 0, 0}, 11, 2, 6, 0x3010, 0,
         true, 0x3000, 0x300c, kUnimp},
        {"FSIN.L D1,FP0: address 0 (choice)", 0x2000, 0, 0, kX0, kX0, {0xf201, 0x400e}, 2, {0, 0, 0}, 11, 2, 4, 0, 0,
         true, 0x3000, 0x300c, kUnimp},
        {"FSIN.X FP1,FP0: address 0 (choice)", 0x2000, 0, 0x0400ff00, kX0, kDen, {0xf200, 0x040e}, 2, {0, 0, 0}, 11, 2,
         4, 0, 0x04000000, true, 0x3000, 0x300c, kUnimp},
        {"FMOVECR #0,FP0: address 0 (choice)", 0x2000, 0, 0, kX0, kX0, {0xf200, 0x5c00}, 2, {0, 0, 0}, 11, 2, 4, 0, 0,
         true, 0x3000, 0x300c, kUnimp},
        {"FSIN.S #1,FP0: address of the operand (choice)", 0x2000, 0, 0, kX0, kX0, {0xf23c, 0x440e, 0x3f80, 0x0000}, 4,
         {0, 0, 0}, 11, 2, 8, 0x1004, 0, true, 0x3000, 0x300c, kUnimp},
        // Vector 11 with frame $0: the instruction itself, and nothing changes (UM 9-20)
        {"opmode $05", 0x2000, 0, 0x04001100, kX0, kX0, {0xf210, 0x4805}, 2, {0, 0, 0}, 11, 0, 0, 0, 0x04001100, false,
         0x3000, 0x300c, kIdle},
        {"opclass 1", 0x2000, 0, 0, kX0, kX0, {0xf210, 0x2000}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FADD.X D0,FP0", 0x2000, 0, 0, kX0, kX0, {0xf200, 0x4822}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FADD.L A0,FP0", 0x2000, 0, 0, kX0, kX0, {0xf208, 0x4022}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FMOVE.X FP0,(d16,PC)", 0x2000, 0, 0, kX0, kX0, {0xf23a, 0x6800, 0x0010}, 3, {0, 0, 0}, 11, 0, 0, 0, 0, false,
         0x3000, 0x300c, kIdle},
        {"FMOVEM.X FP0,(A0)+", 0x2000, 0, 0, kX0, kX0, {0xf218, 0xf080}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FMOVEM.X -(A1),FP0", 0x2000, 0, 0, kX0, kX0, {0xf221, 0xd080}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FMOVE.L A0,FPCR", 0x2000, 0, 0, kX0, kX0, {0xf208, 0x9000}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FMOVEM.L D1,FPCR/FPSR", 0x2000, 0, 0, kX0, kX0, {0xf201, 0x9800}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FScc with mode 7, register 5", 0x2000, 0, 0, kX0, kX0, {0xf27d, 0x0000}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false,
         0x3000, 0x300c, kIdle},
        {"$F380", 0x2000, 0, 0, kX0, kX0, {0xf380, 0x0000}, 1, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        {"FSAVE (A0)+", 0x2000, 0, 0, kX0, kX0, {0xf318}, 1, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        {"FRESTORE -(A0) in user mode", 0x0000, 0, 0, kX0, kX0, {0xf360}, 1, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FRESTORE #", 0x2000, 0, 0, kX0, kX0, {0xf37c, 0}, 2, {0, 0, 0}, 11, 0, 0, 0, 0, false, 0x3000, 0x300c, kIdle},
        // FMOVE to memory and Dn with frame $3 (UM 8-23)
        {"FMOVE.P FP0,(A0): vector 55, not written", 0x2000, 0, 0, kX1, kX0, {0xf210, 0x6c11}, 2, {0, 0, 0}, 55, 3, 4,
         0x3000, 0, true, 0x3000, 0x300c, kBusy},
        {"FMOVE.X FP0,-(A1), denormalized: vector 55, A1 counts", 0x2000, 0, 0, kDen, kX0, {0xf221, 0x6800}, 2,
         {7, 8, 9}, 55, 3, 4, 0x3000, 0, true, 0x3000, 0x3000, kBusy},
        {"FMOVE.S FP0,(A0)+: OVFL, not enabled", 0x2000, 0, 0, {0x43ff, kOne}, kX0, {0xf218, 0x6400}, 2, {0, 0, 0}, 53, 3,
         4, 0x3000, 0x00001048, true, 0x3004, 0x300c, kUnimp},
        {"FMOVE.L FP0,D1: OPERR, not enabled", 0x2000, 0, 0, kInf, kX0, {0xf201, 0x6000}, 2, {0, 0, 0}, 52, 3, 4, 0,
         0x00002080, true, 0x3000, 0x300c, kUnimp},
        {"FMOVE.W FP0,($20,A0): SNAN, not enabled", 0x2000, 0, 0, kSn, kX0, {0xf228, 0x7000, 0x0020}, 3, {0, 0, 0}, 54, 3,
         6, 0x3020, 0x00004080, true, 0x3000, 0x300c, kUnimp},
        {"FMOVE.L FP0,(A0): INEX2 enabled", 0x2000, 0x0200, 0, {0x3fff, 0xc000000000000000ULL}, kX0, {0xf210, 0x6000}, 2,
         {0, 0, 0}, 49, 3, 4, 0x3000, 0x00000208, true, 0x3000, 0x300c, kUnimp},
        // A result in a register: nothing at once, the exception waits for the next FP instruction (UM 9-22 to 9-38)
        {"FADD.X (A0)+,FP0, denormalized", 0x2000, 0, 0, kX1, kX0, {0xf218, 0x4822}, 2, {0, 0, 1}, 0, 0, 0, 0, 0, true,
         0x300c, 0x300c, kBusy},
        {"FMOVE.P (A0),FP0", 0x2000, 0, 0, kX1, kX0, {0xf210, 0x4c00}, 2, {0, 1, 0}, 0, 0, 0, 0, 0, true, 0x3000, 0x300c,
         kBusy},
        {"FDIV.L (A0),FP0, by zero, DZ enabled", 0x2000, 0x0400, 0, kX1, kX0, {0xf210, 0x4020}, 2, {0, 0, 0}, 0, 0, 0, 0,
         0x00000410, true, 0x3000, 0x300c, kUnimp},
        // Conditional instructions (UM 9-26): BSUN with frame $0 before the instruction, FPIAR stays
        {"FBOGT.W, NAN, BSUN enabled", 0x2000, 0x8000, 0x01000000, kX0, kX0, {0xf292, 0x0101}, 2, {0, 0, 0}, 48, 0, 0, 0,
         0x01008080, false, 0x3000, 0x300c, kUnimp},
        {"FSOGT (A0)+, NAN, BSUN enabled: A0 stays", 0x2000, 0x8000, 0x01000000, kX0, kX0, {0xf258, 0x0012}, 2,
         {0, 0, 0}, 48, 0, 0, 0, 0x01008080, false, 0x3000, 0x300c, kUnimp},
        // FTRAPcc: vector 7, frame $2 with its own address (UM 8-22), PC after the operand
        {"FTRAPT", 0x2000, 0, 0, kX0, kX0, {0xf27c, 0x000f}, 2, {0, 0, 0}, 7, 2, 4, 0x1000, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FTRAPT.W", 0x0000, 0, 0, kX0, kX0, {0xf27a, 0x000f, 0x1234}, 3, {0, 0, 0}, 7, 2, 6, 0x1000, 0, false, 0x3000,
         0x300c, kIdle},
        {"FTRAPT.L", 0x2000, 0, 0, kX0, kX0, {0xf27b, 0x000f, 0x1234, 0x5678}, 4, {0, 0, 0}, 7, 2, 8, 0x1000, 0, false,
         0x3000, 0x300c, kIdle},
        // Privilege and format errors (UM 8-9, 8-11)
        {"FSAVE -(A1) in user mode", 0x0000, 0, 0, kX0, kX0, {0xf321}, 1, {0, 0, 0}, 8, 0, 0, 0, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FRESTORE (A0)+ in user mode", 0x0000, 0, 0, kX0, kX0, {0xf358}, 1, {0, 0, 0}, 8, 0, 0, 0, 0, false, 0x3000,
         0x300c, kIdle},
        {"FRESTORE (A0)+ of a frame of the MC68881", 0x2000, 0, 0x04000000, kX1, kX0, {0xf358}, 1, {0x1f180000, 0, 0}, 14,
         0, 0, 0, 0x04000000, false, 0x3000, 0x300c, kIdle},
        // Odd branch targets, also if the branch is not taken (UM 8-8): the address - 1 (UM 8-22)
        {"FBT.W, odd", 0x2000, 0, 0, kX0, kX0, {0xf28f, 0x0101}, 2, {0, 0, 0}, 3, 2, 0, 0x1102, 0, false, 0x3000, 0x300c,
         kIdle},
        {"FBF.L, odd", 0x2000, 0, 0, kX0, kX0, {0xf2c0, 0x0001, 0x0001}, 3, {0, 0, 0}, 3, 2, 0, 0x11002, 0, false, 0x3000,
         0x300c, kIdle},
        {"FDBT D1, odd (choice)", 0x2000, 0, 0, kX0, kX0, {0xf249, 0x000f, 0x0101}, 3, {0, 0, 0}, 3, 2, 0, 0x1104, 0,
         false, 0x3000, 0x300c, kIdle},
    };
    for (const Case& c : kCases) {
        for (int trace = 0; trace < 2; trace++) { // T1 changes nothing if there is an exception (UM 8-20)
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
            const uint16_t nop[] = {0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71};
            t.code(nop, 6);
            t.code(c.words, c.length);
            const uint16_t sr = (uint16_t)(c.sr | (trace ? kT1 : 0));
            t.m.sr = sr;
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
                check(c.name, "length of the frame", kIsp - sp, format ? 12 : 8);
                check(c.name, "stacked SR", mem.get(sp, 2), sr);
                check(c.name, "stacked PC", mem.get(sp + 2, 4), traced ? next : kCode + c.pc);
                check(c.name, "format and vector offset", mem.get(sp + 6, 2), (uint32_t)(format << 12 | vector * 4));
                if (format) check(c.name, "address field", mem.get(sp + 8, 4), traced ? kCode : c.address);
                check(c.name, "SR", r.sr, (c.sr | kS));
            } else {
                check(c.name, "PC", r.pc, next);
                check(c.name, "SR", r.sr, sr);
            }
            check(c.name, "A0", r.a[0], c.a0);
            check(c.name, "A1", r.a[1], c.a1);
            check(c.name, "D1", r.d[1], 5);
            M68040FpuRegisters f;
            t.fpu.getRegisters(f);
            check(c.name, "FPSR", f.fpsr, c.fpsrAfter);
            check(c.name, "FPIAR", f.fpiar, c.fpiar ? kCode : marker);
            check(c.name, "FP0, exponent", f.fp[0].signExp, c.fp0.signExp);
            check(c.name, "FP0, mantissa", f.fp[0].mant, c.fp0.mant);
            // What FSAVE of the handler writes
            const uint16_t save[] = {0xf316};
            t.code(save, 1);
            t.m.sr = 0x2700;
            t.m.a[6] = 0x5000;
            t.load();
            t.cpu.step();
            const uint32_t word = mem.get(0x5000, 4);
            check(c.name, "format word of FSAVE", word,
                  c.frame == kBusy ? 0x41600000 : c.frame == kUnimp ? 0x41300000 : 0x41000000);
            if (failures != before) printf("  in \"%s\"%s\n", c.name, trace ? ", traced" : "");
            t.settle();
        }
    }
}

struct Step { // one instruction of a short program
    const char* name;
    uint16_t words[6];
    int length;
};

// Runs the words at kCode on the Cpu alone, with A0 = $3000 and D1 = 5; returns the vector or 0
int runWords(const uint16_t* words, int length, uint16_t sr, m68k::Registers& r) {
    t.code(words, length);
    t.m.sr = sr;
    t.m.pc = kCode;
    t.m.isp = kIsp;
    t.m.a[0] = 0x3000;
    t.m.a[6] = 0x5000;
    t.m.d[1] = 5;
    t.load();
    t.cpu.step();
    t.cpu.getRegisters(r);
    return r.pc >= handler(2) && r.pc < handler(256) ? (int)((r.pc - handler(0)) / 16) : 0;
}
uint32_t frameWord() { // FSAVE (A6)
    m68k::Registers r;
    const uint16_t save[] = {0xf316};
    runWords(save, 1, 0x2700, r);
    return t.bus.memory.get(0x5000, 4);
}

// What a pending exception holds up, and what comes before it
void testPending() {
    static const Step kReporting[] = {
        // All FP instructions but FSAVE and FRESTORE (UM 9-39), and none has done anything
        {"FMOVE.X FP0,FP1", {0xf200, 0x0080}, 2},          {"FSIN.X (A0),FP0", {0xf210, 0x480e}, 2},
        {"FADD.X (A0)+,FP0", {0xf218, 0x4822}, 2},         {"FMOVE.L FP0,D1", {0xf201, 0x6000}, 2},
        {"FMOVE.X FP0,(A0)+", {0xf218, 0x6800}, 2},        {"FMOVE.L FPCR,D1", {0xf201, 0xb000}, 2},
        {"FMOVE.L D1,FPSR", {0xf201, 0x8800}, 2},          {"FMOVEM.X FP0-FP7,(A0)", {0xf210, 0xf0ff}, 2},
        {"FMOVEM.X (A0)+,FP0-FP7", {0xf218, 0xd0ff}, 2},   {"FNOP", {0xf280, 0x0000}, 2},
        {"FBT.W, odd", {0xf28f, 0x0101}, 2},               {"FDBF D1", {0xf249, 0x0000, 0x0010}, 3},
        {"FST D1", {0xf241, 0x000f}, 2},                   {"FTRAPT", {0xf27c, 0x000f}, 2},
        {"FMOVEM.X (A0)+, empty list", {0xf218, 0xd000}, 2},
    };
    static const Step kFirst[] = {
        // Not FP instructions, so vector 11 comes first (UM 9-20)
        {"opmode $05", {0xf200, 0x0005}, 2}, {"FADD.X D0,FP0", {0xf200, 0x4822}, 2}, {"FScc A7 as #", {0xf27d, 0}, 2},
    };
    for (int reporting = 1; reporting >= 0; reporting--) {
        for (int i = 0; i < (reporting ? 15 : 3); i++) {
            const Step& s = reporting ? kReporting[i] : kFirst[i];
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX1;
            fp[1] = kX0;
            t.setFpu(fp, 0x0400, 0, 7);
            m68k::Registers r;
            const uint16_t divide[] = {0xf200, 0x0420}; // FDIV.X FP1,FP0
            check(s.name, "vector of the FDIV", runWords(divide, 2, 0x2000, r), 0);
            const uint16_t integer[] = {0x7203}; // MOVEQ #3,D1: no FP instruction
            check(s.name, "vector of MOVEQ", runWords(integer, 1, 0x2000, r), 0);
            check(s.name, "D1 after MOVEQ", r.d[1], 3);
            for (int again = 0; again < 2; again++) { // until FSAVE
                t.bus.count = 0;
                check(s.name, "vector", runWords(s.words, s.length, 0x0000, r), reporting ? 50 : 11);
                check(s.name, "accesses: the frame and its vector", t.bus.count, 12);
                check(s.name, "stacked PC", t.bus.memory.get(r.ssp + 2, 4), kCode);
                check(s.name, "format", t.bus.memory.get(r.ssp + 6, 2), reporting ? 200 : 44);
                check(s.name, "A0", r.a[0], 0x3000);
                check(s.name, "D1", r.d[1], 5);
                M68040FpuRegisters f;
                t.fpu.getRegisters(f);
                check(s.name, "FPSR", f.fpsr, 0x00000410);
                check(s.name, "FPIAR", f.fpiar, kCode);
            }
            check(s.name, "frame", frameWord(), 0x41300000);
            check(s.name, "frame after FSAVE", frameWord(), 0x41000000);
            const uint16_t fnop[] = {0xf280, 0x0000};
            check(s.name, "vector of FNOP after FSAVE", runWords(fnop, 2, 0x2000, r), 0);
            check(s.name, "PC after FNOP", r.pc, kCode + 4);
            t.settle();
        }
    }
}

// The NULL frame: which instructions end it (UM 9-39), also if they fail
void testNull() {
    static const struct {
        Step s;
        bool ends;
    } kCases[] = {
        {{"FNOP", {0xf280, 0}, 2}, false},
        {{"FBT.W", {0xf28f, 0x0010}, 2}, false},
        {{"FSF (A0)", {0xf250, 0}, 2}, false},
        {{"FDBF D1", {0xf249, 0, 0x0010}, 3}, false},
        {{"FTRAPT", {0xf27c, 0x000f}, 2}, false},
        {{"line F", {0xf200, 0x0005}, 2}, false},
        {{"FMOVE.X FP0,(A0)", {0xf210, 0x6800}, 2}, true},
        {{"FMOVE.L FPIAR,(A0)", {0xf210, 0xa400}, 2}, true},
        {{"FMOVEM.L FPCR/FPSR/FPIAR,(A0)", {0xf210, 0xbc00}, 2}, true},
        {{"FMOVEM.X FP0,(A0)", {0xf210, 0xf080}, 2}, true},
        {{"FMOVEM.X (A0),FP0/FP1", {0xf210, 0xd0c0}, 2}, true},
        {{"FMOVE.L (A0),FPIAR", {0xf210, 0x8400}, 2}, true},
        {{"FTST.X (A0)", {0xf210, 0x483a}, 2}, true},
    };
    for (const auto& c : kCases) {
        for (int fail = 0; fail < 4; fail++) {
            if (fail && !c.ends) continue;
            cases++;
            t.reset();
            check(c.s.name, "frame after a reset", frameWord(), 0);
            t.bus.fail = fail != 0;
            t.bus.failAt = 0x3000 + (fail == 2 ? 3u : 0u);
            // FMOVEM with a later access that fails
            if (fail == 3) t.bus.failAt = 0x3000 + (c.s.words[1] == 0xbc00 || c.s.words[1] == 0xd0c0 ? 11 : 1);
            m68k::Registers r;
            const int v = runWords(c.s.words, c.s.length, 0x2000, r);
            check(c.s.name, "bus error taken", t.bus.fail, 0);
            t.bus.fail = false;
            if (fail) check(c.s.name, "vector", v, 2);
            const bool idle = c.ends && !fail;
            const model040::State s = model040::resetState();
            if (fail) t.compareFpu(c.s.name, s);
            check(c.s.name, "first long word of FSAVE", frameWord() >> 16, idle ? 0x4100 : 0);
            t.settle();
        }
    }
    // FRESTORE of a NULL frame is a reset of the FPU (PRM 6-12), and so are Cpu::reset() and a change of the model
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
        check(name, "vector of FBOGT", runWords(bsun, 2, 0x2000, r), 48);
        if (how == 0) {
            const uint16_t restore[] = {0xf358};
            t.both(0x3000, 4, 0x00000000);
            check(name, "vector", runWords(restore, 1, 0x2000, r), 0);
            check(name, "A0", r.a[0], 0x3004);
        } else if (how == 1) {
            t.cpu.reset();
        } else {
            check(name, "M68000", t.cpu.setModel(m68k::Model::M68000), 1);
            check(name, "M68040", t.cpu.setModel(m68k::Model::M68040), 1);
        }
        t.compareFpu(name, model040::resetState());
        check(name, "FSAVE", frameWord(), 0);
        t.settle();
    }
}

// A bus error in the fetch of the last extension word: the state is as before the instruction
void testFetch() {
    static const Step kCases[] = {
        {"FMOVE.X FP0,(xxx).L", {0xf239, 0x6800, 0, 0x3000}, 4},   {"FMOVEM.X FP0-FP7,(xxx).L", {0xf239, 0xf0ff, 0, 0x3000}, 4},
        {"FMOVEM.L FPCR/FPSR,(xxx).L", {0xf239, 0xb800, 0, 0x3000}, 4}, {"FMOVE.L #1,FPCR", {0xf23c, 0x9000, 0, 0x10}, 4},
        {"FADD.S #1,FP0", {0xf23c, 0x4422, 0x3f80, 0}, 4},         {"FSIN.X (xxx).L,FP0", {0xf239, 0x480e, 0, 0x3000}, 4},
        {"FSSEQ (xxx).L", {0xf279, 0x0011, 0, 0x3000}, 4},         {"FTRAPSEQ.L", {0xf27b, 0x0011, 0, 0}, 4},
        {"FDBSF D1", {0xf249, 0x0010, 0x0010}, 3},                 {"FBSEQ.L", {0xf2d1, 0, 0x0010}, 3},
        {"FSAVE (xxx).L", {0xf339, 0, 0x3000}, 3},                 {"FRESTORE (xxx).L", {0xf379, 0, 0x3000}, 3},
    };
    for (const Step& s : kCases) {
        cases++;
        t.reset();
        Extended fp[8];
        for (Extended& x : fp) x = kX1;
        t.setFpu(fp, 0, 0x01000000, 7); // NAN, so that some conditions set BSUN
        m68k::Registers r;
        const uint16_t sine[] = {0xf200, 0x000e};
        check(s.name, "vector of FSIN", runWords(sine, 2, 0x2000, r), 11);
        model040::State want = t.m.fpu;
        const uint32_t none[3] = {0, 0, 0};
        model040::operate(want, 0x000e, kCode, none);
        t.bus.failFetch = true;
        t.bus.failAt = kCode + 2 * (uint32_t)s.length - 1;
        check(s.name, "vector", runWords(s.words, s.length, 0x2000, r), 2);
        check(s.name, "bus error taken", t.bus.failFetch, 0);
        t.bus.failFetch = false;
        t.compareFpu(s.name, want);
        check(s.name, "D1", r.d[1], 5);
        check(s.name, "FSAVE", frameWord(), 0x41300000);
        t.settle();
    }
}

// The order in which FSAVE writes: from the lowest address up, also for -(An) (choice)
void testSaveOrder() {
    const uint16_t kWords[] = {0xf310, 0xf320};
    for (uint16_t word : kWords) {
        cases++;
        const char* const name = word == 0xf310 ? "order of FSAVE (A0)" : "order of FSAVE -(A0)";
        t.reset();
        Extended fp[8];
        for (Extended& x : fp) x = kDen;
        t.setFpu(fp, 0, 0, 0);
        m68k::Registers r;
        const uint16_t add[] = {0xf200, 0x0022};
        runWords(add, 2, 0x2000, r);
        check(name, "vector", runWords(&word, 1, 0x2000, r), 0);
        const uint32_t from = word == 0xf310 ? 0x3000 : 0x3000 - 100;
        check(name, "A0", r.a[0], from);
        check(name, "bytes", t.bus.count, 100);
        check(name, "first address", t.bus.order[0], from);
        for (int i = 1; i < t.bus.writes; i++) check(name, "ascending", t.bus.order[i] > t.bus.order[i - 1], 1);
        t.settle();
    }
}

// RTE from a frame $3 while a post-instruction exception is pending again: a new one at once (UM 8-23)
void testReturn() {
    const char* const name = "RTE with a post-instruction exception";
    for (int format = 0; format < 4; format++) {
        for (int how = 0; how < 3; how++) { // 0: no FSAVE, 1: FSAVE and FRESTORE, 2: FSAVE alone
            if (format == 1) continue;
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kInf;
            t.setFpu(fp, 0, 0, 0);
            m68k::Registers r;
            const uint16_t store[] = {0xf210, 0x6000}; // FMOVE.L FP0,(A0)
            check(name, "vector of the FMOVE", runWords(store, 2, 0x2000, r), 52);
            if (how) check(name, "FSAVE", frameWord(), 0x41300000);
            const uint16_t restore[] = {0xf356}; // FRESTORE (A6)
            if (how == 1) check(name, "vector of FRESTORE", runWords(restore, 1, 0x2700, r), 0);
            // The frame, for a user program
            const uint32_t sp = kIsp - 0x40;
            t.both(sp, 2, 0x0015);
            t.both(sp + 2, 4, 0x2000);
            t.both(sp + 6, 2, (uint32_t)format << 12 | 52 * 4);
            t.both(sp + 8, 4, 0x12345678);
            const uint16_t rte[] = {0x4e73};
            t.code(rte, 1);
            t.m.sr = 0x2700;
            t.m.pc = kCode;
            t.m.isp = sp;
            t.load();
            t.cpu.step();
            t.cpu.getRegisters(r);
            const uint32_t after = sp + (format ? 12 : 8);
            if (format == 3 && how != 2) {
                const Memory& mem = t.bus.memory;
                check(name, "PC", r.pc, handler(52));
                check(name, "SR", r.sr, 0x2015);
                check(name, "SSP", r.ssp, sp);
                check(name, "stacked SR", mem.get(sp, 2), 0x0015);
                check(name, "stacked PC", mem.get(sp + 2, 4), 0x2000);
                check(name, "format", mem.get(sp + 6, 2), 0x30d0);
                check(name, "address field (choice)", mem.get(sp + 8, 4), 0x12345678);
            } else {
                check(name, "PC without a new exception", r.pc, 0x2000);
                check(name, "SR without a new exception", r.sr, 0x0015);
                check(name, "SSP without a new exception", r.ssp, after);
            }
            t.settle();
        }
    }
}

// Trace on change of flow (UM 8-10)
void testTrace() {
    static const struct {
        Step s;
        bool traced;
    } kCases[] = {
        {{"FMOVEM.X FP0,(A0)", {0xf210, 0xf080}, 2}, true},
        {{"FMOVEM.X (A0),FP0", {0xf210, 0xd080}, 2}, true},
        {{"FSAVE (A0)", {0xf310}, 1}, true},
        {{"FRESTORE (A0)", {0xf350}, 1}, true},
        {{"FDBF D1, taken", {0xf249, 0, 0x0010}, 3}, true},
        {{"FDBT D1, not taken", {0xf249, 0x000f, 0x0010}, 3}, true},
        {{"FBT.W", {0xf28f, 0x0010}, 2}, true},
        {{"FBT.L", {0xf2cf, 0, 0x0010}, 3}, true},
        {{"FBF.W", {0xf280, 0x0010}, 2}, false},
        {{"FNOP (choice)", {0xf280, 0}, 2}, false},
        {{"FMOVEM.L FPCR/FPSR,(A0) (choice)", {0xf210, 0xb800}, 2}, true},
        {{"FMOVE.L FPCR,(A0) (choice)", {0xf210, 0xb000}, 2}, false},
        {{"FMOVE.X FP0,FP1", {0xf200, 0x0080}, 2}, false},
        {{"FMOVE.X FP0,(A0)", {0xf210, 0x6800}, 2}, false},
        {{"FST (A0)", {0xf250, 0x000f}, 2}, false},
        {{"FTRAPF", {0xf27c, 0}, 2}, false},
    };
    static const uint16_t kModes[] = {0, kT0, kT1};
    for (const auto& c : kCases) {
        for (uint16_t mode : kModes) {
            cases++;
            t.reset();
            Extended fp[8];
            for (Extended& x : fp) x = kX1;
            t.setFpu(fp, 0, 0, 0);
            t.both(0x3000, 4, 0x41000000); // IDLE
            m68k::Registers r;
            const int v = runWords(c.s.words, c.s.length, (uint16_t)(kS | mode), r);
            const bool traced = mode == kT1 || (mode == kT0 && c.traced);
            check(c.s.name, mode == kT1 ? "vector with T1" : mode ? "vector with T0" : "vector", v, traced ? 9 : 0);
            if (traced) {
                check(c.s.name, "address field", t.bus.memory.get(r.ssp + 8, 4), kCode);
                check(c.s.name, "format", t.bus.memory.get(r.ssp + 6, 2), 0x2024);
            }
            t.settle();
        }
    }
}

// --- Random programs

class Generator {
public:
    explicit Generator(uint64_t seed) : state_(seed) {}
    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }
    uint32_t word() { return (uint32_t)(random() >> 32); }
    uint32_t below(uint32_t n) { return word() % n; }
    bool chance(uint32_t n) { return below(n) == 0; }

    Extended operand() {
        static const Extended kSpecial[] = {{0, 0}, {0x8000, 0}, {0x7fff, 0}, {0xffff, 0}, {0x7fff, 0x8000000000000001ULL},
                                            {0xffff, 0xc000000000000000ULL}, {0, 1}, {0x3fff, 1}, {0x7ffe, ~(uint64_t)0},
                                            {1, 0x8000000000000000ULL}};
        if (chance(3)) return kSpecial[below(10)];
        uint64_t m = random();
        if (below(2)) m &= ~(uint64_t)0 << (40 + below(23));
        const uint16_t sign = below(2) ? 0x8000 : 0;
        const uint32_t near = 0x3fff - 8 + below(48);
        const uint32_t exp = chance(4) ? below(0x7fff) : near;
        return Extended{(uint16_t)(sign | exp), m | (uint64_t)1 << 63};
    }

private:
    uint64_t state_;
};

struct Program {
    uint16_t w[16];
    int n;
    void add(uint32_t v) { w[n++] = (uint16_t)v; }
};

unsigned long vectorCount[64], kindCount[8], frameCount[3], failCount;

// The extension words of a mode; op gets the mode
void addMode(Generator& g, Program& p, int col, int size) {
    const uint32_t reg = g.below(8);
    p.w[0] = (uint16_t)(p.w[0] | (col < 7 ? (uint32_t)col << 3 | reg : 0x38 | (uint32_t)(col - 7)));
    switch (col) {
    case fpucore::kDisplacement:
    case fpucore::kShort:
    case fpucore::kPcDisplacement: p.add(g.word()); break;
    case fpucore::kLong:
        p.add(g.word());
        p.add(g.word());
        break;
    case fpucore::kIndexed:
    case fpucore::kPcIndexed: {
        uint32_t e = g.word() & 0xffff;
        if (e & 0x0100) { // the defined full formats (PRM Table 2-2), with something left to add
            e &= ~8u;
            if (!(e & 0x30)) e |= 0x20;
            if ((e & 7) == 4 || ((e & 0x40) && (e & 4))) e &= ~4u;
            if ((e & 0xf0) == 0xd0) e |= 0x30;
        }
        p.add(e);
        if (!(e & 0x0100)) break;
        const uint32_t sizes[] = {e >> 4 & 3, e & 7 ? e & 3 : 0};
        for (uint32_t s : sizes) {
            for (uint32_t i = 1; i < s; i++) p.add(g.word());
        }
        break;
    }
    case fpucore::kNumber:
        for (int i = 0; i < size; i += 2) p.add(g.word());
        break;
    default: break;
    }
}

int pick(Generator& g, unsigned modes) { // one of the modes, or now and then any
    for (;;) {
        const int col = (int)g.below(12);
        if ((modes >> col & 1) || g.chance(40)) return col;
    }
}

const int kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};

// The words of one instruction, and the bytes that its operand should have in memory
void makeInstruction(Generator& g, Program& p, bool pending, uint32_t w[25], int& longs) {
    using namespace fpucore;
    p.n = 0;
    longs = 0;
    const uint32_t kind = pending && g.below(2) ? 26 : g.below(32);
    if (kind < 14) { // operations
        p.add(0xf200);
        uint32_t code = g.below(128);
        while (model040::opmode((int)code).where != model040::kInHardware && !g.chance(12)) code = g.below(128);
        const uint32_t format = g.below(8), n = g.below(8);
        if (kind < 5) {
            p.w[0] = (uint16_t)(p.w[0] | (g.chance(4) ? g.below(64) : 0)); // choice: the mode is ignored
            p.add(format << 10 | n << 7 | code);
            kindCount[0]++;
            return;
        }
        p.add(0x4000 | format << 10 | n << 7 | code);
        const int size = kSizes[format];
        const int col = format == 7 ? 0 : pick(g, kMemoryModes | (size <= 4 ? 1u : 0u));
        addMode(g, p, col, size);
        const Extended x = g.operand();
        if (format == 2) {
            w[0] = (uint32_t)x.signExp << 16;
            w[1] = (uint32_t)(x.mant >> 32);
            w[2] = (uint32_t)x.mant;
            longs = 3;
            for (int i = 0; i < 6 && col == kNumber; i++) p.w[2 + i] = (uint16_t)(w[i / 2] >> (i & 1 ? 0 : 16));
        }
        kindCount[1]++;
    } else if (kind < 18) { // FMOVE to memory
        p.add(0xf200);
        const uint32_t format = g.below(8);
        p.add(0x6000 | format << 10 | g.below(8) << 7 | (format == 3 || format == 7 ? g.below(128) : 0));
        addMode(g, p, pick(g, kMemoryAlterable | (kSizes[format] <= 4 ? 1u : 0u)), kSizes[format]);
        kindCount[2]++;
    } else if (kind < 21) { // control registers
        p.add(0xf200);
        const uint32_t out = g.below(2), list = g.below(8);
        const uint32_t count = list ? (list & 1) + (list >> 1 & 1) + (list >> 2) : 1;
        p.add(0x8000 | out << 13 | list << 10);
        const unsigned registers = count > 1 ? 0 : list < 2 ? 3 : 1;
        const int col = pick(g, (out ? kMemoryAlterable : kMemoryModes) | registers);
        addMode(g, p, col, 4 * (int)count);
        // FPCR with few exceptions enabled
        if (list & 4 && !out) {
            w[0] = (g.chance(3) ? g.word() & 0xff00 : 0) | (g.word() & 0xb0);
            longs = 1;
            if (col == kNumber) p.w[2] = 0, p.w[3] = (uint16_t)w[0];
        }
        kindCount[3]++;
    } else if (kind < 24) { // FMOVEM
        p.add(0xf200);
        const bool out = g.below(2) != 0;
        const int col = pick(g, out ? kControlAlterable | 1u << kPredecrement : kControlModes | 1u << kPostincrement);
        const uint32_t dynamic = g.below(2), list = dynamic ? g.below(8) << 4 : g.below(256);
        p.add(0xc000 | (out ? 0x2000 : 0) | (col == kPredecrement ? 0 : 0x1000) | dynamic << 11 | list);
        addMode(g, p, col, 12);
        kindCount[4]++;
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
                p.add((g.word() & 0xfffe) | (odd ? 1 : 0));
            } else if (form == 1) {
                const uint32_t size = 2 + g.below(3);
                p.w[0] = (uint16_t)(p.w[0] | 0x38 | size);
                p.add(g.word());
                p.add(g.word());
            } else {
                int col = pick(g, kMemoryAlterable | 1);
                if (col == kAn || (col > kLong && col < kNoMode)) col = kIndirect; // other instructions
                addMode(g, p, col, 1);
            }
        }
        kindCount[5]++;
    } else if (kind < 31) { // FSAVE, FRESTORE
        const bool save = pending || g.below(2);
        p.add(save ? 0xf300 : 0xf340);
        addMode(g, p, pick(g, save ? kControlAlterable | 1u << kPredecrement : kControlModes | 1u << kPostincrement), 4);
        if (!save) {
            for (int i = 0; i < 25; i++) w[i] = g.word();
            const uint32_t form = g.below(16);
            const uint32_t format = form < 1 ? g.word() >> 16 : form < 3 ? g.below(256) : form < 6 ? 0x4100
                                  : form < 11 ? 0x4130 : 0x4160;
            w[0] = format << 16 | (w[0] & 0xffff);
            uint32_t* const f = format == 0x4160 ? w + 12 : w;
            if (g.below(4)) { // supported types in most cases
                f[3] &= 0x7fffffff;
                f[5] &= 0x7fffffff;
            }
            longs = 25;
        }
        kindCount[6]++;
    } else {
        if (g.below(2)) p.add(0x4e73);
        else p.add(0xf200 | g.below(512)); // anything
        if (p.w[0] != 0x4e73) p.add(g.word());
        for (int i = 0; i < 6; i++) p.add(g.word() & 0x00fe);
        kindCount[7]++;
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
    printf(", SR %04x, pending %d, FPCR %x FPSR %x\n", before.sr, before.fpu.pending, (unsigned)before.fpu.fpcr,
           (unsigned)before.fpu.fpsr);
}

void testRandom() {
    Generator g(161);
    memcpy(modelMemory.m, t.bus.memory.m, sizeof modelMemory.m); // the cases above ran on the Cpu alone
    t.reset();
    long left = 0;
    const long kSteps = 600000;
    for (long i = 0; i < kSteps && failures < 40; i++) {
        t.settle();
        const int stage = failures;
        if (g.chance(2000)) t.reset(); // back to the NULL state
        // FP registers, on both sides through the interface for debuggers
        if (g.chance(3)) {
            Extended fp[8];
            for (int n = 0; n < 8; n++) fp[n] = g.chance(3) ? g.operand() : t.m.fpu.fp[n];
            const uint32_t fpcr = g.chance(3) ? (g.chance(2) ? g.word() & 0xff00 : 0) | (g.word() & 0xb0) : t.m.fpu.fpcr;
            const uint32_t fpsr = g.chance(3) ? g.word() & 0x0ffffff8 : t.m.fpu.fpsr;
            t.setFpu(fp, fpcr, fpsr, t.m.fpu.fpiar);
        }
        Program p;
        uint32_t w[25];
        int longs;
        makeInstruction(g, p, t.m.fpu.pending != 0, w, longs);
        const bool rte = p.w[0] == 0x4e73;
        Machine& m = t.m;
        for (uint32_t& v : m.d) v = g.word();
        for (uint32_t& v : m.a) v = g.word();
        m.usp = g.word();
        m.isp = g.word();
        m.msp = g.word();
        m.sr = (uint16_t)(g.word() & 0x171f);
        if (rte || g.below(4)) m.sr = (uint16_t)(m.sr | kS);
        if (g.chance(4)) m.sr = (uint16_t)(m.sr | (g.word() & (kT1 | kT0)));
        m.pc = kCode;
        t.code(p.w, p.n);
        if (rte) {
            static const uint32_t kFormats[] = {0, 2, 3, 3};
            const uint32_t sp = m.sp();
            t.both(sp, 2, g.word() & 0xf71f);
            t.both(sp + 2, 4, g.word() & ~1u);
            t.both(sp + 6, 2, kFormats[g.below(4)] << 12 | (g.word() & 0x3fc));
        }
        if (longs) { // put the operand where the instruction finds it
            Machine probe = m;
            probe.pc += p.w[0] >= 0xf300 ? 2 : 4;
            const int col = fpucore::column(p.w[0]);
            const int size = longs == 25 ? 0 : longs == 3 ? 12 : 4;
            if (col >= fpucore::kIndirect && col < fpucore::kNumber) {
                const int bytes = p.w[0] < 0xf300 && longs == 1 ? 0 : size;
                probe.touches = 0;
                // -(An) with a list of control registers: by the length of the list
                const uint32_t list = p.w[1] >> 10 & 7;
                const int all = longs == 1 ? 4 * (int)((list & 1) + (list >> 1 & 1) + (list >> 2)) : bytes;
                const uint32_t at = probe.ea(p.w[0], all).addr;
                for (int k = 0; k < longs; k++) t.both(at + 4 * (uint32_t)k, 4, w[k]);
            }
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
        // A bus error at one of the bytes that the instruction itself reads or writes
        // (not with a frame that could reach the vectors, whose length is not known here)
        const uint32_t stack = (before.sr & kM ? before.msp : before.isp) & fpucore::kMask;
        const bool fits = !(before.sr & (kT1 | kT0)) && stack > 0x800;
        if (m.body > 0 && !m.looseAccesses && fits && g.chance(3)) {
            const uint32_t at = m.touched[g.below((uint32_t)m.body)].addr;
            t.bus.fail = true;
            t.bus.failAt = at;
            failCount++;
            t.cpu.step();
            check("bus error", "taken", t.bus.fail, 0);
            t.bus.fail = false;
            m68k::Registers r;
            t.cpu.getRegisters(r);
            check("bus error", "PC", r.pc, handler(2));
            for (int n = 0; n < 8; n++) check("bus error", "Dn", r.d[n], before.d[n]);
            for (int n = 0; n < 7; n++) check("bus error", "An", r.a[n], before.a[n]);
            if (!(before.sr & kS)) check("bus error", "USP", r.usp, before.usp);
            t.compareFpu("bus error", before.fpu);
            // The handler saves the state, or the instruction runs again
            t.bus.memory.undo();
            if (g.below(2)) {
                modelMemory.undo();
                m = before;
                t.compareFrames("FSAVE after a bus error");
                if (failures != stage) print(p, before);
                continue;
            }
            const Machine after = m;
            m = before;
            t.load();
            m = after;
        }
        t.cpu.step();
        if (!t.compare("random")) print(p, before);
        vectorCount[m.vector & 63]++;
        if (m.savedLength) frameCount[m.savedLength == 1 ? 0 : m.savedLength == 13 ? 1 : 2]++;
    }
    check("random", "cases left out", (unsigned long)left < (unsigned long)kSteps / 50, 1);
    static const int kVectors[] = {0, 3, 7, 8, 9, 11, 14, 48, 49, 50, 51, 52, 53, 54, 55};
    for (int v : kVectors) check("random", "exceptions of a vector: at least 100", vectorCount[v] >= 100, 1);
    for (unsigned long n : frameCount) check("random", "state frames of a kind: at least 500", n >= 500, 1);
    printf("  random: %ld left out, %lu bus errors, frames %lu %lu %lu; vectors", left, failCount, frameCount[0],
           frameCount[1], frameCount[2]);
    for (int v : kVectors) printf(" %d:%lu", v, vectorCount[v]);
    printf("\n");
}

} // namespace

int main() {
    testLiteral();
    testPending();
    testNull();
    testFetch();
    testSaveOrder();
    testReturn();
    testTrace();
    if (!failures) testRandom();
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
