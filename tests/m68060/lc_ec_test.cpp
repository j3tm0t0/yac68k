// The MC68LC060 and MC68EC060 (M14.13): the FP instructions without an FPU, the identification in the PCR, the API,
// and that nothing needs an M68060Fpu. This program does not link yac68k::fpu_060. That the two do as a 68060 with
// PCR.DFP set, word for word, is in lc_ec_compare_test.cpp.
//
// Sources:
// - UM60: M68060 User's Manual, 1-3 and appendix A and B (the two chips), 8-9 (the floating-point disabled exception,
//   frame $4), 3-5 (PCR), 6-35 and 6-36 (FSAVE, FRESTORE)
// - PRM: M68000 Family Programmer's Reference Manual, section 5 (FP instructions)
//
// "Choice" marks what the manual leaves open (README, "CPU model").
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68060.h"
#include "yac68k/m68k.h"

namespace {

using m68k::Control060Registers;
using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Mmu060Registers;
using m68k::Model;
using m68k::Registers;

int failures = 0;
unsigned long cases = 0;

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    cases++;
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}

const Model kModels[] = {Model::M68LC060, Model::M68EC060};
const char* nameOf(Model m) { return m == Model::M68LC060 ? "68LC060" : "68EC060"; }

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, DATA = 0x3000, MASK = 0x3ffff;
const uint16_t NOP = 0x4e71;
uint32_t handler(int v) { return 0x20000 + 0x10 * (uint32_t)v; }

// 256 KB that repeat. Logs the reads and writes in data space, and fails one address on request
class Bus : public m68k::Bus {
public:
    struct Access {
        uint32_t addr;
        int size, fc;
        bool write;
    };
    uint8_t m[MASK + 1];
    Access log[512];
    int count = 0;
    bool fail = false; // a bus error at the next access to failAt in data space
    uint32_t failAt = 0;
    m68k::Cpu* cpu = nullptr;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) m[(a + (uint32_t)i) & MASK] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void access(uint32_t a, int size, int fc, bool write) {
        if ((fc & 3) == 2) return;
        if (fail && failAt - a < (uint32_t)size) {
            fail = false;
            cpu->busError(a, write, fc);
        }
        if (count < 512) log[count++] = Access{a, size, fc, write};
    }
    uint32_t in(uint32_t a, int size, int fc) {
        access(a, size, fc, false);
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        access(a, size, fc, true);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    Registers r;

    explicit Tester(Model model) : cpu(&bus) {
        bus.cpu = &cpu;
        for (uint32_t a = 0; a <= MASK; a += 2) bus.put(a, 2, NOP);
        for (int v = 0; v < 256; v++) bus.put(4 * (uint32_t)v, 4, v == 0 ? SSP : v == 1 ? CODE : handler(v));
        check(nameOf(model), "set68060() without an FPU", cpu.set68060(&unit, nullptr), 1);
        check(nameOf(model), "setModel()", cpu.setModel(model), 1);
        cpu.reset();
    }
    // The words at CODE, and the registers before them: Dn = $1111000n, An = DATA + $100 * n
    void start(const uint16_t* words, int n, uint16_t sr = 0x2700) {
        if (cpu.halted() || cpu.stopped()) cpu.reset();
        for (int i = 0; i < 16; i++) bus.put(CODE + 2 * (uint32_t)i, 2, i < n ? words[i] : NOP);
        memset(&r, 0, sizeof r);
        for (int i = 0; i < 8; i++) r.d[i] = 0x11110000u + (uint32_t)i;
        for (int i = 0; i < 7; i++) r.a[i] = DATA + 0x100 * (uint32_t)i;
        r.usp = USP;
        r.ssp = SSP;
        r.sr = sr;
        r.pc = CODE;
        load();
    }
    void load() {
        r.prefetch[0] = (uint16_t)bus.get(r.pc, 2);
        r.prefetch[1] = (uint16_t)bus.get(r.pc + 2, 2);
        cpu.setRegisters(r);
        bus.count = 0;
    }
    uint32_t stacked(uint32_t offset, int size) {
        Registers now;
        cpu.getRegisters(now);
        return bus.get(now.ssp + offset, size);
    }
    // After a step: vector v with a frame of size bytes, the PC in it, and Dn and An as before
    void frame(const char* name, int format, int v, int size, uint32_t pc) {
        Registers now;
        cpu.getRegisters(now);
        check(name, "halted", cpu.halted(), 0);
        check(name, "PC", now.pc, handler(v));
        check(name, "SR", now.sr, (r.sr | 0x2000u) & 0x3fffu);
        check(name, "SSP", now.ssp, SSP - (uint32_t)size);
        check(name, "stacked SR", stacked(0, 2), r.sr);
        check(name, "stacked PC", stacked(2, 4), pc);
        check(name, "format word", stacked(6, 2), (unsigned)(format << 12 | 4 * v));
        check(name, "USP", now.usp, r.usp);
        for (int i = 0; i < 8; i++) check(name, "Dn", now.d[i], r.d[i]);
        for (int i = 0; i < 7; i++) check(name, "An", now.a[i], r.a[i]);
    }
    // The floating-point disabled exception (UM60 8-9): frame $4 with the address of the operand and of the instruction
    void frame4(const char* name, uint32_t next, uint32_t address) {
        frame(name, 4, 11, 16, next);
        check(name, "effective address", stacked(8, 4), address);
        check(name, "PC of the faulted instruction", stacked(12, 4), CODE);
    }
};

// ---- Cpu: setModel(), the registers and the saved state

void testApi(Model model) {
    const char* const name = nameOf(model);
    static Bus bus;
    m68k::Cpu cpu(&bus);
    static m68k::M68060Unit unit, unit2;
    check(name, "modelAvailable()", m68k::Cpu::modelAvailable(model), 1);
    check(name, "its value, which saved states have", (unsigned)model, model == Model::M68LC060 ? 10 : 11);
    check(name, "setModel() without the unit", cpu.setModel(model), 0);
    check(name, "the model after that", (unsigned)cpu.model(), 0);
    check(name, "set68060()", cpu.set68060(&unit, nullptr), 1);
    check(name, "setModel(68060) without an FPU", cpu.setModel(Model::M68060), 0);
    check(name, "setModel()", cpu.setModel(model), 1);
    cpu.reset();
    check(name, "model()", (unsigned)cpu.model(), (unsigned)model);
    check(name, "set68060() now", cpu.set68060(&unit2, nullptr), 0);
    check(name, "set68060(nullptr) now", cpu.set68060(nullptr, nullptr), 0);

    ControlRegisters c;
    c.vbr = 0x1234, c.sfc = 1, c.dfc = 5, c.cacr = 0xffffffff, c.isp = 0x6000;
    check(name, "setControlRegisters()", cpu.setControlRegisters(c), 1);
    cpu.getControlRegisters(c);
    check(name, "CACR", c.cacr, 0xf880e000);
    c.caar = 4;
    check(name, "a CAAR accepted", cpu.setControlRegisters(c), 0);
    c.caar = 0, c.msp = 0x5000;
    check(name, "an MSP accepted", cpu.setControlRegisters(c), 0);
    c.msp = 0;
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1); // CDIS, as on the 68060
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);

    // The PCR: the identification of the MC68LC060 and MC68EC060 (UM60 A-1, B-1), the revision of the unit, and DFP,
    // which can be written and has no effect (choice)
    Control060Registers k;
    cpu.getControl060Registers(k);
    check(name, "PCR", k.pcr, 0x04310000);
    unit.setRevision(5);
    cpu.getControl060Registers(k);
    check(name, "PCR with revision 5", k.pcr, 0x04310500);
    k.pcr = 0x04300502;
    check(name, "setControl060Registers() with the 68060's identification", cpu.setControl060Registers(k), 0);
    k.pcr = 0x04310583, k.buscr = 0xa0000000;
    check(name, "setControl060Registers()", cpu.setControl060Registers(k), 1);
    cpu.getControl060Registers(k);
    check(name, "PCR then", k.pcr, 0x04310583);
    check(name, "BUSCR then", k.buscr, 0xa0000000);
    unit.setRevision(0);

    Mmu060Registers m, now;
    m.tc = 0xc000, m.urp = 0x1200, m.srp = 0x3400;
    m.itt0 = 0x01000000, m.itt1 = 0x02000000, m.dtt0 = 0x03000000, m.dtt1 = 0x04000000;
    check(name, "setMmu060Registers()", cpu.setMmu060Registers(m), 1);
    cpu.getMmu060Registers(now);
    check(name, "TC", now.tc, m.tc);
    check(name, "URP", now.urp, m.urp);
    check(name, "SRP", now.srp, m.srp);
    check(name, "ITT0", now.itt0, m.itt0);
    check(name, "DTT1", now.dtt1, m.dtt1);
    m.itt0 = 1;
    check(name, "a bit that ITT0 does not have", cpu.setMmu060Registers(m), 0);

    // The state: the model with it, and the same rules as for a 68060. After a reset, with an interrupt held back until
    // the first instruction has run
    static CpuState s;
    cpu.saveState(s);
    check(name, "interruptHeld in the state", s.interruptHeld, 1);
    check(name, "model in the state", (unsigned)s.model, (unsigned)model);
    {
        m68k::Cpu other(&bus);
        check(name, "loadState() without the unit", other.loadState(s), 0);
        check(name, "set68060() of another Cpu", other.set68060(&unit2, nullptr), 1);
        check(name, "loadState()", other.loadState(s), 1);
        check(name, "model after loadState()", (unsigned)other.model(), (unsigned)model);
        other.getControlRegisters(c);
        check(name, "VBR after loadState()", c.vbr, 0x1234);
        check(name, "CACR after loadState()", c.cacr, 0xf880e000);
        s.otherSsp = 4;
        check(name, "loadState() with a second supervisor stack", other.loadState(s), 0);
        s.otherSsp = 0;
        s.t0flag = true;
        check(name, "loadState() with T0", other.loadState(s), 0);
        s.t0flag = false;
        s.cacheDisabled = true;
        check(name, "loadState() with CDIS", other.loadState(s), 1);
        s.cacheDisabled = false;
        check(name, "loadState() again", other.loadState(s), 1);
        // A 68060's state needs the FPU: refused, and nothing changes
        static CpuState before, after;
        Mmu060Registers r;
        r.tc = 0x4000, r.dtt0 = 0x55000000;
        check(name, "setMmu060Registers()", other.setMmu060Registers(r), 1);
        other.saveState(before);
        s.model = Model::M68060;
        s.vbr = 0x7000;
        check(name, "loadState() of a 68060 without an FPU", other.loadState(s), 0);
        other.saveState(after);
        check(name, "the state after that", memcmp(&before, &after, sizeof before), 0);
        other.getMmu060Registers(r);
        check(name, "TC after that", r.tc, 0x4000);
        check(name, "DTT0 after that", r.dtt0, 0x55000000);
    }
    // To the other of the two, and to the 68000: the MMU registers are 0, the common ones stay
    const Model to = model == Model::M68LC060 ? Model::M68EC060 : Model::M68LC060;
    check(name, "setModel() to the other one", cpu.setModel(to), 1);
    cpu.getMmu060Registers(now);
    check(name, "TC and ITT0 then", now.tc | now.itt0, 0);
    cpu.getControlRegisters(c);
    check(name, "CACR then", c.cacr, 0xf880e000);
    cpu.getControl060Registers(k);
    check(name, "PCR then", k.pcr, 0x04310000);
    check(name, "setModel(68000)", cpu.setModel(Model::M68000), 1);
    check(name, "set68060(nullptr) on a 68000", cpu.set68060(nullptr, nullptr), 1);
    check(name, "setModel() without the unit again", cpu.setModel(model), 0);
}

// ---- FP instructions (UM60 1-3, 8-9)

struct Fp {
    const char* name;
    uint16_t words[8];
    int length;       // in words; 0: no FP instruction, line F with frame $0
    uint32_t address; // the effective address in the frame
};

// A0 = $3000, A1 = $3100 ... A6 = $3600; Dn = $1111000n, but D3 = $11110083
const Fp kFp[] = {
    {"FADD.X FP1,FP2", {0xf200, 0x0522}, 2, 0},
    {"FSIN.X FP0 (68881)", {0xf200, 0x000e}, 2, 0},
    {"FMOVECR", {0xf200, 0x5c32}, 2, 0},
    {"FSADD.X FP0,FP0 (68040)", {0xf200, 0x0062}, 2, 0},
    {"FMOVE.L D3,FP0", {0xf203, 0x4000}, 2, 0},
    {"FMOVE.L (A1),FP0", {0xf211, 0x4000}, 2, 0x3100},
    {"FMOVE.B (A1)+,FP0", {0xf219, 0x5800}, 2, 0x3100},
    {"FMOVE.B -(A1),FP0", {0xf221, 0x5800}, 2, 0x30ff},
    {"FMOVE.B -(A7),FP0", {0xf227, 0x5800}, 2, SSP - 2},
    {"FMOVE.W -(A1),FP0", {0xf221, 0x5000}, 2, 0x30fe},
    {"FMOVE.D -(A1),FP0", {0xf221, 0x5400}, 2, 0x30f8},
    {"FMOVE.X -(A1),FP0", {0xf221, 0x4800}, 2, 0x30fc}, // An - 4 for extended precision (UM60 8-9)
    {"FMOVE.P -(A1),FP0", {0xf221, 0x4c00}, 2, 0x30f4},
    {"FMOVE.P (16,A2),FP0", {0xf22a, 0x4c00, 0x0010}, 3, 0x3210},
    {"FMOVE.D (8,A1,D2.W),FP0", {0xf231, 0x5400, 0x2008}, 3, 0x310a},
    {"FMOVE.S ([$3400.W]),FP0", {0xf230, 0x4400, 0x01e1, 0x3400}, 4, 0x4e714e71}, // the pointer: two NOPs
    {"FMOVE.S $3456.W,FP0", {0xf238, 0x4400, 0x3456}, 3, 0x3456},
    {"FMOVE.S $123456,FP0", {0xf239, 0x4400, 0x0012, 0x3456}, 4, 0x123456},
    {"FMOVE.S (4,PC),FP0", {0xf23a, 0x4400, 0x0004}, 3, CODE + 8},
    {"FMOVE.B #1,FP0", {0xf23c, 0x5800, 0x0001}, 3, 0}, // not in memory (UM60 8-9: "valid only if ...")
    {"FMOVE.L #1,FP0", {0xf23c, 0x4000, 0x0000, 0x0001}, 4, 0},
    {"FMOVE.D #1,FP0", {0xf23c, 0x5400, 1, 2, 3, 4}, 6, 0},
    {"FMOVE.X #1,FP0", {0xf23c, 0x4800, 1, 2, 3, 4, 5, 6}, 8, 0},
    {"FMOVE.L FP0,D1", {0xf201, 0x6000}, 2, 0},
    {"FMOVE.X FP0,(A3)+", {0xf21b, 0x6800}, 2, 0x3300},
    {"FMOVE.X FP0,-(A3)", {0xf223, 0x6800}, 2, 0x32fc},
    {"FMOVE.P FP0,-(A3){D1}", {0xf223, 0x7c10}, 2, 0x32f4},
    {"FMOVE.L FPCR,D0", {0xf200, 0xb000}, 2, 0},
    {"FMOVE.L A0,FPIAR", {0xf208, 0x8400}, 2, 0},
    {"FMOVEM.L FPCR/FPSR/FPIAR,-(A3)", {0xf223, 0xbc00}, 2, 0x32f4},
    {"FMOVEM.L FPCR/FPIAR,-(A3)", {0xf223, 0xb400}, 2, 0x32f8},
    {"FMOVEM.L #1,#2,FPCR/FPSR", {0xf23c, 0x9800, 0, 1, 0, 2}, 6, 0},
    // FMOVEM.X to -(An): extended precision, An - 4 whatever the list (choice)
    {"FMOVEM.X FP0-FP7,-(A3)", {0xf223, 0xe0ff}, 2, 0x32fc},
    {"FMOVEM.X FP3,-(A3)", {0xf223, 0xe008}, 2, 0x32fc},
    {"FMOVEM.X D3,-(A3)", {0xf223, 0xe830}, 2, 0x32fc},
    {"FMOVEM.X without a register,-(A3)", {0xf223, 0xe000}, 2, 0x32fc},
    {"FMOVEM.X (A3)+,FP0-FP7", {0xf21b, 0xd0ff}, 2, 0x3300},
    {"FMOVEM.X (8,A3),FP0", {0xf22b, 0xd080, 0x0008}, 3, 0x3308},
    {"FBEQ.W", {0xf281, 0x0101}, 2, 0},
    {"FBEQ.L", {0xf2c1, 0x0000, 0x0101}, 3, 0},
    {"FNOP", {0xf280, 0x0000}, 2, 0},
    {"FDBEQ D1", {0xf249, 0x0001, 0x0101}, 3, 0},
    {"FSEQ D1", {0xf241, 0x0001}, 2, 0},
    {"FSEQ (A1)", {0xf251, 0x0001}, 2, 0x3100},
    {"FSEQ -(A7)", {0xf267, 0x0001}, 2, SSP - 2},
    {"FSEQ -(A1)", {0xf261, 0x0001}, 2, 0x30ff},
    {"FSEQ $3456.W", {0xf278, 0x0001, 0x3456}, 3, 0x3456},
    {"FSEQ $123456", {0xf279, 0x0001, 0x0012, 0x3456}, 4, 0x123456},
    {"FTRAPEQ.W", {0xf27a, 0x0001, 0x1234}, 3, 0},
    {"FTRAPEQ.L", {0xf27b, 0x0001, 0x1234, 0x5678}, 4, 0},
    {"FTRAPEQ", {0xf27c, 0x0001}, 2, 0},
    // FSAVE and FRESTORE: vector 11 in both modes, before the privilege violation (choice: UM60 8-9, Table 8-3), with
    // the address of a frame of three long words
    {"FSAVE (A1)", {0xf311}, 1, 0x3100},
    {"FSAVE -(A1)", {0xf321}, 1, 0x30f4},
    {"FSAVE (16,A1)", {0xf329, 0x0010}, 2, 0x3110},
    {"FRESTORE (A1)+", {0xf359}, 1, 0x3100},
    {"FRESTORE (4,PC)", {0xf37a, 0x0004}, 2, CODE + 6},
    // Not FP instructions: a command word, an addressing mode or an operation word that does not exist
    {"opclass 1", {0xf200, 0x2000}, 0, 0},
    {"operation $05", {0xf200, 0x0005}, 0, 0},
    {"operation $42", {0xf200, 0x0042}, 0, 0},
    {"operation $05 from memory", {0xf211, 0x4005}, 0, 0},
    {"FMOVE.X D0,FP0", {0xf200, 0x4800}, 0, 0},
    {"FMOVE.L A0,FP0", {0xf208, 0x4000}, 0, 0},
    {"FMOVE.L FP0,(4,PC)", {0xf23a, 0x6000, 4}, 0, 0},
    {"FMOVE.L FP0,#", {0xf23c, 0x6000, 4}, 0, 0},
    {"FMOVE.X FP0,D0", {0xf200, 0x6800}, 0, 0},
    {"FMOVE.L A0,FPCR", {0xf208, 0x9000}, 0, 0},
    {"FMOVE.L FPCR,A0", {0xf208, 0xb000}, 0, 0},
    {"FMOVEM.L FPCR/FPSR,D0", {0xf200, 0xb800}, 0, 0},
    {"FMOVEM.L D0,FPCR/FPSR", {0xf200, 0x9800}, 0, 0},
    {"FMOVEM.X FP0,(A3)+", {0xf21b, 0xf080}, 0, 0},
    {"FMOVEM.X -(A3),FP0", {0xf223, 0xd080}, 0, 0},
    {"FMOVEM.X #,FP0", {0xf23c, 0xd080}, 0, 0},
    {"FScc (4,PC)", {0xf27d, 0x0001}, 0, 0},
    {"type 6", {0xf380}, 0, 0},
    {"FSAVE D0", {0xf300}, 0, 0},
    {"FSAVE (A1)+", {0xf319}, 0, 0},
    {"FRESTORE -(A1)", {0xf361}, 0, 0},
    {"PTEST", {0xf548}, 0, 0},
    {"PMOVE of the 68030", {0xf010, 0x4000}, 0, 0},
};

void testFp(Tester& t, Model model) {
    const uint16_t kSr[] = {0x2700, 0x0015, 0xa004, 0x8000}; // traced: no trace exception follows (as after a trap)
    for (const Fp& f : kFp)
        for (uint16_t sr : kSr) {
            char name[96];
            snprintf(name, sizeof name, "%s, %s, SR %04x", nameOf(model), f.name, sr);
            t.start(f.words, 8, sr);
            t.r.d[3] = 0x11110083;
            t.load();
            t.cpu.step();
            const bool user = !(sr & 0x2000);
            if (!f.length) {
                t.frame(name, 0, 11, 8, CODE);
            } else {
                uint32_t address = f.address;
                if (user && address == SSP - 2) address = USP - 2; // -(A7)
                t.frame4(name, CODE + 2 * (uint32_t)f.length, address);
                // Nothing but the frame, the vector and the pointer at $3400 is read or written
                for (int i = 0; i < t.bus.count; i++) {
                    const Bus::Access& a = t.bus.log[i];
                    const bool good = a.write ? a.addr >= SSP - 16 && a.addr < SSP : a.addr == 44 || a.addr == 0x3400;
                    check(name, "address of an access", good ? 0 : a.addr, 0);
                }
            }
            // The handler runs, without a trace first
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            check(name, "PC after the first instruction of the handler", now.pc & 15, 2);
        }
    // DFP cleared: still the same exception (choice)
    Control060Registers k;
    t.cpu.getControl060Registers(k);
    k.pcr &= ~2u;
    check(nameOf(model), "PCR without DFP", t.cpu.setControl060Registers(k), 1);
    const uint16_t fnop[] = {0xf280, 0x0000};
    t.start(fnop, 2);
    t.cpu.step();
    t.frame4(nameOf(model), CODE + 4, 0);
    k.pcr |= 2;
    check(nameOf(model), "PCR with DFP", t.cpu.setControl060Registers(k), 1);
    t.start(fnop, 2);
    t.cpu.step();
    t.frame4(nameOf(model), CODE + 4, 0);
    k.pcr &= ~2u;
    check(nameOf(model), "PCR without DFP again", t.cpu.setControl060Registers(k), 1);
}

// ---- RTE of frame $4, a bus error on the pointer of the operand, and reset

void testRte(Tester& t, Model model) {
    const char* const name = nameOf(model);
    const uint16_t rte[] = {0x4e73};
    t.start(rte, 1);
    t.bus.put(SSP, 2, 0x0015);
    t.bus.put(SSP + 2, 4, 0x2000);
    t.bus.put(SSP + 6, 2, 0x402c);
    t.bus.put(SSP + 8, 4, 0x3456);
    t.bus.put(SSP + 12, 4, CODE);
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "RTE of frame $4: PC", now.pc, 0x2000);
    check(name, "RTE of frame $4: SR", now.sr, 0x0015);
    check(name, "RTE of frame $4: SSP", now.ssp, SSP + 16);
}

void testFault(Tester& t, Model model) {
    char name[96];
    snprintf(name, sizeof name, "%s, bus error on the pointer", nameOf(model));
    const uint16_t indirect[] = {0xf230, 0x4400, 0x01e1, 0x3400}; // FMOVE.S ([$3400.W]),FP0
    t.start(indirect, 4, 0x0011);
    t.bus.fail = true;
    t.bus.failAt = 0x3400;
    t.cpu.step();
    // The access error (UM60 8-21): frame $4 with the address of the instruction, which starts again after RTE
    t.frame(name, 4, 2, 16, CODE);
    check(name, "fault address", t.stacked(8, 4), 0x3400);
    t.bus.put(handler(2), 2, 0x4e73); // RTE
    Registers now;
    t.cpu.getRegisters(now);
    now.prefetch[0] = 0x4e73;
    t.cpu.setRegisters(now);
    t.cpu.step();
    t.cpu.step();
    t.bus.put(handler(2), 2, NOP);
    t.frame4(name, CODE + 8, 0x4e714e71);
}

// An address error: the 68060 tells its FPU, which these do not have
void testAddressError(Tester& t, Model model) {
    char name[96];
    snprintf(name, sizeof name, "%s, JMP to an odd address", nameOf(model));
    const uint16_t jmp[] = {0x4ee9, 0x0001}; // JMP (1,A1)
    t.start(jmp, 2);
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "halted", t.cpu.halted(), 0);
    check(name, "PC", now.pc, handler(3));
    check(name, "vector offset", t.stacked(6, 2) & 0xfff, 12);
}

// Reset: as on the 68060, the PCR's bits are cleared, its identification stays (UM60 8-15)
void testReset(Tester& t, Model model) {
    const char* const name = nameOf(model);
    Control060Registers k;
    t.cpu.getControl060Registers(k);
    k.pcr |= 0x83;
    check(name, "setControl060Registers()", t.cpu.setControl060Registers(k), 1);
    t.cpu.reset();
    t.cpu.getControl060Registers(k);
    check(name, "PCR after a reset", k.pcr, 0x04310000);
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "PC after a reset", now.pc, CODE);
}

// UM60 B-1: the MC68EC060 has the transparent translation registers and the default attributes of TC, but no table
// search. TC, SRP and URP can be written, and E and P do nothing. The same steps on the MC68LC060, which translates
void testPaging(Tester& t, Model model) {
    const bool pages = model == Model::M68LC060;
    const char* name = nameOf(model);
    const uint32_t ROOT = 0x10000, POINTERS = 0x10200, PAGES = 0x10400, OTHER = 0x5000, DWO = 0x20, P = 0x4000;
    const uint16_t MOVE = 0x2210, PLPAR = 0xf5c8, PLPAW = 0xf588, PFLUSHA = 0xf518; // MOVE.L (A0),D1; PLPA (A0)
    t.bus.put(ROOT, 4, POINTERS | 0xb);
    t.bus.put(POINTERS, 4, PAGES | 0xb);
    for (uint32_t i = 0; i < 16; i++) t.bus.put(PAGES + 4 * i, 4, i << 12 | 0x19);
    t.bus.put(PAGES + 4 * (DATA >> 12), 4, OTHER | 0x19);
    t.bus.put(DATA, 4, 0x12345678);
    t.bus.put(OTHER, 4, 0x9abcdef0);
    for (uint32_t tc : {0x8000u, 0x8000u | P, 0x8000u | DWO, 0u}) {
        if (pages && (tc & (P | DWO))) continue; // P: other tables
        const uint32_t at = tc & DWO ? DATA | 0x01000000 : DATA; // A0
        const bool translated = pages && tc;
        Mmu060Registers g;
        g.tc = tc;
        g.srp = g.urp = ROOT;
        g.itt0 = 0x0000c000; // the program: addresses $00xxxxxx in both modes
        if (tc & DWO) g.dtt0 = 0x0000c000; // the stack may be written
        check(name, "setMmu060Registers()", t.cpu.setMmu060Registers(g), 1);
        Mmu060Registers back;
        t.cpu.getMmu060Registers(back);
        check(name, "TC reads what was written", back.tc, tc);
        check(name, "SRP reads what was written", back.srp, ROOT);
        ControlRegisters c;
        for (uint16_t word : {MOVE, PFLUSHA, PLPAR, PLPAW}) {
            t.start(&word, 1);
            t.r.a[0] = at;
            t.load();
            t.cpu.getControlRegisters(c);
            c.dfc = 5;
            check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
            t.bus.count = 0;
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            if (word == PLPAW && !pages && (tc & DWO)) { // the only access error that PLPA can give (B.2)
                check(name, "PLPAW and DWO: PC", now.pc, handler(2));
                check(name, "PLPAW and DWO: A0", now.a[0], at);
                continue;
            }
            check(name, "PC", now.pc, CODE + 2);
            if (word == MOVE) check(name, "MOVE.L (A0),D1", now.d[1], translated ? 0x9abcdef0 : 0x12345678);
            else check(name, "A0", now.a[0], translated && word != PFLUSHA ? OTHER : at);
            if (!pages) check(name, "bus cycles in data space", (unsigned)t.bus.count, word == MOVE);
        }
    }
    check(name, "setMmu060Registers()", t.cpu.setMmu060Registers(Mmu060Registers()), 1);
}

// A fetch that has failed in the table search of the MC68LC060 stays after setModel() to the MC68EC060, which makes no
// search: the state that saveState() then gives can be loaded, and goes on in the same way
void testFailedFetchAndModel() {
    const char* name = "a failed fetch, then the 68EC060";
    const uint32_t ROOT = 0x10000, POINTERS = 0x10200, PAGES = 0x10400, INVALID = 0x2000;
    static Tester t(Model::M68LC060);
    t.bus.put(ROOT, 4, POINTERS | 0xb);
    t.bus.put(POINTERS, 4, PAGES | 0xb);
    for (uint32_t i = 0; i < 64; i++) t.bus.put(PAGES + 4 * i, 4, i == INVALID >> 12 ? 0 : i << 12 | 0x19);
    Mmu060Registers g;
    g.tc = 0x8000;
    g.srp = g.urp = ROOT;
    check(name, "setMmu060Registers()", t.cpu.setMmu060Registers(g), 1);
    const uint16_t word = NOP;
    t.start(&word, 1);
    t.r.pc = INVALID - 8;
    t.load();
    CpuState s, after;
    t.cpu.saveState(s);
    for (int i = 0; i < 4 && !s.failedFetch; i++) {
        t.cpu.step();
        t.cpu.saveState(s);
    }
    check(name, "failedFetch", s.failedFetch & ~3u, INVALID);
    check(name, "failedFetchAtc", s.failedFetchAtc, 1);
    check(name, "setModel()", t.cpu.setModel(Model::M68EC060), 1);
    t.cpu.saveState(s);
    check(name, "failedFetch after setModel()", s.failedFetch & ~3u, INVALID);
    check(name, "failedFetchAtc after setModel()", s.failedFetchAtc, 1);
    Registers now[2];
    for (int loaded = 0; loaded < 2; loaded++) {
        if (loaded) {
            t.cpu.reset();
            check(name, "loadState()", t.cpu.loadState(s), 1);
            t.cpu.saveState(after);
            check(name, "failedFetch after loadState()", after.failedFetch, s.failedFetch);
            check(name, "failedFetchAtc after loadState()", after.failedFetchAtc, 1);
        }
        for (int i = 0; i < 5; i++) t.cpu.step();
        t.cpu.getRegisters(now[loaded]);
        check(name, "halted", t.cpu.halted(), 0);
    }
    check(name, "PC, without and with loadState()", now[1].pc, now[0].pc);
    check(name, "SSP, without and with loadState()", now[1].ssp, now[0].ssp);
}

void testModel(Model model) {
    testApi(model);
    static Tester lc(Model::M68LC060), ec(Model::M68EC060);
    Tester& t = model == Model::M68LC060 ? lc : ec;
    testFp(t, model);
    testRte(t, model);
    testFault(t, model);
    testAddressError(t, model);
    testPaging(t, model);
    testReset(t, model);
}

} // namespace

int main() {
    for (Model model : kModels) testModel(model);
    testFailedFetchAndModel();
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
