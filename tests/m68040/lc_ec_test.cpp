// The MC68LC040 and MC68EC040 (M13.14): the FP instructions without an FPU, frame $4 and its RTE, the access control
// registers of the MC68EC040, and that nothing else needs an M68040Fpu. This program does not link yac68k::fpu_040.
//
// Sources:
// - UM: M68040 User's Manual, Rev. 1, appendix A (MC68LC040) and B (MC68EC040); 8-25 (CP, CU), 4-5 (CINV, CPUSH)
// - PRM: M68000 Family Programmer's Reference Manual: section 5 (FP instructions), 6-22, 6-23 (MOVEC), 6-37, 6-72
//   (PFLUSH, PTEST on the MC68EC040), B-7 (frame $4)
//
// "Choice" marks what the manuals leave open (README, "CPU model"). Every command word against the MC68040 is in
// fpu_core_test.cpp.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68040.h"
#include "yac68k/m68k.h"

namespace {

using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Mmu040Registers;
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

const Model kModels[] = {Model::M68LC040, Model::M68EC040};
const char* nameOf(Model m) { return m == Model::M68LC040 ? "68LC040" : "68EC040"; }

const uint32_t CODE = 0x1000, ISP = 0x8000, USP = 0x7000, DATA = 0x3000, MASK = 0x3ffff;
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
    bool touched(uint32_t a, uint32_t n) const { // in data space
        for (int i = 0; i < count; i++)
            if (log[i].addr < a + n && a < log[i].addr + (uint32_t)log[i].size) return true;
        return false;
    }
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68040Unit unit;
    Registers r;

    explicit Tester(Model model) : cpu(&bus) {
        bus.cpu = &cpu;
        for (uint32_t a = 0; a <= MASK; a += 2) bus.put(a, 2, NOP);
        for (int v = 0; v < 256; v++) bus.put(4 * (uint32_t)v, 4, v == 0 ? ISP : v == 1 ? CODE : handler(v));
        check(nameOf(model), "set68040() without an FPU", cpu.set68040(&unit, nullptr), 1);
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
        r.ssp = ISP;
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
    void setMmu(const char* name, const Mmu040Registers& m) {
        check(name, "setMmu040Registers()", cpu.setMmu040Registers(m), 1);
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
        check(name, "SSP", now.ssp, ISP - (uint32_t)size);
        check(name, "stacked SR", stacked(0, 2), r.sr);
        check(name, "stacked PC", stacked(2, 4), pc);
        check(name, "format word", stacked(6, 2), (unsigned)(format << 12 | 4 * v));
        check(name, "USP", now.usp, r.usp);
        for (int i = 0; i < 8; i++) check(name, "Dn", now.d[i], r.d[i]);
        for (int i = 0; i < 7; i++) check(name, "An", now.a[i], r.a[i]);
    }
    // Frame $4 (UM A-7)
    void frame4(const char* name, uint32_t next, uint32_t address) {
        frame(name, 4, 11, 16, next);
        check(name, "effective address", stacked(8, 4), address);
        check(name, "PC of the faulted instruction", stacked(12, 4), CODE);
    }
};

// ---- Cpu: the storage, setModel(), the registers and the saved state

void testApi(Model model) {
    const char* const name = nameOf(model);
    static Bus bus;
    m68k::Cpu cpu(&bus);
    static m68k::M68040Unit unit, unit2;
    check(name, "modelAvailable()", m68k::Cpu::modelAvailable(model), 1);
    check(name, "its value, which saved states have", (unsigned)model, model == Model::M68LC040 ? 7 : 8);
    check(name, "setModel() without the unit", cpu.setModel(model), 0);
    check(name, "the model after that", (unsigned)cpu.model(), 0);
    check(name, "set68040()", cpu.set68040(&unit, nullptr), 1);
    check(name, "setModel(68040) without an FPU", cpu.setModel(Model::M68040), 0);
    check(name, "setModel()", cpu.setModel(model), 1);
    check(name, "model()", (unsigned)cpu.model(), (unsigned)model);
    check(name, "set68040() now", cpu.set68040(&unit2, nullptr), 0);
    check(name, "set68040(nullptr) now", cpu.set68040(nullptr, nullptr), 0);

    ControlRegisters c;
    c.vbr = 0x1234, c.sfc = 1, c.dfc = 5, c.cacr = 0xffffffff, c.msp = 0x5000, c.isp = 0x6000;
    check(name, "setControlRegisters()", cpu.setControlRegisters(c), 1);
    cpu.getControlRegisters(c);
    check(name, "CACR", c.cacr, 0x80008000);
    check(name, "MSP", c.msp, 0x5000);
    c.caar = 4;
    check(name, "a CAAR accepted", cpu.setControlRegisters(c), 0);
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);
    check(name, "hasDirtyCacheLines()", cpu.hasDirtyCacheLines(), 0);

    Mmu040Registers m, now;
    m.tc = 0xc000, m.urp = 0x1200, m.srp = 0x3400, m.mmusr = 0x5001;
    m.itt0 = 0x01000000, m.itt1 = 0x02000000, m.dtt0 = 0x03000000, m.dtt1 = 0x04000000;
    check(name, "setMmu040Registers()", cpu.setMmu040Registers(m), 1);
    cpu.getMmu040Registers(now);
    check(name, "TC", now.tc, m.tc);
    check(name, "URP", now.urp, m.urp);
    check(name, "SRP", now.srp, m.srp);
    check(name, "MMUSR", now.mmusr, m.mmusr);
    check(name, "ITT0 or IACR0", now.itt0, m.itt0);
    check(name, "DTT1 or DACR1", now.dtt1, m.dtt1);
    m.itt0 = 1;
    check(name, "a bit that ITT0 does not have", cpu.setMmu040Registers(m), 0);

    // The state: the model with it, and the same rules as for a 68040
    static CpuState s;
    cpu.saveState(s);
    check(name, "model in the state", (unsigned)s.model, (unsigned)model);
    {
        m68k::Cpu other(&bus);
        check(name, "loadState() without the unit", other.loadState(s), 0);
        check(name, "set68040() of another Cpu", other.set68040(&unit2, nullptr), 1);
        check(name, "loadState()", other.loadState(s), 1);
        check(name, "model after loadState()", (unsigned)other.model(), (unsigned)model);
        other.getControlRegisters(c);
        check(name, "VBR after loadState()", c.vbr, 0x1234);
        check(name, "CACR after loadState()", c.cacr, 0x80008000);
        s.caar = 4;
        check(name, "loadState() with a CAAR", other.loadState(s), 0);
        s.caar = 0;
        s.cacr = 1;
        check(name, "loadState() with another bit in CACR", other.loadState(s), 0);
        s.cacr = 0;
        s.copState = 1, s.copOp = s.ird = 0xf200;
        check(name, "loadState() with a coprocessor instruction", other.loadState(s), 0);
        s.copState = 0, s.copOp = 0;
        s.version = 5;
        check(name, "loadState() of version 5", other.loadState(s), 0);
        s.version = CpuState::VERSION;
        check(name, "loadState() again", other.loadState(s), 1);
        // A 68040's state needs the FPU: refused, and nothing changes
        static CpuState before, after;
        Mmu040Registers r;
        r.tc = 0x4000, r.dtt0 = 0x55000000;
        check(name, "setMmu040Registers()", other.setMmu040Registers(r), 1);
        other.saveState(before);
        s.model = Model::M68040;
        s.vbr = 0x7000;
        check(name, "loadState() of a 68040 without an FPU", other.loadState(s), 0);
        other.saveState(after);
        check(name, "model after that", (unsigned)other.model(), (unsigned)model);
        check(name, "VBR after that", after.vbr, before.vbr);
        check(name, "CACR after that", after.cacr, before.cacr);
        other.getMmu040Registers(r);
        check(name, "TC after that", r.tc, 0x4000);
        check(name, "DTT0 after that", r.dtt0, 0x55000000);
    }
    // From a 68020 or 68030 with a CAAR, which the two do not have: 0, and the Cpu takes its own state
    const Model kCaar[] = {Model::M68020, Model::M68030};
    for (Model from : kCaar) {
        if (!m68k::Cpu::modelAvailable(from)) continue;
        m68k::Cpu other(&bus);
        check(name, "setModel() to a model with a CAAR", other.setModel(from), 1);
        ControlRegisters x;
        x.caar = 4;
        check(name, "setControlRegisters() with a CAAR", other.setControlRegisters(x), 1);
        check(name, "set68040()", other.set68040(&unit2, nullptr), 1);
        check(name, "setModel() from there", other.setModel(model), 1);
        other.getControlRegisters(x);
        check(name, "CAAR then", x.caar, 0);
        static CpuState own;
        other.saveState(own);
        check(name, "loadState() of its own state", other.loadState(own), 1);
    }
    // To the other of the two, and to the 68000: the MMU registers are 0, the common ones stay
    const Model to = model == Model::M68LC040 ? Model::M68EC040 : Model::M68LC040;
    check(name, "setModel() to the other one", cpu.setModel(to), 1);
    cpu.getMmu040Registers(now);
    check(name, "TC and ITT0 then", now.tc | now.itt0, 0);
    cpu.getControlRegisters(c);
    check(name, "CACR then", c.cacr, 0x80008000);
    check(name, "MSP then", c.msp, 0x5000);
    check(name, "setModel(68000)", cpu.setModel(Model::M68000), 1);
    check(name, "set68040(nullptr) on a 68000", cpu.set68040(nullptr, nullptr), 1);
    check(name, "setModel() without the unit again", cpu.setModel(model), 0);
}

// ---- FP instructions (UM A-5 to A-7, B-10)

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
    {"FMOVE.B -(A7),FP0", {0xf227, 0x5800}, 2, ISP - 2},
    {"FMOVE.W -(A1),FP0", {0xf221, 0x5000}, 2, 0x30fe},
    {"FMOVE.D -(A1),FP0", {0xf221, 0x5400}, 2, 0x30f8},
    {"FMOVE.X -(A1),FP0", {0xf221, 0x4800}, 2, 0x30f4},
    {"FMOVE.P (16,A2),FP0", {0xf22a, 0x4c00, 0x0010}, 3, 0x3210},
    {"FMOVE.D (8,A1,D2.W),FP0", {0xf231, 0x5400, 0x2008}, 3, 0x310a},
    {"FMOVE.S ([$3400.W]),FP0", {0xf230, 0x4400, 0x01e1, 0x3400}, 4, 0x4e714e71}, // the pointer: two NOPs
    {"FMOVE.S $3456.W,FP0", {0xf238, 0x4400, 0x3456}, 3, 0x3456},
    {"FMOVE.S $123456,FP0", {0xf239, 0x4400, 0x0012, 0x3456}, 4, 0x123456},
    {"FMOVE.S (4,PC),FP0", {0xf23a, 0x4400, 0x0004}, 3, CODE + 8},
    {"FMOVE.B #1,FP0", {0xf23c, 0x5800, 0x0001}, 3, 0},
    {"FMOVE.W #1,FP0", {0xf23c, 0x5000, 0x0001}, 3, 0},
    {"FMOVE.L #1,FP0", {0xf23c, 0x4000, 0x0000, 0x0001}, 4, 0},
    {"FMOVE.D #1,FP0", {0xf23c, 0x5400, 1, 2, 3, 4}, 6, 0},
    {"FMOVE.X #1,FP0", {0xf23c, 0x4800, 1, 2, 3, 4, 5, 6}, 8, 0},
    {"FMOVE.L FP0,D1", {0xf201, 0x6000}, 2, 0},
    {"FMOVE.X FP0,(A3)+", {0xf21b, 0x6800}, 2, 0x3300},
    {"FMOVE.P FP0,-(A3){D1}", {0xf223, 0x7c10}, 2, 0x32f4},
    {"FMOVE.L FPCR,D0", {0xf200, 0xb000}, 2, 0},
    {"FMOVE.L A0,FPIAR", {0xf208, 0x8400}, 2, 0},
    {"FMOVEM.L FPCR/FPSR/FPIAR,-(A3)", {0xf223, 0xbc00}, 2, 0x32f4},
    {"FMOVEM.L FPCR/FPIAR,-(A3)", {0xf223, 0xb400}, 2, 0x32f8},
    {"FMOVEM.L #1,#2,FPCR/FPSR", {0xf23c, 0x9800, 0, 1, 0, 2}, 6, 0},
    {"FMOVEM.X FP0-FP7,-(A3)", {0xf223, 0xe0ff}, 2, 0x3300 - 96},
    {"FMOVEM.X FP3,-(A3)", {0xf223, 0xe008}, 2, 0x32f4},
    {"FMOVEM.X D3,-(A3)", {0xf223, 0xe830}, 2, 0x3300 - 36}, // D3 = $11110083: three registers
    {"FMOVEM.X without a register,-(A3)", {0xf223, 0xe000}, 2, 0x3300},
    {"FMOVEM.X (A3)+,FP0-FP7", {0xf21b, 0xd0ff}, 2, 0x3300},
    {"FMOVEM.X (8,A3),FP0", {0xf22b, 0xd080, 0x0008}, 3, 0x3308},
    {"FBEQ.W", {0xf281, 0x0101}, 2, 0},
    {"FBEQ.L", {0xf2c1, 0x0000, 0x0101}, 3, 0},
    {"FNOP", {0xf280, 0x0000}, 2, 0},
    {"FDBEQ D1", {0xf249, 0x0001, 0x0101}, 3, 0},
    {"FSEQ D1", {0xf241, 0x0001}, 2, 0},
    {"FSEQ (A1)", {0xf251, 0x0001}, 2, 0x3100},
    {"FSEQ -(A7)", {0xf267, 0x0001}, 2, ISP - 2},
    {"FSEQ -(A1)", {0xf261, 0x0001}, 2, 0x30ff},
    {"FSEQ $3456.W", {0xf278, 0x0001, 0x3456}, 3, 0x3456},
    {"FSEQ $123456", {0xf279, 0x0001, 0x0012, 0x3456}, 4, 0x123456},
    {"FTRAPEQ.W", {0xf27a, 0x0001, 0x1234}, 3, 0},
    {"FTRAPEQ.L", {0xf27b, 0x0001, 0x1234, 0x5678}, 4, 0},
    {"FTRAPEQ", {0xf27c, 0x0001}, 2, 0},
    {"FSAVE (A1)", {0xf311}, 1, 0x3100},
    {"FSAVE -(A1)", {0xf321}, 1, 0x30fc}, // choice: a null frame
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
    {"FScc, mode 7, register 5 (reserved)", {0xf27d, 0x0001}, 0, 0},
    {"type 6", {0xf380}, 0, 0},
    {"FSAVE D0", {0xf300}, 0, 0},
    {"FSAVE (A1)+", {0xf319}, 0, 0},
    {"FRESTORE -(A1)", {0xf361}, 0, 0},
    {"coprocessor 2", {0xf400}, 0, 0},
    {"PMOVE of the 68030", {0xf010, 0x4000}, 0, 0},
};

void testFp(Tester& t, Model model) {
    const uint16_t kSr[] = {0x2700, 0x0015, 0xa004, 0x4000}; // traced: no trace exception follows (as after a trap)
    for (const Fp& f : kFp)
        for (uint16_t sr : kSr) {
            char name[96];
            snprintf(name, sizeof name, "%s, %s, SR %04x", nameOf(model), f.name, sr);
            t.start(f.words, 8, sr);
            t.r.d[3] = 0x11110083;
            t.load();
            t.cpu.step();
            const bool user = !(sr & 0x2000), saves = (f.words[0] & 0xff80) == 0xf300;
            if (!f.length) {
                t.frame(name, 0, 11, 8, CODE);
            } else if (user && saves) {
                t.frame(name, 0, 8, 8, CODE);
            } else {
                uint32_t address = f.address;
                if (user && address == ISP - 2) address = USP - 2; // -(A7)
                t.frame4(name, CODE + 2 * (uint32_t)f.length, address);
                // Nothing but the frame, the vector and the pointer at $3400 is read or written
                for (int i = 0; i < t.bus.count; i++) {
                    const Bus::Access& a = t.bus.log[i];
                    const bool good = a.write ? a.addr >= ISP - 16 && a.addr < ISP : a.addr == 44 || a.addr == 0x3400;
                    check(name, "address of an access", good ? 0 : a.addr, 0);
                }
            }
            // The handler runs, without a trace first
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            check(name, "PC after the first instruction of the handler", now.pc & 15, 2);
        }
}

// ---- RTE

void putFrame(Tester& t, uint32_t sp, uint16_t sr, uint32_t pc, unsigned formatWord, uint32_t address = 0) {
    t.bus.put(sp, 2, sr);
    t.bus.put(sp + 2, 4, pc);
    t.bus.put(sp + 6, 2, formatWord);
    t.bus.put(sp + 8, 4, address);
}

void testRte(Tester& t, Model model) {
    const uint16_t rte[] = {0x4e73};
    for (int format = 0; format < 16; format++) {
        if (format == 1 || format == 7) continue;
        char name[64];
        snprintf(name, sizeof name, "%s, RTE of frame $%x", nameOf(model), format);
        t.start(rte, 1);
        const int size = format == 0 ? 8 : format == 2 || format == 3 ? 12 : format == 4 ? 16 : 0;
        putFrame(t, ISP, 0x0015, 0x2000, (unsigned)format << 12 | 44);
        t.cpu.step();
        if (!size) {
            t.frame(name, 0, 14, 8, CODE);
            continue;
        }
        Registers now;
        t.cpu.getRegisters(now);
        check(name, "PC", now.pc, 0x2000);
        check(name, "SR", now.sr, 0x0015);
        check(name, "SSP", now.ssp, ISP + (uint32_t)size);
    }
    {
        const char* name = "RTE of a throwaway frame, then $4";
        t.start(rte, 1);
        putFrame(t, ISP, 0x2700, 0x5000, 1 << 12 | 100);
        putFrame(t, ISP + 8, 0x0004, 0x2000, 4 << 12 | 44);
        t.cpu.step();
        Registers now;
        t.cpu.getRegisters(now);
        check(name, "PC", now.pc, 0x2000);
        check(name, "SSP", now.ssp, ISP + 24);
    }
    // The clocks: those of the frame $2 in the 68020's table (choice)
    uint64_t clocks[2];
    for (int i = 0; i < 2; i++) {
        t.start(rte, 1);
        putFrame(t, ISP, 0x2700, 0x2000, i ? 4 << 12 | 44 : 2 << 12 | 24);
        const uint64_t before = t.cpu.cycles();
        t.cpu.step();
        clocks[i] = t.cpu.cycles() - before;
    }
    check(nameOf(model), "clocks of RTE of frame $4", clocks[1], clocks[0]);
    // Frame $7 (UM 8-25): CU gives the FP exception again, with frame $4; the frame $7 has no address of the
    // instruction, so its PC is there too (choice). CP: nothing can be pending without an FPU
    for (int cu = 0; cu < 2; cu++) {
        char name[64];
        snprintf(name, sizeof name, "%s, RTE of frame $7 with %s", nameOf(model), cu ? "CU" : "CP");
        t.start(rte, 1);
        for (uint32_t i = 0; i < 60; i += 4) t.bus.put(ISP + i, 4, 0);
        putFrame(t, ISP, 0x0015, 0x2000, 7 << 12 | 8, 0x3456);
        t.bus.put(ISP + 12, 2, cu ? 0x4000 : 0x8000);
        t.cpu.step();
        Registers now;
        t.cpu.getRegisters(now);
        if (cu) {
            check(name, "PC", now.pc, handler(11));
            check(name, "SR", now.sr, 0x2015);
            check(name, "SSP", now.ssp, ISP + 60 - 16);
            check(name, "stacked SR", t.stacked(0, 2), 0x0015);
            check(name, "stacked PC", t.stacked(2, 4), 0x2000);
            check(name, "format word", t.stacked(6, 2), 0x402c);
            check(name, "effective address", t.stacked(8, 4), 0x3456);
            check(name, "PC of the faulted instruction", t.stacked(12, 4), 0x2000);
        } else {
            check(name, "PC", now.pc, 0x2000);
            check(name, "SR", now.sr, 0x0015);
            check(name, "SSP", now.ssp, ISP + 60);
        }
    }
}

// ---- Faults: where the 68040 looks at its FPU, these two must not

void testFaults(Tester& t, Model model) {
    char name[96];
    const uint16_t indirect[] = {0xf230, 0x4400, 0x01e1, 0x3400}; // FMOVE.S ([$3400.W]),FP0
    // A bus error of each access of the instruction: its pointer, the four long words of the frame. The instruction
    // starts again after RTE
    const uint32_t kAt[] = {0x3400, ISP - 16, ISP - 12, ISP - 8, ISP - 4};
    for (uint32_t at : kAt) {
        snprintf(name, sizeof name, "%s, bus error at %x", nameOf(model), (unsigned)at);
        t.start(indirect, 4, 0x0011);
        t.bus.fail = true;
        t.bus.failAt = at;
        t.cpu.step();
        t.frame(name, 7, 2, 60, CODE);
        check(name, "SSW: R/W", t.stacked(12, 2) >> 8 & 1, at == 0x3400);
        check(name, "fault address", t.stacked(20, 4), at);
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
    // A reserved format of the extension word: an illegal instruction
    snprintf(name, sizeof name, "%s, reserved addressing mode", nameOf(model));
    const uint16_t reserved[] = {0xf230, 0x4400, 0x0100};
    t.start(reserved, 3);
    t.cpu.step();
    t.frame(name, 0, 4, 8, CODE);
    // Address errors: a branch, and an odd vector 11 after frame $4
    snprintf(name, sizeof name, "%s, JMP to an odd address", nameOf(model));
    const uint16_t jmp[] = {0x4ef8, 0x2001};
    t.start(jmp, 2);
    t.cpu.step();
    t.frame(name, 2, 3, 12, CODE);
    snprintf(name, sizeof name, "%s, odd vector", nameOf(model));
    t.bus.put(44, 4, 0x2001);
    t.start(indirect, 4);
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "PC", now.pc, handler(3));
    check(name, "SSP", now.ssp, ISP - 16 - 12);
    check(name, "format word", t.stacked(6, 2), 0x200c);
    t.bus.put(44, 4, handler(11));
}

// ---- MOVEC (PRM 6-23, UM B-12)

void testMovec(Tester& t, Model model) {
    const struct {
        const char* name;
        uint16_t code;
        uint32_t bits;
        uint32_t Mmu040Registers::*field;
    } kRegisters[] = {
        {"TC", 0x003, 0xc000, &Mmu040Registers::tc},
        {"ITT0, IACR0", 0x004, 0xffffe364, &Mmu040Registers::itt0},
        {"ITT1, IACR1", 0x005, 0xffffe364, &Mmu040Registers::itt1},
        {"DTT0, DACR0", 0x006, 0xffffe364, &Mmu040Registers::dtt0},
        {"DTT1, DACR1", 0x007, 0xffffe364, &Mmu040Registers::dtt1},
        {"MMUSR", 0x805, 0xfffffff7, &Mmu040Registers::mmusr},
        {"URP", 0x806, 0xfffffe00, &Mmu040Registers::urp},
        {"SRP", 0x807, 0xfffffe00, &Mmu040Registers::srp},
    };
    for (const auto& x : kRegisters) {
        char name[64];
        snprintf(name, sizeof name, "%s, MOVEC to %s", nameOf(model), x.name);
        t.setMmu(name, Mmu040Registers());
        const uint16_t words[] = {0x4e7b, (uint16_t)(0x1000 | x.code), 0x4e7a, (uint16_t)(0x2000 | x.code)};
        t.start(words, 4);
        const uint32_t noE = x.code >= 3 && x.code <= 7 ? 0xffff7fffu : 0xffffffffu;
        t.r.d[1] = noE;
        t.load();
        t.cpu.step();
        t.cpu.step();
        Registers now;
        t.cpu.getRegisters(now);
        check(name, "PC", now.pc, CODE + 8);
        check(name, "read back", now.d[2], x.bits & noE);
        Mmu040Registers m;
        t.cpu.getMmu040Registers(m);
        check(name, "getMmu040Registers()", m.*x.field, x.bits & noE);
    }
    const char* name = "MOVEC to CACR and CAAR";
    const uint16_t words[] = {0x4e7b, 0x1002, 0x4e7a, 0x2002, 0x4e7b, 0x1802};
    t.start(words, 6);
    t.r.d[1] = 0xffffffff;
    t.load();
    t.cpu.step();
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "CACR", now.d[2], 0x80008000);
    t.cpu.step();
    t.cpu.getRegisters(now);
    check(name, "CAAR: PC", now.pc, handler(4));
    t.setMmu(name, Mmu040Registers());
    t.cpu.reset();
}

// Reset clears E of TC and of the four registers (UM 3-31, B-8)
void testReset(Tester& t, Model model) {
    const char* name = nameOf(model);
    Mmu040Registers m;
    m.tc = 0xc000;
    m.itt0 = m.itt1 = m.dtt0 = m.dtt1 = 0x00ffe364;
    m.urp = m.srp = 0x1200;
    t.setMmu(name, m);
    t.cpu.reset();
    t.cpu.getMmu040Registers(m);
    check(name, "TC after a reset", m.tc, 0x4000);
    const uint32_t changed =
        (m.itt0 ^ 0x00ff6364) | (m.itt1 ^ 0x00ff6364) | (m.dtt0 ^ 0x00ff6364) | (m.dtt1 ^ 0x00ff6364);
    check(name, "the TTRs or ACRs after a reset", changed, 0);
    check(name, "URP after a reset", m.urp, 0x1200);
    t.setMmu(name, Mmu040Registers());
}

// ---- The MC68EC040's access control (UM B-5 to B-8, B-12)

void testAccessControl(Tester& t) {
    // TC with both bits, and root pointers to tables that do not exist: no search, no translation
    Mmu040Registers m;
    m.tc = 0xc000;
    m.urp = m.srp = 0x3e00;
    m.dtt0 = 0x1000c004 | 0x00000000; // $10xxxxxx: E, S = 2 (both modes), write-protected
    const uint16_t kSr[] = {0x2700, 0x0000};
    for (uint16_t sr : kSr) {
        char name[64];
        snprintf(name, sizeof name, "68EC040, access control, SR %04x", sr);
        const uint16_t store[] = {0x2080, 0x2411}; // MOVE.L D0,(A0); MOVE.L (A1),D2
        t.start(store, 2, sr);
        t.setMmu(name, m);
        t.r.a[0] = 0x2f003ffe; // no register matches. On two pages, if there were any
        t.r.a[1] = 0x10003000; // DACR0: reads are allowed
        t.load();
        t.cpu.step();
        t.cpu.step();
        Registers now;
        t.cpu.getRegisters(now);
        check(name, "PC", now.pc, CODE + 4);
        check(name, "the long word read", now.d[2], t.bus.get(0x3000, 4));
        check(name, "bus cycles", (unsigned)t.bus.count, 3);
        check(name, "address of the first write", t.bus.log[0].addr, 0x2f003ffe);
        check(name, "address of the second write", t.bus.log[1].addr, 0x2f004000);
        check(name, "address of the read", t.bus.log[2].addr, 0x10003000);
        t.bus.put(0x3ffe, 4, 0x4e714e71);
        // A write to the block of DACR0: an access error as for a page that is not there
        t.start(store, 1, sr);
        t.r.a[0] = 0x10003000;
        t.load();
        t.cpu.step();
        snprintf(name, sizeof name, "68EC040, write-protected, SR %04x", sr);
        t.frame(name, 7, 2, 60, CODE + 2);
        check(name, "SSW: ATC, not R/W", t.stacked(12, 2) & 0x0500, 0x0400);
        check(name, "fault address", t.stacked(20, 4), 0x10003000);
        check(name, "written", t.bus.touched(0x10003000, 4), 0);
    }
    // Which accesses match (UM B-6, B-7, figure B-4), by the write protection of DACR0, and that DACR0
    // counts if both do
    const struct {
        const char* name;
        uint32_t dacr0, dacr1, address;
        bool user, supervisor; // whether a write is refused
    } kMatch[] = {
        {"disabled", 0x10004004, 0, 0x10003000, false, false},
        {"S field 0: user", 0x10008004, 0, 0x10003000, true, false},
        {"S field 1: supervisor", 0x1000a004, 0, 0x10003000, false, true},
        {"S field 3: both", 0x1000e004, 0, 0x10003000, true, true},
        {"another base", 0x1000c004, 0, 0x11003000, false, false},
        {"a base bit under the mask", 0x1001c004, 0, 0x11003000, true, true},
        {"a base bit beside the mask", 0x1001c004, 0, 0x12003000, false, false},
        {"seven mask bits", 0x11fec004, 0, 0xef003000, true, true},
        {"DACR1 alone", 0, 0x1000c004, 0x10003000, true, true},
        {"both, DACR0 allows", 0x1000c000, 0x1000c004, 0x10003000, false, false},
        {"both, DACR1 allows", 0x1000c004, 0x1000c000, 0x10003000, true, true},
        {"DACR0 of the other mode, DACR1 refuses", 0x1000a000, 0x1000c004, 0x10003000, true, false},
    };
    for (const auto& x : kMatch)
        for (int user = 0; user < 2; user++) {
            char name[96];
            snprintf(name, sizeof name, "68EC040, DACR match, %s, %s", x.name, user ? "user" : "supervisor");
            const uint16_t store[] = {0x2080}; // MOVE.L D0,(A0)
            t.start(store, 1, user ? 0 : 0x2700);
            Mmu040Registers r;
            r.dtt0 = x.dacr0, r.dtt1 = x.dacr1;
            t.setMmu(name, r);
            t.r.a[0] = x.address;
            t.load();
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            check(name, "PC", now.pc, (user ? x.user : x.supervisor) ? handler(2) : CODE + 2);
        }
    // IACR0 and IACR1 are for instructions only: the same address is cached or not by each. An operand relative to
    // the PC is data (UM 8-28). The code at $1000 is noncachable in one of the two caches
    for (int i = 0; i < 4; i++) {
        const bool inst = i & 1, data = i & 2; // noncachable
        char name[96];
        snprintf(name, sizeof name, "68EC040, instructions %s, data %s", inst ? "noncachable" : "cached",
                 data ? "noncachable" : "cached");
        const uint16_t load[] = {0x243a, 0x00fe, 0x4e71, 0x4e71}; // MOVE.L ($1100,PC),D2
        Registers now;
        ControlRegisters c;
        t.cpu.getControlRegisters(c);
        for (int pass = 0; pass < 2; pass++) {
            t.start(load, 4);
            Mmu040Registers r;
            r.itt0 = 0x0000c000u | (inst ? 0x40u : 0u);
            r.dtt0 = 0x0000c000u | (data ? 0x40u : 0u);
            t.setMmu(name, r);
            c.cacr = 0x80008000;
            check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
            t.bus.put(0x1100, 4, pass ? 0x22222222 : 0x11111111);
            t.cpu.step();
        }
        t.cpu.getRegisters(now);
        check(name, "the operand of the second time", now.d[2], data ? 0x22222222 : 0x11111111);
        // Instructions: the word at $1200 changes in memory between two runs
        for (int pass = 0; pass < 2; pass++) {
            t.start(load, 4);
            t.bus.put(0x1200, 2, pass ? 0x7002 : 0x7001); // MOVEQ #1,D0 or #2,D0
            const uint16_t jump[] = {0x4ef8, 0x1200};
            for (uint32_t n = 0; n < 2; n++) t.bus.put(0x2200 + 0x10 * (uint32_t)pass + 2 * n, 2, jump[n]);
            t.r.pc = 0x2200 + 0x10 * (uint32_t)pass;
            t.load();
            t.cpu.step();
            t.cpu.step();
        }
        t.cpu.getRegisters(now);
        check(name, "the instruction of the second time", now.d[0], inst ? 2 : 1);
        t.bus.put(0x1200, 2, NOP);
        c.cacr = 0;
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        const uint16_t clear[] = {0xf4d8}; // CINVA BC
        t.start(clear, 1);
        t.cpu.step();
    }
    // PFLUSH and PTEST do nothing but, in user mode, a privilege violation (PRM 6-37, 6-72)
    const uint16_t kOps[] = {0xf500, 0xf508, 0xf510, 0xf518, 0xf548, 0xf568};
    m.mmusr = 0x12345001;
    for (uint16_t op : kOps)
        for (uint32_t dfc = 1; dfc < 7; dfc++) {
            char name[64];
            snprintf(name, sizeof name, "68EC040, %04x, DFC %u", op, (unsigned)dfc);
            t.start(&op, 1);
            t.setMmu(name, m);
            ControlRegisters c;
            t.cpu.getControlRegisters(c);
            c.dfc = dfc;
            check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
            t.r.a[0] = 0x10003000; // in the block of DACR0
            t.load();
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            check(name, "PC", now.pc, CODE + 2);
            check(name, "accesses", (unsigned)t.bus.count, 0);
            Mmu040Registers after;
            t.cpu.getMmu040Registers(after);
            check(name, "MMUSR", after.mmusr, m.mmusr);
            t.start(&op, 1, 0x0000);
            t.cpu.step();
            t.frame(name, 0, 8, 8, CODE);
        }
    // Cache modes: DACR1 makes $30xxxxxx copyback. CPUSHP takes a page of 4 Kbytes, also with TC.P (UM B-12)
    const char* name = "68EC040, CPUSHP";
    m.dtt1 = 0x3000c020;
    const uint16_t words[] = {0x2080, 0x2280, 0xf470, 0xf471}; // MOVE.L D0,(A0); D0,(A1); CPUSHP DC,(A0); (A1)
    t.start(words, 4);
    t.setMmu(name, m);
    ControlRegisters c;
    t.cpu.getControlRegisters(c);
    c.cacr = 0x80000000;
    check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    t.r.a[0] = 0x30002100;
    t.r.a[1] = 0x30003200; // the other half of 8 Kbytes
    t.load();
    t.cpu.step();
    t.cpu.step();
    check(name, "written before the push", t.bus.get(0x2100, 4) != 0x11110000 && t.bus.get(0x3200, 4) != 0x11110000, 1);
    check(name, "hasDirtyCacheLines()", t.cpu.hasDirtyCacheLines(), 1);
    t.cpu.step();
    check(name, "the first page", t.bus.get(0x2100, 4), 0x11110000);
    check(name, "the second page after the first push", t.bus.get(0x3200, 4) != 0x11110000, 1);
    t.cpu.step();
    check(name, "the second page", t.bus.get(0x3200, 4), 0x11110000);
    check(name, "hasDirtyCacheLines() after both", t.cpu.hasDirtyCacheLines(), 0);
    t.setMmu(name, Mmu040Registers());
    t.cpu.reset();
}

// ---- The MC68LC040 has the MMU of the 68040

void testTranslation(Tester& t) {
    const uint32_t ROOT = 0x10000, POINTER = 0x10200, PAGE = 0x10400;
    const auto map = [&] {
        for (uint32_t i = 0; i < 0x500; i += 4) t.bus.put(ROOT + i, 4, 0);
        t.bus.put(ROOT, 4, POINTER | 2);
        t.bus.put(POINTER, 4, PAGE | 2);
        for (uint32_t i = 0; i < 0x40; i++) t.bus.put(PAGE + 4 * i, 4, i << 12 | 0x19); // resident, U and M set
    };
    map();
    t.bus.put(PAGE + 4 * 5, 4, 0x6019); // page 5 is at $6000
    t.bus.put(0x6000, 4, 0x12345678);
    const char* name = "68LC040, translation";
    Mmu040Registers m;
    m.tc = 0x8000;
    m.urp = m.srp = ROOT;
    const uint16_t words[] = {0x2411, 0xf569}; // MOVE.L (A1),D2; PTESTR (A1)
    t.start(words, 2);
    t.setMmu(name, m);
    ControlRegisters c;
    t.cpu.getControlRegisters(c);
    c.dfc = 5;
    check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    t.r.a[1] = 0x5000;
    t.load();
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "MOVE.L from page 5", now.d[2], 0x12345678);
    t.cpu.step();
    t.cpu.getMmu040Registers(m);
    check(name, "MMUSR after PTEST", m.mmusr, 0x6011);

    // An FP instruction at the end of its page, the next one missing: the page fault comes first (UM 3-30, 3-31), and
    // frame $4 after RTE. Its extension words are on the page
    name = "68LC040, FP instruction before a missing page";
    t.bus.put(PAGE + 4 * 5, 4, 0);
    t.start(words, 0);
    m.mmusr = 0;
    t.setMmu(name, m);
    t.bus.put(0x4ffc, 4, 0xf2000522); // FADD.X FP1,FP2
    t.r.pc = 0x4ffc;
    t.load();
    t.cpu.step();
    t.cpu.getRegisters(now);
    check(name, "PC", now.pc, handler(2));
    check(name, "format word", t.stacked(6, 2), 0x7008);
    check(name, "stacked PC", t.stacked(2, 4), 0x4ffc);
    t.bus.put(0x4ffc, 4, 0x4e714e71);
    t.setMmu(name, Mmu040Registers());
    t.cpu.reset();
}

// The host's view of the data cache (CDIS and snooping, README), as on the MC68040
void testSnoop(Tester& t, Model model) {
    const char* const name = nameOf(model);
    const uint16_t words[] = {0x2080, 0x2411, 0x2611}; // MOVE.L D0,(A0); MOVE.L (A1),D2; MOVE.L (A1),D3
    t.start(words, 3);
    Mmu040Registers m;
    m.dtt1 = 0x3000c020; // copyback at $30xxxxxx
    t.setMmu(name, m);
    ControlRegisters c;
    t.cpu.getControlRegisters(c);
    c.cacr = 0x80000000;
    check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    t.bus.put(0x2100, 4, 0x01020304);
    t.r.a[0] = t.r.a[1] = 0x30002100;
    t.load();
    t.cpu.step();
    check(name, "memory before cacheSnoopRead()", t.bus.get(0x2100, 4), 0x01020304);
    check(name, "cacheSnoopRead()", t.cpu.cacheSnoopRead(0x30002100, 4), 1);
    check(name, "memory after cacheSnoopRead()", t.bus.get(0x2100, 4), 0x11110000);
    t.bus.put(0x2100, 4, 0x05060708);
    check(name, "setCacheDisabled(true)", t.cpu.setCacheDisabled(true), 1);
    t.cpu.step();
    check(name, "setCacheDisabled(false)", t.cpu.setCacheDisabled(false), 1);
    t.cpu.step();
    Registers now;
    t.cpu.getRegisters(now);
    check(name, "read with the caches disabled", now.d[2], 0x05060708);
    check(name, "read from the cache", now.d[3], 0x11110000);
    const uint16_t again[] = {0x2411};
    t.start(again, 1);
    t.r.a[1] = 0x30002100;
    t.load();
    check(name, "cacheSnoopWrite()", t.cpu.cacheSnoopWrite(0x30002100, 4), 1);
    t.cpu.step();
    t.cpu.getRegisters(now);
    check(name, "read after cacheSnoopWrite()", now.d[2], 0x05060708);
    t.setMmu(name, Mmu040Registers());
    t.cpu.reset();
}

void testModel(Model model) {
    testApi(model);
    static Tester lc(Model::M68LC040), ec(Model::M68EC040);
    Tester& t = model == Model::M68LC040 ? lc : ec;
    testFp(t, model);
    testRte(t, model);
    testFaults(t, model);
    testMovec(t, model);
    testReset(t, model);
    testSnoop(t, model);
    if (model == Model::M68EC040)
        testAccessControl(t);
    else
        testTranslation(t);
}

} // namespace

int main() {
    for (Model model : kModels) testModel(model);
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
