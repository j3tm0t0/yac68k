// The programming model of the MC68020 and MC68EC020 (M10.1): SR with T0 and M, the three stack pointers, the control
// registers, reset, address width, and saving and restoring the state.
//
// Sources:
// - UM: MC68020/MC68EC020 User's Manual (M68020UM), 1-4 to 1-7 (registers), 2-2 and 2-3 (privilege levels, the M bit),
//   4-3 (CACR), 6-2 to 6-5 (exceptions, reset), 6-9 (trace)
// - PRM: M68000 Family Programmer's Reference Manual, 1-10 and 1-11 (SR, active stack), 6-23 (MOVEC)
// - The public header, for what is a choice of yac68k: which values are refused, and what reset() and setModel() keep
//
// Written without reading the core. The groups in kPending need instructions that a later step adds; --all runs them.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Model;
using m68k::Registers;

int failures = 0;

void check(const char* what, unsigned long got, unsigned long want, int line) {
    if (got == want) return;
    if (++failures <= 40) printf("  line %d: %s: got %lx, want %lx\n", line, what, got, want);
}
#define CHECK_EQ(got, want) check(#got, (unsigned long)(got), (unsigned long)(want), __LINE__)

const Model MODELS[] = {Model::M68020, Model::M68EC020};
const uint16_t SR_BITS = 0xf71f; // UM figure 1-4
const uint32_t CODE = 0x1000, HANDLER = 0x3000;
enum { S = 0x2000, M = 0x1000, T1 = 0x8000, T0 = 0x4000 };

struct Random {
    uint32_t x = 2463534242u;
    uint32_t next() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x * 2654435769u;
    }
    uint32_t below(uint32_t n) { return (next() >> 8) % n; }
    // An even address whose low half is in the upper half of a 64 KB page: stacks that don't hit the code
    uint32_t stack() {
        const uint32_t high = next() & 0xffff0000; // compilers differ in the order within one expression
        return high | 0x9000 | (next() & 0x3ffc);
    }
};

// 64 KB that repeat over the whole address space, and a log of the bytes. The 32-bit calls of the 68020 arrive as two
// 16-bit ones
class Bus : public m68k::Bus {
public:
    struct Byte {
        uint32_t addr;
        bool write;
        int fc;
    };
    uint8_t mem[0x10000];
    Byte log[256];
    int count = 0;

    Bus() { memset(mem, 0, sizeof mem); }
    uint8_t read8(uint32_t a, int fc) override {
        note(a, false, fc);
        return mem[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        note(a, false, fc);
        note(a + 1, false, fc);
        return get16(a);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        note(a, true, fc);
        mem[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        note(a, true, fc);
        note(a + 1, true, fc);
        put16(a, v);
    }
    uint16_t get16(uint32_t a) const { return (uint16_t)(mem[a & 0xffff] << 8 | mem[(a + 1) & 0xffff]); }
    uint32_t get32(uint32_t a) const { return (uint32_t)get16(a) << 16 | get16(a + 2); }
    void put16(uint32_t a, uint32_t v) {
        mem[a & 0xffff] = (uint8_t)(v >> 8);
        mem[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void put32(uint32_t a, uint32_t v) {
        put16(a, v >> 16);
        put16(a + 2, v);
    }
    bool accessed(uint32_t a, bool write, int fc) const {
        for (int i = 0; i < count; i++)
            if (log[i].addr == a && log[i].write == write && log[i].fc == fc) return true;
        return false;
    }

private:
    void note(uint32_t a, bool write, int fc) {
        if (count < 256) log[count++] = Byte{a, write, fc};
    }
};

struct Machine {
    Bus bus;
    m68k::Cpu cpu;
    explicit Machine(Model model) : cpu(&bus) { CHECK_EQ(cpu.setModel(model), true); }

    // Registers with SR and the stack pointers, and D and A with values that depend on the number
    void set(uint16_t sr, uint32_t usp, uint32_t isp, uint32_t msp, uint32_t pc = CODE) {
        Registers r;
        memset(&r, 0, sizeof r);
        for (uint32_t i = 0; i < 8; i++) r.d[i] = 0xd0d00000 + i;
        for (uint32_t i = 0; i < 7; i++) r.a[i] = 0xa0a00000 + i * 2;
        r.usp = usp;
        r.ssp = sr & M ? msp : isp;
        r.sr = sr;
        r.pc = pc;
        r.prefetch[0] = bus.get16(pc);
        r.prefetch[1] = bus.get16(pc + 2);
        cpu.setRegisters(r);
        ControlRegisters c = control();
        c.isp = isp;
        c.msp = msp;
        CHECK_EQ(cpu.setControlRegisters(c), true);
        bus.count = 0;
    }
    Registers registers() const {
        Registers r;
        cpu.getRegisters(r);
        return r;
    }
    ControlRegisters control() const {
        ControlRegisters c;
        cpu.getControlRegisters(c);
        return c;
    }
    void checkStacks(uint32_t usp, uint32_t isp, uint32_t msp) {
        const Registers r = registers();
        const ControlRegisters c = control();
        CHECK_EQ(r.usp, usp);
        CHECK_EQ(c.isp, isp);
        CHECK_EQ(c.msp, msp);
        CHECK_EQ(r.ssp, r.sr & M ? msp : isp);
    }
};

const uint32_t USP = 0x11119100, ISP = 0x22229200, MSP = 0x33339300;

// ---- SR ----

void testStatusRegister() {
    for (Model model : MODELS) {
        Machine m(model);
        CHECK_EQ(m.cpu.model() == model, true);
        for (uint32_t sr = 0; sr < 0x10000; sr++) {
            m.set((uint16_t)sr, USP, ISP, MSP);
            CHECK_EQ(m.registers().sr, sr & SR_BITS);
        }
        // By instructions, from a state without trace: MOVE, ANDI, ORI and EORI to SR
        for (uint32_t i = 0; i < 0x10000; i += 0x11) {
            const uint16_t ops[] = {0x46fc, 0x027c, 0x007c, 0x0a7c};
            const uint16_t old = (uint16_t)(S | (i & 0x100 ? M : 0) | (i * 5 & 0x71f));
            const uint32_t want[] = {i, old & i, old | i, old ^ i};
            for (int k = 0; k < 4; k++) {
                m.bus.put16(CODE, ops[k]);
                m.bus.put16(CODE + 2, i);
                m.set(old, USP, ISP, MSP);
                m.cpu.step();
                CHECK_EQ(m.registers().sr, want[k] & SR_BITS);
                CHECK_EQ(m.registers().pc, CODE + 4);
                m.checkStacks(USP, ISP, MSP);
            }
            m.bus.put16(CODE, 0x40c3); // MOVE SR,D3
            const uint16_t sr = (uint16_t)((i | S) & ~T1 & SR_BITS);
            m.set(sr, USP, ISP, MSP);
            m.cpu.step();
            CHECK_EQ(m.registers().d[3], 0xd0d00000 | sr);
            CHECK_EQ(m.registers().sr, sr);
        }
    }
}

// The 68000 and the 68010 have neither T0 nor M, and one supervisor stack
void testOlderModels() {
    const Model older[] = {Model::M68000, Model::M68010};
    for (Model model : older) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        Machine m(Model::M68020);
        CHECK_EQ(m.cpu.setModel(model), true);
        Registers r = m.registers();
        r.sr = 0xffff;
        r.usp = USP;
        r.ssp = ISP;
        r.pc = CODE;
        m.cpu.setRegisters(r);
        CHECK_EQ(m.registers().sr, 0xa71f);
        CHECK_EQ(m.registers().ssp, ISP);
        const ControlRegisters before = m.control();
        CHECK_EQ(before.isp | before.msp | before.cacr | before.caar, 0);
        for (int i = 0; i < 4; i++) {
            ControlRegisters c;
            if (model != Model::M68000) c.vbr = 0x100;
            (i == 0 ? c.cacr : i == 1 ? c.caar : i == 2 ? c.msp : c.isp) = 1;
            CHECK_EQ(m.cpu.setControlRegisters(c), false);
            CHECK_EQ(m.control().vbr, before.vbr);
        }
        CHECK_EQ(m.registers().ssp, ISP);
    }
}

// ---- Stack pointers ----

// Which one A7 is (PRM 1-11), as an operand and for a push, with the function code
void testActiveStack() {
    for (Model model : MODELS) {
        Machine m(model);
        const uint32_t mask = model == Model::M68020 ? 0xffffffff : 0xffffff;
        for (int k = 0; k < 4; k++) {
            const uint16_t sr = (uint16_t)((k & 1 ? S : 0) | (k & 2 ? M : 0));
            const uint32_t sp = !(k & 1) ? USP : k & 2 ? MSP : ISP;
            m.bus.put16(CODE, 0x200f);     // MOVE.L A7,D0
            m.bus.put16(CODE + 2, 0x3f01); // MOVE.W D1,-(A7)
            m.set(sr, USP, ISP, MSP);
            m.checkStacks(USP, ISP, MSP);
            m.cpu.step();
            CHECK_EQ(m.registers().d[0], sp);
            m.bus.count = 0;
            m.cpu.step();
            CHECK_EQ(m.bus.accessed((sp - 2) & mask, true, k & 1 ? 5 : 1), true);
            m.checkStacks(USP - (sp == USP ? 2 : 0), ISP - (sp == ISP ? 2 : 0), MSP - (sp == MSP ? 2 : 0));
        }
    }
}

// setRegisters() and setControlRegisters() in both orders: the later one wins
void testStackOrder() {
    for (int k = 0; k < 4; k++) {
        Machine m(Model::M68020);
        const uint16_t sr = (uint16_t)((k & 1 ? S : 0) | (k & 2 ? M : 0));
        m.set(sr, USP, ISP, MSP);
        Registers r = m.registers();
        r.ssp = 0x55559500;
        m.cpu.setRegisters(r);
        m.checkStacks(USP, k & 2 ? ISP : 0x55559500, k & 2 ? 0x55559500 : MSP);
        // With another M: ssp goes to the stack that the new M selects, and the other one stays
        r.sr = (uint16_t)(sr ^ M);
        r.ssp = 0x66669600;
        m.cpu.setRegisters(r);
        m.checkStacks(USP, k & 2 ? 0x66669600 : 0x55559500, k & 2 ? 0x55559500 : 0x66669600);
        ControlRegisters c = m.control();
        c.isp = ISP;
        c.msp = MSP;
        CHECK_EQ(m.cpu.setControlRegisters(c), true);
        m.checkStacks(USP, ISP, MSP);
    }
}

// Random programs that switch S and M, compared with a model of the three stack pointers. Between the instructions
// the state moves to another Cpu now and then, or the registers are set from outside. No trace bits
struct Step {
    uint16_t sr;
    uint32_t pc, usp, isp, msp, d0, a0, a1;
    int before; // 0 nothing, 1 loadState() on the other Cpu, 2 setRegisters(), 3 setControlRegisters()
};

class Program {
public:
    Step now;
    Step steps[400];
    int count = 0;

    Program(Bus& b, Random& r) : bus(b), rnd(r) {
        now = Step{(uint16_t)(S | (r.below(2) ? M : 0)), CODE, r.stack(), r.stack(), r.stack(), 0, 0, 0, 0};
        first = now;
        int traps = 0;
        for (int i = 0; i < 70; i++) {
            const bool super = now.sr & S;
            const uint32_t kind = rnd.below(super ? 8 : 4);
            const uint32_t value = rnd.next();
            switch (kind) {
            case 0: // MOVE.L A7,D0
                word(0x200f);
                now.d0 = sp();
                move(now.d0);
                done();
                break;
            case 1: { // LEA (d16,A7),A7
                const uint32_t d = (value & 0xfc) - 0x80;
                word(0x4fef);
                word(d);
                sp() += d;
                done();
                break;
            }
            case 2: // TRAP #n: a frame of format 0, M stays as it is (UM 2-3), and the vector leads to the next word
            case 3: {
                if (traps == 16) break;
                const uint32_t vector = 32 + (uint32_t)traps;
                word(0x4e40 + (uint32_t)traps++);
                bus.put32(vector * 4, now.pc);
                now.sr |= S;
                sp() -= 8;
                done();
                break;
            }
            case 4: { // MOVE, ANDI, ORI, EORI to SR
                const uint32_t v = value & ~(uint32_t)(T1 | T0), op = rnd.below(4);
                const uint16_t ops[] = {0x46fc, 0x027c, 0x007c, 0x0a7c};
                word(ops[op]);
                word(v);
                now.sr = (uint16_t)((op == 0 ? v : op == 1 ? now.sr & v : op == 2 ? now.sr | v : now.sr ^ v) & SR_BITS);
                done();
                break;
            }
            case 5: // MOVEA.L #,A0; MOVE A0,USP
                word(0x207c);
                now.a0 = rnd.stack();
                longWord(now.a0);
                done();
                word(0x4e60);
                now.usp = now.a0;
                done();
                break;
            case 6: // MOVE USP,A1
                word(0x4e69);
                now.a1 = now.usp;
                done();
                break;
            case 7: { // a frame of format 0, and RTE
                const uint32_t sr = value & SR_BITS & ~(uint32_t)(T1 | T0), back = now.pc + 4 + 6 + 4 + 2;
                word(0x3f3c);
                word(0x0080);
                sp() -= 2;
                move(0x00800000);
                done(true);
                word(0x2f3c);
                longWord(back);
                sp() -= 4;
                move(back);
                done(true);
                word(0x3f3c);
                word(sr);
                sp() -= 2;
                move(sr << 16);
                done(true);
                word(0x4e73);
                sp() += 8;
                now.sr = (uint16_t)sr;
                done();
                break;
            }
            }
        }
    }
    Step first;

private:
    Bus& bus;
    Random& rnd;

    uint32_t& sp() { return !(now.sr & S) ? now.usp : now.sr & M ? now.msp : now.isp; }
    void word(uint32_t w) {
        bus.put16(now.pc, w);
        now.pc += 2;
    }
    void longWord(uint32_t v) {
        word(v >> 16);
        word(v);
    }
    // The flags of a MOVE: v has the operand in its upper bits
    void move(uint32_t v) { now.sr = (uint16_t)((now.sr & ~0xf) | (v >> 31 ? 8 : 0) | (v ? 0 : 4)); }
    // frame: the stack must stay, as the next instruction uses it too
    void done(bool frame = false) {
        steps[count++] = now;
        now.before = 0;
        const uint32_t k = rnd.below(8);
        if (k == 0) now.before = 1;
        if (k == 1 && !frame) {
            // Sets SR too: M changes, and with it the stack that ssp goes to
            now.before = 2;
            if (rnd.below(2)) now.sr ^= M;
            now.usp = rnd.stack();
            (now.sr & M ? now.msp : now.isp) = rnd.stack();
        }
        if (k == 2 && !frame) {
            now.before = 3;
            now.isp = rnd.stack();
            now.msp = rnd.stack();
        }
        outside[count] = now;
    }

public:
    Step outside[401]; // the state after `before`, for step i
};

void testStackPrograms() {
    Random rnd;
    for (int n = 0; n < 600; n++) {
        const Model model = MODELS[n & 1];
        Machine m(model);
        m68k::Cpu other(&m.bus);
        const Program p(m.bus, rnd);
        m68k::Cpu* cpu = &m.cpu;
        m.set(p.first.sr, p.first.usp, p.first.isp, p.first.msp);
        Registers r = m.registers();
        r.d[0] = r.a[0] = r.a[1] = 0;
        cpu->setRegisters(r);
        const int failed = failures;
        for (int i = 0; i < p.count && failures == failed; i++) {
            const Step& o = p.outside[i];
            if (i > 0 && o.before == 1) {
                CpuState s;
                cpu->saveState(s);
                cpu = cpu == &other ? &m.cpu : &other;
                CHECK_EQ(cpu->loadState(s), true);
                CHECK_EQ(cpu->model() == model, true);
            }
            if (i > 0 && o.before == 2) {
                cpu->getRegisters(r);
                r.sr = o.sr;
                r.usp = o.usp;
                r.ssp = o.sr & M ? o.msp : o.isp;
                cpu->setRegisters(r);
            }
            if (i > 0 && o.before == 3) {
                ControlRegisters c;
                cpu->getControlRegisters(c);
                c.isp = o.isp;
                c.msp = o.msp;
                CHECK_EQ(cpu->setControlRegisters(c), true);
            }
            cpu->step();
            const Step& want = p.steps[i];
            ControlRegisters c;
            cpu->getRegisters(r);
            cpu->getControlRegisters(c);
            CHECK_EQ(r.pc, want.pc);
            CHECK_EQ(r.sr, want.sr);
            CHECK_EQ(r.usp, want.usp);
            CHECK_EQ(r.ssp, want.sr & M ? want.msp : want.isp);
            CHECK_EQ(c.isp, want.isp);
            CHECK_EQ(c.msp, want.msp);
            CHECK_EQ(r.d[0], want.d0);
            CHECK_EQ(r.a[0], want.a0);
            CHECK_EQ(r.a[1], want.a1);
            if (failures != failed)
                printf("  program %d, step %d, code %04x\n", n, i, m.bus.get16(i ? p.steps[i - 1].pc : CODE));
        }
    }
}

// ---- Exceptions: the saved SR has T0 and M, T1 and T0 are cleared, M stays (UM 2-3, 6-2, 6-5) ----

void testExceptions() {
    for (Model model : MODELS) {
        Machine m(model);
        const uint32_t vbr = 0x44440000, mask = model == Model::M68020 ? 0xffffffff : 0xffffff;
        ControlRegisters c = m.control();
        c.vbr = vbr;
        CHECK_EQ(m.cpu.setControlRegisters(c), true);
        m.bus.put16(CODE, 0x4afc); // ILLEGAL: not traced (UM 6-9)
        m.bus.put32(4 * 4, HANDLER);
        m.bus.put32(29 * 4, HANDLER + 0x100);
        for (uint32_t bits = 0; bits < 16; bits++) {
            if ((bits & 0xc) == 0xc) continue; // T1 and T0 both set: reserved (UM table 6-2)
            const uint16_t sr = (uint16_t)(bits << 12 | 0x0215), mode = (uint16_t)(sr & M);
            const uint32_t sp = (sr & M ? MSP : ISP) - 8;
            m.set(sr, USP, ISP, MSP);
            m.cpu.step();
            CHECK_EQ(m.registers().sr, S | mode | 0x0215);
            CHECK_EQ(m.registers().pc, HANDLER);
            m.checkStacks(USP, sr & M ? ISP : sp, sr & M ? sp : MSP);
            CHECK_EQ(m.bus.get16(sp), sr);
            CHECK_EQ(m.bus.get32(sp + 2), CODE);
            CHECK_EQ(m.bus.get16(sp + 6), 0x0010);
            CHECK_EQ(m.bus.accessed((vbr + 16) & mask, false, 5), true);
            CHECK_EQ(m.bus.accessed(sp & mask, true, 5), true);
            if (sr & M) continue; // an interrupt with M set makes two frames: a later step
            m.set(sr, USP, ISP, MSP);
            for (uint32_t i = 0; i < 8; i += 2) m.bus.put16(sp + i, 0xeeee); // not what the ILLEGAL left there
            m.cpu.setIPL(5);
            m.cpu.step();
            m.cpu.setIPL(0);
            CHECK_EQ(m.registers().sr, S | 0x0515);
            CHECK_EQ(m.registers().pc, HANDLER + 0x100);
            CHECK_EQ(m.bus.get16(sp), sr);
            CHECK_EQ(m.bus.get32(sp + 2), CODE);
            CHECK_EQ(m.bus.get16(sp + 6), 29 * 4);
            m.checkStacks(USP, sp, MSP);
        }
    }
}

// run(), and a bus error that ends the instruction. Its frame is a later step: only the SR, the stack that is used, and
// the vector (UM 6-4, 6-5)
class FaultBus : public Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint32_t bad = 0;
    uint16_t read16(uint32_t a, int fc) override {
        if (bad && a == bad) cpu->busError(a, false, fc);
        return Bus::read16(a, fc);
    }
};

void testRunAndBusError() {
    for (int k = 0; k < 4; k++) {
        const Model model = MODELS[k & 1];
        FaultBus bus;
        m68k::Cpu cpu(&bus);
        bus.cpu = &cpu;
        CHECK_EQ(cpu.setModel(model), true);
        const uint16_t sr = (uint16_t)(S | T0 | (k & 2 ? M : 0));
        bus.put32(8, HANDLER);
        for (uint32_t i = 0; i < 16; i += 2) bus.put16(CODE + i, 0x4e71);
        bus.put16(CODE + 16, 0x3010);   // MOVE.W (A0),D0
        bus.put32(HANDLER, 0x60fe60fe); // BRA to itself
        Registers r;
        memset(&r, 0, sizeof r);
        r.a[0] = 0x9000;
        r.usp = USP;
        r.ssp = k & 2 ? MSP : ISP;
        r.sr = sr;
        r.pc = CODE;
        r.prefetch[0] = r.prefetch[1] = 0x4e71;
        cpu.setRegisters(r);
        const uint64_t start = cpu.cycles();
        const int64_t used = cpu.run(1);
        CHECK_EQ(used >= 1, true);
        CHECK_EQ(cpu.cycles() - start == (uint64_t)used, true);
        cpu.getRegisters(r);
        CHECK_EQ(r.pc, CODE + 2); // one NOP, which is no change of flow and so not traced
        bus.bad = 0x9000;
        for (int i = 0; i < 8; i++) cpu.step();
        cpu.getRegisters(r);
        CHECK_EQ(r.pc, HANDLER);
        CHECK_EQ(r.sr, S | (k & 2 ? M : 0));
        CHECK_EQ(cpu.halted(), false);
        const uint32_t sp = k & 2 ? MSP : ISP;
        CHECK_EQ(r.ssp < sp && sp - r.ssp <= 92, true); // the largest frame has 46 words (UM 6-28)
        ControlRegisters c;
        cpu.getControlRegisters(c);
        CHECK_EQ(k & 2 ? c.isp : c.msp, 0);
        CHECK_EQ(r.usp, USP);
        CHECK_EQ(cpu.run(100) >= 100, true);
        cpu.getRegisters(r);
        CHECK_EQ(r.pc, HANDLER);
    }
}

// ---- Control registers ----

void checkControl(const ControlRegisters& got, const ControlRegisters& want) {
    CHECK_EQ(got.vbr, want.vbr);
    CHECK_EQ(got.sfc, want.sfc);
    CHECK_EQ(got.dfc, want.dfc);
    CHECK_EQ(got.cacr, want.cacr);
    CHECK_EQ(got.caar, want.caar);
    CHECK_EQ(got.msp, want.msp);
    CHECK_EQ(got.isp, want.isp);
}

ControlRegisters someControl() {
    ControlRegisters c;
    c.vbr = 0x89abcdef;
    c.sfc = 5;
    c.dfc = 6;
    c.cacr = 3;
    c.caar = 0xfedcba98;
    c.msp = 0x76543211;
    c.isp = 0x13579bdf;
    return c;
}

void testControlRegisters() {
    for (Model model : MODELS) {
        Machine m(model);
        const ControlRegisters all = someControl();
        CHECK_EQ(m.cpu.setControlRegisters(all), true);
        checkControl(m.control(), all);
        for (uint32_t i = 0; i < 64; i++) {
            ControlRegisters c = all;
            c.sfc = i & 7;
            c.dfc = i >> 3;
            CHECK_EQ(m.cpu.setControlRegisters(c), true);
            checkControl(m.control(), c);
        }
        CHECK_EQ(m.cpu.setControlRegisters(all), true);
        // Refused, and nothing changes
        for (int i = 0; i < 4; i++) {
            ControlRegisters c;
            (i & 1 ? c.dfc : c.sfc) = i & 2 ? 0x80000001 : 8;
            CHECK_EQ(m.cpu.setControlRegisters(c), false);
            checkControl(m.control(), all);
        }
        // CACR: only E and F read back; C and CE are commands, the rest is reserved (UM 4-3)
        for (int bit = 0; bit < 32; bit++) {
            ControlRegisters c = all;
            c.cacr = 1u << bit;
            CHECK_EQ(m.cpu.setControlRegisters(c), true);
            c.cacr &= 3;
            checkControl(m.control(), c);
        }
        // setRegisters() leaves the others alone
        CHECK_EQ(m.cpu.setControlRegisters(all), true);
        Registers r = m.registers();
        r.sr = S;
        r.ssp = ISP;
        m.cpu.setRegisters(r);
        ControlRegisters want = all;
        want.isp = ISP;
        checkControl(m.control(), want);
    }
}

// PRM 6-23: the codes of the registers. Another code is an illegal instruction
void testMovec() {
    const uint16_t codes[] = {0x000, 0x001, 0x002, 0x800, 0x801, 0x802, 0x803, 0x804};
    for (Model model : MODELS) {
        for (int master = 0; master < 2; master++) {
            Machine m(model);
            m.bus.put32(16, HANDLER);
            const uint16_t sr = (uint16_t)(S | (master ? M : 0));
            for (uint32_t code = 0; code < 0x1000; code++) {
                int which = -1;
                for (int i = 0; i < 8; i++)
                    if (codes[i] == code) which = i;
                for (int write = 0; write < 2; write++) {
                    m.bus.put16(CODE, 0x4e7a + (uint32_t)write);
                    m.bus.put16(CODE + 2, 0x3000 | code); // D3
                    ControlRegisters c;
                    c.vbr = 0;
                    c.sfc = 2; // not the low bits of the value that is written
                    c.dfc = 4;
                    c.cacr = 1;
                    c.caar = 0x5a5a5a5a;
                    CHECK_EQ(m.cpu.setControlRegisters(c), true);
                    m.set(sr, USP, ISP, MSP);
                    c = m.control();
                    m.cpu.step();
                    const Registers r = m.registers();
                    CHECK_EQ(r.pc, which < 0 ? HANDLER : CODE + 4);
                    if (which < 0) continue;
                    const uint32_t v = 0xd0d00003;
                    uint32_t usp = USP;
                    uint32_t* const at[] = {&c.sfc, &c.dfc, &c.cacr, &usp, &c.vbr, &c.caar, &c.msp, &c.isp};
                    CHECK_EQ(r.d[3], write ? v : *at[which]);
                    if (write) *at[which] = which < 2 ? v & 7 : which == 2 ? v & 3 : v;
                    checkControl(m.control(), c);
                    CHECK_EQ(r.usp, usp);
                }
            }
        }
    }
}

// MOVEC with an address register (bit 15 of the extension word), A7 with MSP and ISP both ways, and the 68020's codes
// in user mode. Written by the implementer of M10.1 after the review of #115 (PRM 6-23, UM 1-6: in supervisor mode A7
// is the stack pointer that M selects)
void testMovecAddress() {
    const uint16_t codes[] = {0x002, 0x802, 0x803, 0x804};
    for (Model model : MODELS) {
        for (int master = 0; master < 2; master++) {
            for (uint32_t k = 0; k < 4; k++) {
                for (uint32_t an = 1; an < 8; an += 6) { // A1 and A7
                    for (int write = 0; write < 2; write++) {
                        Machine m(model);
                        const uint32_t code = codes[k];
                        m.bus.put16(CODE, 0x4e7a + (uint32_t)write);
                        m.bus.put16(CODE + 2, 0x8000 | an << 12 | code);
                        const uint16_t sr = (uint16_t)(S | (master ? M : 0));
                        ControlRegisters c = m.control();
                        c.cacr = 2;
                        c.caar = 0x5a5a5a5a;
                        CHECK_EQ(m.cpu.setControlRegisters(c), true);
                        m.set(sr, USP, ISP, MSP);
                        const uint32_t active = master ? MSP : ISP;
                        const uint32_t before = an == 7 ? active : 0xa0a00000 + an * 2;
                        m.cpu.step();
                        const Registers r = m.registers();
                        const ControlRegisters got = m.control();
                        CHECK_EQ(r.pc, CODE + 4);
                        uint32_t msp = MSP, isp = ISP, cacr = 2, caar = 0x5a5a5a5a;
                        if (write) {
                            if (code == 0x002) cacr = before & 3;
                            if (code == 0x802) caar = before;
                            if (code == 0x803) msp = before;
                            if (code == 0x804) isp = before;
                            if (an == 1) CHECK_EQ(r.a[1], before);
                        } else {
                            const uint32_t v = code == 0x002 ? 2 : code == 0x802 ? 0x5a5a5a5a : code == 0x803 ? MSP : ISP;
                            if (an == 1) CHECK_EQ(r.a[1], v);
                            // MOVEC to A7 writes the active one of MSP / ISP
                            if (an == 7 && master) msp = v;
                            if (an == 7 && !master) isp = v;
                        }
                        CHECK_EQ(got.cacr, cacr);
                        CHECK_EQ(got.caar, caar);
                        m.checkStacks(USP, isp, msp);
                    }
                }
            }
            // User mode: a privilege violation (vector 8), nothing changes
            for (uint32_t k = 0; k < 4; k++) {
                for (int write = 0; write < 2; write++) {
                    Machine m(model);
                    m.bus.put32(32, HANDLER);
                    m.bus.put16(CODE, 0x4e7a + (uint32_t)write);
                    m.bus.put16(CODE + 2, 0x3000 | codes[k]);
                    m.set((uint16_t)(master ? M : 0), USP, ISP, MSP);
                    const ControlRegisters c = m.control();
                    m.cpu.step();
                    CHECK_EQ(m.registers().pc, HANDLER);
                    CHECK_EQ(m.registers().d[3], 0xd0d00003);
                    ControlRegisters want = c;
                    const uint32_t frame = 8; // format $0: the active SSP after the exception
                    if (master) want.msp -= frame;
                    else want.isp -= frame;
                    checkControl(m.control(), want);
                }
            }
        }
    }
}

// ---- Reset (UM 6-4) ----

void testReset() {
    for (Model model : MODELS) {
        for (uint32_t bits = 0; bits < 16; bits++) {
            Machine m(model);
            m.bus.put32(0, 0x7777a000);
            m.bus.put32(4, CODE);
            m.bus.put16(CODE, 0x4e71);
            ControlRegisters c = someControl();
            CHECK_EQ(m.cpu.setControlRegisters(c), true);
            m.set((uint16_t)(bits << 12 | 0x0010), USP, ISP, MSP);
            m.cpu.reset();
            CHECK_EQ(m.registers().sr & 0xff00, 0x2700); // the manual says nothing about the CCR
            CHECK_EQ(m.registers().pc, CODE);
            m.checkStacks(USP, 0x7777a000, MSP);
            c.vbr = 0; // SFC, DFC, CAAR, MSP and USP: not in the manual, the README says that they stay
            c.cacr = 0;
            c.isp = 0x7777a000;
            c.msp = MSP;
            checkControl(m.control(), c);
            for (uint32_t i = 0; i < 8; i++) CHECK_EQ(m.bus.accessed(i, false, 6), true);
            for (int i = 0; i < m.bus.count; i++) CHECK_EQ(m.bus.log[i].fc, 6);
            m.cpu.step();
            CHECK_EQ(m.registers().pc, CODE + 2);
        }
    }
}

// ---- Addresses: 32 bits, or 24 on the 68EC020 (UM 1-4 ff.); 32 on the 68030 (UM30 1-1), with translation off. The
// registers have 32 bits on all ----

void testAddresses() {
    const Model models[] = {Model::M68020, Model::M68EC020, Model::M68030};
    for (Model model : models) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        Machine m(model);
        const uint32_t mask = model == Model::M68EC020 ? 0xffffff : 0xffffffff;
        for (uint32_t bit = 24; bit < 32; bit++) {
            const uint32_t pc = CODE | 1u << bit, data = 0x9000 | 1u << bit;
            m.bus.put16(CODE, 0x3290);     // MOVE.W (A0),(A1)
            m.bus.put16(CODE + 2, 0x4ed2); // JMP (A2)
            m.bus.put16(CODE + 0x100, 0x4e71);
            m.set(S, USP, ISP, MSP, pc);
            Registers r = m.registers();
            r.a[0] = data;
            r.a[1] = data + 0x100;
            r.a[2] = pc + 0x100;
            m.cpu.setRegisters(r);
            m.bus.count = 0;
            m.cpu.step();
            CHECK_EQ(m.bus.accessed(data & mask, false, 5), true);
            CHECK_EQ(m.bus.accessed((data + 0x100) & mask, true, 5), true);
            CHECK_EQ(m.registers().a[0], data);
            CHECK_EQ(m.registers().pc, pc + 2);
            m.cpu.step();
            CHECK_EQ(m.registers().pc, pc + 0x100);
            CHECK_EQ(m.bus.accessed((pc + 0x100) & mask, false, 6), true);
            if (model == Model::M68EC020)
                for (int i = 0; i < m.bus.count; i++) CHECK_EQ(m.bus.log[i].addr >> 24, 0);
        }
    }
}

// Bytes and TAS, and the fast pages: those cover the first 16 MB, and what is above goes to the Bus (#33)
void testAccessSizes() {
    const uint16_t codes[] = {0x1290, 0x3290, 0x4ad0}; // MOVE.B (A0),(A1); MOVE.W (A0),(A1); TAS (A0)
    static uint8_t fast[0x10000];
    for (Model model : MODELS) {
        const bool full = model == Model::M68020;
        for (int k = 0; k < 6; k++) {
            const bool pages = k >= 3, tas = k % 3 == 2;
            for (uint32_t high = 0; high < 2; high++) {
                Machine m(model);
                const uint32_t from = (high ? 0x81000000 : 0) + 0x00459000, to = tas ? from : from + 0x100;
                const uint32_t mask = full ? 0xffffffff : 0xffffff;
                m.bus.put16(CODE, codes[k % 3]);
                m.bus.put16(0x9000, 0x1234);
                memset(fast, 0, sizeof fast);
                fast[0x9000] = 0x56;
                fast[0x9001] = 0x78;
                if (pages) m.cpu.setFastPage(true, 0x45, fast, fast);
                m.set(S, USP, ISP, MSP);
                Registers r = m.registers();
                r.a[0] = from;
                r.a[1] = to;
                m.cpu.setRegisters(r);
                m.bus.count = 0;
                m.cpu.step();
                const bool direct = pages && !tas && !(full && high); // TAS never uses the pages
                CHECK_EQ(m.bus.accessed(from & mask, false, 5), !direct);
                CHECK_EQ(m.bus.accessed(to & mask, true, 5), !direct);
                CHECK_EQ(m.bus.mem[to & 0xffff], direct ? 0 : tas ? 0x92 : 0x12);
                CHECK_EQ(fast[0x9100], direct ? 0x56 : 0);
                CHECK_EQ(fast[0x9101], direct && k % 3 == 1 ? 0x78 : 0);
                CHECK_EQ(m.registers().pc, CODE + 2);
            }
        }
    }
}

// ---- State ----

bool same(const CpuState& a, const CpuState& b) {
    return a.version == b.version && a.model == b.model && !memcmp(a.d, b.d, sizeof a.d) &&
           !memcmp(a.a, b.a, sizeof a.a) && a.inactiveSp == b.inactiveSp && a.pc == b.pc && a.sflag == b.sflag &&
           a.tflag == b.tflag && a.imask == b.imask && a.vbr == b.vbr && a.sfc == b.sfc && a.dfc == b.dfc &&
           a.t0flag == b.t0flag && a.mflag == b.mflag && a.otherSsp == b.otherSsp && a.cacr == b.cacr &&
           a.caar == b.caar && a.flagX == b.flagX && a.flagN == b.flagN && a.flagZ == b.flagZ && a.flagV == b.flagV &&
           a.flagC == b.flagC && a.cycles == b.cycles &&
           a.ird == b.ird && a.irc == b.irc && a.ipl == b.ipl && a.lastIpl == b.lastIpl &&
           a.nmiPending == b.nmiPending && a.halted == b.halted && a.stopped == b.stopped &&
           a.inGroup0 == b.inGroup0 && a.faultPc == b.faultPc && a.faultNotInstr == b.faultNotInstr &&
           a.noTrace == b.noTrace && a.inIack == b.inIack && a.curOp == b.curOp;
}

void checkRefused(m68k::Cpu& cpu, const CpuState& s, int line) {
    CpuState before, after;
    cpu.saveState(before);
    check("loadState() of a bad state", cpu.loadState(s), false, line);
    cpu.saveState(after);
    check("the state after a refused one", same(before, after), true, line);
}

void testState() {
    for (Model model : MODELS) {
        CpuState s;
        for (uint32_t bits = 0; bits < 16; bits++) {
            Machine from(model);
            CHECK_EQ(from.cpu.setControlRegisters(someControl()), true);
            from.set((uint16_t)(bits << 12 | 0x0513), USP, ISP, MSP);
            from.cpu.saveState(s);
            CHECK_EQ(s.version, CpuState::VERSION);
            CHECK_EQ(s.model == model, true);
            CHECK_EQ(s.t0flag, bits >> 2 & 1);
            CHECK_EQ(s.mflag, bits & 1);
            CHECK_EQ(s.a[7], !(bits & 2) ? USP : bits & 1 ? MSP : ISP);
            CHECK_EQ(s.inactiveSp, bits & 2 ? USP : bits & 1 ? MSP : ISP);
            CHECK_EQ(s.otherSsp, bits & 1 ? ISP : MSP);
            Bus bus;
            m68k::Cpu to(&bus); // a 68000 until loadState()
            CHECK_EQ(to.loadState(s), true);
            CHECK_EQ(to.model() == model, true);
            Registers a = from.registers(), b;
            ControlRegisters c;
            to.getRegisters(b);
            to.getControlRegisters(c);
            CHECK_EQ(memcmp(a.d, b.d, sizeof a.d) | memcmp(a.a, b.a, sizeof a.a), 0);
            CHECK_EQ(b.usp, a.usp);
            CHECK_EQ(b.ssp, a.ssp);
            CHECK_EQ(b.sr, a.sr);
            CHECK_EQ(b.pc, a.pc);
            checkControl(c, from.control());
            CpuState again;
            to.saveState(again);
            CHECK_EQ(same(s, again), true);
        }
        Machine m(model);
        CHECK_EQ(m.cpu.setControlRegisters(someControl()), true);
        CpuState bad = s;
        bad.version = 4; // 1.0.0 had no 68020
        checkRefused(m.cpu, bad, __LINE__);
        for (int bit = 2; bit < 32; bit++) {
            bad = s;
            bad.cacr = 1u << bit;
            checkRefused(m.cpu, bad, __LINE__);
        }
        bad = s;
        bad.sfc = 8;
        checkRefused(m.cpu, bad, __LINE__);
        bad = s;
        bad.dfc = 8;
        checkRefused(m.cpu, bad, __LINE__);
        // The older models refuse every field that only the 68020 has
        const Model older[] = {Model::M68000, Model::M68010};
        for (Model old : older) {
            if (!m68k::Cpu::modelAvailable(old)) continue;
            Machine o(Model::M68020);
            CHECK_EQ(o.cpu.setModel(old), true);
            CpuState good;
            o.cpu.saveState(good);
            // Version 4 did not have the fields: they count as 0, whatever they are
            bad = good;
            bad.version = 4;
            bad.t0flag = bad.mflag = true;
            bad.otherSsp = bad.cacr = bad.caar = 0xffffffff;
            CHECK_EQ(o.cpu.loadState(bad), true);
            CpuState again;
            o.cpu.saveState(again);
            CHECK_EQ(same(again, good), true);
            CHECK_EQ(good.t0flag || good.mflag || good.otherSsp || good.cacr || good.caar, false);
            for (int i = 0; i < 5; i++) {
                bad = good;
                if (i == 0) bad.t0flag = true;
                if (i == 1) bad.mflag = true;
                if (i == 2) bad.otherSsp = 2;
                if (i == 3) bad.cacr = 1;
                if (i == 4) bad.caar = 1;
                checkRefused(m.cpu, bad, __LINE__);
            }
            CHECK_EQ(m.cpu.model() == model, true);
        }
    }
}

// setModel(): what the header promises
void testSetModel() {
    const Model older[] = {Model::M68000, Model::M68010};
    for (uint32_t k = 0; k < 32; k++) {
        const Model old = older[k >> 4];
        if (!m68k::Cpu::modelAvailable(old)) continue;
        const uint16_t sr = (uint16_t)(k << 12 | 0x0304);
        const uint32_t ssp = sr & M ? MSP : ISP;
        Machine m(Model::M68020);
        CHECK_EQ(m.cpu.setControlRegisters(someControl()), true);
        m.set(sr, USP, ISP, MSP);
        const ControlRegisters all = m.control();
        // Between the 68020 and the 68EC020 nothing changes
        CHECK_EQ(m.cpu.setModel(Model::M68EC020), true);
        CHECK_EQ(m.registers().sr, sr);
        checkControl(m.control(), all);
        CHECK_EQ(m.cpu.setModel(Model::M68020), true);
        checkControl(m.control(), all);
        ControlRegisters left; // what the older model has
        if (old == Model::M68010) {
            left.vbr = all.vbr;
            left.sfc = all.sfc;
            left.dfc = all.dfc;
        }
        CHECK_EQ(m.cpu.setModel(old), true);
        CHECK_EQ(m.registers().sr, sr & ~(T0 | M));
        CHECK_EQ(m.registers().ssp, ssp);
        CHECK_EQ(m.registers().usp, USP);
        checkControl(m.control(), left);
        // And back: the 68020 starts in the interrupt mode, with nothing left of the registers that were cleared
        CHECK_EQ(m.cpu.setModel(Model::M68020), true);
        CHECK_EQ(m.registers().sr, sr & ~(T0 | M));
        m.checkStacks(USP, ssp, 0);
        left.isp = ssp;
        checkControl(m.control(), left);
    }
}

struct Group {
    const char* name;
    void (*run)();
};
const Group kGroups[] = {{"testStatusRegister", testStatusRegister},
                         {"testOlderModels", testOlderModels},
                         {"testActiveStack", testActiveStack},
                         {"testStackOrder", testStackOrder},
                         {"testStackPrograms", testStackPrograms},
                         {"testExceptions", testExceptions},
                         {"testRunAndBusError", testRunAndBusError},
                         {"testControlRegisters", testControlRegisters},
                         {"testMovec", testMovec},
                         {"testMovecAddress", testMovecAddress},
                         {"testReset", testReset},
                         {"testAddresses", testAddresses},
                         {"testAccessSizes", testAccessSizes},
                         {"testState", testState},
                         {"testSetModel", testSetModel}};

// Remove a line when the core has it
const char* const kPending[] = {
    nullptr, // none at the moment (an array can't be empty)
};

bool pending(const char* name) {
    for (const char* p : kPending)
        if (p && !strcmp(p, name)) return true;
    return false;
}

} // namespace

// [--all | GROUP ...]
int main(int argc, char** argv) {
    const bool all = argc > 1 && !strcmp(argv[1], "--all");
    for (int i = 1; i < argc && !all; i++) {
        bool known = false;
        for (const Group& g : kGroups) known = known || !strcmp(argv[i], g.name);
        if (known) continue;
        printf("unknown group: %s\n", argv[i]);
        return 2;
    }
    int total = 0;
    for (const Group& g : kGroups) {
        bool chosen = all || (argc < 2 && !pending(g.name));
        for (int i = 1; i < argc; i++) chosen = chosen || !strcmp(argv[i], g.name);
        if (!chosen) {
            if (argc < 2) printf("pending: %s\n", g.name);
            continue;
        }
        failures = 0;
        g.run();
        printf("%s: %s (%d failures)\n", failures ? "FAIL" : "PASS", g.name, failures);
        total += failures;
    }
    return total ? 1 : 0;
}
