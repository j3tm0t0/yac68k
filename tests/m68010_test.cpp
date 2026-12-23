// The MC68010 so far (M9.1): choosing the model, VBR / SFC / DFC, the format $0 exception frame, and RTE with the
// format word. Only in builds with the 68010 (CMake option YAC68K_WITH_68010).
//
// Expected values: M68000 Family Programmer's Reference Manual (RTE; Table 1-1 and section 1.3.3 for VBR / SFC / DFC;
// Figure B-3 for the format $0 frame) and the M68000 User's Manual, section 6 (vectors at VBR + 4 * vector, the
// 68010 stack frames, reset sets VBR to 0). Where the manuals leave a choice open (order of the frame writes and of
// the RTE reads, the stacked PC of a format error), the test checks only the documented results.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

const uint32_t CODE = 0x1000;
const uint32_t SSP = 0x8000;

// 64 KB mirrored through the 24-bit space; NOP everywhere
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    Mem() {
        for (uint32_t a = 0; a < sizeof m; a += 2) w16(a, 0x4e71);
    }
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int) override { return r16(a); }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override { w16(a, v); }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    // Vectors 2..255 at base point to handler(v) = 0x4000 + 0x10 * v
    void vectors(uint32_t base) {
        for (uint32_t v = 2; v < 256; v++) w32(base + v * 4, handler((int)v));
    }
    static uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }
};

m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Registers for a start at CODE in supervisor mode with SR = sr
m68k::Registers startRegs(const Mem& mem, uint16_t sr) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111111u * (uint32_t)i;
    r.usp = 0x7000;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = mem.r16(CODE);
    r.prefetch[1] = mem.r16(CODE + 2);
    return r;
}

m68k::ControlRegisters ctrl(const m68k::Cpu& cpu) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    return c;
}

void setControl(m68k::Cpu& cpu, uint32_t vbr, uint32_t sfc = 0, uint32_t dfc = 0) {
    m68k::ControlRegisters c;
    c.vbr = vbr;
    c.sfc = sfc;
    c.dfc = dfc;
    CHECK_EQ(cpu.setControlRegisters(c), true);
}

bool sameExceptModel(m68k::CpuState a, m68k::CpuState b) {
    a.model = b.model;
    return memcmp(&a, &b, sizeof a) == 0;
}

// setModel() keeps the whole state: registers, cycle counter, interrupt level, fast pages; and back
void testSetModelKeepsState() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    static uint8_t page[0x10000];
    for (uint32_t a = 0; a < sizeof page; a += 2) page[a] = 0x4e, page[a + 1] = 0x71; // NOP
    cpu.setFastPage(true, 0x20, page, page);
    m68k::Registers r = startRegs(mem, 0x2700);
    r.pc = 0x200000; // in the fast page
    r.prefetch[0] = r.prefetch[1] = 0x4e71;
    cpu.setRegisters(r);
    cpu.setIPL(2);
    cpu.setCycles(12345);
    m68k::CpuState before, after;
    memset(&before, 0, sizeof before);
    memset(&after, 0, sizeof after);
    cpu.saveState(before);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    CHECK_EQ(cpu.model() == m68k::Model::M68010, true);
    cpu.saveState(after);
    CHECK_EQ(after.model == m68k::Model::M68010, true);
    CHECK_EQ(sameExceptModel(after, before), true);
    // The fast page is still mapped: NOPs from it, without a bus access (the Bus has NOPs too, so check the PC)
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(regs(cpu).pc, 0x200002u);
    memset(&before, 0, sizeof before);
    cpu.saveState(before);
    CHECK_EQ(cpu.setModel(m68k::Model::M68000), true);
    memset(&after, 0, sizeof after);
    cpu.saveState(after);
    CHECK_EQ(after.model == m68k::Model::M68000, true);
    CHECK_EQ(sameExceptModel(after, before), true);
    cpu.clearFastPages();
}

// loadState() switches to the state's model; a rejected state changes nothing, the model included
void testLoadStateSwitchesModel() {
    static Mem mem;
    static m68k::Cpu cpu010(&mem), cpu(&mem);
    CHECK_EQ(cpu010.setModel(m68k::Model::M68010), true);
    cpu010.setRegisters(startRegs(mem, 0x2700));
    setControl(cpu010, 0x3000);
    m68k::CpuState s;
    cpu010.saveState(s);
    CHECK_EQ(s.vbr, 0x3000u);
    m68k::CpuState bad = s;
    bad.imask = 8;
    CHECK_EQ(cpu.loadState(bad), false);
    CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(cpu.model() == m68k::Model::M68010, true);
    CHECK_EQ(ctrl(cpu).vbr, 0x3000u);
    // And back to the 68000 with a 68000 state
    m68k::Cpu cpu000(&mem);
    m68k::CpuState s000;
    cpu000.saveState(s000);
    CHECK_EQ(cpu.loadState(s000), true);
    CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    CHECK_EQ(ctrl(cpu).vbr, 0u);
}

// The control registers: VBR is 32 bits, SFC and DFC 0-7; a value above 7 is refused and changes nothing.
// setRegisters() does not touch them. The 68000 has none
void testControlRegisters() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    m68k::ControlRegisters c;
    c.vbr = 0x12345678;
    c.sfc = 5;
    c.dfc = 6;
    CHECK_EQ(cpu.setControlRegisters(c), false); // a 68000
    CHECK_EQ(ctrl(cpu).vbr, 0u);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    CHECK_EQ(cpu.setControlRegisters(c), true);
    CHECK_EQ(ctrl(cpu).vbr, 0x12345678u);
    CHECK_EQ(ctrl(cpu).sfc, 5u);
    CHECK_EQ(ctrl(cpu).dfc, 6u);
    m68k::ControlRegisters bad = c;
    bad.vbr = 0;
    bad.sfc = 8;
    CHECK_EQ(cpu.setControlRegisters(bad), false);
    bad.sfc = 7;
    bad.dfc = 8;
    CHECK_EQ(cpu.setControlRegisters(bad), false);
    CHECK_EQ(ctrl(cpu).vbr, 0x12345678u); // unchanged
    CHECK_EQ(ctrl(cpu).sfc, 5u);
    bad.dfc = 7;
    CHECK_EQ(cpu.setControlRegisters(bad), true);
    CHECK_EQ(ctrl(cpu).sfc, 7u);
    CHECK_EQ(ctrl(cpu).dfc, 7u);
    cpu.setRegisters(startRegs(mem, 0x2700));
    CHECK_EQ(ctrl(cpu).sfc, 7u);
    // A 68010 state with them round-trips through saveState() / loadState()
    setControl(cpu, 0x40000, 3, 4);
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK_EQ(s.vbr, 0x40000u);
    CHECK_EQ(s.sfc, 3u);
    CHECK_EQ(s.dfc, 4u);
    s.sfc = 7;
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(ctrl(cpu).sfc, 7u);
    s.dfc = 8;
    CHECK_EQ(cpu.loadState(s), false);
}

// Switching to the 68000 clears the control registers, so that its state can be loaded again
void testSwitchTo68000ClearsControl() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    cpu.setRegisters(startRegs(mem, 0x2700));
    setControl(cpu, 0x3000, 1, 2);
    CHECK_EQ(cpu.setModel(m68k::Model::M68000), true);
    CHECK_EQ(ctrl(cpu).vbr, 0u);
    CHECK_EQ(ctrl(cpu).sfc, 0u);
    CHECK_EQ(ctrl(cpu).dfc, 0u);
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK_EQ(cpu.loadState(s), true);
}

// reset() sets VBR to 0 and reads the vectors from address 0; SFC and DFC keep their values
void testReset() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    cpu.setRegisters(startRegs(mem, 0x2700));
    setControl(cpu, 0x3000, 1, 2);
    mem.w32(0, SSP);
    mem.w32(4, CODE);
    mem.w32(0x3000, 0x6000); // the "vectors" at VBR must not be used
    mem.w32(0x3004, 0x2000);
    cpu.reset();
    CHECK_EQ(ctrl(cpu).vbr, 0u);
    CHECK_EQ(regs(cpu).pc, CODE);
    CHECK_EQ(regs(cpu).ssp, SSP);
    CHECK_EQ(ctrl(cpu).sfc, 1u);
    CHECK_EQ(ctrl(cpu).dfc, 2u);
}

// Checks the format $0 frame at SP: SR, PC, format word ($0, offset 4 * vector)
void checkFrame0(const Mem& mem, uint32_t sp, uint16_t sr, uint32_t pc, int vector) {
    CHECK_EQ(mem.r16(sp), sr);
    CHECK_EQ(mem.r32(sp + 2), pc);
    CHECK_EQ(mem.r16(sp + 6), (uint16_t)(vector * 4));
}

// TRAP, an illegal instruction and an interrupt: the vector is read at VBR + 4 * vector, and the frame has 4 words
void testFormat0Frames() {
    const uint32_t vbr = 0x2000;
    {
        static Mem mem;
        static m68k::Cpu cpu(&mem);
        mem.vectors(vbr);
        mem.w16(CODE, 0x4e43); // TRAP #3
        CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
        cpu.setRegisters(startRegs(mem, 0x2700));
        setControl(cpu, vbr);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(35));
        CHECK_EQ(regs(cpu).ssp, SSP - 8);
        checkFrame0(mem, SSP - 8, 0x2700, CODE + 2, 35);
    }
    {
        static Mem mem;
        static m68k::Cpu cpu(&mem);
        mem.vectors(vbr);
        mem.w16(CODE, 0x4afc); // ILLEGAL
        CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
        cpu.setRegisters(startRegs(mem, 0x2704));
        setControl(cpu, vbr);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(4));
        checkFrame0(mem, SSP - 8, 0x2704, CODE, 4);
    }
    {
        static Mem mem;
        static m68k::Cpu cpu(&mem);
        mem.vectors(vbr);
        CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
        cpu.setRegisters(startRegs(mem, 0x2000));
        setControl(cpu, vbr);
        cpu.setIPL(3);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(27)); // autovector of level 3
        CHECK_EQ((regs(cpu).sr >> 8) & 7, 3u);
        checkFrame0(mem, SSP - 8, 0x2000, CODE, 27);
    }
}

// RTE: format $0 restores SR and PC and removes 4 words. Another format takes the format error exception
// (vector 14) and leaves the frame and SP as they were before the new frame
void testRte() {
    const uint32_t vbr = 0x2000;
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.vectors(vbr);
    mem.w16(CODE, 0x4e73); // RTE
    const uint32_t sp = 0x7f00;
    mem.w16(sp, 0x0004);   // SR: user mode, Z
    mem.w32(sp + 2, 0x1234);
    mem.w16(sp + 6, 0x0000 | 32 * 4);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    m68k::Registers r = startRegs(mem, 0x2700);
    r.ssp = sp;
    cpu.setRegisters(r);
    setControl(cpu, vbr);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, 0x1234u);
    CHECK_EQ(regs(cpu).sr, 0x0004u);
    CHECK_EQ(regs(cpu).ssp, sp + 8);

    for (uint16_t format : {0x1000, 0x8000, 0xf000}) {
        mem.w16(sp + 6, (uint16_t)(format | 32 * 4));
        cpu.setRegisters(r);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(14));
        CHECK_EQ(regs(cpu).ssp, sp - 8); // the format error's frame, below the old frame
        CHECK_EQ(mem.r16(sp - 8 + 6), 14 * 4);
        CHECK_EQ(mem.r16(sp + 6), (uint16_t)(format | 32 * 4)); // the old frame is unchanged
        CHECK_EQ(mem.r32(sp + 2), 0x1234u);
    }
}

// A bus error on the 68010: from step() and from run(), the vector is read at VBR. (The frame is still the 68000's
// until M9.6: only the vector, the PC and the size of the frame are checked)
class BusErrorMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    uint16_t read16(uint32_t a, int fc) override {
        if ((a & 0xffff) == 0x3000) cpu->busError(a, false, fc);
        return Mem::read16(a, fc);
    }
};

void testBusError() {
    const uint32_t vbr = 0x2000;
    static BusErrorMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    mem.vectors(vbr);
    mem.w16(CODE, 0x3238); // MOVE.W $3000.W,D1
    mem.w16(CODE + 2, 0x3000);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    setControl(cpu, vbr);
    cpu.setRegisters(startRegs(mem, 0x2700));
    // Until the format $8 frame (M9.6), a bus error pushes the 68000's 7-word frame on the 68010 too
    CHECK_EQ(cpu.step() > 0, true);
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, SSP - 14);
    cpu.setRegisters(startRegs(mem, 0x2700));
    CHECK_EQ(cpu.run(1) > 0, true);
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, SSP - 14);
}

// run() on the 68010 when the cycle counter is about to wrap (the loop that compares the elapsed cycles)
void testRunNearWrap() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    cpu.setRegisters(startRegs(mem, 0x2700)); // NOPs
    cpu.setCycles(~(uint64_t)0 - 5);
    CHECK_EQ(cpu.run(12), 12);
    CHECK_EQ(cpu.cycles(), (uint64_t)6); // wrapped: 2^64 - 6 + 12
    CHECK_EQ(regs(cpu).pc, CODE + 6);
}

// The 68000 keeps its 3-word frame and reads the vectors from address 0
void testM68000Unchanged() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.vectors(0);
    mem.w16(CODE, 0x4e43); // TRAP #3
    cpu.setRegisters(startRegs(mem, 0x2700));
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(35));
    CHECK_EQ(regs(cpu).ssp, SSP - 6);
}

} // namespace

int main() {
    testSetModelKeepsState();
    testLoadStateSwitchesModel();
    testControlRegisters();
    testSwitchTo68000ClearsControl();
    testReset();
    testFormat0Frames();
    testRte();
    testBusError();
    testRunNearWrap();
    testM68000Unchanged();
    printf(failures ? "FAILED (%d failures)\n" : "PASSED (%d failures)\n", failures);
    return failures ? 1 : 0;
}
