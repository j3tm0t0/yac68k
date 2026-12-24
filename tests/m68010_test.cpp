// The MC68010 so far: choosing the model, VBR / SFC / DFC, the format $0 exception frame, RTE with the format word
// (M9.1), MOVEC, RTD, MOVE from CCR and the privileged MOVE from SR (M9.2), MOVES and CPU space (M9.3). Only in builds
// with the 68010 (CMake option YAC68K_WITH_68010).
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
const uint32_t F8 = SSP - 58; // a format $8 frame (bus and address error) on the empty stack

// 64 KB mirrored through the 24-bit space; NOP everywhere. CPU space (function code 7) is another 64 KB
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    uint8_t cpuSpace[0x10000];
    // CPU space: the default of Bus (a bus error), or a bus error at the given call (0: the first) after clearLog()
    bool cpuSpaceDefault = false;
    int cpuSpaceFailAt = -1;
    int cpuSpaceCalls = 0;
    Mem() {
        for (uint32_t a = 0; a < sizeof m; a += 2) w16(a, 0x4e71);
        for (uint32_t a = 0; a < sizeof cpuSpace; a++) cpuSpace[a] = (uint8_t)(a * 7 + 3);
    }
    // The bus cycles since clearLog() (the first 64)
    struct Access {
        uint32_t addr;
        bool write;
        int fc;
        int size; // bytes
        uint32_t value;
    };
    Access log[64];
    int count = 0;
    void clearLog() { count = cpuSpaceCalls = 0; }
    void note(uint32_t a, bool write, int fc = -1, int size = 2, uint32_t value = 0) {
        if (count < 64) log[count] = Access{a & 0xffffff, write, fc, size, value};
        count++;
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        if (cpuSpaceDefault) return Bus::cpuSpaceRead(a, size, v);
        v = size == 1 ? cpuSpace[a & 0xffff] : (uint32_t)(cpuSpace[a & 0xffff] << 8 | cpuSpace[(a + 1) & 0xffff]);
        note(a, false, 7, size, v);
        return cpuSpaceCalls++ != cpuSpaceFailAt;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        if (cpuSpaceDefault) return Bus::cpuSpaceWrite(a, size, v);
        note(a, true, 7, size, v);
        if (cpuSpaceCalls++ == cpuSpaceFailAt) return false;
        if (size == 1) {
            cpuSpace[a & 0xffff] = (uint8_t)v;
        } else {
            cpuSpace[a & 0xffff] = (uint8_t)(v >> 8);
            cpuSpace[(a + 1) & 0xffff] = (uint8_t)v;
        }
        return true;
    }
    int writes() const {
        int n = 0;
        for (int i = 0; i < count && i < 64; i++) n += log[i].write;
        return n;
    }
    bool readAt(uint32_t a) const {
        for (int i = 0; i < count && i < 64; i++)
            if (!log[i].write && log[i].addr == (a & 0xffffff)) return true;
        return false;
    }
    uint8_t read8(uint32_t a, int fc) override {
        note(a, false, fc, 1, m[a & 0xffff]);
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        note(a, false, fc, 2, r16(a));
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        note(a, true, fc, 1, v);
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        note(a, true, fc, 2, v);
        w16(a, v);
    }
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
    // The format $8 frame, 29 words. The extension word fetched, the failed read, and 126 cycles (UM Table 9-19)
    CHECK_EQ(cpu.step(), 4 + 4 + 126);
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, F8);
    cpu.setRegisters(startRegs(mem, 0x2700));
    CHECK_EQ(cpu.run(1) > 0, true);
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, F8);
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

// ---------------------------------------------------------------- M9.2: MOVEC, RTD, MOVE from CCR, MOVE from SR

// A 68010 at CODE with the given code, SR and VBR = 0; vectors at 0
void start010(m68k::Cpu& cpu, Mem& mem, uint16_t sr, std::initializer_list<uint16_t> code) {
    mem.vectors(0);
    uint32_t a = CODE;
    for (uint16_t w : code) {
        mem.w16(a, w);
        a += 2;
    }
    mem.w16(a, 0x4e71);
    mem.w16(a + 2, 0x4e71);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    cpu.setRegisters(startRegs(mem, sr));
    setControl(cpu, 0);
    mem.clearLog();
}

// MOVEC (PRM 6-22): SFC $000, DFC $001, USP $800, VBR $801, to and from every general register. SFC and DFC keep the
// low 3 bits. Cycles and bus cycles from UM Table 9-18: 12(2/0) to the control register, 10(2/0) from it
void testMovec() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint16_t kCodes[] = {0x000, 0x001, 0x800, 0x801};
    const uint32_t value = 0x89abcdef;
    for (uint16_t code : kCodes) {
        for (int reg = 0; reg < 16; reg++) {
            const uint16_t ext = (uint16_t)(reg << 12 | code);
            // Rn to the control register
            start010(cpu, mem, 0x2700, {0x4e7b, ext});
            m68k::Registers r = regs(cpu);
            if (reg < 8) r.d[reg] = value;
            else if (reg < 15) r.a[reg - 8] = value;
            else r.ssp = value; // A7 in supervisor mode
            cpu.setRegisters(r);
            mem.clearLog();
            CHECK_EQ(cpu.step(), 12);
            CHECK_EQ(mem.count, 2);
            CHECK_EQ(mem.writes(), 0);
            m68k::Registers after = regs(cpu);
            m68k::ControlRegisters c = ctrl(cpu);
            CHECK_EQ(after.pc, CODE + 4);
            CHECK_EQ(c.sfc, code == 0x000 ? (value & 7) : 0u);
            CHECK_EQ(c.dfc, code == 0x001 ? (value & 7) : 0u);
            CHECK_EQ(c.vbr, code == 0x801 ? value : 0u);
            CHECK_EQ(after.usp, code == 0x800 ? value : r.usp);
            CHECK_EQ(after.sr, 0x2700u); // flags unchanged

            // The control register to Rn
            start010(cpu, mem, 0x271f, {0x4e7a, ext});
            setControl(cpu, 0x00123456, 5, 2);
            r = regs(cpu);
            r.usp = 0x00654320;
            cpu.setRegisters(r);
            mem.clearLog();
            CHECK_EQ(cpu.step(), 10);
            CHECK_EQ(mem.count, 2);
            after = regs(cpu);
            const uint32_t want = code == 0x000 ? 5 : code == 0x001 ? 2 : code == 0x800 ? 0x00654320 : 0x00123456;
            CHECK_EQ(reg < 8 ? after.d[reg] : reg < 15 ? after.a[reg - 8] : after.ssp, want);
            CHECK_EQ(after.sr, 0x271fu);
            CHECK_EQ(after.pc, CODE + 4);
        }
    }
}

// MOVEC with another control register code: the illegal instruction exception, with the address of the MOVEC stacked
// (chosen: the manuals do not say). In user mode, MOVEC is a privilege violation whatever the code (chosen order)
void testMovecIllegal() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint16_t kBad[] = {0x002, 0x003, 0x7ff, 0x802, 0x803, 0xfff};
    for (uint16_t code : kBad) {
        for (uint16_t op : {0x4e7a, 0x4e7b}) {
            start010(cpu, mem, 0xa700, {op, (uint16_t)(0x1000 | code)}); // T set: no trace after it
            int cycles = cpu.step();
            CHECK_EQ(regs(cpu).pc, Mem::handler(4));
            CHECK_EQ(regs(cpu).ssp, SSP - 8);
            checkFrame0(mem, SSP - 8, 0xa700, CODE, 4);
            CHECK_EQ(cycles <= 46, true); // UM Table 9-19: 46 at most
            CHECK_EQ(cycles, 38);         // here (a choice): no bus cycle before the exception, as ILLEGAL
            CHECK_EQ(mem.readAt(CODE + 4), false);
            CHECK_EQ(regs(cpu).d[1], 0x11111111u);
            CHECK_EQ(ctrl(cpu).vbr, 0u);

            start010(cpu, mem, 0x0000, {op, (uint16_t)(0x1000 | code)});
            cpu.step();
            CHECK_EQ(regs(cpu).pc, Mem::handler(8));
            checkFrame0(mem, SSP - 8, 0x0000, CODE, 8);
        }
    }
    start010(cpu, mem, 0x0000, {0x4e7b, 0x1801}); // MOVEC D1,VBR in user mode (D1 = $11111111)
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(8));
    CHECK_EQ(ctrl(cpu).vbr, 0u);
}

// RTD #d (PRM 4-166): PC from the stack, then SP += 4 + d. 16(4/0) (UM Table 9-18). Not privileged: A7 is the USP in
// user mode
void testRtd() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint16_t kDisp[] = {0, 2, 0x10, 0x7ffe, 0x8000, 0xfffc};
    for (int user = 0; user < 2; user++) {
        for (uint16_t d : kDisp) {
            start010(cpu, mem, user ? 0x001f : 0x2700, {0x4e74, d});
            m68k::Registers r = regs(cpu);
            uint32_t& sp = user ? r.usp : r.ssp;
            sp -= 4;
            mem.w32(sp, CODE + 0x200);
            cpu.setRegisters(r);
            mem.clearLog();
            CHECK_EQ(cpu.step(), 16);
            CHECK_EQ(mem.count, 4);
            m68k::Registers after = regs(cpu);
            CHECK_EQ(after.pc, CODE + 0x200);
            CHECK_EQ(user ? after.usp : after.ssp, sp + 4 + (uint32_t)(int32_t)(int16_t)d);
            CHECK_EQ(user ? after.ssp : after.usp, user ? r.ssp : r.usp);
            CHECK_EQ(after.sr, r.sr);
        }
    }
    // An odd return address: address error, as for RTS
    start010(cpu, mem, 0x2700, {0x4e74, 0});
    m68k::Registers r = regs(cpu);
    r.ssp -= 4;
    mem.w32(r.ssp, CODE + 0x201);
    cpu.setRegisters(r);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
}

// MOVE from CCR (PRM 4-121): the CCR zero-extended to a word, also in user mode; the operand is written without a read
// before. MOVE from SR is privileged on the 68010 (PRM 6-17) and gives all of SR. Cycles: 4(1/0) to Dn, 8(1/1) plus
// the "no fetch" column of UM Table 9-1 to memory
void testMoveFromCcrSr() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint32_t RESULT = 0x3000;
    for (int super = 0; super < 2; super++) {
        for (uint16_t ccr = 0; ccr < 32; ccr++) {
            const uint16_t sr = (uint16_t)(ccr | (super ? 0x2300 : 0));
            start010(cpu, mem, sr, {0x42c0}); // MOVE CCR,D0
            CHECK_EQ(cpu.step(), 4);
            CHECK_EQ(regs(cpu).d[0], 0u | ccr); // D0 was 0
            CHECK_EQ(regs(cpu).sr, sr);
            start010(cpu, mem, sr, {0x42c1}); // MOVE CCR,D1: the upper word stays
            cpu.step();
            CHECK_EQ(regs(cpu).d[1], 0x11110000u | ccr);
            start010(cpu, mem, sr, {0x40c1}); // MOVE SR,D1
            cpu.step();
            if (super) {
                CHECK_EQ(regs(cpu).d[1], 0x11110000u | sr);
                CHECK_EQ(regs(cpu).pc, CODE + 2);
            } else {
                CHECK_EQ(regs(cpu).pc, Mem::handler(8));
                checkFrame0(mem, SSP - 8, sr, CODE, 8);
                CHECK_EQ(regs(cpu).d[1], 0x11111111u);
            }
        }
    }
    // To memory, every mode, without reading the operand. A0 = RESULT, D2 = 0x10 (index). In user mode MOVE from CCR
    // is the same, and MOVE from SR is a privilege violation before the address calculation (A0 is not changed)
    struct Case {
        uint16_t op, ext[2];
        int words, cycles;
        uint32_t addr;
        uint32_t a0; // A0 afterwards
    };
    const Case kCases[] = {
        {0x42d0, {0, 0}, 0, 10, RESULT, RESULT},                    // (A0)
        {0x42d8, {0, 0}, 0, 12, RESULT, RESULT + 2},                // (A0)+
        {0x42e0, {0, 0}, 0, 12, RESULT - 2, RESULT - 2},            // -(A0)
        {0x42e8, {0x0040, 0}, 1, 12, RESULT + 0x40, RESULT},        // (d16,A0)
        {0x42f0, {0x2006, 0}, 1, 16, RESULT + 0x16, RESULT},        // (6,A0,D2.W)
        {0x42f8, {0x3100, 0}, 1, 12, 0x3100, RESULT},               // (xxx).W
        {0x42f9, {0x0000, 0x3200}, 2, 16, 0x3200, RESULT},          // (xxx).L
    };
    for (const Case& c : kCases) {
        for (int k = 0; k < 4; k++) {
            const int sr = k & 1;
            const uint16_t start = (k & 2) ? 0x0015 : 0x2715; // user mode, supervisor mode
            const uint16_t op = (uint16_t)(sr ? c.op - 0x0200 : c.op); // MOVE from SR: $40xx
            if (c.words == 0) start010(cpu, mem, start, {op});
            else if (c.words == 1) start010(cpu, mem, start, {op, c.ext[0]});
            else start010(cpu, mem, start, {op, c.ext[0], c.ext[1]});
            m68k::Registers r = regs(cpu);
            r.a[0] = RESULT;
            r.d[2] = 0x10;
            cpu.setRegisters(r);
            mem.w16(c.addr, 0xffff);
            mem.clearLog();
            if (sr && (k & 2)) {
                cpu.step();
                CHECK_EQ(regs(cpu).pc, Mem::handler(8));
                CHECK_EQ(regs(cpu).a[0], RESULT);
                CHECK_EQ(mem.r16(c.addr), 0xffffu);
                continue;
            }
            CHECK_EQ(cpu.step(), c.cycles);
            CHECK_EQ(mem.r16(c.addr), sr ? 0x2715u : 0x15u);
            CHECK_EQ(mem.readAt(c.addr), false);
            CHECK_EQ(mem.writes(), 1);
            CHECK_EQ(mem.count, 2 + c.words);
            CHECK_EQ(regs(cpu).a[0], c.a0);
            CHECK_EQ(regs(cpu).pc, CODE + 2 + 2 * (uint32_t)c.words);
        }
    }
}

// ---------------------------------------------------------------- M9.3: MOVES and CPU space

const uint32_t DATA = 0x3000;

// MOVES (PRM 6-24) in each size and direction, with each function code and each general register. The operand cycles
// carry DFC (writes) or SFC (reads), never use the fast pages (here: pages with other data for every address, in
// both modes), and function code 7 goes to the CPU space functions of the Bus. A byte or word into An is
// sign-extended; into Dn only the low bits change. MOVES 8(A6): 20 cycles for a byte or word, 24 for a long word
// (UM Table 9-16)
void testMoves() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    static uint8_t page[0x10000];
    for (int size = 0; size < 3; size++) {
        const int bytes = 1 << size;
        const uint32_t mask = size == 0 ? 0xff : size == 1 ? 0xffff : 0xffffffff;
        for (int store = 0; store < 2; store++) {
            for (int fc = 0; fc < 8; fc++) {
                for (int reg = 0; reg < 16; reg++) {
                    const uint16_t op = (uint16_t)(0x0e2e | size << 6), ext = (uint16_t)(reg << 12 | store << 11);
                    start010(cpu, mem, 0x2715, {op, ext, 8}); // MOVES 8(A6),Rn / Rn,8(A6)
                    m68k::Registers r = regs(cpu);
                    for (int i = 0; i < 8; i++) r.d[i] = 0x8899aab0u + (uint32_t)i;
                    for (int i = 0; i < 6; i++) r.a[i] = 0x00f0e080u + (uint32_t)i;
                    r.a[6] = DATA;
                    cpu.setRegisters(r);
                    setControl(cpu, 0, (uint32_t)(store ? fc ^ 7 : fc), (uint32_t)(store ? fc : fc ^ 7));
                    const uint32_t at = DATA + 8;
                    mem.w32(at, 0xfedcba98);
                    mem.w16(at + 4, 0x5a5a);
                    uint8_t* space = fc == 7 ? mem.cpuSpace : mem.m;
                    const uint32_t before =
                        (uint32_t)(space[at] << 24 | space[at + 1] << 16 | space[at + 2] << 8 | space[at + 3]);
                    const uint8_t after = space[at + 4];
                    memset(page, 0xee, sizeof page);
                    memcpy(page + CODE, mem.m + CODE, 0x20);
                    cpu.setFastPage(true, 0, page, page);
                    cpu.setFastPage(false, 0, page, page);
                    mem.clearLog();
                    CHECK_EQ(cpu.step(), size == 2 ? 24 : 20);
                    cpu.clearFastPages();

                    const m68k::Registers got = regs(cpu);
                    const uint32_t source = reg < 8 ? r.d[reg] : reg < 15 ? r.a[reg - 8] : r.ssp;
                    const uint32_t operand = before >> (32 - 8 * bytes);
                    CHECK_EQ(got.pc, CODE + 6);
                    CHECK_EQ(got.sr, 0x2715u);
                    if (store) {
                        const uint32_t stored = (uint32_t)(space[at] << 24 | space[at + 1] << 16 | space[at + 2] << 8 |
                                                           space[at + 3]) >> (32 - 8 * bytes);
                        CHECK_EQ(stored, source & mask);
                        const uint8_t next =
                            bytes == 1 ? (uint8_t)(before >> 16) : bytes == 2 ? (uint8_t)(before >> 8) : after;
                        CHECK_EQ(space[at + (uint32_t)bytes], next); // the byte after the operand is kept
                        CHECK_EQ(got.d[0], r.d[0]);
                    } else {
                        uint32_t want = operand;
                        if (reg < 8) want = (r.d[reg] & ~mask) | operand;
                        else if (size == 0) want = (uint32_t)(int32_t)(int8_t)operand;
                        else if (size == 1) want = (uint32_t)(int32_t)(int16_t)operand;
                        CHECK_EQ(reg < 8 ? got.d[reg] : reg < 15 ? got.a[reg - 8] : got.ssp, want);
                    }
                    CHECK_EQ(page[at] == 0xee && page[at + 1] == 0xee && page[at + 2] == 0xee && page[at + 3] == 0xee,
                             true);
                    // Only the operand cycles reach the Bus (the program is in the fast page)
                    CHECK_EQ(mem.count, size == 2 ? 2 : 1);
                    for (int i = 0; i < mem.count && i < 64; i++) {
                        CHECK_EQ(mem.log[i].fc, fc);
                        CHECK_EQ(mem.log[i].write, store != 0);
                        CHECK_EQ(mem.log[i].size, bytes == 1 ? 1 : 2);
                        CHECK_EQ(mem.log[i].addr, at + 2 * (uint32_t)i);
                    }
                }
            }
        }
    }
}

// MOVES in each addressing mode: the cycles and bus cycles of UM Table 9-16, the operand address, An afterwards, and
// the order of the two words of a long word (as MOVE.L: high word first, but low word first for a write to -(An))
void testMovesModes() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    struct Mode {
        uint16_t ea, ext[2];
        int words;
        int cycles, reads; // byte / word, M->R
        uint32_t addr;     // of a word; byte: the same but for -(An), +1
        int32_t step;      // An afterwards, per byte of the size
    };
    const uint32_t A0 = DATA + 0x10;
    const Mode kModes[] = {
        {0x10, {0, 0}, 0, 18, 3, A0, 0},                   // (A0)
        {0x18, {0, 0}, 0, 20, 3, A0, 1},                   // (A0)+
        {0x20, {0, 0}, 0, 20, 3, A0, -1},                  // -(A0)
        {0x28, {0x0040, 0}, 1, 20, 4, A0 + 0x40, 0},       // (d16,A0)
        {0x30, {0x2006, 0}, 1, 24, 4, A0 + 0x16, 0},       // (6,A0,D2.W)
        {0x38, {0x3100, 0}, 1, 20, 4, 0x3100, 0},          // (xxx).W
        {0x39, {0x0000, 0x3200}, 2, 24, 5, 0x3200, 0},     // (xxx).L
    };
    for (const Mode& m : kModes) {
        for (int size = 0; size < 3; size++) {
            const uint32_t bytes = 1u << size;
            for (int store = 0; store < 2; store++) {
                const uint16_t op = (uint16_t)(0x0e00 | size << 6 | m.ea);
                const uint16_t ext = (uint16_t)(0x1000 | store << 11); // D1
                if (m.words == 0) start010(cpu, mem, 0x2700, {op, ext});
                else if (m.words == 1) start010(cpu, mem, 0x2700, {op, ext, m.ext[0]});
                else start010(cpu, mem, 0x2700, {op, ext, m.ext[0], m.ext[1]});
                m68k::Registers r = regs(cpu);
                r.a[0] = A0;
                r.d[1] = 0x12345678;
                r.d[2] = 0x10;
                cpu.setRegisters(r);
                setControl(cpu, 0, 5, 5);
                const uint32_t addr = m.step < 0 ? m.addr - bytes : m.addr;
                mem.w32(addr, 0x9abcdef0);
                mem.clearLog();
                const int cycles = m.cycles + (size == 2 ? 4 : 0);
                CHECK_EQ(cpu.step(), cycles);
                const m68k::Registers got = regs(cpu);
                CHECK_EQ(got.a[0], A0 + (uint32_t)(m.step * (int32_t)bytes));
                CHECK_EQ(got.pc, CODE + 4 + 2 * (uint32_t)m.words);
                const int operands = size == 2 ? 2 : 1;
                // Reads: the extension words and the prefetch (and the operand, M->R); writes: the operand
                CHECK_EQ(mem.count, store ? m.reads - 1 + operands : m.reads + (size == 2 ? 1 : 0));
                CHECK_EQ(mem.writes(), store ? operands : 0);
                int found = 0;
                for (int i = 0; i < mem.count && i < 64; i++) {
                    const Mem::Access& a = mem.log[i];
                    if (a.fc != 5) continue;
                    const uint32_t want = size == 2 && store && m.step < 0 ? addr + 2 - 2 * (uint32_t)found
                                                                         : addr + 2 * (uint32_t)found;
                    CHECK_EQ(a.addr, want);
                    CHECK_EQ(a.write, store != 0);
                    found++;
                }
                CHECK_EQ(found, operands);
                if (store) CHECK_EQ(mem.r32(addr) >> (32 - 8 * bytes), 0x12345678u & (0xffffffffu >> (32 - 8 * bytes)));
                else CHECK_EQ(got.d[1], size == 0 ? 0x1234569au : size == 1 ? 0x12349abcu : 0x9abcdef0u);
            }
        }
    }
}

// MOVES An,(An)+ and MOVES An,-(An) store the changed An (PRM 6-26: "the current implementations of the MC68010 ...
// store the incremented or decremented value of An"); a byte through A7 moves it by 2
void testMovesSameRegister() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    struct Case {
        uint16_t op, ext;
        uint32_t a0, after, at;
        int bytes;
    };
    const Case kCases[] = {
        {0x0e98, 0x8800, DATA, DATA + 4, DATA, 4},          // MOVES.L A0,(A0)+
        {0x0ea0, 0x8800, DATA, DATA - 4, DATA - 4, 4},      // MOVES.L A0,-(A0)
        {0x0e58, 0x8800, DATA, DATA + 2, DATA, 2},          // MOVES.W A0,(A0)+
        {0x0e1f, 0xf800, SSP - 0x20, SSP - 0x1e, SSP - 0x20, 1}, // MOVES.B A7,(A7)+
        {0x0e27, 0xf800, SSP - 0x20, SSP - 0x22, SSP - 0x22, 1}, // MOVES.B A7,-(A7)
    };
    for (const Case& c : kCases) {
        start010(cpu, mem, 0x2700, {c.op, c.ext});
        m68k::Registers r = regs(cpu);
        r.a[0] = c.a0;
        r.ssp = c.a0;
        cpu.setRegisters(r);
        setControl(cpu, 0, 5, 5);
        mem.w32(c.at, 0);
        cpu.step();
        const m68k::Registers got = regs(cpu);
        CHECK_EQ((c.ext & 0x7000) ? got.ssp : got.a[0], c.after);
        const uint32_t stored = c.bytes == 4 ? mem.r32(c.at) : c.bytes == 2 ? mem.r16(c.at) : mem.m[c.at];
        CHECK_EQ(stored, c.after & (0xffffffffu >> (32 - 8 * c.bytes)));
    }
}

// MOVES that do not complete: in user mode a privilege violation, before any operand cycle; an odd address gives an
// address error with SFC / DFC as the function code; a CPU space cycle that the Bus refuses gives a bus error, and a
// long word stops at the word that failed. (The frame of the bus and address errors is still the 68000's until M9.6)
void testMovesFaults() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    // User mode
    for (int store = 0; store < 2; store++) {
        start010(cpu, mem, 0x0000, {0x0e58, (uint16_t)(0x1000 | store << 11)}); // MOVES.W (A0)+,D1 / D1,(A0)+
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.clearLog();
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(8));
        checkFrame0(mem, SSP - 8, 0x0000, CODE, 8);
        CHECK_EQ(regs(cpu).a[0], DATA);
        CHECK_EQ(regs(cpu).d[1], r.d[1]);
        for (int i = 0; i < mem.count && i < 64; i++) CHECK_EQ(mem.log[i].addr == DATA, false);
    }
    // Odd addresses: word and long, each direction; -(A0).L written: reported at the low word, which comes first
    struct Odd {
        uint16_t op;
        int store;
        uint32_t a0, fault;
    };
    const Odd kOdd[] = {
        {0x0e50, 0, DATA + 1, DATA + 1}, {0x0e50, 1, DATA + 1, DATA + 1}, {0x0e90, 0, DATA + 1, DATA + 1},
        {0x0e90, 1, DATA + 1, DATA + 1}, {0x0ea0, 1, DATA + 5, DATA + 3},
    };
    for (const Odd& o : kOdd) {
        start010(cpu, mem, 0x2700, {o.op, (uint16_t)(0x1000 | o.store << 11)});
        m68k::Registers r = regs(cpu);
        r.a[0] = o.a0;
        cpu.setRegisters(r);
        setControl(cpu, 0, 3, 4);
        mem.clearLog();
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        CHECK_EQ(regs(cpu).ssp, F8);
        CHECK_EQ(mem.r16(F8 + 8) & 0x1107, (o.store ? 0x0000 : 0x1100) | (o.store ? 4 : 3)); // DF, RW and the FC
        CHECK_EQ(mem.r32(F8 + 10), o.fault);
        CHECK_EQ(regs(cpu).d[1], r.d[1]);
        for (int i = 0; i < mem.count && i < 64; i++) CHECK_EQ(mem.log[i].fc == 3 || mem.log[i].fc == 4, false);
    }
    // CPU space refused at the first or the second word of a long word, and by the default of Bus
    for (int store = 0; store < 2; store++) {
        for (int failAt = -1; failAt < 2; failAt++) {
            start010(cpu, mem, 0x2700, {0x0e90, (uint16_t)(0x1000 | store << 11)}); // MOVES.L (A0),D1 / D1,(A0)
            m68k::Registers r = regs(cpu);
            r.a[0] = DATA;
            cpu.setRegisters(r);
            setControl(cpu, 0, 7, 7);
            mem.cpuSpaceDefault = failAt < 0;
            mem.cpuSpaceFailAt = failAt;
            mem.clearLog();
            cpu.step();
            mem.cpuSpaceDefault = false;
            mem.cpuSpaceFailAt = -1;
            const int at = failAt < 0 ? 0 : failAt;
            CHECK_EQ(regs(cpu).pc, Mem::handler(2));
            CHECK_EQ(regs(cpu).ssp, F8);
            CHECK_EQ(mem.r16(F8 + 8) & 0x1107, (store ? 0x0000 : 0x1100) | 7);
            CHECK_EQ(mem.r32(F8 + 10), DATA + 2 * (uint32_t)at);
            CHECK_EQ(mem.cpuSpaceCalls, failAt < 0 ? 0 : failAt + 1); // no cycle after the one that failed
            CHECK_EQ(regs(cpu).d[1], r.d[1]);
        }
    }
}

// A Bus that calls the Cpu from its callbacks: wait states on one program read and in CPU space, Cpu::busError() in
// a CPU space write, and other data in the high bits of the CPU space values it returns
class CallbackMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    uint32_t waitAt = 0xffffffff;
    int wait = 0, cpuSpaceWait = 0;
    bool berrOnWrite = false, garbage = false;
    uint16_t read16(uint32_t a, int fc) override {
        if ((a & 0xffffff) == waitAt) cpu->addCycles(wait);
        return Mem::read16(a, fc);
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        cpu->addCycles(cpuSpaceWait);
        const bool ok = Mem::cpuSpaceRead(a, size, v);
        if (garbage) v |= size == 1 ? 0xabcdef00u : 0xabcd0000u;
        return ok;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        cpu->addCycles(cpuSpaceWait);
        if (berrOnWrite) cpu->busError(a, true, 7);
        return Mem::cpuSpaceWrite(a, size, v);
    }
};

// Wait states and the other calls from the callbacks during MOVES: a wait state adds to the cycles of Table 9-16
// (also in a fetch before the operand), busError() in a CPU space write gives a bus error, and only the low bits of
// the value of cpuSpaceRead() are used
void testMovesCallbacks() {
    static CallbackMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    // MOVES.W (A0),D1: 18 cycles, plus 10 in the fetch of the word after it (by readExt) or 6 in CPU space
    for (int k = 0; k < 2; k++) {
        start010(cpu, mem, 0x2700, {0x0e50, 0x1000});
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        setControl(cpu, 0, k ? 7 : 5, 5);
        mem.waitAt = k ? 0xffffffff : CODE + 4;
        mem.wait = 10;
        mem.cpuSpaceWait = k ? 6 : 0;
        mem.garbage = k != 0;
        mem.clearLog();
        CHECK_EQ(cpu.step(), k ? 18 + 6 : 18 + 10);
        const uint16_t want = k ? (uint16_t)(mem.cpuSpace[DATA & 0xffff] << 8 | mem.cpuSpace[(DATA + 1) & 0xffff])
                                : mem.r16(DATA);
        CHECK_EQ(regs(cpu).d[1], (r.d[1] & 0xffff0000u) | want); // the high bits of cpuSpaceRead() not used
    }
    // MOVES.B (A0),A1 from CPU space: sign-extended from the low byte only
    start010(cpu, mem, 0x2700, {0x0e10, 0x9000});
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    cpu.setRegisters(r);
    setControl(cpu, 0, 7, 7);
    mem.waitAt = 0xffffffff;
    mem.cpuSpaceWait = 0;
    mem.garbage = true;
    cpu.step();
    CHECK_EQ(regs(cpu).a[1], (uint32_t)(int32_t)(int8_t)mem.cpuSpace[DATA & 0xffff]);
    mem.garbage = false;
    // MOVES.W D1,(A0) to CPU space ended by busError()
    start010(cpu, mem, 0x2700, {0x0e50, 0x1800});
    r = regs(cpu);
    r.a[0] = DATA;
    cpu.setRegisters(r);
    setControl(cpu, 0, 7, 7);
    mem.berrOnWrite = true;
    cpu.step();
    mem.berrOnWrite = false;
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(mem.r16(F8 + 8) & 0x1107, 7u); // a write, function code 7
    CHECK_EQ(mem.r32(F8 + 10), DATA);
    CHECK_EQ(mem.r16(F8 + 16), (uint16_t)r.d[1]); // data output buffer
}

// ---------------------------------------------------------------- M9.4: BKPT

// A Bus whose CPU space reads can end with Cpu::busError() (BERR), when cpu is set
class BerrCpuSpaceMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        const bool ok = Mem::cpuSpaceRead(a, size, v);
        if (cpu) cpu->busError(a, false, 7);
        return ok;
    }
};

// BKPT #n (PRM 4-53; UM 5.1.4 and 6.3.6): one breakpoint acknowledge cycle, a word read in CPU space at address 0
// whatever n, before any write; then the illegal instruction exception (format $0 frame, the PC of the BKPT, no trace
// after it) whether the cycle ends normally, refused (false), by the default of Bus, or by Cpu::busError(). 46 cycles:
// UM Table 9-19 prints 45(5/4), which cannot be; 46 as for an interrupt (also 5 reads with an acknowledge cycle)
void testBkpt() {
    static BerrCpuSpaceMem mem;
    static m68k::Cpu cpu(&mem);
    for (int n = 0; n < 8; n++) {
        for (int how = 0; how < 4; how++) { // answered, refused, default of Bus, busError()
            const uint16_t sr = (n & 1) ? 0xa000 : 0x0015; // T set: no trace after it; user mode
            start010(cpu, mem, sr, {(uint16_t)(0x4848 | n)});
            mem.cpuSpaceFailAt = how == 1 ? 0 : -1;
            mem.cpuSpaceDefault = how == 2;
            mem.cpu = how == 3 ? &cpu : nullptr;
            mem.clearLog();
            CHECK_EQ(cpu.step(), 46);
            CHECK_EQ(regs(cpu).pc, Mem::handler(4));
            checkFrame0(mem, SSP - 8, sr, CODE, 4);
            int found = 0, at = -1;
            for (int i = 0; i < mem.count && i < 64; i++) {
                if (mem.log[i].fc != 7) continue;
                found++;
                at = i;
                CHECK_EQ(mem.log[i].addr, 0u);
                CHECK_EQ(mem.log[i].size, 2);
                CHECK_EQ(mem.log[i].write, false);
            }
            CHECK_EQ(found, how == 2 ? 0 : 1); // the default of Bus is not logged
            for (int i = 0; i < at; i++) CHECK_EQ(mem.log[i].write, false);
            CHECK_EQ(mem.count, (how == 2 ? 4 : 5) + 4);
            mem.cpuSpaceFailAt = -1;
            mem.cpuSpaceDefault = false;
            mem.cpu = nullptr;
            CHECK_EQ(cpu.step(), 4); // the handler's NOP: the CPU goes on normally
        }
    }
}

// ---------------------------------------------------------------- M9.5: cycles (the tables: tests/m68010/timing_test)

// CLR on the 68010 writes without reading (UM Table 9-10): an odd address gives an address error on the write, at the
// first word written (the low word of a long word, which goes first, as on the 68000), with no read of the operand
void testClrOdd() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint16_t kOps[] = {0x4250, 0x4290}; // CLR.W (A0), CLR.L (A0)
    for (uint16_t op : kOps) {
        start010(cpu, mem, 0x2700, {op});
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA + 1;
        cpu.setRegisters(r);
        mem.clearLog();
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        CHECK_EQ(mem.r16(F8 + 8) & 0x0100, 0u); // a write
        CHECK_EQ(mem.r32(F8 + 10), op == 0x4290 ? DATA + 3 : DATA + 1);
        for (int i = 0; i < mem.count && i < 64; i++) CHECK_EQ((mem.log[i].addr & ~3u) == DATA, false);
    }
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

// ---------------------------------------------------------------- M9.6: format $8 frame

// A bus error at access number failAt after clearLog()
class FailMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    int failAt = -1;
    int wait = 0; // added to each access
    void check(uint32_t a, bool write, int fc) {
        if (wait) cpu->addCycles(wait);
        if (count != failAt) return;
        failAt = -1; // once: the faulted access is not logged, so the count stays
        cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        check(a, false, fc);
        return Mem::read8(a, fc);
    }
    uint16_t read16(uint32_t a, int fc) override {
        check(a, false, fc);
        return Mem::read16(a, fc);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        check(a, true, fc);
        Mem::write8(a, v, fc);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        check(a, true, fc);
        Mem::write16(a, v, fc);
    }
};

// Runs one instruction with A0 = DATA, D0 = 0x12345678 and a bus error at access failAt; checks the frame's fixed
// part and returns its special status word. The stacked PC (checked unless pc is 0) follows the 68000's rules
uint16_t frame8(m68k::Cpu& cpu, FailMem& mem, std::initializer_list<uint16_t> code, int failAt, uint32_t fault,
                uint32_t pc, uint32_t pushed = 0) {
    start010(cpu, mem, 0x2700, code);
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    r.d[0] = 0x12345678;
    cpu.setRegisters(r);
    for (uint32_t a = F8 - 8; a < SSP; a += 2) mem.w16(a, 0xa5a5);
    mem.w16(DATA, 0x0102);
    mem.clearLog();
    mem.failAt = failAt;
    cpu.step();
    mem.failAt = -1;
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    const uint32_t f = F8 - pushed; // below what the instruction pushed
    CHECK_EQ(regs(cpu).ssp, f);
    CHECK_EQ(mem.r16(f), 0x2700);
    if (pc) CHECK_EQ(mem.r32(f + 2), pc);
    CHECK_EQ(mem.r16(f + 6), 0x8008);
    CHECK_EQ(mem.r32(f + 10), fault);
    CHECK_EQ(mem.r16(f + 14), 0xa5a5); // the three reserved words are not written
    CHECK_EQ(mem.r16(f + 18), 0xa5a5);
    CHECK_EQ(mem.r16(f + 22), 0xa5a5);
    CHECK_EQ(mem.r16(f + 26), 1 << 10);           // version 1
    CHECK_EQ(mem.r32(f + 28), CODE);              // internal information: the instruction
    CHECK_EQ(mem.r16(f + 32), *code.begin());
    CHECK_EQ(mem.r16(f + 34), mem.r16(CODE + 2)); // IRC at the start
    CHECK_EQ(mem.r16(f + 36), 0x2700);            // SR at the start
    return mem.r16(f + 8);
}

void testFrame8() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
    const uint16_t DF = 0x1000, IF = 0x2000, RM = 0x0800, HB = 0x0400, BY = 0x0200, RW = 0x0100;
    // MOVE.L D0,(A0): each word written; the data output buffer has the word
    CHECK_EQ(frame8(cpu, mem, {0x2080, 0xabcd}, 0, DATA, 0), 5u);
    CHECK_EQ(mem.r16(F8 + 16), 0x1234);
    CHECK_EQ(mem.r16(F8 + 24), 0xabcd); // instruction input buffer: IRC, the word after the instruction
    CHECK_EQ(frame8(cpu, mem, {0x2080}, 1, DATA + 2, 0), 5u);
    CHECK_EQ(mem.r16(F8 + 16), 0x5678);
    // MOVE.W (A0),D1: a data read
    CHECK_EQ(frame8(cpu, mem, {0x3210}, 0, DATA, 0), (unsigned)(DF | RW | 5));
    // NOP: the prefetch, an instruction fetch
    CHECK_EQ(frame8(cpu, mem, {0x4e71}, 0, CODE + 4, CODE + 4), (unsigned)(IF | RW | 6));
    // MOVEP.L D0,0(A0) and MOVEP.L 0(A0),D1: HB for bits 15-8 of a word of the register, the byte in that half
    CHECK_EQ(frame8(cpu, mem, {0x01c8, 0}, 1, DATA, 0), (unsigned)(HB | BY | 5));
    CHECK_EQ(mem.r16(F8 + 16), 0x1200);
    CHECK_EQ(frame8(cpu, mem, {0x01c8, 0}, 2, DATA + 2, 0), (unsigned)(BY | 5));
    CHECK_EQ(mem.r16(F8 + 16), 0x0034);
    CHECK_EQ(frame8(cpu, mem, {0x0348, 0}, 1, DATA, 0), (unsigned)(DF | HB | BY | RW | 5));
    CHECK_EQ(frame8(cpu, mem, {0x0348, 0}, 4, DATA + 6, 0), (unsigned)(DF | BY | RW | 5));
    // TAS (A0): either cycle is read-modify-write; the byte written in the output buffer
    CHECK_EQ(frame8(cpu, mem, {0x4ad0}, 0, DATA, 0), (unsigned)(DF | RM | BY | RW | 5));
    CHECK_EQ(frame8(cpu, mem, {0x4ad0}, 1, DATA, 0), (unsigned)(RM | BY | 5));
    CHECK_EQ(mem.r16(F8 + 16), 0x0081);
    // BSR.S *+12: a fault at the branch target stacks the target, 6 words on (not limited to five words)
    CHECK_EQ(frame8(cpu, mem, {0x610a}, 2, CODE + 12, CODE + 12, 4), (unsigned)(IF | RW | 6));
    // MOVE.W (xxx).L,(xxx).L, fault in its last prefetch: at most five words on (UM 6.3.9.2)
    CHECK_EQ(frame8(cpu, mem, {0x33f9, 0, DATA, 0, DATA + 2}, 6, CODE + 12, CODE + 10), (unsigned)(IF | RW | 6));
    // Address error: 4 cycles for the access and 126 (UM Table 9-19)
    start010(cpu, mem, 0x2700, {0x3010}); // MOVE.W (A0),D0
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA + 1;
    cpu.setRegisters(r);
    CHECK_EQ(cpu.step(), 4 + 126);
    CHECK_EQ(regs(cpu).ssp, F8);
    CHECK_EQ(mem.r16(F8 + 6), 0x800c);
    CHECK_EQ(mem.r16(F8 + 8), (unsigned)(DF | RW | 5));
    // MOVES.L D0,-(A0) to an odd address: the low word, written first, in the output buffer
    start010(cpu, mem, 0x2700, {0x0ea0, 0x0800});
    r = regs(cpu);
    r.a[0] = DATA + 5;
    r.d[0] = 0x12345678;
    cpu.setRegisters(r);
    setControl(cpu, 0, 1, 1);
    cpu.step();
    CHECK_EQ(mem.r16(F8 + 8), 1u);
    CHECK_EQ(mem.r16(F8 + 16), 0x5678);
    CHECK_EQ(mem.r32(F8 + 10), DATA + 3);
    // Address errors found before the bus cycle: the kind of cycle and the output buffer are those of that cycle.
    // RTS to an odd address: an instruction fetch
    start010(cpu, mem, 0x2700, {0x4e75});
    mem.w32(SSP, DATA + 1);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    CHECK_EQ(mem.r16(regs(cpu).ssp + 8), (unsigned)(IF | RW | 6));
    CHECK_EQ(mem.r32(regs(cpu).ssp + 10), DATA + 1);
    // MOVE.L D0,(A0) and MOVE.L D0,-(A0) to an odd address: the word that would be written first
    const uint16_t kMoves[] = {0x2080, 0x2100};
    for (uint16_t op : kMoves) {
        start010(cpu, mem, 0x2700, {op});
        r = regs(cpu);
        r.a[0] = DATA + 5;
        r.d[0] = 0x12345678;
        cpu.setRegisters(r);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        CHECK_EQ(mem.r16(F8 + 8), 5u);
        CHECK_EQ(mem.r16(F8 + 16), op == 0x2100 ? 0x5678 : 0x1234);
    }
    // CMPM.W (A0)+,(A1)+ and ADDX.L -(A0),-(A1) from an odd address: data reads
    const uint16_t kReads[] = {0xb348, 0xd388};
    for (uint16_t op : kReads) {
        start010(cpu, mem, 0x2700, {op});
        r = regs(cpu);
        r.a[0] = DATA + 5;
        r.a[1] = DATA + 0x10;
        cpu.setRegisters(r);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        CHECK_EQ(mem.r16(F8 + 8), (unsigned)(DF | RW | 5));
    }
    // CLR.W to an odd address after a write of another value (MOVE.W D0,(A1)): 0
    start010(cpu, mem, 0x2700, {0x3280, 0x4250});
    r = regs(cpu);
    r.a[0] = DATA + 1;
    r.a[1] = DATA + 0x10;
    r.d[0] = 0x12345678;
    cpu.setRegisters(r);
    cpu.step();
    cpu.step();
    CHECK_EQ(mem.r16(F8 + 8), 5u);
    CHECK_EQ(mem.r16(F8 + 16), 0u);
    // A bus error on the stack while an interrupt is taken: the internal words name the instruction it comes before,
    // and the stacked PC is that of the 68000's rules
    start010(cpu, mem, 0x2000, {0x4e71});
    cpu.setIPL(3);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    mem.failAt = -1;
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    const uint32_t f = regs(cpu).ssp;
    CHECK_EQ(mem.r16(f + 6), 0x8008);
    CHECK_EQ(mem.r32(f + 2), CODE);
    CHECK_EQ(mem.r32(f + 28), CODE);
    CHECK_EQ(mem.r16(f + 32), 0x4e71);
    cpu.setIPL(0);
    // MOVES.W A1,(A0) to an odd address: from an address register
    start010(cpu, mem, 0x2700, {0x0e50, 0x9800});
    r = regs(cpu);
    r.a[0] = DATA + 1;
    r.a[1] = 0xabcd1234;
    cpu.setRegisters(r);
    setControl(cpu, 0, 1, 1);
    cpu.step();
    CHECK_EQ(mem.r16(F8 + 16), 0x1234);
}

// ---------------------------------------------------------------- M9.7: RTE of a format $8 frame

// A bus error while an interrupt or a trace is stacked: RTE goes back to where the exception processing started (the
// interrupt is taken again, and so is the trace exception); frames this library cannot continue take the format error
void testContinuationBetween() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    // Interrupt: its first write fails
    start010(cpu, mem, 0x2000, {0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    cpu.setIPL(3);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, F8 - 8);        // below the 4 words the interrupt had made room for
    CHECK_EQ(mem.r16(F8 - 8 + 26) & 7, 1u); // between instructions
    cpu.step();                             // RTE
    CHECK_EQ(regs(cpu).pc, CODE);
    CHECK_EQ(regs(cpu).sr, 0x2000);
    CHECK_EQ(regs(cpu).ssp, SSP);
    cpu.step(); // the interrupt again
    CHECK_EQ(regs(cpu).pc, Mem::handler(27));
    CHECK_EQ(regs(cpu).ssp, SSP - 8);
    cpu.setIPL(0);
    // Trace after a NOP: the stacking fails; RTE takes the trace exception of the NOP again
    start010(cpu, mem, 0xa000, {0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    mem.clearLog();
    mem.failAt = 1; // the NOP's prefetch is 0
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).ssp, F8 - 8);
    CHECK_EQ(mem.r16(F8 - 8 + 26) & 15, 8u | 1u); // kind 1, the trace exception
    CHECK_EQ(mem.r32(F8 - 8 + 28), CODE + 2);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(9));
    CHECK_EQ(regs(cpu).ssp, SSP - 8);
    CHECK_EQ(mem.r16(SSP - 8), 0xa000);
    CHECK_EQ(mem.r32(SSP - 6), CODE + 2);
    CHECK_EQ(mem.r16(SSP - 2), 9 * 4);
}

// The bus cycles that RTE makes after it has taken a frame, failing in their turn: the trace exception taken again
// (kind 1), the trace exception after an instruction run again, and the fetch after a format $0 frame (also at an odd
// PC). Each gives a frame that RTE continues
void testRteSecondFault() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    // The index of the first write of the next step(), from a run that does not fail
    auto firstWrite = [&](void (*setup)(m68k::Cpu&, FailMem&)) {
        setup(cpu, mem);
        mem.clearLog();
        cpu.step();
        for (int k = 0; k < mem.count && k < 64; k++)
            if (mem.log[k].write) return k;
        return -1;
    };
    // Trace after a NOP, its stacking fails, and RTE's stacking of the trace exception fails too
    void (*traceAgain)(m68k::Cpu&, FailMem&) = [](m68k::Cpu& c, FailMem& m) {
        start010(c, m, 0xa000, {0x4e71});
        m.w16(Mem::handler(2), 0x4e73);
        m.clearLog();
        m.failAt = 1;
        c.step();
    };
    int w = firstWrite(traceAgain);
    CHECK_EQ(w >= 26, true); // after the 26 reads of the frame
    traceAgain(cpu, mem);
    mem.clearLog();
    mem.failAt = w;
    cpu.step(); // RTE: the trace exception fails again
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(mem.r16(regs(cpu).ssp + 26) & 15, 8u | 1u);
    CHECK_EQ(mem.r32(regs(cpu).ssp + 28), CODE + 2);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, Mem::handler(9));
    CHECK_EQ(regs(cpu).ssp, SSP - 8);
    CHECK_EQ(mem.r32(SSP - 6), CODE + 2);
    // MOVE.W (A0),D0 traced, its read fails; the instruction is run again by RTE, and its trace exception fails
    void (*traced)(m68k::Cpu&, FailMem&) = [](m68k::Cpu& c, FailMem& m) {
        start010(c, m, 0xa000, {0x3010});
        m.w16(Mem::handler(2), 0x4e73);
        m.w16(DATA, 0x1234);
        m68k::Registers r = regs(c);
        r.a[0] = DATA;
        r.d[0] = 0;
        c.setRegisters(r);
        m.clearLog();
        m.failAt = 0; // the read of (A0)
        c.step();
    };
    w = firstWrite(traced);
    CHECK_EQ(w >= 26, true); // after the 26 reads of the frame
    traced(cpu, mem);
    CHECK_EQ(mem.r32(regs(cpu).ssp + 10), DATA);
    mem.clearLog();
    mem.failAt = w;
    cpu.step(); // RTE: the MOVE is done, its trace exception fails
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(regs(cpu).d[0], 0x1234u);
    CHECK_EQ(mem.r16(regs(cpu).ssp + 26) & 15, 8u | 1u);
    CHECK_EQ(mem.r32(regs(cpu).ssp + 28), CODE + 2);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, Mem::handler(9));
    CHECK_EQ(regs(cpu).d[0], 0x1234u);
    // RTE of a format $0 frame, the fetch at the PC fails (first word, then second): kind 0, and RTE runs it again
    for (int k = 0; k < 2; k++) {
        start010(cpu, mem, 0x2700, {0x4e73});
        mem.w16(Mem::handler(2), 0x4e73);
        mem.w16(SSP, 0x2000);
        mem.w32(SSP + 2, CODE + 0x100);
        mem.w16(SSP + 6, 0x0000);
        mem.w16(CODE + 0x100, 0x4e71);
        mem.w16(CODE + 0x102, 0x4e71);
        mem.w16(CODE + 0x104, 0x4e71);
        mem.clearLog();
        mem.failAt = 4 + k; // after SR, PC and the format word
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        uint32_t f = regs(cpu).ssp;
        CHECK_EQ(mem.r16(f + 26) & 7, 0u);
        CHECK_EQ(mem.r32(f + 10), CODE + 0x100 + 2 * (uint32_t)k);
        CHECK_EQ(mem.r32(f + 28), CODE);
        cpu.step(); // RTE: the RTE again
        CHECK_EQ(regs(cpu).pc, CODE + 0x100);
        CHECK_EQ(regs(cpu).sr, 0x2000);
        CHECK_EQ(regs(cpu).ssp, SSP + 8);
        cpu.step(); // the NOP
        CHECK_EQ(regs(cpu).pc, CODE + 0x102);
    }
    // MOVEM.L D0-D1,-(A7) and MOVE.L D0,-(A7): the last write fails. The frame goes below SP, which the instruction
    // has not moved yet, over what it has written: RTE writes that again
    for (int k = 0; k < 2; k++) {
        if (k == 0)
            start010(cpu, mem, 0x2700, {0x48e7, 0xc000});
        else
            start010(cpu, mem, 0x2700, {0x2f00});
        mem.w16(Mem::handler(2), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.d[0] = 0x11112222;
        r.d[1] = 0x33334444;
        cpu.setRegisters(r);
        mem.clearLog();
        cpu.step();
        int last = -1;
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].write) last = i;
        if (k == 0)
            start010(cpu, mem, 0x2700, {0x48e7, 0xc000});
        else
            start010(cpu, mem, 0x2700, {0x2f00});
        mem.w16(Mem::handler(2), 0x4e73);
        cpu.setRegisters(r);
        mem.clearLog();
        mem.failAt = last;
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        cpu.step(); // RTE
        CHECK_EQ(regs(cpu).ssp, SSP - (k == 0 ? 8u : 4u));
        CHECK_EQ(mem.r32(SSP - 4), k == 0 ? 0x33334444u : 0x11112222u);
        if (k == 0) CHECK_EQ(mem.r32(SSP - 8), 0x11112222u);
    }
    // MOVEM.L D0-D7/A0-A6,-(A7): each write in turn fails; the frame goes below all 60 bytes, and after the RTE
    // they hold the registers. MOVEM.L D0-D3,-32(A7) (data below SP, not pushed): the frame goes below SP, as with an
    // interrupt
    for (int which = 0; which < 2; which++) {
        const uint16_t w1 = which ? 0x48ef : 0x48e7, w2 = which ? 0x000f : 0xfffe, w3 = which ? 0xffe0 : 0x4e71;
        const uint32_t base = which ? SSP - 32 : SSP - 60, regsN = which ? 4 : 15;
        m68k::Registers r;
        int writes[64], nWrites = 0;
        start010(cpu, mem, 0x2700, {w1, w2, w3});
        r = regs(cpu);
        for (int i = 0; i < 8; i++) r.d[i] = 0x11111111u * (uint32_t)(i + 1);
        for (int i = 0; i < 7; i++) r.a[i] = 0x01010101u * (uint32_t)(i + 0x20);
        cpu.setRegisters(r);
        mem.clearLog();
        cpu.step();
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].write && nWrites < 64) writes[nWrites++] = i;
        for (int w = 0; w < nWrites; w++) {
            const int at = writes[w];
            start010(cpu, mem, 0x2700, {w1, w2, w3});
            mem.w16(Mem::handler(2), 0x4e73);
            cpu.setRegisters(r);
            mem.clearLog();
            mem.failAt = at;
            cpu.step();
            CHECK_EQ(regs(cpu).pc, Mem::handler(2));
            CHECK_EQ(regs(cpu).ssp, which ? SSP - 58 : base - 58);
            cpu.step(); // RTE
            CHECK_EQ(regs(cpu).ssp, which ? SSP : SSP - 60);
            for (uint32_t k = 0; !which && k < regsN; k++)
                CHECK_EQ(mem.r32(base + 4 * k), k < 8 ? r.d[k] : r.a[k - 8]);
        }
    }
    // MOVEM.L D0-D1,-(A7) with SSP 0 (the stack wraps to the top of memory): the first write of D0 fails, after D1
    // is written. The frame goes below both
    {
        start010(cpu, mem, 0x2700, {0x48e7, 0xc000});
        mem.w16(Mem::handler(2), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.ssp = 0;
        r.d[0] = 0x01234567;
        r.d[1] = 0x89abcdef;
        cpu.setRegisters(r);
        mem.clearLog();
        mem.failAt = 3; // the fetch of the next word, D1 low, D1 high, then D0 low
        cpu.step();
        CHECK_EQ(mem.log[1].addr, 0xfffffeu); // D1 low and high written; D0 low (0xfffffa) failed, not logged
        CHECK_EQ(mem.log[2].addr, 0xfffffcu);
        CHECK_EQ(mem.log[3].addr != 0xfffffau, true);
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        CHECK_EQ(regs(cpu).ssp, 0u - 8 - 58);
        cpu.step(); // RTE
        CHECK_EQ(regs(cpu).ssp, 0u - 8);
        CHECK_EQ(mem.r32(0xfff8), 0x01234567u);
        CHECK_EQ(mem.r32(0xfffc), 0x89abcdefu);
    }
    // The same to an odd PC: an address error, kind 0; its RTE runs the RTE again, and takes the address error again
    start010(cpu, mem, 0x2700, {0x4e73});
    mem.w16(Mem::handler(3), 0x4e73);
    mem.w16(SSP, 0x2000);
    mem.w32(SSP + 2, CODE + 0x101);
    mem.w16(SSP + 6, 0x0000);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    uint32_t f = regs(cpu).ssp;
    CHECK_EQ(mem.r16(f + 26) & 7, 0u);
    CHECK_EQ(mem.r32(f + 10), CODE + 0x101);
    CHECK_EQ(mem.r16(f + 8) & 0x2000, 0x2000); // IF
    cpu.step(); // RTE
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    CHECK_EQ(regs(cpu).ssp, f);
    CHECK_EQ(mem.r32(f + 10), CODE + 0x101);
}

void testForgedFrame() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    // MOVE.W (A0),D1 with its read failed, then the frame changed: kind 2 (the log did not fit), 5, too much read data
    // for the log, more MOVEM registers than there are, the trace mark (bit 3) on an instruction
    struct Change {
        uint32_t offset;
        uint16_t andMask, orMask;
    };
    const Change kChanges[] = {{26, 0xfff8, 2}, {26, 0xfff8, 5}, {42, 0x00ff, 0x0800}, {26, 0xfe08, 0x0114 | 4},
                                {26, 0xfff0, 8}};
    for (const Change& c : kChanges) {
        start010(cpu, mem, 0x2700, {0x3210});
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.w16(Mem::handler(2), 0x4e73);
        mem.clearLog();
        mem.failAt = 0;
        cpu.step();
        CHECK_EQ(regs(cpu).ssp, F8);
        mem.w16(F8 + c.offset, (uint16_t)((mem.r16(F8 + c.offset) & c.andMask) | c.orMask));
        cpu.step(); // RTE: the format error, SP unchanged
        CHECK_EQ(regs(cpu).pc, Mem::handler(14));
        CHECK_EQ(regs(cpu).ssp, F8 - 8);
        CHECK_EQ(mem.r16(F8 - 2), 14 * 4);
    }
    // A bus error on each write of the format error's frame (kind 5 above): the RTE has changed nothing, so its frame
    // is kind 3 (not kind 2 with RTE's own 26 reads as a log), and the RTE of that frame runs it again whole
    for (int write = 0; write < 4; write++) {
        start010(cpu, mem, 0x2700, {0x3210});
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.w16(Mem::handler(2), 0x4e73);
        mem.clearLog();
        mem.failAt = 0;
        cpu.step();
        mem.w16(F8 + 26, (uint16_t)((mem.r16(F8 + 26) & 0xfff8) | 5));
        mem.clearLog();
        mem.failAt = 26 + write; // the RTE's 26 reads, then the format error's writes
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        const uint32_t f = regs(cpu).ssp;
        CHECK_EQ(mem.r16(f + 8) & 0x0100, 0u); // a write
        CHECK_EQ(mem.r16(f + 26) & 7, 3u);
        CHECK_EQ(mem.r32(f + 28), Mem::handler(2)); // the RTE
        cpu.step(); // RTE of the bus error: the next step runs the RTE again
        CHECK_EQ(regs(cpu).ssp, F8);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(14));
        CHECK_EQ(regs(cpu).ssp, F8 - 8);
    }
}

// A frame made up with RR and RM set on an instruction that is not TAS: the handler did the read, and the next read is
// the instruction's own (not one at the fault address of an earlier frame)
void testForgedRmFrame() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    start010(cpu, mem, 0x2700, {0xb348}); // CMPM.W (A0)+,(A1)+
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    r.a[1] = DATA + 0x10;
    cpu.setRegisters(r);
    mem.w16(DATA, 0x1111);
    mem.w16(DATA + 0x10, 0x2222);
    mem.w16(Mem::handler(2), 0x4e73);
    mem.clearLog();
    mem.failAt = 0; // the read of (A0)
    cpu.step();
    CHECK_EQ(regs(cpu).ssp, F8);
    mem.w16(F8 + 8, (uint16_t)(mem.r16(F8 + 8) | 0x8800)); // RR, RM
    mem.w16(F8 + 20, 0x2222);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, CODE + 2);
    CHECK_EQ(regs(cpu).a[0], DATA + 2);
    CHECK_EQ(regs(cpu).a[1], DATA + 0x12);
    CHECK_EQ(regs(cpu).sr & 4, 4); // Z: $2222 - $2222
}

// MOVE.L to an odd address, the handler doing each word and setting RR: the second word faults in its turn (low word
// first for -(An)), then the instruction ends
void testContinuationOddLong() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    const uint16_t kOps[] = {0x2080, 0x2100}; // MOVE.L D0,(A0) / D0,-(A0)
    for (uint16_t op : kOps) {
        start010(cpu, mem, 0x2700, {op});
        mem.w16(Mem::handler(3), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.a[0] = op == 0x2100 ? DATA + 5 : DATA + 1;
        r.d[0] = 0x12345678;
        cpu.setRegisters(r);
        const uint32_t first = op == 0x2100 ? DATA + 3 : DATA + 1, second = op == 0x2100 ? DATA + 1 : DATA + 3;
        cpu.step();
        for (int word = 0; word < 2; word++) {
            CHECK_EQ(regs(cpu).pc, Mem::handler(3));
            CHECK_EQ(mem.r32(F8 + 10), word ? second : first);
            const uint32_t a = mem.r32(F8 + 10);
            mem.w16(a, mem.r16(F8 + 16));
            mem.w16(F8 + 8, (uint16_t)(mem.r16(F8 + 8) | 0x8000));
            cpu.step();
        }
        CHECK_EQ(regs(cpu).pc, CODE + 2);
        CHECK_EQ(mem.r32(DATA + 1), 0x12345678u);
        CHECK_EQ(regs(cpu).a[0], DATA + 1);
        CHECK_EQ(regs(cpu).sr, 0x2700);
    }
}

// Frames changed so that RTE has less than it needs: the replay runs out of logged data (0 is read), a TAS write with
// no cycles before it or no data for them, a TAS write without RM (only the write is run again)
void testChangedLog() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    start010(cpu, mem, 0x2700, {0x3210}); // MOVE.W (A0),D1, its read failed, 1 cycle and no data
    mem.w16(Mem::handler(2), 0x4e73);
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    cpu.setRegisters(r);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    mem.w16(F8 + 42, 1);
    cpu.step();
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(regs(cpu).d[1] & 0xffff, 0u);
    for (int change = 0; change < 3; change++) {
        start010(cpu, mem, 0x2700, {0x4ad0}); // TAS (A0), its write failed
        mem.w16(Mem::handler(2), 0x4e73);
        r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.w16(DATA, 0x0102);
        mem.clearLog();
        mem.failAt = 1;
        cpu.step();
        CHECK_EQ(mem.r16(F8 + 8) & 0x0800, 0x0800u);
        if (change == 0) mem.w16(F8 + 8, (uint16_t)(mem.r16(F8 + 8) & ~0x0800));
        else mem.w16(F8 + 42, (uint16_t)(change - 1)); // 0 or 1 cycle before, no data
        cpu.step();
        CHECK_EQ(cpu.halted(), false);
        CHECK_EQ(regs(cpu).pc, CODE + 2);
        CHECK_EQ(mem.m[DATA], 0x81);
    }
}

// A frame whose instruction is an RTE that reads the same frame again: bounded, then the format error. A continued
// instruction that was traced is traced after the RTE
void testRteNesting() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    start010(cpu, mem, 0x2700, {0x3210}); // MOVE.W (A0),D1, its read failed
    mem.w16(Mem::handler(2), 0x4e73);
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    cpu.setRegisters(r);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).ssp, F8);
    mem.w16(F8 + 32, 0x4e73);                    // the instruction: RTE
    mem.w32(F8 + 38, (uint32_t)-58);             // its SP: this frame
    mem.w16(F8 + 42, 0);                         // no cycles completed
    mem.w32(F8 + 10, F8 + 6);                    // the faulted read: the format word
    mem.w16(F8 + 8, (uint16_t)(0x1100 | 5));     // a data read, RR clear
    cpu.step();
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(regs(cpu).pc, Mem::handler(14));
    // Traced
    start010(cpu, mem, 0xa700, {0x3210});
    mem.w16(Mem::handler(2), 0x4e73);
    r = regs(cpu);
    r.a[0] = DATA;
    cpu.setRegisters(r);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    cpu.step(); // RTE, the MOVE, then the trace
    CHECK_EQ(regs(cpu).pc, Mem::handler(9));
    CHECK_EQ(mem.r32(SSP - 6), CODE + 2);
    CHECK_EQ(mem.r16(SSP - 8), 0xa700);
    // Traced, but not executed: ILLEGAL, whose first stack write failed. No trace after it
    start010(cpu, mem, 0xa700, {0x4afc});
    mem.w16(Mem::handler(2), 0x4e73);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(mem.r16(regs(cpu).ssp + 32), 0x4afc);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(4));
    CHECK_EQ(regs(cpu).ssp, SSP - 8);
    CHECK_EQ(mem.r16(SSP - 2), 4 * 4);
    // The handler makes the fault address of a word odd: the rerun is an address error, not a word at an odd address.
    // A read, a write, a fetch (the prefetch of MOVE.W (A0),D1)
    for (int write = 0; write < 3; write++) {
        start010(cpu, mem, 0x2700, {write == 1 ? (uint16_t)0x3081 : (uint16_t)0x3210}); // MOVE.W D1,(A0) / (A0),D1
        mem.w16(Mem::handler(2), 0x4e73);
        r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.clearLog();
        mem.failAt = write == 2 ? 1 : 0;
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        const uint32_t f = regs(cpu).ssp;
        CHECK_EQ(mem.r32(f + 10), write == 2 ? CODE + 4 : DATA);
        mem.w32(f + 10, DATA + 1);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        CHECK_EQ(mem.r32(regs(cpu).ssp + 10), DATA + 1);
        CHECK_EQ(mem.r16(regs(cpu).ssp + 8) & 0x3100, write == 0 ? 0x1100 : write == 1 ? 0 : 0x2100);
    }
}

// MOVEM to registers (frame kind 4) with An in the list, .W and .L, (A0) and (A0)+: a fault in the read of the third
// register (A0). The registers loaded before the fault stay loaded, so the handler sees them (the CPU loads them into
// the register file as it goes, UM 6.3.9.2 lets it continue from there); a register the handler changes that is
// loaded already keeps the handler's value, one not loaded yet gets the value from memory. Memory to registers is the
// other direction: the handler's change to a register not stored yet is what the rest of the instruction stores
void testMovemContinuation() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    const uint16_t kOps[] = {0x4cd0, 0x4c90, 0x4cd8, 0x4c98}; // MOVEM.L / .W (A0) / (A0)+, D1-D2/A0/A2
    const uint16_t mask = 0x0506;
    for (uint16_t op : kOps) {
        const bool lng = (op & 0x40) != 0, post = (op & 0x38) == 0x18;
        const uint32_t s = lng ? 4 : 2;
        for (int run = 0; run < 2; run++) {
            start010(cpu, mem, 0x2700, {op, mask});
            mem.w16(Mem::handler(2), 0x4e73);
            for (uint32_t i = 0; i < 16; i++) mem.w16(DATA + 2 * i, (uint16_t)(0x1000 + 0x111 * i));
            m68k::Registers r = regs(cpu);
            r.a[0] = DATA;
            for (int i = 0; i < 8; i++) r.d[i] = 0xd0d0d000u + (uint32_t)i;
            r.a[2] = 0xa2a2a2a2u;
            cpu.setRegisters(r);
            mem.clearLog();
            if (run == 0) { // without a fault: find the read of the third register
                cpu.step();
                const m68k::Registers want = regs(cpu);
                int third = -1;
                for (int k = 0; k < mem.count; k++)
                    if (!mem.log[k].write && mem.log[k].addr == DATA + 2 * s) third = third < 0 ? k : third;
                CHECK_EQ(third >= 0, true);
                // With a fault there
                start010(cpu, mem, 0x2700, {op, mask});
                mem.w16(Mem::handler(2), 0x4e73);
                cpu.setRegisters(r);
                mem.clearLog();
                mem.failAt = third;
                cpu.step();
                CHECK_EQ(regs(cpu).pc, Mem::handler(2));
                const m68k::Registers h = regs(cpu);
                CHECK_EQ(mem.r16(h.ssp + 26) & 0x01f7, (2 << 4) | 4); // kind 4, two registers loaded
                CHECK_EQ(h.d[1], want.d[1]);                         // loaded: the handler sees them
                CHECK_EQ(h.d[2], want.d[2]);
                CHECK_EQ(h.a[0], post ? DATA + 2 * s + 2 : DATA); // A0: not loaded yet ((A0)+: as on the 68000)
                // The handler changes D1 (loaded) and A2 (not loaded yet)
                m68k::Registers c = h;
                c.d[1] = 0x11111111;
                c.a[2] = 0x22222222;
                cpu.setRegisters(c);
                cpu.step(); // RTE
                const m68k::Registers e = regs(cpu);
                CHECK_EQ(e.pc, want.pc);
                CHECK_EQ(e.d[1], 0x11111111u);
                CHECK_EQ(e.d[2], want.d[2]);
                CHECK_EQ(e.a[0], want.a[0]);
                CHECK_EQ(e.a[2], want.a[2]);
                CHECK_EQ(e.ssp, SSP);
            } else {
                // Registers to memory, MOVEM D1-D2/A0/A2,(A1): a fault in the third write; the handler changes A2
                start010(cpu, mem, 0x2700, {(uint16_t)(lng ? 0x48d1 : 0x4891), mask});
                mem.w16(Mem::handler(2), 0x4e73);
                m68k::Registers w = regs(cpu); // with this instruction's prefetch
                for (int i = 0; i < 8; i++) w.d[i] = r.d[i];
                w.a[0] = DATA;
                w.a[1] = DATA + 0x100;
                w.a[2] = r.a[2];
                cpu.setRegisters(w);
                mem.clearLog();
                mem.failAt = lng ? 5 : 3; // the mask, then two writes per long word: the first of A0's
                cpu.step();
                CHECK_EQ(regs(cpu).pc, Mem::handler(2));
                CHECK_EQ(mem.r32(regs(cpu).ssp + 10), DATA + 0x100 + 2 * s);
                m68k::Registers c = regs(cpu);
                c.a[2] = 0x22222222;
                cpu.setRegisters(c);
                cpu.step(); // RTE
                CHECK_EQ(regs(cpu).pc, CODE + 4);
                CHECK_EQ(mem.r16(DATA + 0x100 + 3 * s + s - 2), 0x2222); // A2's low word: the handler's
                CHECK_EQ(mem.r16(DATA + 0x100 + 2 * s + s - 2), (uint16_t)DATA); // A0
            }
        }
    }
}

// TAS (A0) with the fault address changed by the handler (RR clear), the read or the write failed: the read and the
// write of the read-modify-write cycle both go to the new address. UM 6.3.9.2: "If the faulted bus cycle is a
// read-modify-write, the entire cycle is rerun, whether the fault occurred during the read or the write operation."
// With RR set: "the entire read-modify-write cycle is assumed to have been completed by software" (testChangedLog and
// tests/m68010_continuation_test)
void testTasMovedFault() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    for (int failWrite = 0; failWrite < 2; failWrite++) {
        start010(cpu, mem, 0x2700, {0x4ad0});
        mem.w16(Mem::handler(2), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA;
        cpu.setRegisters(r);
        mem.w16(DATA, 0x0100);
        mem.w16(DATA + 0x10, 0x0200);
        mem.clearLog();
        mem.failAt = failWrite ? 1 : 0;
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        const uint32_t f = regs(cpu).ssp;
        CHECK_EQ(mem.r32(f + 10), DATA);
        CHECK_EQ(mem.r16(f + 8) & 0x0800, 0x0800); // RM
        mem.w32(f + 10, DATA + 0x10);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, CODE + 2);
        CHECK_EQ(mem.r16(DATA), 0x0100);      // not written
        CHECK_EQ(mem.r16(DATA + 0x10), 0x8200); // read and written
    }
}

// An address error whose fault address the handler makes even (RR clear): the word is read or written there
void testAddressErrorMoved() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    for (int write = 0; write < 2; write++) {
        start010(cpu, mem, 0x2700, {write ? (uint16_t)0x3080 : (uint16_t)0x3010}); // MOVE.W D0,(A0) / (A0),D0
        mem.w16(Mem::handler(3), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.a[0] = DATA + 1;
        r.d[0] = write ? 0xabcd : 0;
        cpu.setRegisters(r);
        mem.w16(DATA + 0x20, 0x1234);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        const uint32_t f = regs(cpu).ssp;
        CHECK_EQ(mem.r32(f + 10), DATA + 1);
        mem.w32(f + 10, DATA + 0x20);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, CODE + 2);
        if (write) CHECK_EQ(mem.r16(DATA + 0x20), 0xabcd);
        else CHECK_EQ(regs(cpu).d[0] & 0xffff, 0x1234u);
    }
}

// An address error of a PC-relative read, run again by RTE with RR clear, faults again in program space: the second
// frame is the first one (UM 6.3.10: "another address error exception occurs")
void testAddressErrorAgainPcRelative() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    start010(cpu, mem, 0x2700, {0x303a, 0x0001}); // MOVE.W 1(PC),D0: the operand at CODE + 3
    mem.w16(Mem::handler(3), 0x4e73);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    const uint32_t f = regs(cpu).ssp;
    const uint16_t ssw = mem.r16(f + 8);
    CHECK_EQ(ssw & 7, 6u); // supervisor program
    CHECK_EQ(mem.r32(f + 10), CODE + 3);
    cpu.step(); // RTE: the read again, the same address error
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    CHECK_EQ(regs(cpu).ssp, f);
    CHECK_EQ(mem.r16(f + 8), ssw);
    CHECK_EQ(mem.r32(f + 10), CODE + 3);
}

// Fable's and astra's points on the frame and its continuation:
// - +32 is the instruction's first word also for MOVE.W D0,-(A0), whose write comes after the next opcode is read;
// - all 32 bits of the fault address are in the frame (24 on the bus);
// - a long word read at an odd address that the handler did word by word (RR set) is written back with a check;
// - a MOVE.L whose fault addresses the handler moves (RR clear): each word goes to its moved address;
// - an interrupt out of STOP whose stacking fails: RTE goes on with the instruction after STOP
void testFrameDetails() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    // MOVE.W D0,-(A0): a bus error on the write, and an address error
    for (int odd = 0; odd < 2; odd++) {
        start010(cpu, mem, 0x2700, {0x3100});
        mem.w16(Mem::handler(2), 0x4e73);
        mem.w16(Mem::handler(3), 0x4e73);
        m68k::Registers r = regs(cpu);
        r.a[0] = odd ? DATA + 3 : DATA + 2;
        cpu.setRegisters(r);
        mem.clearLog();
        if (!odd) { // the first write
            cpu.step();
            int w = -1;
            for (int k = 0; k < mem.count; k++)
                if (mem.log[k].write && w < 0) w = k;
            start010(cpu, mem, 0x2700, {0x3100});
            mem.w16(Mem::handler(2), 0x4e73);
            cpu.setRegisters(r);
            mem.clearLog();
            mem.failAt = w;
        }
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(odd ? 3 : 2));
        CHECK_EQ(mem.r16(regs(cpu).ssp + 32), 0x3100);
        CHECK_EQ(mem.r32(regs(cpu).ssp + 28), CODE);
    }
    // A0 = $FF002001: the frame has $FF002001; moved to $FF003000 (RR clear), the read goes to $003000
    start010(cpu, mem, 0x2700, {0x3010}); // MOVE.W (A0),D0
    mem.w16(Mem::handler(3), 0x4e73);
    m68k::Registers r = regs(cpu);
    r.a[0] = 0xff002001;
    r.d[0] = 0;
    cpu.setRegisters(r);
    mem.w16(DATA, 0x1234);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    uint32_t f = regs(cpu).ssp;
    CHECK_EQ(mem.r32(f + 10), 0xff002001u);
    mem.w32(f + 10, 0xff000000u | DATA);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, CODE + 2);
    CHECK_EQ(regs(cpu).d[0], 0x1234u);
    // ADD.L D0,(A0) at an odd address, both reads done by the handler: the write back is an address error (low word
    // first, as the write of a read-modify-write long word)
    start010(cpu, mem, 0x2700, {0xd190});
    mem.w16(Mem::handler(3), 0x4e73);
    r = regs(cpu);
    r.a[0] = DATA + 1;
    r.d[0] = 1;
    cpu.setRegisters(r);
    for (int k = 0; k < 2; k++) {
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        f = regs(cpu).ssp;
        CHECK_EQ(mem.r32(f + 10), DATA + 1 + 2 * (uint32_t)k);
        CHECK_EQ(mem.r16(f + 8) & 0x0100, 0x0100); // a read
        mem.w16(f + 20, (uint16_t)(k ? 0x5678 : 0x1234));
        mem.w16(f + 8, (uint16_t)(mem.r16(f + 8) | 0x8000));
    }
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(3));
    f = regs(cpu).ssp;
    CHECK_EQ(mem.r32(f + 10), DATA + 3);
    CHECK_EQ(mem.r16(f + 8) & 0x0100, 0); // a write
    CHECK_EQ(mem.r16(f + 16), 0x5679);    // the low word of $12345678 + 1
    // MOVE.L D0,(A0) at an odd address, both fault addresses moved by the handler (RR clear)
    start010(cpu, mem, 0x2700, {0x2080});
    mem.w16(Mem::handler(3), 0x4e73);
    r = regs(cpu);
    r.a[0] = DATA + 1;
    r.d[0] = 0x11223344;
    cpu.setRegisters(r);
    cpu.step();
    for (int k = 0; k < 2; k++) {
        CHECK_EQ(regs(cpu).pc, Mem::handler(3));
        f = regs(cpu).ssp;
        CHECK_EQ(mem.r32(f + 10), DATA + 1 + 2 * (uint32_t)k);
        mem.w32(f + 10, DATA + 0x20 + 2 * (uint32_t)k);
        cpu.step();
    }
    CHECK_EQ(regs(cpu).pc, CODE + 2);
    CHECK_EQ(mem.r32(DATA + 0x20), 0x11223344u);
    // STOP #$2000, then an interrupt whose first stack write fails; the device drops its request. After the RTE the
    // CPU runs the NOP after STOP (it does not stop again)
    start010(cpu, mem, 0x2700, {0x4e72, 0x2000, 0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    cpu.step(); // STOP
    CHECK_EQ(cpu.stopped(), true);
    cpu.setIPL(3);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    f = regs(cpu).ssp;
    CHECK_EQ(mem.r16(f + 26) & 0x020f, 0x0201u); // kind 1, out of STOP
    CHECK_EQ(mem.r32(f + 28), CODE + 4);
    cpu.setIPL(0);
    cpu.step(); // RTE
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(regs(cpu).pc, CODE + 4);
    CHECK_EQ(regs(cpu).prefetch[0], 0x4e71);
    cpu.step(); // the NOP
    CHECK_EQ(regs(cpu).pc, CODE + 6);
    // The same, and RTE's fetch of the instruction after STOP fails (its first word, then its second): the frame is the
    // same kind 1 frame out of STOP, and its RTE goes on
    for (int k = 0; k < 2; k++) {
        start010(cpu, mem, 0x2700, {0x4e72, 0x2000, 0x4e71});
        mem.w16(Mem::handler(2), 0x4e73);
        cpu.step();
        cpu.setIPL(3);
        mem.clearLog();
        mem.failAt = 0;
        cpu.step();
        cpu.setIPL(0);
        mem.clearLog();
        mem.failAt = 26 + k; // RTE reads 26 words of the frame, then the instruction
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(2));
        f = regs(cpu).ssp;
        CHECK_EQ(mem.r16(f + 26) & 0x020f, 0x0201u);
        CHECK_EQ(mem.r32(f + 28), CODE + 4);
        CHECK_EQ(mem.r32(f + 10), CODE + 4 + 2 * (uint32_t)k);
        CHECK_EQ(mem.r16(f + 8) & 0x2000, 0x2000); // IF
        CHECK_EQ(mem.r16(f), 0x2000); // the SR after the RTE: STOP's
        cpu.step(); // RTE
        CHECK_EQ(regs(cpu).pc, CODE + 4);
        CHECK_EQ(regs(cpu).sr, 0x2000);
        CHECK_EQ(regs(cpu).ssp, SSP);
        cpu.step(); // the NOP
        CHECK_EQ(regs(cpu).pc, CODE + 6);
    }
    // An NMI (level 7, the mask at 7) whose stacking fails: the frame marks it (bit 4 of +26), and after the RTE it is
    // taken again although IPL has stayed at 7
    start010(cpu, mem, 0x2700, {0x4e71, 0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    cpu.setIPL(7);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    f = regs(cpu).ssp;
    CHECK_EQ(mem.r16(f + 26) & 0x021f, 0x0011u);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, CODE);
    cpu.step(); // the NMI again
    CHECK_EQ(regs(cpu).pc, Mem::handler(31));
    cpu.setIPL(0);
    // The same, and the device drops its request before the RTE: the NMI is lost
    start010(cpu, mem, 0x2700, {0x4e71, 0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    cpu.step(); // a NOP at IPL 0, so that 7 is an edge
    cpu.setIPL(7);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(mem.r16(regs(cpu).ssp + 26) & 0x021f, 0x0011u);
    cpu.setIPL(0);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, CODE + 2);
    cpu.step(); // the NOP
    CHECK_EQ(regs(cpu).pc, CODE + 4);
    // The same out of STOP #$2700, and RTE's fetch after STOP fails too: the second frame keeps both marks
    start010(cpu, mem, 0x2700, {0x4e72, 0x2700, 0x4e71});
    mem.w16(Mem::handler(2), 0x4e73);
    cpu.step();
    cpu.setIPL(7);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step();
    CHECK_EQ(mem.r16(regs(cpu).ssp + 26) & 0x021f, 0x0211u);
    mem.clearLog();
    mem.failAt = 26;
    cpu.step(); // RTE: its fetch fails
    CHECK_EQ(regs(cpu).pc, Mem::handler(2));
    CHECK_EQ(mem.r16(regs(cpu).ssp + 26) & 0x021f, 0x0211u);
    cpu.step(); // RTE
    CHECK_EQ(regs(cpu).pc, CODE + 4);
    cpu.step(); // the NMI again
    CHECK_EQ(regs(cpu).pc, Mem::handler(31));
    cpu.setIPL(0);
}

} // namespace

// ---------------------------------------------------------------- M9.8: loop mode (more in tests/m68010/loop_test.cpp)

// MOVE.W (A0)+,(A1)+ (or looped) and DBF D6 with displacement disp
void startLoop(m68k::Cpu& cpu, Mem& mem, uint16_t disp, uint16_t looped = 0x32d8) {
    start010(cpu, mem, 0x2000, {looped, 0x51ce, disp});
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    r.a[1] = DATA + 0x100;
    r.d[6] = 5;
    cpu.setRegisters(r);
    mem.w16(Mem::handler(27), 0x4e73);
}

void testLoopState() {
    // An interrupt pending after the MOVE of pass 0, 1 and 2: in loop mode (from the first branch back, so passes 1 and
    // 2; UM A-2) the DBcc runs first, in the same step (stacked PC: the MOVE); in pass 0 the two are ordinary
    // instructions, and the interrupt is taken before the DBcc (stacked PC: the DBcc). Also after MULU.W (A0)+,D1,
    // which is not looped
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    for (int c = 0; c < 4; c++) {
        const int pass = c == 3 ? 2 : c;
        const bool loop = c == 1 || c == 2;
        startLoop(cpu, mem, 0xfffc, c == 3 ? 0xc2d8 : 0x32d8);
        for (int i = 0; i < 2 * pass + 1; i++) cpu.step(); // up to the MOVE (MULU) of the pass
        cpu.setIPL(3);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(27));
        CHECK_EQ(mem.r32(regs(cpu).ssp + 2), loop ? CODE : CODE + 2);
        CHECK_EQ(regs(cpu).d[6], 5u - (unsigned)pass - (loop ? 1 : 0));
        cpu.setIPL(0);
    }
    // In loop mode, an interrupt requested after the DBcc is taken before the looped instruction, and ends the loop
    startLoop(cpu, mem, 0xfffc);
    for (int i = 0; i < 2; i++) cpu.step(); // the DBcc that starts loop mode
    cpu.setIPL(3);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(27));
    CHECK_EQ(mem.r32(regs(cpu).ssp + 2), CODE);
    CHECK_EQ(regs(cpu).d[6], 4u);
    cpu.setIPL(0);
    mem.clearLog();
    cpu.step(); // RTE, then the MOVE is read again
    CHECK_EQ(mem.readAt(CODE), true);
    // In loop mode, a level 7 request that has gone (an NMI made pending by RTE): the step is the DBcc alone
    startLoop(cpu, mem, 0xfffc);
    for (int i = 0; i < 5; i++) cpu.step(); // the MOVE of pass 2, in loop mode
    m68k::CpuState st;
    cpu.saveState(st);
    st.nmiPending = true;
    CHECK_EQ(cpu.loadState(st), true);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, CODE);
    CHECK_EQ(regs(cpu).d[6], 2u);
    // loadState(): the loop fields only for the 68010
    static m68k::Cpu cpu000(&mem);
    for (int field = 0; field < 3; field++) {
        m68k::CpuState st;
        cpu000.saveState(st);
        if (field == 0) st.loopActive = true;
        if (field == 1) st.loopOp = 0x32d8;
        if (field == 2) st.loopStart = 1;
        CHECK_EQ(cpu000.loadState(st), false);
    }
    // ... and on the 68010: in loop mode a loopable loopOp, and IRD that holds it or the DBcc; outside it, all 0
    startLoop(cpu, mem, 0xfffc);
    for (int i = 0; i < 3; i++) cpu.step(); // the MOVE of pass 1, in loop mode: IRD holds the DBcc
    cpu.saveState(st);
    CHECK_EQ(st.loopActive, true);
    CHECK_EQ(st.loopOp, 0x32d8u);
    CHECK_EQ(st.ird, 0x51ceu);
    for (int c = 0; c < 7; c++) {
        m68k::CpuState t = st;
        if (c == 1) t.loopOp = 0x4ef9; // JMP
        if (c == 2) t.ird = 0x4e71;
        if (c == 3) t.ird = t.loopOp, t.irc = 0x51ce; // the start of a pass
        if (c == 4) t.loopActive = false;
        if (c == 5) t.loopActive = false, t.loopOp = 0, t.loopStart = 0;
        if (c == 6) t.ird = t.loopOp, t.irc = 0x4e71; // the instruction, but no DBcc after it
        CHECK_EQ(cpu.loadState(t), c == 0 || c == 3 || c == 5);
    }
}

// Only an instruction of UM Table A-1 is looped: MULU.W (A0)+,D1 is read on each pass, MOVE.W (A0)+,(A1)+ only twice
// (at the start, and by the first branch back)
void testLoopable() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    for (uint16_t looped : {0x32d8, 0xc2d8}) {
        startLoop(cpu, mem, 0xfffc, looped);
        mem.clearLog();
        for (int i = 0; i < 4; i++) cpu.step(); // two passes
        mem.clearLog();
        for (int i = 0; i < 4; i++) cpu.step();
        CHECK_EQ(mem.readAt(CODE), looped == 0xc2d8);
        CHECK_EQ(regs(cpu).d[6], 1u);
    }
}

// The clocks of a pass in loop mode (MOVE.W (A0)+,(A1)+: 14, Table 9-3; already pass 1, after the first branch back)
// with waits on top, across a wrap of the cycle counter, and an interrupt in loop mode after MOVE.W (A0)+,-(A1) and after RTE went on in loop mode; not when the DBcc
// is the first instruction of a handler
void testLoopClocks() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    for (int c = 0; c < 3; c++) {
        startLoop(cpu, mem, 0xfffc);
        for (int i = 0; i < 2; i++) cpu.step(); // pass 0: loop mode from its DBcc
        if (c == 2) cpu.setCycles(~0ull - 5);
        mem.wait = c == 1 ? 2 : 0;
        const uint64_t at = cpu.cycles();
        cpu.step();
        cpu.step();
        CHECK_EQ(cpu.cycles() - at, c == 1 ? 18u : 14u);
        mem.wait = 0;
    }
    for (int c = 0; c < 2; c++) {
        startLoop(cpu, mem, 0xfffc, c == 0 ? 0x3318 : 0x32d8);
        for (int i = 0; i < 4; i++) cpu.step(); // two passes: in loop mode
        if (c == 1) { // a bus error on the read of the MOVE; the handler masks the interrupt until its RTE
            mem.w16(Mem::handler(2), 0x46fc);
            mem.w16(Mem::handler(2) + 2, 0x2700);
            mem.w16(Mem::handler(2) + 4, 0x4e73);
            mem.clearLog();
            mem.failAt = 0;
            cpu.step();
            cpu.step(); // MOVE #$2700,SR
            cpu.setIPL(3);
        }
        cpu.step(); // the MOVE (c == 1: RTE, and the MOVE again in loop mode)
        cpu.setIPL(3);
        cpu.step();
        CHECK_EQ(regs(cpu).pc, Mem::handler(27));
        CHECK_EQ(mem.r32(regs(cpu).ssp + 2), CODE);
        CHECK_EQ(regs(cpu).d[6], 2u);
        cpu.setIPL(0);
    }
    startLoop(cpu, mem, 0xfffc);
    mem.w16(Mem::handler(2), 0x51ce);
    mem.w16(Mem::handler(2) + 2, 0xfffc);
    mem.clearLog();
    mem.failAt = 0;
    cpu.step(); // the bus error of the MOVE
    cpu.setIPL(3);
    cpu.step();
    CHECK_EQ(regs(cpu).pc, Mem::handler(27));
    CHECK_EQ(mem.r32(regs(cpu).ssp + 2), Mem::handler(2));
    CHECK_EQ(regs(cpu).d[6], 5u);
    cpu.setIPL(0);
}

// A loop that ends in pass 1, the first pass in loop mode: by the count (D6 = 1) or by the condition (DBEQ, the second
// word moved is 0). The pass has the "terminated" clocks of Table 9-3 (count expired 18, cc true 20) and reads only
// the two words after the DBcc
void testLoopEndsInPass1() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    for (int cc = 0; cc < 2; cc++) {
        startLoop(cpu, mem, 0xfffc);
        if (cc) mem.w16(CODE + 2, 0x57ce); // DBEQ D6
        mem.w16(DATA, 0x1234);
        mem.w16(DATA + 2, cc ? 0 : 0x5678);
        m68k::Registers r = regs(cpu);
        r.d[6] = cc ? 5 : 1;
        r.prefetch[1] = mem.r16(CODE + 2); // the DBcc
        cpu.setRegisters(r);
        cpu.step();
        cpu.step(); // pass 0: the DBcc branches back, loop mode starts
        mem.clearLog();
        const uint64_t at = cpu.cycles();
        cpu.step();
        cpu.step(); // pass 1: the MOVE and the DBcc that ends the loop
        CHECK_EQ(cpu.cycles() - at, (cc ? 20u : 18u));
        CHECK_EQ(regs(cpu).pc, CODE + 6);
        CHECK_EQ(regs(cpu).d[6] & 0xffff, (cc ? 4u : 0xffffu));
        CHECK_EQ(mem.readAt(CODE), false);
        CHECK_EQ(mem.readAt(CODE + 2), false);
        CHECK_EQ(mem.readAt(CODE + 4), false);
        CHECK_EQ(mem.readAt(CODE + 6) && mem.readAt(CODE + 8), true);
        CHECK_EQ(mem.r16(DATA + 0x102), (cc ? 0u : 0x5678u));
    }
}

// setModel() ends the loop: the state of the other model is valid, and back on the 68010 the loop reads its words again
void testLoopSetModel() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    for (m68k::Model other : {m68k::Model::M68000, m68k::Model::M68020}) {
        startLoop(cpu, mem, 0xfffc);
        for (int i = 0; i < 5; i++) cpu.step(); // in loop mode, after the MOVE
        if (!cpu.setModel(other)) continue; // a build without the 68020
        m68k::CpuState st;
        cpu.saveState(st);
        CHECK_EQ(st.loopActive || st.loopOp != 0 || st.loopStart != 0, false);
        CHECK_EQ(cpu.loadState(st), true);
        CHECK_EQ(cpu.setModel(m68k::Model::M68010), true);
        mem.clearLog();
        cpu.step(); // DBcc: reads the MOVE again
        CHECK_EQ(mem.readAt(CODE), true);
    }
}

// Code changed by the looped instruction: loop mode starts only if the words read by the branch are a loopable
// instruction and the same DBcc; once in it, no word is read, so a change of the loop's words is not seen (UM A-2)
void testLoopChangedCode() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    // MOVE.W (A0)+,(A1)+ writes NOP over the DBcc, then a DBcc after the NOP (it branches to the NOP)
    start010(cpu, mem, 0x2000, {0x32d8, 0x51ce, 0xfffc, 0xfffc});
    m68k::Registers r = regs(cpu);
    r.a[0] = DATA;
    r.a[1] = CODE + 2;
    r.d[6] = 5;
    cpu.setRegisters(r);
    mem.w16(DATA, 0x4e71);
    mem.w16(DATA + 2, 0x51ce);
    for (int i = 0; i < 6; i++) cpu.step(); // MOVE, DBcc, MOVE, NOP, DBcc at +4, NOP
    CHECK_EQ(regs(cpu).a[1], CODE + 6);
    CHECK_EQ(regs(cpu).a[0], DATA + 4);
    CHECK_EQ(regs(cpu).pc, CODE + 4); // after the NOP, read at the branch of the DBcc at +4
    CHECK_EQ(regs(cpu).d[6], 3u);
    // MOVE.W (A0)+,(A1) writes +2 over the DBcc's displacement from pass 1 on, in loop mode: all six passes run
    start010(cpu, mem, 0x2000, {0x3298, 0x51ce, 0xfffc, 0x4e71});
    r = regs(cpu);
    r.a[0] = DATA;
    r.a[1] = CODE + 4;
    r.d[6] = 5;
    cpu.setRegisters(r);
    mem.w16(DATA, 0xfffc);
    for (uint32_t i = 1; i < 6; i++) mem.w16(DATA + 2 * i, 0x0002);
    for (int i = 0; i < 12; i++) cpu.step();
    CHECK_EQ(regs(cpu).a[0], DATA + 12);
    CHECK_EQ(regs(cpu).d[6], 0xffffu);
    CHECK_EQ(mem.r16(CODE + 4), 0x0002u);
    CHECK_EQ(regs(cpu).pc, CODE + 6);
}

// A frame of a fault in loop mode: RTE takes the loop state (bit 14 at +26) only for a loopable instruction with the
// DBcc in IRC (+34), or the DBcc after one (its looped instruction at +56); bit 15 must be 0
void testLoopFrame() {
    static FailMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    struct Change {
        uint16_t version, op, last, irc;
        bool ok;
    };
    const Change kChanges[] = {{0x4000, 0x32d8, 0, 0x51ce, true},       {0x8000, 0x32d8, 0, 0x51ce, false},
                               {0xc000, 0x32d8, 0, 0x51ce, false},      {0x4000, 0x4e71, 0, 0x51ce, false},
                               {0x4000, 0x32d8, 0, 0x4e71, false},      {0x4000, 0x51ce, 0x32d8, 0xfffc, true},
                               {0x8000, 0x51ce, 0x32d8, 0xfffc, false}};
    for (const Change& c : kChanges) {
        startLoop(cpu, mem, 0xfffc);
        mem.w16(Mem::handler(2), 0x4e73);
        mem.clearLog();
        mem.failAt = 0; // the read of the MOVE
        cpu.step();
        CHECK_EQ(regs(cpu).ssp, F8);
        mem.w16(F8 + 26, (uint16_t)(mem.r16(F8 + 26) | c.version));
        mem.w16(F8 + 32, c.op);
        mem.w16(F8 + 34, c.irc); // IRC: after the looped instruction, its DBcc
        mem.w16(F8 + 56, c.last);
        cpu.step(); // RTE
        CHECK_EQ(regs(cpu).pc == Mem::handler(14), !c.ok);
    }
}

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
    testMovec();
    testMovecIllegal();
    testRtd();
    testMoveFromCcrSr();
    testMoves();
    testMovesModes();
    testMovesSameRegister();
    testMovesFaults();
    testMovesCallbacks();
    testBkpt();
    testClrOdd();
    testFrame8();
    testContinuationBetween();
    testForgedFrame();
    testForgedRmFrame();
    testContinuationOddLong();
    testChangedLog();
    testRteNesting();
    testMovemContinuation();
    testTasMovedFault();
    testAddressErrorMoved();
    testAddressErrorAgainPcRelative();
    testFrameDetails();
    testRteSecondFault();
    testLoopState();
    testLoopable();
    testLoopClocks();
    testLoopEndsInPass1();
    testLoopSetModel();
    testLoopChangedCode();
    testLoopFrame();
    printf(failures ? "FAILED (%d failures)\n" : "PASSED (%d failures)\n", failures);
    return failures ? 1 : 0;
}
