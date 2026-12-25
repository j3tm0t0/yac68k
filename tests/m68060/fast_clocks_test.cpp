// Random programs on two MC68060s: the memory of one has fast pages, the other makes every access through the Bus.
// After each instruction the registers and the clocks have to be the same, and at the end the memory. So the reference
// for the ways past the Bus (fast pages, the fast path of translated accesses) is the core without them. It says
// nothing about whether the clocks are right: that is in timing_test.cpp and timing_rules_test.cpp.
//
// Each program has its own translation (or none), with pages of 4 or 8 Kbytes, cache modes, CACR bits, wait states and
// PCR.ESS, and uses L and LE of the BUSCR. The second 64 Kbytes are a device in half of the programs: no fast page, and
// a part of it gives a bus error. Interrupts come between the instructions, and some instructions run with trace. An
// exception goes to a handler that does nothing; then the test goes on with the next instruction, in user or
// supervisor mode.
//
// Arguments: the number of programs, and the first one
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

uint32_t seed = 1;
uint32_t rnd(uint32_t n) {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return (seed >> 8) % n;
}
bool oneIn(uint32_t n) { return rnd(n) == 0; }

const uint32_t kSize = 0x20000, kCode = 0x1000, kCodeEnd = 0x1300, kHandler = 0x2000;
const uint32_t kStack = 0x3800, kUserStack = 0x3400;
const uint32_t kRoot = 0x8000, kPointers = 0x8200, kPages = 0x8400, kBad = 0x16000, kBadEnd = 0x16100;

struct Memory : public m68k::Bus {
    uint8_t ram[kSize];
    m68k::Cpu* cpu = nullptr;
    unsigned long calls = 0;
    bool device = false; // with a part that gives a bus error

    uint32_t get(uint32_t a, int size, int fc) {
        calls++;
        if (device && a >= kBad && a < kBadEnd) cpu->busError(a, false, fc);
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % kSize];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v, int fc) {
        calls++;
        if (device && a >= kBad && a < kBadEnd) cpu->busError(a, true, fc);
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) % kSize] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)get(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)get(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return get(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { put(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { put(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { put(a, 4, v, fc); }
};

struct Machine {
    Memory memory;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Cpu cpu;
    alignas(8) unsigned char extension[8192];

    Machine() : cpu(&memory) { memory.cpu = &cpu; }
    bool start() {
        return cpu.set68060(&unit, &fpu) && cpu.setModel(m68k::Model::M68060) && m68k::Cpu::extensionSize(0) <= 8192 &&
               cpu.setExtension(extension, m68k::Cpu::extensionSize(0));
    }
};

// The program: words at kCode, and where each instruction starts
struct Program {
    uint8_t image[kSize];
    uint32_t start[kCodeEnd - kCode], count, end;

    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) image[a + (uint32_t)i] = (uint8_t)v;
    }
    void word(uint32_t v) {
        put(end, 2, v);
        end += 2;
    }
    // (An), (An)+, -(An) or (d16,An) with A0 to A3, in the low bits of op
    void ea(uint32_t op) {
        const uint32_t mode = 2 + rnd(4);
        word(op | mode << 3 | rnd(4));
        if (mode == 5) word((rnd(64) - 32) & 0xffff);
    }
    void instruction() {
        const uint32_t an = rnd(4), dn = rnd(4) << 9;
        start[count++] = end;
        switch (rnd(29)) {
        case 0: return ea(0x2000 | dn); // MOVE.L, MOVE.W, MOVE.B <ea>,Dn
        case 1: return ea(0x3000 | dn);
        case 2: return ea(0x1000 | dn);
        case 3:
        case 4:
        case 5: { // MOVE Dn,<ea>
            const uint32_t mode = 2 + rnd(4);
            word((1 + rnd(3)) << 12 | an << 9 | mode << 6 | rnd(4));
            if (mode == 5) word((rnd(64) - 32) & 0xffff);
            return;
        }
        case 6: return ea(0xd180 | dn);         // ADD.L Dn,<ea>
        case 7: return ea(0xd080 | dn);         // ADD.L <ea>,Dn
        case 8: return word(0xd080 | dn | an);  // ADD.L Dn,Dn
        case 9: return word(0x5280 | an);       // ADDQ.L #1,Dn
        case 10: return two(0x48d0 | an, 0x0f); // MOVEM.L D0-D3,(An) and back
        case 11: return two(0x4cd0 | an, 0x0f);
        case 12: return two(0xefd0 | an, rnd(4) << 12 | rnd(32) << 6 | rnd(32)); // BFINS, BFEXTU
        case 13: return two(0xe9d0 | an, rnd(4) << 12 | rnd(32) << 6 | rnd(32));
        case 14: return word(0x4ad0 | an);                                 // TAS (An)
        case 15: return two(0x0ed0 | an, rnd(4) << 6 | rnd(4));            // CAS.L Dc,Du,(An)
        case 16: return two(0xf620 | an, 0x8000 | rnd(4) << 12);           // MOVE16 (An)+,(Am)+
        case 17: return two(0xf210 | an, oneIn(2) ? 0x4400 : 0x6400);      // FMOVE.S (An),FP0 and back
        case 18: return two(0xf210 | an, oneIn(2) ? 0x5400 : 0x7400);      // FMOVE.D
        case 19: return two(0x0e90 | an, rnd(4) << 12 | rnd(2) << 11);     // MOVES.L (An),Dn and back
        case 20: return word((oneIn(2) ? 0xf508u : 0xf510u) | an);         // PFLUSH (An), PFLUSHAN
        case 21: return word((oneIn(2) ? 0xf588u : 0xf5c8u) | an);         // PLPAW, PLPAR (An)
        case 22: return word(0xf408 | rnd(3) << 6 | 0x40 | rnd(2) << 5 | an); // CINVL, CPUSHL
        case 23: return word(0xf478);                                      // CPUSHA DC
        case 24: return two(0x4e7b, 0x5002);                               // MOVEC D5,CACR
        case 25: return two(0x4e7b, 0x6008);                               // BUSCR: L, L and LE, 0
        case 26:
        case 27: return two(0x4e7b, 0x7008);
        default: return two(0x4e7b, 0x4008);
        }
    }
    void two(uint32_t a, uint32_t b) {
        word(a);
        word(b);
    }
    // The memory: random operands, all vectors to kHandler, the tables, the instructions
    void make(bool large) { // large: pages of 8 Kbytes
        for (uint8_t& b : image) b = (uint8_t)rnd(256);
        for (uint32_t v = 0; v < 256; v++) put(4 * v, 4, kHandler);
        for (uint32_t a = kHandler; a < kHandler + 32; a += 2) put(a, 2, 0x4e71);
        put(kRoot, 4, kPointers | 2);
        put(kPointers, 4, kPages | 2);
        for (uint32_t i = 0; i < 64; i++) { // each page is mapped to itself
            const uint32_t mode = rnd(4) << 5;
            uint32_t d = i << (large ? 13 : 12) | mode | 0x19; // U, M, resident
            if (i >= (large ? 5u : 9u) && i < 32) {
                if (oneIn(4)) d &= ~0x18u;      // not used yet
                if (oneIn(12)) d |= 4;          // write protected
                if (oneIn(12)) d |= 0x80;       // supervisor only
                if (oneIn(16)) d = 0;           // not there
            }
            put(kPages + 4 * i, 4, d);
        }
        end = kCode;
        count = 0;
        while (end < kCodeEnd - 8) instruction();
        for (uint32_t a = end; a < kCodeEnd + 16; a += 2) put(a, 2, 0x4e71);
    }
    uint32_t next(uint32_t pc) const { // the first instruction after pc
        for (uint32_t i = 0; i < count; i++)
            if (start[i] > pc) return start[i];
        return end;
    }
};

Program program;
Machine fast, slow;
struct {
    unsigned long steps, exceptions, traces, interrupts, saved;
} n;

m68k::Registers registers(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

const char* compare(const m68k::Registers& a, const m68k::Registers& b) {
    if (memcmp(a.d, b.d, sizeof a.d) || memcmp(a.a, b.a, sizeof a.a)) return "D or A";
    if (a.pc != b.pc || a.sr != b.sr || a.usp != b.usp || a.ssp != b.ssp) return "PC, SR or SP";
    return fast.cpu.cycles() != slow.cpu.cycles() ? "clocks" : nullptr;
}

// Both go on at pc with new addresses, in user mode sometimes
void go(uint32_t pc) {
    m68k::Registers r = registers(slow.cpu);
    for (int i = 0; i < 4; i++) r.d[i] = rnd(0x1000000);
    for (int i = 0; i < 4; i++) r.a[i] = oneIn(4) ? kBad - 32 + rnd(320) : 0x9100 + rnd(0x16000);
    r.d[4] = 0;
    r.d[6] = 0x80000000;
    r.d[7] = 0xa0000000;
    r.sr = (uint16_t)((oneIn(4) ? 0 : 0x2000) | (oneIn(16) ? 0x8000 : 0) | rnd(8) << 8); // S, T, the interrupt mask
    r.ssp = kStack;
    r.usp = kUserStack;
    r.pc = pc;
    const uint8_t* const w = slow.memory.ram + pc;
    r.prefetch[0] = (uint16_t)(w[0] << 8 | w[1]);
    r.prefetch[1] = (uint16_t)(w[2] << 8 | w[3]);
    fast.cpu.setRegisters(r);
    slow.cpu.setRegisters(r);
}

// Program i. What is wrong, or a null pointer; pc: the instruction
const char* run(uint32_t i, uint32_t& pc) {
    seed = 0x9e3779b9u * i | 1;
    const bool large = oneIn(3);
    program.make(large);
    m68k::Mmu060Registers mmu;
    mmu.urp = mmu.srp = kRoot;
    if (!oneIn(4)) // E, P, NAD, NAI
        mmu.tc = 0x8000 | (large ? 0x4000 : 0) | (oneIn(8) ? 0x2000 : 0) | (oneIn(8) ? 0x1000 : 0);
    else if (oneIn(2)) mmu.dtt0 = 0x0000e000 | rnd(4) << 5;
    m68k::ControlRegisters control;
    slow.cpu.getControlRegisters(control);
    control.vbr = 0;
    control.sfc = (uint8_t)(oneIn(2) ? 1 : 5);
    control.dfc = (uint8_t)(oneIn(2) ? 1 : 5);
    control.cacr = 0;
    m68k::BusClass classes[2];
    for (m68k::BusClass& c : classes) {
        c.portWidth = 32;
        if (oneIn(2)) continue;
        c.waits.read8 = (uint8_t)rnd(5), c.waits.read16 = (uint8_t)rnd(5), c.waits.read32 = (uint8_t)rnd(5);
        c.waits.write8 = (uint8_t)rnd(5), c.waits.write16 = (uint8_t)rnd(5), c.waits.write32 = (uint8_t)rnd(5);
    }
    const bool device = oneIn(2), ess = oneIn(2);
    // CACR: the caches in some programs, ESB in half of them, NAD
    const uint32_t cacr = (oneIn(4) ? 0x80000000u : 0) | (oneIn(4) ? 0x8000u : 0) | (oneIn(2) ? 0x20000000u : 0) |
                          (oneIn(8) ? 0x40000000u : 0);
    for (Machine* m : {&fast, &slow}) {
        m68k::Cpu& cpu = m->cpu;
        memcpy(m->memory.ram, program.image, kSize);
        m->memory.calls = 0;
        m->memory.device = device;
        cpu.clearFastPages();
        cpu.reset();
        for (int k = 0; k < 2; k++)
            if (!cpu.setBusClass(k + 1, classes[k]) || !cpu.setPageClass((uint32_t)k, 1, k + 1)) return "a class";
        for (int k = 0; k < 4 && m == &fast; k++)
            if (!(k & 1) || !device) {
                uint8_t* const page = m->memory.ram + 0x10000 * (k & 1);
                cpu.setFastPage(k > 1, k & 1, page, page);
            }
        m68k::Control060Registers c;
        cpu.getControl060Registers(c);
        c.buscr = 0;
        c.pcr = (c.pcr & ~1u) | ess;
        if (!cpu.setMmu060Registers(mmu) || !cpu.setControl060Registers(c) || !cpu.setControlRegisters(control))
            return "a register";
        static m68k::CpuState state;
        cpu.saveState(state);
        if (!cpu.loadState(state)) return "loadState()"; // empties the caches
        cpu.setCycles(0);
    }
    go(kCode);
    for (Machine* m : {&fast, &slow}) {
        m68k::Registers r = registers(m->cpu);
        r.d[5] = cacr;
        m->cpu.setRegisters(r);
    }
    pc = kCode;
    for (int k = 0; k < 600 && pc < program.end; k++, n.steps++) {
        const int level = oneIn(20) ? 1 + (int)rnd(7) : 0;
        for (Machine* m : {&fast, &slow}) m->cpu.setIPL(level);
        fast.cpu.step();
        slow.cpu.step();
        const m68k::Registers r = registers(slow.cpu);
        if (const char* why = compare(registers(fast.cpu), r)) return why;
        if (slow.cpu.halted() || fast.cpu.halted()) break;
        if (r.pc >= kHandler && r.pc < kHandler + 32) {
            n.exceptions++;
            const uint8_t* const frame = slow.memory.ram + r.ssp;
            const uint32_t vector = (frame[6] & 15u) << 8 | frame[7]; // its offset
            n.traces += vector == 4 * 9;
            n.interrupts += vector >= 4 * 24 && vector < 4 * 32;
            go(program.next(pc));
        }
        pc = slow.cpu.pc();
    }
    n.saved += slow.memory.calls - fast.memory.calls;
    return memcmp(fast.memory.ram, slow.memory.ram, kSize) ? "memory" : nullptr;
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t programs = argc > 1 ? (uint32_t)atol(argv[1]) : 600, first = argc > 2 ? (uint32_t)atol(argv[2]) : 1;
    if (!fast.start() || !slow.start()) return printf("no 68060\n"), 1;
    int failures = 0;
    for (uint32_t i = first; i < first + programs && failures < 8; i++) {
        uint32_t pc = 0;
        if (const char* why = run(i, pc)) {
            const uint8_t* const w = program.image + pc;
            printf("  program %lu, instruction %02x%02x %02x%02x at %lx: %s (clocks: %lu, through the Bus %lu)\n",
                   (unsigned long)i, w[0], w[1], w[2], w[3], (unsigned long)pc, why, (unsigned long)fast.cpu.cycles(),
                   (unsigned long)slow.cpu.cycles());
            failures++;
        }
    }
    printf("  %lu instructions, %lu exceptions, %lu of them trace, %lu interrupts, %lu calls of the Bus saved\n",
           n.steps, n.exceptions, n.traces, n.interrupts, n.saved);
    if (argc == 1 && !failures &&
        (n.steps < 20000 || n.exceptions < 1000 || n.traces < 500 || n.interrupts < 500 || n.saved < 50000)) {
        printf("  too few of a kind\n");
        failures++;
    }
    printf("m68060 fast_clocks_test: %s\n", failures ? "FAIL" : "OK");
    return failures != 0;
}
