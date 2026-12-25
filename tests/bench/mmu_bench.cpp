// Measures the run speed of the MC68030, the MC68040 and the MC68060, those in the build, with the MMU off and on,
// through the Bus and with fast pages, with the caches off and on, and with the fast path of translated accesses
// (src/m68030_mmu.inc, src/m68040_mmu.inc) switched off, for comparison.
// Not a pass/fail test: CI runs it and prints the numbers.
//
//   yac68k_mmu_bench [seconds per measurement, default 0.5]
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>
#include <initializer_list>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

const uint32_t RAM_SIZE = 0x10000;

class Board : public m68k::Bus {
public:
    uint8_t ram[RAM_SIZE];
    uint8_t read8(uint32_t a, int) override { return ram[a & (RAM_SIZE - 1)]; }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)(read8(a, fc) << 8 | read8(a + 1, fc)); }
    uint32_t read32(uint32_t a, int fc) override { return (uint32_t)read16(a, fc) << 16 | read16(a + 2, fc); }
    void write8(uint32_t a, uint8_t v, int) override { ram[a & (RAM_SIZE - 1)] = v; }
    void write16(uint32_t a, uint16_t v, int fc) override {
        write8(a, (uint8_t)(v >> 8), fc);
        write8(a + 1, (uint8_t)v, fc);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        write16(a, (uint16_t)(v >> 16), fc);
        write16(a + 2, (uint16_t)v, fc);
    }
};

Board board;

// Copies 16 KB (five pages with the code's) and sums it, forever
const uint16_t kWork[] = {
    0x41f8, 0x2000, // $1000 start: lea     $2000.w,a0
    0x43f8, 0x6000, // $1004        lea     $6000.w,a1
    0x323c, 0x0fff, // $1008        move.w  #4095,d1
    0x2018,         // $100c copy:  move.l  (a0)+,d0
    0x22c0,         // $100e        move.l  d0,(a1)+
    0x51c9, 0xfffa, // $1010        dbra    d1,copy
    0x43f8, 0x6000, // $1014        lea     $6000.w,a1
    0x323c, 0x1fff, // $1018        move.w  #8191,d1
    0x3419,         // $101c sum:   move.w  (a1)+,d2
    0xd642,         // $101e        add.w   d2,d3
    0x51c9, 0xfffa, // $1020        dbra    d1,sum
    0x60da,         // $1024        bra.s   start
};

void put16(uint32_t a, uint16_t v) { board.write16(a, v, 5); }

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Million instructions per second: the cycles per instruction differ with the caches and the MMU, so clocks per
// second would not compare the forms
double measure(m68k::Model model, bool mmu, bool fastPages, bool caches, bool fastPath, double seconds) {
    memset(board.ram, 0, sizeof board.ram);
    put16(2, 0xf000); // SSP
    put16(6, 0x1000); // PC
    for (size_t i = 0; i < sizeof kWork / sizeof kWork[0]; i++) put16(0x1000 + (uint32_t)i * 2, kWork[i]);
    m68k::Cpu cpu(&board);
    static m68k::M68040Unit unit;
    static m68k::M68040Fpu fpu;
    cpu.set68040(&unit, &fpu);
    static m68k::M68060Unit unit060;
    static m68k::M68060Fpu fpu060;
    cpu.set68060(&unit060, &fpu060);
    const bool m68060 = model == m68k::Model::M68060;
    const bool m68040 = model == m68k::Model::M68040 || m68060; // the same bits in CACR and TC, and the same tables
    if (!cpu.setModel(model)) return -1;
    YAC68K_LAUNDER(reinterpret_cast<m68k::detail::CpuCore*>(&cpu))->xlatOff_ = !fastPath;
    if (fastPages) cpu.setFastPage(true, 0, board.ram, board.ram);
    cpu.reset();
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = !caches ? 0 : m68040 ? 0x80008000 : 0x101; // the data and the instruction cache
    if (!cpu.setControlRegisters(c)) return -1;
    if (mmu && m68040) { // physical = logical for the first 64 KB: a root, a pointer and a page table at $E000
        const auto put32 = [](uint32_t a, uint32_t v) { board.write32(a, v, 5); };
        put32(0xe000, 0xe20a), put32(0xe200, 0xe40a);                          // U
        for (uint32_t p = 0; p < 16; p++) put32(0xe400 + p * 4, p << 12 | 0x39); // copyback, M, U
        m68k::Mmu040Registers m;
        m68k::Mmu060Registers m060;
        m.tc = m060.tc = 0x8000; // E, pages of 4 KB
        m.urp = m.srp = m060.urp = m060.srp = 0xe000;
        if (!(m68060 ? cpu.setMmu060Registers(m060) : cpu.setMmu040Registers(m))) return -1;
    } else if (mmu) {
        m68k::MmuRegisters m;
        m.tc = 0x80c0aa00;                          // E, pages of 4 KB, TIA = TIB = 10
        m.crp = m.srp = (uint64_t)0x7fff0001 << 32; // DT = 1: physical = logical, without tables
        if (!cpu.setMmuRegisters(m)) return -1;
    }
    const double start = now();
    double t = start;
    uint64_t steps = 0;
    while (t < start + seconds) {
        for (int i = 0; i < 100000; i++) cpu.step();
        steps += 100000;
        t = now();
    }
    return (double)steps / (t - start) / 1e6;
}

} // namespace

int main(int argc, char** argv) {
    double seconds = argc > 1 ? atof(argv[1]) : 0.5;
    if (!(seconds > 0)) seconds = 0.5;
    for (m68k::Model model : {m68k::Model::M68030, m68k::Model::M68040, m68k::Model::M68060}) {
        const char* name = model == m68k::Model::M68030 ? "68030" : model == m68k::Model::M68040 ? "68040" : "68060";
        if (!m68k::Cpu::modelAvailable(model)) {
            printf("the %s is not in the build\n", name);
            continue;
        }
        printf("%s, million instructions/s with step():  MMU off   MMU on   MMU on, without the fast path\n", name);
        for (int i = 0; i < 4; i++) {
            const bool fast = i & 1, caches = i & 2;
            printf("  %-10s  caches %-3s                     %7.1f  %7.1f  %7.1f\n", fast ? "fast pages" : "Bus",
                   caches ? "on" : "off", measure(model, false, fast, caches, true, seconds),
                   measure(model, true, fast, caches, true, seconds),
                   measure(model, true, fast, caches, false, seconds));
        }
    }
    return 0;
}
