// Measures the run speed of the MC68030 with its MMU off and on, through the Bus and with fast pages, with its caches
// off and on, and with the fast path of translated accesses (src/m68030_mmu.inc) switched off, for comparison.
// Not a pass/fail test: CI runs it and prints the numbers.
//
//   yac68k_mmu_bench [seconds per measurement, default 0.5]
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>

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

// Million instructions per second. The clocks are not those of the 68030 yet, so they are not printed
double measure(bool mmu, bool fastPages, bool caches, bool fastPath, double seconds) {
    memset(board.ram, 0, sizeof board.ram);
    put16(2, 0xf000); // SSP
    put16(6, 0x1000); // PC
    for (size_t i = 0; i < sizeof kWork / sizeof kWork[0]; i++) put16(0x1000 + (uint32_t)i * 2, kWork[i]);
    m68k::Cpu cpu(&board);
    if (!cpu.setModel(m68k::Model::M68030)) return -1;
    YAC68K_LAUNDER(reinterpret_cast<m68k::detail::CpuCore*>(&cpu))->xlatOff_ = !fastPath;
    if (fastPages) cpu.setFastPage(true, 0, board.ram, board.ram);
    cpu.reset();
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = caches ? 0x101 : 0; // ED, EI
    if (!cpu.setControlRegisters(c)) return -1;
    if (mmu) {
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
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030)) {
        printf("the 68030 is not in the build\n");
        return 0;
    }
    printf("68030, million instructions/s with step():  MMU off   MMU on   MMU on, without the fast path\n");
    for (int i = 0; i < 4; i++) {
        const bool fast = i & 1, caches = i & 2;
        printf("  %-10s  caches %-3s                     %7.1f  %7.1f  %7.1f\n", fast ? "fast pages" : "Bus",
               caches ? "on" : "off", measure(false, fast, caches, true, seconds),
               measure(true, fast, caches, true, seconds), measure(true, fast, caches, false, seconds));
    }
    return 0;
}
