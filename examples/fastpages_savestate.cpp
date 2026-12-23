// Fast pages and save states.
//
// The board is 64 KB of RAM at $000000 (mirrored over the 16 MB address space), with a small 68000 program that
// fills 4 KB of RAM with a pattern and computes a checksum of it. The example runs the program three ways and
// checks that all give the same result and the same cycle count:
//
// 1. Every memory access goes through the Bus callbacks.
// 2. With fast pages: the RAM page is mapped with Cpu::setFastPage(), so the CPU reads and writes it directly and
//    the Bus is not called for it. Fast pages change the speed of the emulation, not the timing of the 68000: the
//    cycle count is the same.
// 3. Save and restore: run part of the program, save the CPU (Cpu::saveState()) and the RAM, run to the end, then
//    restore both into a new Cpu and run to the end again. A save state is the CpuState plus the memory and the
//    devices; the fast page tables and the Bus pointer are not part of CpuState, so set them up again.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

const uint32_t RAM_SIZE = 0x10000; // one fast page: 64 KB (address bits 23-16 select the page)
const uint32_t RESULT = 0x1f00;    // where the program stores the checksum

class Board : public m68k::Bus {
public:
    uint8_t ram[RAM_SIZE];
    unsigned long busCalls = 0; // how many times the CPU called the Bus

    uint8_t read8(uint32_t addr, int) override {
        busCalls++;
        return ram[addr & (RAM_SIZE - 1)];
    }
    uint16_t read16(uint32_t addr, int) override { // addr is even
        busCalls++;
        addr &= RAM_SIZE - 1;
        return (uint16_t)((ram[addr] << 8) | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override {
        busCalls++;
        ram[addr & (RAM_SIZE - 1)] = value;
    }
    void write16(uint32_t addr, uint16_t value, int) override {
        busCalls++;
        addr &= RAM_SIZE - 1;
        ram[addr] = (uint8_t)(value >> 8);
        ram[addr + 1] = (uint8_t)value;
    }
};

// The program, assembled by hand. Each line: address, words, instruction.
const uint16_t kProgram[] = {
    0x41f8, 0x2000, // $1000        lea     $2000.w,a0
    0x323c, 0x0fff, // $1004        move.w  #4095,d1
    0x7000,         // $1008        moveq   #0,d0
    0x10c0,         // $100a fill:  move.b  d0,(a0)+         ; 4096 bytes: 0, 7, 14, ...
    0x5e00,         // $100c        addq.b  #7,d0
    0x51c9, 0xfffa, // $100e        dbra    d1,fill
    0x41f8, 0x2000, // $1012        lea     $2000.w,a0
    0x323c, 0x0fff, // $1016        move.w  #4095,d1
    0x7400,         // $101a        moveq   #0,d2            ; checksum
    0x7600,         // $101c        moveq   #0,d3
    0x1618,         // $101e sum:   move.b  (a0)+,d3
    0xd483,         // $1020        add.l   d3,d2
    0xe39a,         // $1022        rol.l   #1,d2
    0x51c9, 0xfff8, // $1024        dbra    d1,sum
    0x21c2, 0x1f00, // $1028        move.l  d2,$1f00.w
    0x4e72, 0x2700, // $102c        stop    #$2700
};

// The same computation on the host, to check the result
uint32_t expectedChecksum() {
    uint32_t sum = 0;
    uint8_t v = 0;
    for (int i = 0; i < 4096; i++, v = (uint8_t)(v + 7)) {
        sum += v;
        sum = (sum << 1) | (sum >> 31);
    }
    return sum;
}

void put16(Board& b, uint32_t addr, uint16_t v) {
    b.ram[addr] = (uint8_t)(v >> 8);
    b.ram[addr + 1] = (uint8_t)v;
}

void load(Board& b) {
    memset(b.ram, 0, sizeof b.ram);
    put16(b, 0, 0x0000); // initial SSP = $8000
    put16(b, 2, 0x8000);
    put16(b, 4, 0x0000); // initial PC = $1000
    put16(b, 6, 0x1000);
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) put16(b, 0x1000 + (uint32_t)i * 2, kProgram[i]);
    b.busCalls = 0;
}

// Map the RAM as a fast page for user and supervisor accesses. Every page of the 16 MB space mirrors the RAM, but
// the program only uses page 0.
void mapFastPages(m68k::Cpu& cpu, Board& b) {
    cpu.setFastPage(false, 0, b.ram, b.ram);
    cpu.setFastPage(true, 0, b.ram, b.ram);
}

// step() until the program has executed its STOP. (run() would also do, but in STOP it keeps counting idle cycles
// up to the end of its budget, so the cycle count would depend on the budget.)
void runToStop(m68k::Cpu& cpu) {
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 10000000) cpu.step();
}

uint32_t result(const Board& b) {
    return ((uint32_t)b.ram[RESULT] << 24) | ((uint32_t)b.ram[RESULT + 1] << 16) | ((uint32_t)b.ram[RESULT + 2] << 8) |
           b.ram[RESULT + 3];
}

struct Outcome {
    uint32_t checksum;
    uint64_t cycles;
    unsigned long busCalls;
    bool stopped; // ended at the program's STOP (not halted, not out of cycles)
};

Outcome finish(m68k::Cpu& cpu, Board& b) {
    runToStop(cpu);
    Outcome o = {result(b), cpu.cycles(), b.busCalls, cpu.stopped() && !cpu.halted()};
    return o;
}

Board board;
Board board2;
uint8_t savedRam[RAM_SIZE]; // the rest of the save state: the memory (and, on a real board, the devices)

} // namespace

int main() {
    bool ok = true;
    const uint32_t want = expectedChecksum();

    // 1. Through the Bus only
    load(board);
    m68k::Cpu cpu1(&board);
    cpu1.reset();
    Outcome bus = finish(cpu1, board);
    printf("bus only:    checksum $%08x, %llu cycles, %lu bus calls\n", (unsigned)bus.checksum,
           (unsigned long long)bus.cycles, bus.busCalls);

    // 2. With fast pages
    load(board);
    m68k::Cpu cpu2(&board);
    mapFastPages(cpu2, board);
    cpu2.reset();
    Outcome fast = finish(cpu2, board);
    printf("fast pages:  checksum $%08x, %llu cycles, %lu bus calls\n", (unsigned)fast.checksum,
           (unsigned long long)fast.cycles, fast.busCalls);
    ok &= bus.stopped && fast.stopped && bus.checksum == want && fast.checksum == want && fast.cycles == bus.cycles && fast.busCalls == 0;

    // 3. Save in the middle, finish, then restore into a new Cpu and finish again
    load(board);
    m68k::Cpu cpu3(&board);
    mapFastPages(cpu3, board);
    cpu3.reset();
    cpu3.run((int64_t)(bus.cycles / 2));

    m68k::CpuState saved;
    cpu3.saveState(saved);
    memcpy(savedRam, board.ram, sizeof savedRam);
    printf("saved at:    %llu cycles\n", (unsigned long long)saved.cycles);

    Outcome first = finish(cpu3, board);

    memcpy(board2.ram, savedRam, sizeof board2.ram);
    m68k::Cpu cpu4(&board2); // the Bus is given to the constructor
    mapFastPages(cpu4, board2); // fast pages are not in CpuState
    if (!cpu4.loadState(saved)) {
        printf("loadState failed\n");
        return 1;
    }
    Outcome second = finish(cpu4, board2);
    printf("restored:    checksum $%08x, %llu cycles (first run: $%08x, %llu cycles)\n", (unsigned)second.checksum,
           (unsigned long long)second.cycles, (unsigned)first.checksum, (unsigned long long)first.cycles);
    ok &= first.stopped && second.stopped && first.checksum == want && second.checksum == want && second.cycles == first.cycles &&
          first.cycles == bus.cycles;

    printf("%s\n", ok ? "OK" : "FAILED");
    return ok ? 0 : 1;
}
