// Minimal example: 64 KB of RAM, a small 68000 program, and a memory-mapped output port.
//
// The program adds 1..10, writes the sum to RAM, prints "Hi" through the port at $FF0000
// (which is not RAM, so it goes through the Bus), and stops with STOP.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];

    // Addresses are 24 bits. RAM is mirrored over the low 16 MB except for the port.
    uint8_t read8(uint32_t addr, int) override { return ram[addr & 0xffff]; }
    uint16_t read16(uint32_t addr, int) override {
        addr &= 0xffff;
        return (uint16_t)((ram[addr] << 8) | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override {
        if (addr == 0xff0000) {
            putchar(value);
            return;
        }
        ram[addr & 0xffff] = value;
    }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        write8(addr, (uint8_t)(value >> 8), fc);
        write8(addr + 1, (uint8_t)value, fc);
    }
};

Board board;

const uint16_t kProgram[] = {
    0x7000,                 // $1000  moveq   #0,d0
    0x7201,                 // $1002  moveq   #1,d1
    0xd081,                 // $1004  loop: add.l d1,d0
    0x5281,                 // $1006  addq.l  #1,d1
    0x0c81, 0x0000, 0x000b, // $1008  cmpi.l  #11,d1
    0x66f4,                 // $100e  bne.s   loop
    0x23c0, 0x0000, 0x2000, // $1010  move.l  d0,$2000
    0x13fc, 0x0048, 0x00ff, 0x0000, // $1016 move.b #'H',$ff0000
    0x13fc, 0x0069, 0x00ff, 0x0000, // $101e move.b #'i',$ff0000
    0x13fc, 0x000a, 0x00ff, 0x0000, // $1026 move.b #'\n',$ff0000
    0x4e72, 0x2700,         // $102e  stop    #$2700
};

void put16(uint32_t addr, uint16_t v) {
    board.ram[addr] = (uint8_t)(v >> 8);
    board.ram[addr + 1] = (uint8_t)v;
}

} // namespace

int main() {
    memset(board.ram, 0, sizeof board.ram);
    // Reset vectors: initial SSP = $8000, initial PC = $1000
    put16(0, 0x0000);
    put16(2, 0x8000);
    put16(4, 0x0000);
    put16(6, 0x1000);
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) put16(0x1000 + (uint32_t)i * 2, kProgram[i]);

    m68k::Cpu cpu(&board);
    // Optional: let the CPU access RAM directly, without calling the Bus.
    // Page 0 (addresses $000000-$00FFFF) is plain RAM for both user and supervisor accesses.
    cpu.setFastPage(false, 0, board.ram, board.ram);
    cpu.setFastPage(true, 0, board.ram, board.ram);

    cpu.reset();
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 100000) cpu.step();

    m68k::Registers r;
    cpu.getRegisters(r);
    uint32_t sum = ((uint32_t)board.ram[0x2000] << 24) | (board.ram[0x2001] << 16) | (board.ram[0x2002] << 8) |
                   board.ram[0x2003];
    printf("d0=%u sum=%u pc=$%06x cycles=%llu\n", r.d[0], sum, r.pc, (unsigned long long)cpu.cycles());
    return cpu.stopped() && sum == 55 ? 0 : 1;
}
