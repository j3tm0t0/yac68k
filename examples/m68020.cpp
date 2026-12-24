// The MC68020: switching the model on, a Bus with 32-bit cycles, and the instruction cache.
//
// The program adds a table of 8 long words with a scaled index (a 68020 addressing mode), takes the low byte of the
// sum with a bit field instruction, and stops. It runs twice, with the instruction cache off and on: the results are
// the same, and with the cache on the loop's code comes from the cache, without bus cycles.
//
// The 68020 is in the build only with YAC68K_WITH_68020 (README, "MC68020"). Without it, setModel() returns false and
// the program says so.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    unsigned calls = 0; // Bus calls, to show what the cache saves

    // Addresses are 32 bits on the 68020. RAM is mirrored over the whole space.
    uint8_t read8(uint32_t addr, int) override {
        calls++;
        return ram[addr & 0xffff];
    }
    uint16_t read16(uint32_t addr, int) override { // addr is even
        calls++;
        addr &= 0xffff;
        return (uint16_t)(ram[addr] << 8 | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override {
        calls++;
        ram[addr & 0xffff] = value;
    }
    void write16(uint32_t addr, uint16_t value, int) override {
        calls++;
        addr &= 0xffff;
        ram[addr] = (uint8_t)(value >> 8);
        ram[addr + 1] = (uint8_t)value;
    }
    // The 68020 only: one 32-bit bus cycle, addr a multiple of 4. Without these two the default makes two 16-bit
    // calls. portWidth() is not overridden, so every address is a 32-bit port.
    uint32_t read32(uint32_t addr, int) override {
        calls++;
        addr &= 0xffff;
        return (uint32_t)ram[addr] << 24 | (uint32_t)ram[addr + 1] << 16 | (uint32_t)ram[addr + 2] << 8 | ram[addr + 3];
    }
    void write32(uint32_t addr, uint32_t value, int) override {
        calls++;
        addr &= 0xffff;
        ram[addr] = (uint8_t)(value >> 24);
        ram[addr + 1] = (uint8_t)(value >> 16);
        ram[addr + 2] = (uint8_t)(value >> 8);
        ram[addr + 3] = (uint8_t)value;
    }
};

Board board;

const uint16_t kProgram[] = {
    0x41f8, 0x2000, // $1000        lea     $2000.w,a0
    0x7000,         // $1004        moveq   #0,d0
    0x7200,         // $1006        moveq   #0,d1
    0xd0b0, 0x1400, // $1008 loop:  add.l   (a0,d1.w*4),d0
    0x5281,         // $100c        addq.l  #1,d1
    0x0c41, 0x0008, // $100e        cmpi.w  #8,d1
    0x66f4,         // $1012        bne.s   loop
    0xe9c0, 0x2608, // $1014        bfextu  d0{24:8},d2
    0x21c0, 0x3000, // $1018        move.l  d0,$3000.w
    0x11c2, 0x3004, // $101c        move.b  d2,$3004.w
    0x4e72, 0x2700, // $1020        stop    #$2700
};

void put16(uint32_t addr, uint16_t v) {
    board.ram[addr] = (uint8_t)(v >> 8);
    board.ram[addr + 1] = (uint8_t)v;
}

void load() {
    memset(board.ram, 0, sizeof board.ram);
    // Reset vectors: initial ISP = $8000, initial PC = $1000
    put16(2, 0x8000);
    put16(6, 0x1000);
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) put16(0x1000 + (uint32_t)i * 2, kProgram[i]);
    for (uint32_t i = 0; i < 8; i++) put16(0x2000 + 4 * i + 2, (uint16_t)(i + 1)); // the table: 1 to 8
}

// Runs the program from reset; true if it stopped with the right results
bool runOnce(m68k::Cpu& cpu, bool cache) {
    load();
    cpu.reset(); // also clears CACR
    if (cache) {
        // As a boot program would do with MOVEC: CACR.E (bit 0) enables the cache
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = 1;
        if (!cpu.setControlRegisters(c)) return false;
    }
    board.calls = 0;
    const uint64_t start = cpu.cycles();
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() - start < 100000) cpu.step();

    m68k::Registers r;
    cpu.getRegisters(r);
    const unsigned sum = (unsigned)(board.ram[0x3002] << 8 | board.ram[0x3003]);
    printf("cache %-3s: d0=%u d2=$%02x sum=%u, %u Bus calls, %llu clocks\n", cache ? "on" : "off", r.d[0], r.d[2], sum,
           board.calls, (unsigned long long)(cpu.cycles() - start));
    return cpu.stopped() && sum == 36 && r.d[2] == 0x24 && board.ram[0x3004] == 0x24;
}

} // namespace

int main() {
    m68k::Cpu cpu(&board);
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("this build has no 68020 (define YAC68K_WITH_68020)\n");
        return 0;
    }
    const bool off = runOnce(cpu, false);
    const bool on = runOnce(cpu, true);
    return off && on ? 0 : 1;
}
