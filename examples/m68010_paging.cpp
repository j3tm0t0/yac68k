// The MC68010 continuing an instruction after a bus error: demand paging in a few lines.
//
// The page at $20000 is "not present": the Bus answers an access there with Cpu::busError(). The bus error handler
// (68000 code) asks the board to map the page by a write to a control port, and returns with RTE. RTE of the 68010's
// format $8 frame continues the instruction that faulted, from the faulted bus cycle on: the program does not know
// that its data was missing. On the 68000 the same RTE would not continue the instruction (its bus error frame cannot
// be returned from), so the example needs a build with the 68010 (CMake: -DYAC68K_WITH_68010=ON). See docs/m68010.md.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t ram[0x10000];   // $000000-$00FFFF
    uint8_t page[0x10000];  // $020000-$02FFFF, once mapped
    bool mapped = false;
    int faults = 0;

    // The direction and the function code of the cycle go to busError(): they are in the frame's special status word
    // (RW, FC), where a handler finds whether it was a read or a write, and from which space
    uint8_t* at(uint32_t addr, bool write, int fc) {
        addr &= 0xffffff;
        if (addr < 0x10000) return &ram[addr];
        if (addr >= 0x20000 && addr < 0x30000) {
            if (mapped) return &page[addr - 0x20000];
            faults++;
            cpu->busError(addr, write, fc); // does not return
        }
        return nullptr;
    }
    uint8_t read8(uint32_t addr, int fc) override {
        uint8_t* p = at(addr, false, fc);
        return p ? *p : 0xff;
    }
    uint16_t read16(uint32_t addr, int fc) override {
        return (uint16_t)(read8(addr, fc) << 8 | read8(addr + 1, fc));
    }
    void write8(uint32_t addr, uint8_t value, int fc) override {
        if ((addr & 0xffffff) == 0xff0000) { // the control port: map the page
            mapped = true;
            for (int i = 0; i < 0x10000; i += 2) { // its contents: the word i / 2 at each word
                page[i] = (uint8_t)(i >> 9);
                page[i + 1] = (uint8_t)(i >> 1);
            }
            return;
        }
        uint8_t* p = at(addr, true, fc);
        if (p) *p = value;
    }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        write8(addr, (uint8_t)(value >> 8), fc);
        write8(addr + 1, (uint8_t)value, fc);
    }
};

Board board;

const uint16_t kProgram[] = {
    0x41f9, 0x0002, 0x0100, // $1000  lea     $20100,a0
    0x7003,                 // $1006  moveq   #3,d0
    0x7200,                 // $1008  moveq   #0,d1
    0xd258,                 // $100a  loop: add.w (a0)+,d1
    0x51c8, 0xfffc,         // $100c  dbf     d0,loop
    0x4e72, 0x2700,         // $1010  stop    #$2700
};

// A real handler would read the fault address (+10) and the special status word (+8) to find the page and the kind of
// access; this one keeps the status word at $2000 for main() and maps the only page there is
const uint16_t kHandler[] = {
    0x33ef, 0x0008, 0x0000, 0x2000, // $1100  move.w  8(a7),$2000   the special status word
    0x13fc, 0x0001, 0x00ff, 0x0000, // $1108  move.b  #1,$ff0000   map the page
    0x4e73,                         // $1110  rte                   continue the instruction
};

void put16(uint32_t addr, uint16_t v) {
    board.ram[addr] = (uint8_t)(v >> 8);
    board.ram[addr + 1] = (uint8_t)v;
}

} // namespace

int main() {
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68010)) {
        printf("this build has no 68010 (YAC68K_WITH_68010)\n");
        return 0;
    }
    memset(board.ram, 0, sizeof board.ram);
    put16(0, 0x0000); // reset: SSP = $8000, PC = $1000
    put16(2, 0x8000);
    put16(4, 0x0000);
    put16(6, 0x1000);
    put16(8, 0x0000); // vector 2, bus error: $1100
    put16(10, 0x1100);
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) put16(0x1000 + (uint32_t)i * 2, kProgram[i]);
    for (size_t i = 0; i < sizeof kHandler / sizeof kHandler[0]; i++) put16(0x1100 + (uint32_t)i * 2, kHandler[i]);

    cpu.reset();
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 100000) cpu.step();

    m68k::Registers r;
    cpu.getRegisters(r);
    // The words at $20100 to $20106 are $80 to $83: the sum is $206. The fault was a data read (DF, bit 12; RW, bit 8)
    // in supervisor data space (FC 5): special status word $1105
    const unsigned sum = r.d[1] & 0xffff;
    const unsigned ssw = (unsigned)(board.ram[0x2000] << 8 | board.ram[0x2001]);
    printf("bus errors=%d sum=$%x ssw=$%04x a0=$%06x pc=$%06x\n", board.faults, sum, ssw, r.a[0], r.pc);
    return cpu.stopped() && board.faults == 1 && sum == 0x206 && ssw == 0x1105 ? 0 : 1;
}
