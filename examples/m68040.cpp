// The MC68040: its two objects, its MMU, a data cache that memory does not see at once, and its FPU.
//
// The program does what the start of an operating system does: it loads the root pointers and the translation control
// register and turns both caches on, with MOVEC. Then it adds a table that it sees at logical address $00400000, while
// the memory chip has it at $5000. The page of the results, at $00401000 ($6000), is copyback: what the program stores
// there stays in the data cache. The host is a device that uses the memory directly, as a disk controller does with
// DMA. It asks for the cached data with Cpu::cacheSnoopRead() before it reads the results, and calls
// Cpu::cacheSnoopWrite() before it writes a new table; then an interrupt lets the program add again.
//
// The 68040 is in the build only with YAC68K_WITH_68040 (README, "MC68040"). Without it, setModel() returns false and
// the program says so.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    unsigned calls = 0;

    // The addresses are physical: the MMU has translated them already. RAM is mirrored over the whole space
    uint32_t get(uint32_t addr, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(addr + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t addr, int size, uint32_t v) {
        for (int i = 0; i < size; i++) ram[(addr + (uint32_t)i) & 0xffff] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }

    uint8_t read8(uint32_t addr, int) override { return calls++, (uint8_t)get(addr, 1); }
    uint16_t read16(uint32_t addr, int) override { return calls++, (uint16_t)get(addr, 2); }
    uint32_t read32(uint32_t addr, int) override { return calls++, get(addr, 4); }
    void write8(uint32_t addr, uint8_t v, int) override { calls++, put(addr, 1, v); }
    void write16(uint32_t addr, uint16_t v, int) override { calls++, put(addr, 2, v); }
    void write32(uint32_t addr, uint32_t v, int) override { calls++, put(addr, 4, v); }
};

Board board;
// Not in the Cpu, because they are large. Each Cpu needs its own two
m68k::M68040Unit unit; // the MMUs and the caches
m68k::M68040Fpu fpu;

const uint16_t kProgram[] = {
    0xf4d8,                 // $1000        cinva   bc              a reset of the chip empties neither the caches
    0xf518,                 // $1002        pflusha                 nor the ATCs
    0x203c, 0x0000, 0x2000, // $1004        move.l  #$2000,d0
    0x4e7b, 0x0806,         // $100a        movec   d0,urp
    0x4e7b, 0x0807,         // $100e        movec   d0,srp
    0x203c, 0x0000, 0x8000, // $1012        move.l  #$8000,d0       E, pages of 4 KB
    0x4e7b, 0x0003,         // $1018        movec   d0,tc           the MMU is on
    0x203c, 0x8000, 0x8000, // $101c        move.l  #$80008000,d0   DE and IE
    0x4e7b, 0x0002,         // $1022        movec   d0,cacr         both caches are on
    0x41f9, 0x0040, 0x0000, // $1026 again: lea     $400000,a0
    0x7000,                 // $102c        moveq   #0,d0
    0x7207,                 // $102e        moveq   #7,d1
    0xd098,                 // $1030 loop:  add.l   (a0)+,d0
    0x51c9, 0xfffc,         // $1032        dbra    d1,loop
    0x23c0, 0x0040, 0x1000, // $1036        move.l  d0,$401000
    0xf200, 0x4000,         // $103c        fmove.l d0,fp0
    0xf200, 0x0004,         // $1040        fsqrt.x fp0
    0xf239, 0x7400,         // $1044        fmove.d fp0,$401008
    0x0040, 0x1008,         //
    0x4e72, 0x2000,         // $104c        stop    #$2000          wait for the device
    0x60d4,                 // $1050        bra.s   again
    0x4e73,                 // $1052 irq:   rte
};

void load() {
    memset(board.ram, 0, sizeof board.ram);
    board.put(0, 4, 0x9000);    // initial ISP
    board.put(4, 4, 0x1000);    // initial PC
    board.put(0x64, 4, 0x1052); // level 1 autovector
    const uint32_t words = sizeof kProgram / sizeof kProgram[0];
    for (uint32_t i = 0; i < words; i++) board.put(0x1000 + 2 * i, 2, kProgram[i]);
    // The root table: 128 descriptors for 32 MB each. UDT = 2: a table. The others are invalid (0)
    board.put(0x2000, 4, 0x2200 | 2);
    // The pointer table: 128 descriptors for 256 KB each
    board.put(0x2200 + 4 * 0, 4, 0x2400 | 2);  // $00000000-$0003FFFF
    board.put(0x2200 + 4 * 16, 4, 0x2500 | 2); // $00400000-$0043FFFF
    // The page tables: 64 descriptors for 4 KB each. PDT = 1: a page. Bits 6-5, CM: 0 writethrough, 1 copyback.
    // The first 64 KB have the same logical and physical addresses
    for (uint32_t page = 0; page < 16; page++) board.put(0x2400 + 4 * page, 4, page << 12 | 1);
    board.put(0x2500, 4, 0x5000 | 1);        // $00400000
    board.put(0x2504, 4, 0x6000 | 0x20 | 1); // $00401000: copyback
    for (uint32_t i = 0; i < 8; i++) board.put(0x5000 + 4 * i, 4, i + 1); // the numbers 1 to 8
}

// Until the program waits in STOP. False if it does not get there
bool runToStop(m68k::Cpu& cpu) {
    const uint64_t start = cpu.cycles();
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() - start < 100000) cpu.step();
    return cpu.stopped();
}

// The device reads the results: the sum, and the high long word of its square root in double precision
bool readResults(m68k::Cpu& cpu, unsigned sum, uint32_t root) {
    const bool dirty = cpu.hasDirtyCacheLines();
    const unsigned before = (unsigned)board.get(0x6000, 4);
    if (!cpu.cacheSnoopRead(0x6000, 16)) return false; // only after a bus error, which this Bus never gives
    const unsigned after = (unsigned)board.get(0x6000, 4);
    const uint32_t high = board.get(0x6008, 4);
    printf("sum in memory: %u before cacheSnoopRead(), %u after it; root $%08x; %u Bus calls so far\n", before, after,
           (unsigned)high, board.calls);
    return dirty && before != sum && after == sum && high == root && !cpu.hasDirtyCacheLines();
}

} // namespace

int main() {
    m68k::Cpu cpu(&board);
    // setModel() also returns false without the two objects
    if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) {
        printf("this build has no 68040 (define YAC68K_WITH_68040)\n");
        return 0;
    }
    load();
    cpu.reset();
    bool ok = runToStop(cpu) && readResults(cpu, 36, 0x40180000); // 6.0

    // The device writes a new table. Without cacheSnoopWrite() the program would add the old one, from the data cache
    ok = ok && cpu.cacheSnoopWrite(0x5000, 32);
    for (uint32_t i = 0; i < 8; i++) board.put(0x5000 + 4 * i, 4, 8);
    cpu.setIPL(1);
    cpu.step(); // takes the interrupt; its handler has nothing to do
    cpu.setIPL(0);
    ok = ok && runToStop(cpu) && readResults(cpu, 64, 0x40200000); // 8.0

    printf("%s\n", ok ? "as expected" : "NOT as expected");
    return ok ? 0 : 1;
}
