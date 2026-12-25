// The MC68030: switching the model on, its MMU and its caches, a page that comes on demand, and Cpu::translate().
//
// The program does what the start of an operating system does: it loads the root pointer and the translation control
// register with PMOVE, and turns both caches on with MOVEC. Then it adds the numbers of a table, each one twice. It
// sees the table at logical address $00400000, while the memory chip has it at $5000. It stores the sum at $00401000
// ($6000), and a second time at $00403000, which has no page yet: the CPU takes a bus error, the handler maps the page
// to $A000, and its RTE makes the write again. Then the program stops. The host asks Cpu::translate() where some
// logical addresses go, as a debugger would.
//
// The 68030 is in the build only with YAC68K_WITH_68030 (README, "MC68030"). Without it, setModel() returns false and
// the program says so.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    unsigned calls = 0;    // Bus calls outside table searches
    unsigned searched = 0; // Bus calls of table searches
    bool locked = false;

    // The addresses are physical: the MMU has translated them already. RAM is mirrored over the whole space
    uint32_t get(uint32_t addr, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(addr + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t addr, int size, uint32_t v) {
        for (int i = 0; i < size; i++) ram[(addr + (uint32_t)i) & 0xffff] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void count() { locked ? searched++ : calls++; }

    uint8_t read8(uint32_t addr, int) override { return count(), (uint8_t)get(addr, 1); }
    uint16_t read16(uint32_t addr, int) override { return count(), (uint16_t)get(addr, 2); }
    uint32_t read32(uint32_t addr, int) override { return count(), get(addr, 4); }
    void write8(uint32_t addr, uint8_t v, int) override { count(), put(addr, 1, v); }
    void write16(uint32_t addr, uint16_t v, int) override { count(), put(addr, 2, v); }
    void write32(uint32_t addr, uint32_t v, int) override { count(), put(addr, 4, v); }
    // Around a table search, and around TAS, CAS and CAS2, which this program does not have
    void busLock(bool on) override { locked = on; }
    // For Cpu::translate(): memory without a side effect
    bool peek32(uint32_t addr, int, uint32_t& value) override {
        value = get(addr, 4);
        return true;
    }
};

Board board;

const uint16_t kProgram[] = {
    0xf038, 0x4c00, 0x1100, // $1000        pmove   $1100.w,crp
    0xf038, 0x4000, 0x1108, // $1006        pmove   $1108.w,tc      the MMU is on
    0x203c, 0x0000, 0x0101, // $100c        move.l  #$101,d0        EI and ED
    0x4e7b, 0x0002,         // $1012        movec   d0,cacr         both caches are on
    0x41f9, 0x0040, 0x0000, // $1016        lea     $400000,a0
    0x7000,                 // $101c        moveq   #0,d0
    0x7207,                 // $101e        moveq   #7,d1
    0xd090,                 // $1020 loop:  add.l   (a0),d0
    0xd098,                 // $1022        add.l   (a0)+,d0        again: from the data cache
    0x51c9, 0xfffa,         // $1024        dbra    d1,loop
    0x23c0, 0x0040, 0x1000, // $1028        move.l  d0,$401000
    0x23c0, 0x0040, 0x3000, // $102e        move.l  d0,$403000      no page: the handler below
    0x4e72, 0x2700,         // $1034        stop    #$2700
};
// The handler of the bus error. That of an operating system would find the page from the fault address in the frame, and
// look at the special status word
const uint16_t kHandler[] = {
    0x21fc, 0x0000, 0xa001, 0x400c, // $1080  move.l  #$a001,$400c.w  the page descriptor of $00403000
    0xf000, 0x2400,                 // $1088  pflusha                 the ATC still has the page as invalid
    0x4e73,                         // $108c  rte                     makes the write again
};

void load() {
    memset(board.ram, 0, sizeof board.ram);
    board.put(0, 4, 0x9000); // initial ISP
    board.put(4, 4, 0x1000); // initial PC
    board.put(8, 4, 0x1080); // the vector of the bus error
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) board.put(0x1000 + (uint32_t)i * 2, 2, kProgram[i]);
    for (size_t i = 0; i < sizeof kHandler / sizeof kHandler[0]; i++)
        board.put(0x1080 + (uint32_t)i * 2, 2, kHandler[i]);
    // CRP: no limit, DT = 2 (short descriptors), the first table at $2000
    board.put(0x1100, 4, 0x7fff0002);
    board.put(0x1104, 4, 0x2000);
    // TC: E, pages of 4 KB (PS = 12), no initial shift, 10 address bits for each of two levels (12 + 10 + 10 = 32)
    board.put(0x1108, 4, 0x80c0aa00);
    // The first table: 1,024 descriptors for 4 MB each. DT = 2: a table of short descriptors. The others are invalid (0)
    board.put(0x2000, 4, 0x3000 | 2); // $00000000-$003FFFFF
    board.put(0x2004, 4, 0x4000 | 2); // $00400000-$007FFFFF
    // The second level: page descriptors (DT = 1). The first 64 KB have the same logical and physical addresses
    for (uint32_t page = 0; page < 16; page++) board.put(0x3000 + 4 * page, 4, page << 12 | 1);
    board.put(0x4000, 4, 0x5000 | 1);     // $00400000
    board.put(0x4004, 4, 0x6000 | 1);     // $00401000
    board.put(0x4008, 4, 0x7000 | 4 | 1); // $00402000, WP: write protected
    for (uint32_t i = 0; i < 8; i++) board.put(0x5000 + 4 * i, 4, i + 1); // the numbers 1 to 8
}

bool show(const m68k::Cpu& cpu, uint32_t logical, bool write, m68k::TranslationFault expected, uint32_t physical) {
    m68k::Translation t;
    const bool ok = cpu.translate(logical, m68k::FC_SUPER_DATA, write, t);
    printf("%-5s $%08x: ", write ? "write" : "read", (unsigned)logical);
    if (ok) printf("physical $%08x\n", (unsigned)t.physical);
    else if (t.fault == m68k::TranslationFault::WriteProtected) printf("write protected\n");
    else if (t.fault == m68k::TranslationFault::Invalid) printf("no page\n");
    else printf("fault %d\n", (int)t.fault);
    return t.fault == expected && (!ok || t.physical == physical);
}

} // namespace

int main() {
    m68k::Cpu cpu(&board);
    if (!cpu.setModel(m68k::Model::M68030)) {
        printf("this build has no 68030 (define YAC68K_WITH_68030)\n");
        return 0;
    }
    load();
    cpu.reset();
    board.calls = 0;
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 100000) cpu.step();

    const unsigned sum = (unsigned)board.get(0x6000, 4);
    const unsigned second = (unsigned)board.get(0xa000, 4);
    printf("sum=%u at physical $6000, %u at $a000, %u Bus calls and %u of table searches\n", sum, second, board.calls,
           board.searched);
    typedef m68k::TranslationFault Fault;
    // 79 calls. Without the data cache, which has each number for its second read, 87; without the instruction cache 95
    const bool cached = board.calls < 87;
    const bool ok = cpu.stopped() && sum == 72 && second == 72 && board.searched > 0 && cached &&
                    show(cpu, 0x00400004, false, Fault::None, 0x5004) &&
                    show(cpu, 0x00402000, false, Fault::None, 0x7000) &&
                    show(cpu, 0x00402000, true, Fault::WriteProtected, 0) &&
                    show(cpu, 0x00403000, false, Fault::None, 0xa000) &&
                    show(cpu, 0x00404000, false, Fault::Invalid, 0);
    printf("%s\n", ok ? "as expected" : "NOT as expected");
    return ok ? 0 : 1;
}
