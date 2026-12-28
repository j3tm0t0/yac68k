// The short way for a bus cycle in a fast page with an extension block (hostCycle(), src/m68020_bus.inc; dcReadOne(),
// dcWriteOne() and fetchLong030(), src/m68030_cache.inc) gives the same as the general one. Random programs run on two
// machines with the same bus classes: one with fast pages, one where all goes through the Bus, which takes the general
// way. After each short run() the registers and the clocks are the same, after each round the saved state and the
// caches, at the end the memory too. At least three of the eight classes are 16-bit ports, one for each value of cacheInhibit. Some
// pages are fast on no machine, and one of them gives bus errors, also for the second half of an operand that starts in
// a fast page: its frame then holds the bytes done. Before them, a long word whose translation ends between its words.
#include <stdio.h>
#include <string.h>

#include <memory>

#include "yac68k/m68k.h"

namespace {

const uint32_t SIZE = 0x80000; // 8 pages, repeated through the 24 bits that the programs use
const uint32_t TABLE = 0x70000; // of 32 pages of 4 KB

uint64_t gSeed;
uint32_t rnd() {
    gSeed = gSeed * 6364136223846793005ull + 1442695040888963407ull;
    return (uint32_t)(gSeed >> 33);
}

struct Setup { // the same for both machines
    m68k::Model model;
    uint8_t ram[SIZE];
    m68k::BusClass classes[8];
    uint8_t pageClass[256];
    uint8_t fast[256]; // 0 none, 1 reads only, 2 reads and writes
    uint32_t faults;   // the 256 bytes there give a bus error
};

class Machine : public m68k::Bus {
public:
    m68k::Cpu cpu;
    uint8_t ram[SIZE];
    uint32_t faults;
    alignas(void*) unsigned char ext[m68k::Cpu::extensionSize(0)];

    bool ok; // the setup
    uint32_t clearAt = 0xffffffff; // a table search that reads here clears TC.E (this one: never)

    Machine(const Setup& s, bool fastPages) : cpu(this), faults(s.faults) {
        memcpy(ram, s.ram, SIZE);
        ok = cpu.setModel(s.model) && cpu.setExtension(ext, sizeof ext);
        for (int i = 0; i < 8; i++) ok = cpu.setBusClass(i, s.classes[i]) && ok;
        for (uint32_t i = 0; i < 256; i++) {
            ok = cpu.setPageClass(i, 1, s.pageClass[i]) && ok;
            uint8_t* const p = ram + ((i << 16) & (SIZE - 1));
            if (!fastPages || !s.fast[i]) continue;
            for (int super = 0; super < 2; super++) cpu.setFastPage(super != 0, i, p, s.fast[i] == 2 ? p : nullptr);
        }
        cpu.reset();
    }
    uint8_t* at(uint32_t addr, bool write, int fc) {
        if ((addr & 0xffff00) == faults) cpu.busError(addr, write, fc);
        if (addr == clearAt) {
            m68k::MmuRegisters mmu;
            cpu.getMmuRegisters(mmu);
            mmu.tc = 0;
            ok = cpu.setMmuRegisters(mmu) && ok;
        }
        return ram + (addr & (SIZE - 1));
    }
    uint8_t read8(uint32_t addr, int fc) override { return *at(addr, false, fc); }
    uint16_t read16(uint32_t addr, int fc) override {
        const uint8_t* p = at(addr, false, fc);
        return (uint16_t)(p[0] << 8 | p[1]);
    }
    uint32_t read32(uint32_t addr, int fc) override {
        const uint8_t* p = at(addr, false, fc);
        return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    }
    void write8(uint32_t addr, uint8_t v, int fc) override { *at(addr, true, fc) = v; }
    void write16(uint32_t addr, uint16_t v, int fc) override {
        uint8_t* p = at(addr, true, fc);
        p[0] = (uint8_t)(v >> 8);
        p[1] = (uint8_t)v;
    }
    void write32(uint32_t addr, uint32_t v, int fc) override {
        uint8_t* p = at(addr, true, fc);
        for (int i = 3; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
    }
    // Class width 0 and cacheInhibit 0 ask here: as for a fast page, 32 bits and cachable
};

// MOVE, ADD, CAS, TAS, MOVEM, bit fields, branches, and any word at all
uint16_t opcode() {
    static const uint16_t kOps[][2] = {
        {0x2018, 0xe07}, {0x1010, 0xe07}, {0x3010, 0xe07}, {0x2080, 0xe07}, {0x10c0, 0xe07}, {0x3100, 0xe07},
        {0xd090, 0xe07}, {0xd190, 0xe07}, {0x20d8, 0xe07}, {0x1290, 0xe07}, {0x6002, 0xf0c}, {0x51c8, 0x007},
        {0x48e7, 0x000}, {0x4cdf, 0x000}, {0x4ad0, 0x007}, {0x0ed0, 0x207}, {0xe9d0, 0x607}, {0x2028, 0xe07},
        {0x7000, 0xeff}, {0x0000, 0xffff}};
    const uint16_t* const k = kOps[rnd() % (sizeof kOps / sizeof kOps[0])];
    return (uint16_t)(k[0] | (rnd() & k[1]));
}

void put16(uint8_t* ram, uint32_t addr, uint32_t v) {
    ram[addr] = (uint8_t)(v >> 8);
    ram[addr + 1] = (uint8_t)v;
}

void makeSetup(Setup& s) {
    static const m68k::Model kModels[] = {
        m68k::Model::M68030, m68k::Model::M68030, m68k::Model::M68030, m68k::Model::M68EC030,
#ifdef YAC68K_WITH_68020
        m68k::Model::M68020, m68k::Model::M68EC020,
#endif
    };
    s.model = kModels[rnd() % (sizeof kModels / sizeof kModels[0])];
    for (uint32_t i = 0; i < SIZE; i++) s.ram[i] = (uint8_t)rnd();
    for (uint32_t a = 0x1000; a < 0x10000; a += 2) put16(s.ram, a, opcode());
    for (uint32_t v = 2; v < 256; v++) {
        put16(s.ram, v * 4, 0);
        put16(s.ram, v * 4 + 2, 0x1000 + (rnd() & 0x3ffe));
    }
    put16(s.ram, 0, 0);
    put16(s.ram, 2, 0x8000);
    put16(s.ram, 4, 0);
    put16(s.ram, 6, 0x1000);
    // Not the same page behind the first 64 KB: an access that is not translated goes to other memory
    for (uint32_t i = 0; i < 32; i++) {
        put16(s.ram, TABLE + i * 4, i < 16 ? 0 : (i + 32) >> 4);
        put16(s.ram, TABLE + i * 4 + 2, i << 12 | 0x19 | (i % 4 == 3 ? 0x40 : 0)); // M, U, a page; some with CI
    }
    static const uint8_t kWidths[] = {0, 32, 32, 32, 16, 8};
    for (m68k::BusClass& c : s.classes) {
        c = m68k::BusClass();
        c.termination = (uint8_t)(rnd() % 3);
        c.portWidth = c.termination ? 32 : kWidths[rnd() % 6];
        uint8_t* const w[] = {&c.waits.read8,  &c.waits.read16,  &c.waits.read32,
                              &c.waits.write8, &c.waits.write16, &c.waits.write32};
        for (uint8_t* p : w) {
            const uint32_t most = rnd() % 3 ? 4 : 60;
            *p = (uint8_t)(rnd() % most);
        }
        c.cacheInhibit = (uint8_t)(rnd() % 3);
        if (rnd() & 1) c.burstRead = (uint8_t)(rnd() % 5);
    }
    for (uint8_t i = 0; i < 3; i++) { // always 16-bit ports with each value of cacheInhibit
        s.classes[i].portWidth = 16;
        s.classes[i].termination = 0;
        s.classes[i].cacheInhibit = i;
    }
    for (int i = 0; i < 256; i++) {
        s.pageClass[i] = (uint8_t)(rnd() & 7);
        const uint32_t k = rnd() % 5;
        s.fast[i] = (uint8_t)(k > 2 ? 2 : k);
    }
    // At the start or the end of a page that is not fast
    const uint32_t page = 1 + rnd() % 255;
    s.fast[page] = 0;
    s.faults = page << 16;
}

bool same(Machine& a, Machine& b) {
    if (a.cpu.cycles() != b.cpu.cycles() || a.cpu.halted() != b.cpu.halted()) return false;
    m68k::Registers x, y;
    a.cpu.getRegisters(x);
    b.cpu.getRegisters(y);
    if (memcmp(x.d, y.d, sizeof x.d) != 0 || memcmp(x.a, y.a, sizeof x.a) != 0) return false;
    return x.usp == y.usp && x.ssp == y.ssp && x.pc == y.pc && x.sr == y.sr;
}

// (static: padding, if there is any, is 0)
bool sameState(const Machine& a, const Machine& b) {
    static m68k::CpuState x, y;
    a.cpu.saveState(x);
    b.cpu.saveState(y);
    return memcmp(&x, &y, sizeof x) == 0;
}

bool sameCache(const Machine& a, const Machine& b, bool m68030) {
    if (m68030) {
        static m68k::Cache030State x, y;
        return a.cpu.saveCache030State(x) && b.cpu.saveCache030State(y) && memcmp(&x, &y, sizeof x) == 0;
    }
    static m68k::CacheState x, y;
    return a.cpu.saveCacheState(x) && b.cpu.saveCacheState(y) && memcmp(&x, &y, sizeof x) == 0;
}

int runSeed(uint32_t seed, uint64_t& ran) {
    gSeed = seed * 7919ull + 13;
    static Setup s;
    makeSetup(s);
    const std::unique_ptr<Machine> fast(new Machine(s, true)), bus(new Machine(s, false));
    const bool m68030 = s.model == m68k::Model::M68030 || s.model == m68k::Model::M68EC030;
    Machine* const both[] = {fast.get(), bus.get()};
    if (!fast->ok || !bus->ok) {
        printf("FAIL seed %u: the setup\n", (unsigned)seed);
        return 1;
    }
    for (int round = 0; round < 60; round++) {
        const uint32_t cacr = rnd() & (m68030 ? 0x3313 : 3);
        // A transparent translation register, sometimes with CI
        uint32_t tt = 0;
        if (rnd() % 3 == 0) {
            tt = 0x00c08107 | (rnd() & 0x3f0600);
            tt |= (rnd() & 0x3f) << 24;
        }
        const bool jump = round % 3 == 0, translated = rnd() % 4 == 0;
        m68k::Registers r;
        fast->cpu.getRegisters(r);
        if (jump) {
            for (uint32_t& a : r.a) {
                a = rnd() & 0xffffff;
                if (rnd() & 3) a &= ~3u;
                if (rnd() % 6 == 0) a = (s.faults - (rnd() & 7)) & 0xffffff; // up to the page with bus errors
            }
            r.ssp = rnd() & 0x7fffc;
            r.pc = 0x1000 + (rnd() & 0xeffe);
            r.sr = 0x2000;
        }
        for (Machine* m : both) {
            if (m->cpu.halted()) m->cpu.reset();
            m68k::ControlRegisters c;
            m->cpu.getControlRegisters(c);
            c.cacr = cacr;
            bool ok = m->cpu.setControlRegisters(c);
            if (m68030) {
                m68k::MmuRegisters mmu;
                m->cpu.getMmuRegisters(mmu);
                mmu.tt0 = tt;
                if (s.model == m68k::Model::M68030) { // with TC.E: 4 KB, 15 address bits ignored, one table of 32 entries
                    mmu.tc = translated ? 0x80cf5000 : 0;
                    mmu.crp = mmu.srp = (uint64_t)0x7fff0002 << 32 | TABLE; // no limit, short descriptors
                }
                ok = m->cpu.setMmuRegisters(mmu) && ok;
            }
            if (jump) m->cpu.setRegisters(r);
            if (!ok) {
                printf("FAIL seed %u: a register was refused\n", (unsigned)seed);
                return 1;
            }
        }
        for (int i = 0; i < 40; i++) {
            const int n = 1 + (int)(rnd() % 60);
            const uint64_t before = fast->cpu.cycles();
            for (Machine* m : both) m->cpu.run(n);
            ran += fast->cpu.cycles() - before;
            if (!same(*fast, *bus)) {
                printf("FAIL seed %u, round %d, run %d: clocks %llu with fast pages, %llu without\n", (unsigned)seed,
                       round, i, (unsigned long long)fast->cpu.cycles(), (unsigned long long)bus->cpu.cycles());
                return 1;
            }
        }
        if (!sameState(*fast, *bus)) {
            printf("FAIL seed %u, round %d: the saved states differ\n", (unsigned)seed, round);
            return 1;
        }
        if (!sameCache(*fast, *bus, m68030)) {
            printf("FAIL seed %u, round %d: the caches differ\n", (unsigned)seed, round);
            return 1;
        }
    }
    if (memcmp(fast->ram, bus->ram, SIZE) != 0) {
        printf("FAIL seed %u: the memory differs\n", (unsigned)seed);
        return 1;
    }
    return 0;
}

// A long word in a fast page with a 16-bit port, whose first bus cycle needs a table search that ends the translation (a
// Bus callback clears TC.E): the second word is at the address that is not translated. For each value of cacheInhibit
int clearedInSearch(bool write, uint8_t inhibit) {
    static Setup s;
    memset(&s, 0, sizeof s);
    s.model = m68k::Model::M68030;
    for (m68k::BusClass& c : s.classes) c = m68k::BusClass();
    s.classes[1].portWidth = 16;
    s.classes[1].cacheInhibit = inhibit;
    memset(s.pageClass, 1, sizeof s.pageClass);
    memset(s.fast, 2, sizeof s.fast);
    s.fast[TABLE >> 16] = 0;
    s.faults = 1; // none
    const uint32_t from = 0x11000, to = 0x35000, entry = TABLE + (from >> 12) * 4;
    for (uint32_t i = 0; i < 32; i++) put16(s.ram, TABLE + i * 4 + 2, i << 12 | 0x19);
    put16(s.ram, entry, to >> 16);
    put16(s.ram, entry + 2, (to & 0xf000) | 0x19);
    for (uint32_t i = 0; i < 4; i++) s.ram[from + i] = (uint8_t)(0x10 + i), s.ram[to + i] = (uint8_t)(0x30 + i);
    put16(s.ram, 2, 0x8000);
    put16(s.ram, 6, 0x1000);
    put16(s.ram, 0x1000, write ? 0x2080 : 0x2010); // MOVE.L D0,(A0) or MOVE.L (A0),D0
    for (uint32_t a = 0x1002; a < 0x1010; a += 2) put16(s.ram, a, 0x4e71);
    int fails = 0;
    for (int fastPages = 0; fastPages < 2; fastPages++) {
        const std::unique_ptr<Machine> m(new Machine(s, fastPages != 0));
        m68k::MmuRegisters mmu;
        m->cpu.getMmuRegisters(mmu);
        mmu.tc = 0x80cf5000; // as in runSeed()
        mmu.crp = mmu.srp = (uint64_t)0x7fff0002 << 32 | TABLE;
        bool ok = m->cpu.setMmuRegisters(mmu);
        m68k::Registers r;
        m->cpu.getRegisters(r);
        r.d[0] = 0xa0a1a2a3;
        r.a[0] = from;
        m->cpu.setRegisters(r);
        m->clearAt = entry;
        m->cpu.step();
        m->cpu.getRegisters(r);
        m->cpu.getMmuRegisters(mmu);
        ok = ok && m->ok && mmu.tc == 0;
        if (write) {
            static const uint8_t kFrom[] = {0x10, 0x11, 0xa2, 0xa3}, kTo[] = {0xa0, 0xa1, 0x32, 0x33};
            ok = ok && memcmp(m->ram + from, kFrom, 4) == 0 && memcmp(m->ram + to, kTo, 4) == 0;
        } else {
            ok = ok && r.d[0] == 0x30311213;
        }
        if (!ok) {
            printf("FAIL TC.E cleared in the search of a %s, cacheInhibit %d, fast pages %d: D0 %08x\n",
                   write ? "write" : "read", inhibit, fastPages, (unsigned)r.d[0]);
            fails++;
        }
    }
    return fails;
}

} // namespace

int main() {
    int fails = 0;
    for (uint8_t inhibit = 0; inhibit < 3; inhibit++)
        fails += clearedInSearch(false, inhibit) + clearedInSearch(true, inhibit);
    if (fails) return 1;
    uint64_t ran = 0;
    for (uint32_t seed = 0; seed < 300; seed++) fails += runSeed(seed, ran);
    printf("%d of 300 programs differ, %llu clocks\n", fails, (unsigned long long)ran);
    return fails ? 1 : 0;
}
