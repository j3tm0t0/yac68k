// Tests of the API and execution states that the other tests do not reach: setFastPage(), waitingInStop(), step()
// after a halt (double fault), run() across a bus error, spurious interrupts (interruptAck() = -2), the default
// interruptAck() and resetDevices() of Bus, and the range checks of loadState().
// The expected values come from the API descriptions in the README and include/yac68k/m68k.h, and from chapter 6
// (exception processing) of the MC68000 User's Manual.
#include <stdio.h>
#include <string.h>

#include <type_traits>

#include "yac68k/m68040.h"
#include "yac68k/m68k.h"

#ifndef YAC68K_TEST_HAS_68010 // a build without CMake: as YAC68K_WITH_68010 says
#ifdef YAC68K_WITH_68010
#define YAC68K_TEST_HAS_68010 1
#else
#define YAC68K_TEST_HAS_68010 0
#endif
#endif
#ifndef YAC68K_TEST_HAS_68020 // the same for YAC68K_WITH_68020
#ifdef YAC68K_WITH_68020
#define YAC68K_TEST_HAS_68020 1
#else
#define YAC68K_TEST_HAS_68020 0
#endif
#endif
#ifndef YAC68K_TEST_HAS_68060 // and for YAC68K_WITH_68060
#ifdef YAC68K_WITH_68060
#define YAC68K_TEST_HAS_68060 1
#else
#define YAC68K_TEST_HAS_68060 0
#endif
#endif

// A Cpu holds its core in its own storage: it cannot be copied or moved (saveState / loadState duplicate a CPU)
static_assert(!std::is_copy_constructible<m68k::Cpu>::value && !std::is_copy_assignable<m68k::Cpu>::value &&
                  !std::is_move_constructible<m68k::Cpu>::value && !std::is_move_assignable<m68k::Cpu>::value,
              "m68k::Cpu must not be copyable or movable");

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

// Memory that mirrors the 24-bit address space every 64 KB and counts the accesses. Default interruptAck()
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    int reads = 0, writes = 0;
    uint8_t read8(uint32_t a, int) override {
        reads++;
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int) override {
        reads++;
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int) override {
        writes++;
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int) override {
        writes++;
        w16(a, v);
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    // Points vector v to 0x4000 + v * 0x10 and fills everything with NOP
    void init() {
        for (uint32_t a = 0; a < sizeof m; a += 2) w16(a, 0x4e71);
        w32(0, 0x8000);
        w32(4, 0x1000);
        for (uint32_t v = 2; v < 256; v++) w32(v * 4, 0x4000 + v * 0x10);
        reads = writes = 0;
    }
};

// interruptAck() returns a spurious interrupt
class SpuriousMem : public Mem {
public:
    int level = 0;
    int interruptAck(int l) override {
        level = l;
        return -2;
    }
};

// A word read or write at 0x3000 takes a bus error
class BusErrorMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    uint16_t read16(uint32_t a, int fc) override {
        if (a == 0x3000) cpu->busError(a, false, fc);
        return Mem::read16(a, fc);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        if (a == 0x3000) cpu->busError(a, true, fc);
        Mem::write16(a, v, fc);
    }
};

m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Starts at 0x1000 with SR = sr. A0 = 0x012340, A1 = 0x022340, D0 = 0x11223344
void start(m68k::Cpu& cpu, const Mem& mem, uint16_t sr) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = 0x11223344;
    r.a[0] = 0x012340;
    r.a[1] = 0x022340;
    r.usp = 0x7000;
    r.ssp = 0x8000;
    r.sr = sr;
    r.pc = 0x1000;
    r.prefetch[0] = mem.r16(0x1000);
    r.prefetch[1] = mem.r16(0x1002);
    cpu.setRegisters(r);
}

uint8_t page[0x10000];

// Only page 1 is a fast page. The values read and written and the cycles are the same as through the Bus, and the
// Bus is not called
void testFastPages() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    struct {
        uint16_t op;
        int cycles, reads, writes; // reads and writes: Bus accesses besides the prefetch (page 2)
    } const kCases[] = {
        {0x1010, 8, 1, 0},  // MOVE.B (A0),D0
        {0x3010, 8, 1, 0},  // MOVE.W (A0),D0
        {0x2010, 12, 2, 0}, // MOVE.L (A0),D0
        {0x1080, 8, 0, 1},  // MOVE.B D0,(A0)
        {0x3080, 8, 0, 1},  // MOVE.W D0,(A0)
        {0x2080, 12, 0, 2}, // MOVE.L D0,(A0)
    };
    for (int super = 0; super < 2; super++) {
        const uint16_t sr = super ? 0x2700 : 0x0700;
        for (const auto& c : kCases) {
            for (int mapped = 0; mapped < 2; mapped++) {
                mem.init();
                mem.w16(0x1000, c.op);
                mem.w32(0x2340, 0x99aabbcc); // the value on the Bus side
                memset(page, 0, sizeof page);
                page[0x2340] = 0x55;
                page[0x2341] = 0x66;
                page[0x2342] = 0x77;
                page[0x2343] = 0x88;
                cpu.clearFastPages();
                // Only the low 8 bits of the page number are used. The other table (user / supervisor) is not used
                cpu.setFastPage(super != 0, mapped ? 0x101 : 0x103, page, page);
                cpu.setFastPage(super == 0, 1, page + 1, page + 1);
                start(cpu, mem, sr);
                mem.reads = mem.writes = 0;
                CHECK_EQ(cpu.step(), c.cycles);
                CHECK_EQ(mem.reads, 1 + (mapped ? 0 : c.reads)); // 1 is the prefetch
                CHECK_EQ(mem.writes, mapped ? 0 : c.writes);
                const uint32_t hostBefore = mapped ? 0x55667788u : 0x99aabbccu;
                const uint32_t after = mapped ? ((uint32_t)page[0x2340] << 24) | ((uint32_t)page[0x2341] << 16) |
                                                    ((uint32_t)page[0x2342] << 8) | page[0x2343]
                                              : mem.r32(0x2340);
                const uint32_t d0 = regs(cpu).d[0];
                switch (c.op) {
                case 0x1010: CHECK_EQ(d0, 0x11223300u | (hostBefore >> 24)); break;
                case 0x3010: CHECK_EQ(d0, 0x11220000u | (hostBefore >> 16)); break;
                case 0x2010: CHECK_EQ(d0, hostBefore); break;
                case 0x1080: CHECK_EQ(after, 0x44000000u | (hostBefore & 0xffffff)); break;
                case 0x3080: CHECK_EQ(after, 0x33440000u | (hostBefore & 0xffff)); break;
                case 0x2080: CHECK_EQ(after, 0x11223344); break;
                }
                if (c.writes == 0) CHECK_EQ(after, hostBefore);
            }
        }
    }
    // A read-only page (ROM): writes go to the Bus
    mem.init();
    mem.w16(0x1000, 0x3080); // MOVE.W D0,(A0)
    cpu.clearFastPages();
    cpu.setFastPage(true, 1, page, nullptr);
    memset(page, 0, sizeof page);
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(mem.writes, 1);
    CHECK_EQ(mem.r16(0x2340), 0x3344);
    CHECK_EQ(page[0x2340], 0);
    // TAS does not use the table
    mem.init();
    mem.w16(0x1000, 0x4ad0); // TAS (A0)
    mem.w16(0x2340, 0x0100);
    cpu.setFastPage(true, 1, page, page);
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(mem.m[0x2340], 0x81);
    CHECK_EQ(page[0x2340], 0);
}

// Two pages of 64 KB on the Bus, chosen by address bit 16, and a log of the accesses above the program. The first of
// them can map or unmap the page of the next one
class LongBus : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint16_t prog[4] = {};
    uint8_t mem[2][0x10000];
    int accesses = 0;
    uint32_t addr[4] = {};
    int fc[4] = {};
    uint64_t at[4] = {};           // the cycle counter in the callback
    int change = -1;               // the page to change in the first access, or -1
    uint8_t* changeTo = nullptr;   // its memory from then on
    void note(uint32_t a, int f) {
        if (accesses < 4) {
            addr[accesses] = a;
            fc[accesses] = f;
            at[accesses] = cpu->cycles();
        }
        if (accesses++ == 0 && change >= 0) cpu->setFastPage((f & 4) != 0, change, changeTo, changeTo);
    }
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t a, int f) override {
        if (a >= 0x400000 && a < 0x400008) return prog[(a & 7) >> 1];
        note(a, f);
        const uint8_t* p = mem[(a >> 16) & 1] + (a & 0xffff);
        return (uint16_t)(p[0] << 8 | p[1]);
    }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t a, uint16_t v, int f) override {
        note(a, f);
        uint8_t* p = mem[(a >> 16) & 1] + (a & 0xffff);
        p[0] = (uint8_t)(v >> 8);
        p[1] = (uint8_t)v;
    }
};

// A long word whose two words are in one page or in two, each a fast page or on the Bus: every word comes from (goes
// to) its own page, in order, 4 cycles each, also when the callback of the first word changes the page of the second
void testFastPageLongs() {
    static LongBus bus;
    static m68k::Cpu cpu(&bus);
    static uint8_t host[2][0x10000];
    bus.cpu = &cpu;
    const uint32_t kAddrs[] = {0x01fffa, 0x01fffc, 0x01fffe, 0x020000, 0x02fffe, 0xfffffe, 0x5501fffe};
    for (uint32_t a : kAddrs) {
        for (int n = 0; n < 48; n++) { // bits 0, 1: fast pages; 2: write; 3: user; 16 and up: the callback's change
            const bool write = (n & 4) != 0, super = (n & 8) == 0;
            const uint32_t word[2] = {a & 0xffffff, (a + 2) & 0xffffff};
            const int pageOf[2] = {(int)(word[0] >> 16), (int)(word[1] >> 16)};
            bool fast[2] = {(n & 1) != 0, (n & 2) != 0};
            if (pageOf[0] == pageOf[1] && fast[0] != fast[1]) continue;
            for (int i = 0; i < 0x10000; i++) {
                for (int p = 0; p < 2; p++) {
                    bus.mem[p][i] = (uint8_t)(i * 3 + p * 0x35 + 1);
                    host[p][i] = (uint8_t)(i * 5 + p * 0x35 + 0x82);
                }
            }
            cpu.clearFastPages();
            for (int w = 0; w < 2; w++)
                if (fast[w]) cpu.setFastPage(super, pageOf[w], host[pageOf[w] & 1], host[pageOf[w] & 1]);
            bus.change = -1;
            if (n >= 16 && !fast[0]) { // the first word is on the Bus: 16 maps the page of the second, 32 unmaps it
                bus.change = pageOf[1];
                bus.changeTo = n < 32 ? host[pageOf[1] & 1] : nullptr;
                fast[1] = n < 32;
            }
            bus.prog[0] = write ? 0x2080 : 0x2010; // MOVE.L D0,(A0) or MOVE.L (A0),D0
            bus.prog[1] = bus.prog[2] = bus.prog[3] = 0x4e71;
            m68k::Registers r;
            memset(&r, 0, sizeof r);
            r.d[0] = 0x11223344;
            r.a[0] = a;
            r.sr = super ? 0x2700 : 0x0700;
            r.pc = 0x400000;
            r.prefetch[0] = bus.prog[0];
            r.prefetch[1] = bus.prog[1];
            cpu.setRegisters(r);
            uint32_t want = 0;
            for (int w = 0; w < 2; w++) {
                const uint8_t* p = (fast[w] ? host : bus.mem)[pageOf[w] & 1] + (word[w] & 0xffff);
                want = want << 16 | (uint32_t)(p[0] << 8 | p[1]);
            }
            bus.accesses = 0;
            const uint64_t before = cpu.cycles();
            CHECK_EQ(cpu.step(), 12);
            int k = 0;
            for (int w = 0; w < 2; w++) {
                if (write) {
                    const uint16_t part = w ? 0x3344 : 0x1122;
                    const uint8_t* p = (fast[w] ? host : bus.mem)[pageOf[w] & 1] + (word[w] & 0xffff);
                    CHECK_EQ((uint16_t)(p[0] << 8 | p[1]), part);
                }
                if (fast[w]) continue;
                CHECK_EQ(bus.addr[k], word[w]);
                CHECK_EQ(bus.fc[k], super ? 5 : 1);
                CHECK_EQ(bus.at[k] - before, 4 * (w + 1));
                k++;
            }
            CHECK_EQ(bus.accesses, k);
            if (!write) CHECK_EQ(regs(cpu).d[0], want);
        }
    }
}

// True only when stopped by STOP and the current interrupt level does not wake the CPU. The wake condition is the
// same as for taking an interrupt
void testWaitingInStop() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w16(0x1000, 0x4e72); // STOP #$2300
    mem.w16(0x1002, 0x2300);
    start(cpu, mem, 0x2700);
    CHECK_EQ(cpu.waitingInStop(), false); // not executed yet
    cpu.step();
    for (int level = 0; level < 8; level++) {
        cpu.setIPL(level);
        CHECK_EQ(cpu.waitingInStop(), level <= 3);
    }
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.waitingInStop(), true); // 3 is not above the mask, so it keeps waiting
    cpu.setIPL(4);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.step();
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(cpu.waitingInStop(), false);

    // With the mask at 7, only a rising edge to level 7 wakes it
    mem.init();
    mem.w16(0x1000, 0x4e72); // STOP #$2700
    mem.w16(0x1002, 0x2700);
    cpu.setIPL(0);
    start(cpu, mem, 0x2700);
    cpu.step();
    cpu.setIPL(6);
    CHECK_EQ(cpu.waitingInStop(), true);
    cpu.setIPL(7);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.step(); // NMI
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(regs(cpu).pc, 0x4000 + 31 * 0x10);
    // Another STOP with the level still at 7: there is no rising edge, so it waits
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(cpu.waitingInStop(), true);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.stopped(), true);
}

// UM chapter 6: only a reset restarts a CPU halted by a double fault. step() only advances the time
void testHalted() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w32(4, 0x1001); // odd reset PC: an address error during the reset
    cpu.reset();
    CHECK_EQ(cpu.halted(), true);
    cpu.setIPL(7); // not even an NMI restarts it
    mem.reads = mem.writes = 0;
    const uint64_t before = cpu.cycles();
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.run(100), 100);
    CHECK_EQ(cpu.cycles() - before, 104);
    CHECK_EQ(mem.reads + mem.writes, 0);
    CHECK_EQ(cpu.halted(), true);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.setIPL(0);
    mem.w32(4, 0x1000);
    cpu.reset();
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(regs(cpu).pc, 0x1000);
}

// Counts the bus cycles from the one that fails first, and fails again: the k-th cycle after it, or never (k = -1).
// A cycle is a call here, as the port is 32 bits wide and all addresses are even
class FailingBus : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x10000];
    int again = -1;
    int since = -1; // cycles since the first failure, or -1 before it
    int cycles = 0;
    void cycle(uint32_t a, bool write, int fc) {
        cycles++;
        if (since >= 0) {
            if (since++ == again) cpu->busError(a, write, fc);
        } else if ((a & 0xffffff) == 0x5000) {
            since = 0;
            cpu->busError(a, write, fc);
        }
    }
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) m[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int fc) override {
        cycle(a, false, fc);
        return (uint8_t)get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        cycle(a, false, fc);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        cycle(a, false, fc);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        cycle(a, true, fc);
        put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        cycle(a, true, fc);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        cycle(a, true, fc);
        put(a, 4, v);
    }
};

// The step that ends in a double fault takes time, so that run(1) ends with it, too, and its bus cycles are not free.
// A longer run() goes on with the halted CPU, 4 clocks at a time and without a bus cycle, to the end of its budget.
// A choice (README): on the 68020 3 clocks for each bus cycle of the exception processing that failed, on the 68030 2
// and its wait states: 1 for an asynchronous cycle, also in the first cycle that failed; none for a synchronous one
void testDoubleFaultTime() {
    static FailingBus bus;
    static m68k::M68040Unit unit;
    alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
    const m68k::Model kModels[] = {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020,
                                   m68k::Model::M68EC020, m68k::Model::M68030, m68k::Model::M68EC030,
                                   m68k::Model::M68LC040, m68k::Model::M68EC040};
    for (m68k::Model model : kModels) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        const bool m68020 = model == m68k::Model::M68020 || model == m68k::Model::M68EC020;
        const bool m68030 = model == m68k::Model::M68030 || model == m68k::Model::M68EC030;
        for (int sync = 0; sync < (m68030 ? 2 : 1); sync++) {
            int halts = 0;
            // -2: ILLEGAL whose vector and that of the address error are odd. -1: a bus error whose vector is odd. From
            // 0: a bus error in that bus cycle of the first one's processing, until it does not halt any more
            for (int k = -2; k < 60; k++) {
                const int kBudget = 2000;
                int took[3] = {0, 0, 0}, cycles[3] = {0, 0, 0}; // by step(), run(1) and run(kBudget)
                bool halted[3] = {false, false, false};
                for (int way = 0; way < 3; way++) {
                    m68k::Cpu cpu(&bus);
                    bus.cpu = &cpu;
                    memset(bus.m, 0, sizeof bus.m);
                    bus.again = -1;
                    bus.since = -1;
                    bus.put(0, 4, 0x8000);
                    bus.put(4, 4, 0x1000);
                    bus.put(8, 4, k < 0 ? 0x2001 : 0x2000);
                    bus.put(12, 4, 0x2001);
                    bus.put(16, 4, 0x2001);
                    for (uint32_t a = 0x1000; a < 0x3000; a += 2) bus.put(a, 2, 0x4e71); // NOP
                    bus.put(0x1002, 2, k == -2 ? 0x4afc : 0x2038); // ILLEGAL, or MOVE.L $5000.W,D0
                    bus.put(0x1004, 2, k == -2 ? 0x4e71 : 0x5000);
                    if (model >= m68k::Model::M68040) CHECK_EQ(cpu.set68040(&unit, nullptr), true);
                    CHECK_EQ(cpu.setModel(model), true);
                    m68k::BusClass cls;
                    cls.termination = 1; // synchronous, which needs a 32-bit port
                    cls.portWidth = 32;
                    if (sync) {
                        CHECK_EQ(cpu.setExtension(extension, sizeof extension), true);
                        CHECK_EQ(cpu.setBusClass(0, cls), true);
                    }
                    cpu.reset();
                    cpu.step(); // NOP
                    CHECK_EQ(cpu.halted(), false);
                    bus.again = k;
                    bus.cycles = 0;
                    const uint64_t before = cpu.cycles();
                    took[way] = way ? (int)cpu.run(way == 1 ? 1 : kBudget) : cpu.step();
                    CHECK_EQ(cpu.cycles() - before, took[way]);
                    cycles[way] = bus.cycles;
                    halted[way] = cpu.halted();
                    bus.cpu = nullptr;
                    if (!halted[way] || way == 2 || k == -2) continue;
                    if (m68020) CHECK_EQ(took[way], 3 * bus.since);
                    if (m68030) CHECK_EQ(took[way], sync ? 2 * bus.since : 3 * bus.since + 1);
                }
                CHECK_EQ(took[0], took[1]);
                CHECK_EQ(cycles[0], cycles[1]);
                CHECK_EQ(took[0] > 0, true);
                CHECK_EQ(halted[1], halted[0]);
                CHECK_EQ(halted[2], halted[0]);
                if (k < 0) CHECK_EQ(halted[0], true);
                if (!halted[0]) break;
                CHECK_EQ(cycles[2], cycles[0]);
                CHECK_EQ(took[2], took[0] + (kBudget - took[0] + 3) / 4 * 4);
                halts++;
            }
            CHECK_EQ(halts >= 5, true);
        }
    }
}

// The frame, SR and vector of an interrupt
void checkInterrupt(m68k::Cpu& cpu, const Mem& mem, int level, uint32_t vector) {
    const m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + vector * 0x10);
    CHECK_EQ(r.sr, 0x2015 | (level << 8)); // CCR unchanged
    CHECK_EQ(r.ssp, 0x8000 - 6);
    CHECK_EQ(mem.r16(r.ssp), 0x0015); // the SR before the interrupt
    CHECK_EQ(mem.r32(r.ssp + 2), 0x1000);
}

void testInterruptAck() {
    static Mem mem; // default interruptAck(): autovector (24 + level)
    static m68k::Cpu cpu(&mem);
    static SpuriousMem spurious; // a spurious interrupt uses vector 24 at any level
    static m68k::Cpu cpu2(&spurious);
    for (int level = 1; level < 8; level++) {
        mem.init();
        start(cpu, mem, 0x0015);
        cpu.setIPL(level);
        CHECK_EQ(cpu.step(), 48); // README: an autovector takes 4 more cycles (VPA sync)
        checkInterrupt(cpu, mem, level, 24u + (uint32_t)level);
        cpu.setIPL(0);
        cpu.step();

        spurious.init();
        start(cpu2, spurious, 0x0015);
        cpu2.setIPL(level);
        CHECK_EQ(cpu2.step(), 44); // UM Table 8-14 (with a 4-cycle IACK)
        CHECK_EQ(spurious.level, level);
        checkInterrupt(cpu2, spurious, level, 24);
        cpu2.setIPL(0);
        cpu2.step();
    }
}

// After an instruction aborted by a bus error, run() goes on from the exception handler until the given number of
// cycles. The result is the same as with repeated step()
void testRunThroughBusError() {
    static BusErrorMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    m68k::Registers result[2];
    int64_t cycles[2] = {0, 0};
    for (int stepping = 0; stepping < 2; stepping++) {
        mem.init();
        mem.w16(0x1000, 0x3038); // MOVE.W $3000.W,D0
        mem.w16(0x1002, 0x3000);
        mem.w16(0x4020, 0x7207); // bus error handler (vector 2): MOVEQ #7,D1
        start(cpu, mem, 0x2700);
        if (stepping) {
            cycles[1] = 0;
            while (cycles[1] < 100) cycles[1] += cpu.step();
        } else {
            cycles[0] = cpu.run(100);
        }
        result[stepping] = regs(cpu);
        CHECK_EQ(result[stepping].d[0], 0x11223344); // the MOVE was not executed
        CHECK_EQ(result[stepping].d[1], 7);
        CHECK_EQ(result[stepping].ssp, 0x8000 - 14); // 7-word frame
        CHECK_EQ(cpu.halted(), false);
    }
    CHECK_EQ(cycles[0], cycles[1]);
    CHECK_EQ(cycles[0] >= 100, true);
    CHECK_EQ(result[0].pc, result[1].pc);
}

// The group 0 frame of UM chapter 6: the status word (bit 4 = read, bit 3 = not an instruction, bits 2-0 = FC),
// the access address, the instruction, SR and PC, in that order. The other bits of the status word, the value of the
// PC and whether the aborted instruction has already changed the CCR are not defined, so they are not checked
void testBusErrorFrame() {
    static BusErrorMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    for (int write = 0; write < 2; write++) {
        for (int super = 0; super < 2; super++) {
            const uint16_t op = write ? 0x31c0 : 0x3038; // MOVE.W D0,$3000.W / MOVE.W $3000.W,D0
            const uint16_t sr = super ? 0x2715 : 0x0715;
            mem.init();
            mem.w16(0x1000, op);
            mem.w16(0x1002, 0x3000);
            start(cpu, mem, sr);
            cpu.step();
            const m68k::Registers r = regs(cpu);
            CHECK_EQ(r.pc, 0x4020); // vector 2
            CHECK_EQ(r.ssp, 0x8000 - 14);
            CHECK_EQ(mem.r16(r.ssp) & 0x1f, (write ? 0 : 0x10) | (super ? 5 : 1));
            CHECK_EQ(mem.r32(r.ssp + 2), 0x3000);
            CHECK_EQ(mem.r16(r.ssp + 6), op);
            CHECK_EQ(mem.r16(r.ssp + 8) & 0xff00, sr & 0xff00);
            CHECK_EQ(mem.r16(0x3000), 0x4e71); // not written
            CHECK_EQ(r.d[0], 0x11223344);
        }
    }
}

// RESET instruction: the default resetDevices() does nothing. It goes on to the next instruction after 132 cycles
// (Table 8-12)
void testDefaultReset() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w16(0x1000, 0x4e70);
    start(cpu, mem, 0x2700);
    CHECK_EQ(cpu.step(), 132);
    CHECK_EQ(regs(cpu).pc, 0x1002);
    CHECK_EQ(mem.writes, 0);
}

bool sameState(const m68k::CpuState& a, const m68k::CpuState& b) {
    for (int i = 0; i < 8; i++) {
        if (a.d[i] != b.d[i] || a.a[i] != b.a[i]) return false;
    }
    return a.version == b.version && a.inactiveSp == b.inactiveSp && a.pc == b.pc && a.ird == b.ird &&
           a.irc == b.irc && a.flagX == b.flagX && a.flagN == b.flagN && a.flagZ == b.flagZ && a.flagV == b.flagV &&
           a.flagC == b.flagC && a.sflag == b.sflag && a.tflag == b.tflag && a.imask == b.imask &&
           a.cycles == b.cycles && a.ipl == b.ipl && a.lastIpl == b.lastIpl && a.nmiPending == b.nmiPending &&
           a.halted == b.halted && a.stopped == b.stopped && a.inGroup0 == b.inGroup0 && a.faultPc == b.faultPc &&
           a.faultNotInstr == b.faultNotInstr && a.noTrace == b.noTrace && a.inIack == b.inIack && a.curOp == b.curOp &&
           a.model == b.model && a.vbr == b.vbr && a.sfc == b.sfc && a.dfc == b.dfc && a.t0flag == b.t0flag &&
           a.mflag == b.mflag && a.otherSsp == b.otherSsp && a.cacr == b.cacr && a.caar == b.caar;
}

// loadState() returns ok. When it rejects s, the current state stays unchanged.
// Every field of s that loadState() lets differ on this model differs from the current state
void checkLoad(m68k::Cpu& cpu, const m68k::CpuState& s, bool ok) {
    m68k::CpuState before, after;
    cpu.saveState(before);
    CHECK_EQ(cpu.loadState(s), ok);
    cpu.saveState(after);
    CHECK_EQ(sameState(after, ok ? s : before), true);
    CHECK_EQ(cpu.loadState(before), true);
}

// loadState(): one value out of range at a time. A rejected state changes nothing
void testLoadStateRanges() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    start(cpu, mem, 0x2700);
    // A state that differs from the current one in every field (inGroup0 and inIack can only be false outside step(),
    // and vbr, sfc and dfc only 0 on the 68000)
    m68k::CpuState now, other;
    cpu.saveState(now);
    other = now;
    for (int i = 0; i < 8; i++) {
        other.d[i] = ~now.d[i];
        other.a[i] = ~now.a[i];
    }
    other.inactiveSp = ~now.inactiveSp;
    other.pc = now.pc + 0x100;
    other.ird = (uint16_t)~now.ird;
    other.irc = (uint16_t)~now.irc;
    other.flagX = now.flagX ^ 1;
    other.flagN = now.flagN ^ 1;
    other.flagZ = now.flagZ ^ 1;
    other.flagV = now.flagV ^ 1;
    other.flagC = now.flagC ^ 1;
    other.sflag = !now.sflag;
    other.tflag = !now.tflag;
    other.imask = now.imask ^ 1;
    other.cycles = now.cycles + 1000;
    other.ipl = now.ipl ^ 1;
    other.lastIpl = now.lastIpl ^ 1;
    other.nmiPending = !now.nmiPending;
    other.halted = !now.halted;
    other.stopped = !now.stopped;
    other.faultPc = now.faultPc ^ 2;
    other.faultNotInstr = !now.faultNotInstr;
    other.noTrace = !now.noTrace;
    other.curOp = (uint16_t)~now.curOp;
    checkLoad(cpu, other, true);
    // Version 4 (1.0) is accepted, without the fields that 5 adds; older versions are not
    m68k::CpuState s = other;
    s.version = 4;
    s.otherSsp = 0x1234; // not in version 4: taken as 0
    s.cacr = 1;
    m68k::CpuState before, after;
    cpu.saveState(before);
    CHECK_EQ(cpu.loadState(s), true);
    cpu.saveState(after);
    CHECK_EQ(sameState(after, other), true);
    CHECK_EQ(cpu.loadState(before), true);
    s.version = 5; // 1.1: without the fields that 6 adds
    s.otherSsp = s.cacr = 0;
    s.failedFetch = 2; // refused in version 6 (bit 0 clear)
    s.failedFetchAtc = true;
    CHECK_EQ(cpu.loadState(s), true);
    cpu.saveState(after);
    CHECK_EQ(after.version, m68k::CpuState::VERSION);
    CHECK_EQ(after.failedFetch, 0);
    CHECK_EQ(after.failedFetchAtc, false);
    CHECK_EQ(sameState(after, other), true);
    CHECK_EQ(cpu.loadState(before), true);
    s.version = 6;
    checkLoad(cpu, s, false);
    s.failedFetch = 0;
    checkLoad(cpu, s, false); // failedFetchAtc alone
    s.failedFetchAtc = false;
    s.version = 3;
    checkLoad(cpu, s, false);
    s.version = m68k::CpuState::VERSION + 1;
    checkLoad(cpu, s, false);
    s = other;
    // The 68010 only in builds that have it; no model at all
    s = other;
    s.model = m68k::Model::M68010;
    checkLoad(cpu, s, YAC68K_TEST_HAS_68010);
    s.model = static_cast<m68k::Model>(200);
    checkLoad(cpu, s, false);
    // The 68010 registers: none for the 68000; SFC and DFC are 3 bits
    uint32_t m68k::CpuState::*const k010[] = {&m68k::CpuState::vbr, &m68k::CpuState::sfc, &m68k::CpuState::dfc};
    for (auto field : k010) {
        s = other;
        s.*field = 1;
        checkLoad(cpu, s, false); // a 68000 state
        if (YAC68K_TEST_HAS_68010) {
            s.model = m68k::Model::M68010;
            checkLoad(cpu, s, true);
            s.*field = field == &m68k::CpuState::vbr ? 0xfffffffe : 8;
            checkLoad(cpu, s, field == &m68k::CpuState::vbr);
        }
    }
    int m68k::CpuState::*const kLevels[] = {&m68k::CpuState::imask, &m68k::CpuState::ipl, &m68k::CpuState::lastIpl};
    for (auto field : kLevels) {
        for (int value = -1; value <= 8; value++) {
            s = other;
            s.*field = value;
            checkLoad(cpu, s, value >= 0 && value <= 7);
        }
    }
    // Control registers: all 0 on the 68000 (the only model of this build that loadState() accepts)
    const uint32_t kValues[] = {1, 7, 8, 0x80000000};
    uint32_t m68k::CpuState::*const kControl[] = {&m68k::CpuState::vbr, &m68k::CpuState::sfc, &m68k::CpuState::dfc};
    for (auto field : kControl) {
        for (uint32_t value : kValues) {
            s = other;
            s.*field = value;
            checkLoad(cpu, s, false);
        }
    }
    uint32_t m68k::CpuState::*const kFlags[] = {&m68k::CpuState::flagX, &m68k::CpuState::flagN, &m68k::CpuState::flagZ,
                                                &m68k::CpuState::flagV, &m68k::CpuState::flagC};
    for (auto field : kFlags) {
        for (uint32_t value = 0; value <= 2; value++) {
            s = other;
            s.*field = value;
            checkLoad(cpu, s, value <= 1);
        }
    }
}

// The model: a Cpu starts as a 68000, and setModel() refuses a model that the build does not have. The 68010 is in
// the build when YAC68K_TEST_HAS_68010 is 1 (CMake option YAC68K_WITH_68010); CI also builds without it
void testModels() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68000), true);
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68010), YAC68K_TEST_HAS_68010);
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68020), YAC68K_TEST_HAS_68020);
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68EC020), YAC68K_TEST_HAS_68020);
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68060), YAC68K_TEST_HAS_68060);
    CHECK_EQ(m68k::Cpu::modelAvailable(static_cast<m68k::Model>(200)), false);
    CHECK_EQ(m68k::Cpu::modelAvailable(m68k::Model::M68EC030), m68k::Cpu::modelAvailable(m68k::Model::M68030));
    CHECK_EQ(cpu.setModel(m68k::Model::M68EC030), m68k::Cpu::modelAvailable(m68k::Model::M68030));
    CHECK_EQ(cpu.setModel(m68k::Model::M68000), true);
    // The 68LC040 and 68EC040 are in the builds with the 68040, and need its M68040Unit
    // The 68LC060 and 68EC060 are in the builds with the 68060, and need its M68060Unit
    const m68k::Model kLcEc[] = {m68k::Model::M68LC040, m68k::Model::M68EC040, m68k::Model::M68LC060,
                                 m68k::Model::M68EC060};
    for (m68k::Model model : kLcEc) {
        const bool is040 = model == m68k::Model::M68LC040 || model == m68k::Model::M68EC040;
        CHECK_EQ(m68k::Cpu::modelAvailable(model),
                 m68k::Cpu::modelAvailable(is040 ? m68k::Model::M68040 : m68k::Model::M68060));
        CHECK_EQ(cpu.setModel(model), false);
        m68k::CpuState s;
        cpu.saveState(s);
        s.model = model;
        CHECK_EQ(cpu.loadState(s), false);
        CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    }
    CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    start(cpu, mem, 0x2700);
    cpu.step();
    m68k::CpuState before, after;
    cpu.saveState(before);
    CHECK_EQ(cpu.setModel(static_cast<m68k::Model>(200)), false);
    cpu.saveState(after);
    CHECK_EQ(sameState(after, before), true); // nothing changed
    CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    CHECK_EQ(cpu.setModel(m68k::Model::M68010), YAC68K_TEST_HAS_68010);
    cpu.saveState(after);
    CHECK_EQ(after.model == (YAC68K_TEST_HAS_68010 ? m68k::Model::M68010 : m68k::Model::M68000), true);
    after.model = before.model;
    CHECK_EQ(sameState(after, before), true); // everything else kept
    CHECK_EQ(cpu.setModel(m68k::Model::M68000), true); // back to the 68000 if it changed
    CHECK_EQ(cpu.setModel(m68k::Model::M68000), true); // and to the model it already is: nothing to do
    CHECK_EQ(cpu.model() == m68k::Model::M68000, true);
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK_EQ(s.model == m68k::Model::M68000, true);
    CHECK_EQ(s.vbr | s.sfc | s.dfc, 0u);
}

// The control registers: the 68000 has none, so they read as 0 and setControlRegisters() refuses any value
void testControlRegisters() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    start(cpu, mem, 0x2700);
    m68k::ControlRegisters c;
    c.vbr = c.sfc = c.dfc = 0x55;
    cpu.getControlRegisters(c);
    CHECK_EQ(c.vbr, 0u);
    CHECK_EQ(c.sfc, 0u);
    CHECK_EQ(c.dfc, 0u);
    m68k::CpuState before, after;
    cpu.saveState(before);
    m68k::ControlRegisters zero;
    CHECK_EQ(cpu.setControlRegisters(zero), false); // also 0: the 68000 has no such registers
    c.vbr = 0x1000;
    c.sfc = 5;
    c.dfc = 1;
    CHECK_EQ(cpu.setControlRegisters(c), false);
    cpu.saveState(after);
    CHECK_EQ(sameState(after, before), true);
}

// Checks in every bus access that Cpu::pc() is the PC that getRegisters() gives there
class PcMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    int checks = 0;
    void check() {
        if (!cpu) return;
        CHECK_EQ(cpu->pc(), regs(*cpu).pc);
        checks++;
    }
    uint8_t read8(uint32_t a, int fc) override {
        check();
        return Mem::read8(a, fc);
    }
    uint16_t read16(uint32_t a, int fc) override {
        check();
        return Mem::read16(a, fc);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        check();
        Mem::write8(a, v, fc);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        check();
        Mem::write16(a, v, fc);
    }
};

// Cpu::pc() is Registers::pc of getRegisters(): after reset(), after each step() through instructions with extension
// words, an exception (TRAP), STOP and the interrupt that ends it, and after loadState(); and inside the Bus callbacks
void testPc(m68k::Model model) {
    static PcMem mem;
    static m68k::Cpu cpu(&mem);
    CHECK_EQ(cpu.setModel(model), true);
    mem.init();
    mem.cpu = nullptr;
    mem.w16(0x1000, 0x203c); // MOVE.L #$12345678,D0
    mem.w32(0x1002, 0x12345678);
    mem.w16(0x1006, 0x4e40); // TRAP #0 (vector 32 -> 0x4200)
    mem.w16(0x4200, 0x4e72); // STOP #$2000
    mem.w16(0x4202, 0x2000);
    cpu.setIPL(0);
    mem.cpu = &cpu;
    cpu.reset();
    CHECK_EQ(cpu.pc(), 0x1000);
    CHECK_EQ(cpu.pc(), regs(cpu).pc);

    const uint32_t want[] = {0x1006, 0x4200, 0x4200, 0x4200};
    m68k::CpuState stopped;
    for (uint32_t w : want) {
        cpu.step();
        CHECK_EQ(cpu.pc(), w);
        CHECK_EQ(cpu.pc(), regs(cpu).pc);
    }
    CHECK_EQ(cpu.stopped(), true);
    cpu.saveState(stopped);

    cpu.setIPL(1); // above the mask 0: the autovectored interrupt ends STOP (vector 25 -> 0x4190)
    cpu.step();
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(cpu.pc(), 0x4190);
    CHECK_EQ(cpu.pc(), regs(cpu).pc);
    cpu.step(); // NOP
    CHECK_EQ(cpu.pc(), 0x4192);
    CHECK_EQ(cpu.pc(), regs(cpu).pc);

    CHECK_EQ(cpu.loadState(stopped), true);
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(cpu.pc(), 0x4200);
    CHECK_EQ(cpu.pc(), regs(cpu).pc);
    CHECK_EQ(mem.checks > 0, true);
    mem.cpu = nullptr;
    cpu.setIPL(0);
}

} // namespace

int main() {
    testPc(m68k::Model::M68000);
    if (m68k::Cpu::modelAvailable(m68k::Model::M68010)) testPc(m68k::Model::M68010);
    testModels();
    testControlRegisters();
    testFastPages();
    testFastPageLongs();
    testWaitingInStop();
    testHalted();
    testDoubleFaultTime();
    testInterruptAck();
    testRunThroughBusError();
    testBusErrorFrame();
    testDefaultReset();
    testLoadStateRanges();
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
