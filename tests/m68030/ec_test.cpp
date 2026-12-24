// The MC68EC030 (M12.12): its access control registers AC0 and AC1, ACUSR, PMOVE and PTEST, the words of coprocessor ID
// 0 that it does not have, and that nothing is translated.
//
// Source: M68000 Family Programmer's Reference Manual ("PRM"): 1-11 (ACUSR), 1-12, 1-13 (AC0, AC1), 6-51, 6-52 (PMOVE),
// 6-68, 6-69 (PTEST), 8-22 to 8-25 (formats), A-6 (PFLUSH, PLOAD: not on the MC68EC030). The caches are those of the
// MC68030 (User's Manual, third edition, section 6).
//
// "Choice" marks what the manual leaves open (README, "MC68030").
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::MmuRegisters;
using m68k::Model;
using m68k::Registers;

int failures = 0;
unsigned long cases = 0;

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    cases++;
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, DATA = 0x3000, MASK = 0x3ffff;
const uint32_t AC_BITS = 0xffff8777; // PRM figure 1-9
uint32_t handler(int v) { return 0x20000 + 0x10 * (uint32_t)v; }

// 256 KB that repeat. Counts and keeps the accesses in data space
class Bus : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    int count = 0;
    uint32_t last = 0;
    int lastFc = 0;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) m[(a + (uint32_t)i) & MASK] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void access(uint32_t a, int fc) {
        if ((fc & 3) == 2) return;
        count++;
        last = a;
        lastFc = fc;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        access(a, fc);
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        access(a, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    Registers r;

    Tester() : cpu(&bus) {
        for (uint32_t a = 0; a <= MASK; a += 2) bus.put(a, 2, 0x4e71);
        for (int v = 0; v < 256; v++) bus.put(4 * (uint32_t)v, 4, v == 0 ? SSP : v == 1 ? CODE : handler(v));
        check("setModel()", "MC68EC030", cpu.setModel(Model::M68EC030), 1);
        cpu.reset();
    }
    // The words at CODE; An = DATA + $100 * n, Dn = n
    void start(uint16_t op, uint16_t w, uint16_t sr = 0x2700, uint16_t x = 0x4e71, uint16_t y = 0x4e71) {
        const uint16_t words[] = {op, w, x, y, 0x4e71, 0x4e71};
        for (uint32_t i = 0; i < 6; i++) bus.put(CODE + 2 * i, 2, words[i]);
        memset(&r, 0, sizeof r);
        for (int i = 0; i < 8; i++) r.d[i] = (uint32_t)i;
        for (int i = 0; i < 7; i++) r.a[i] = DATA + 0x100 * (uint32_t)i;
        r.usp = USP;
        r.ssp = SSP;
        r.sr = sr;
        r.pc = CODE;
        load();
    }
    void load() {
        r.prefetch[0] = (uint16_t)bus.get(r.pc, 2);
        r.prefetch[1] = (uint16_t)bus.get(r.pc + 2, 2);
        cpu.setRegisters(r);
        bus.count = 0;
    }
    void set(uint32_t ac0, uint32_t ac1, uint16_t acusr = 0) {
        MmuRegisters m;
        m.tt0 = ac0, m.tt1 = ac1, m.mmusr = acusr;
        check("setMmuRegisters()", "AC0, AC1, ACUSR", cpu.setMmuRegisters(m), 1);
    }
    MmuRegisters get() {
        MmuRegisters m;
        cpu.getMmuRegisters(m);
        return m;
    }
    uint32_t pc() {
        Registers now;
        cpu.getRegisters(now);
        return now.pc;
    }
};

// ---- Which words of ID 0 are instructions

// The length of the FC operand's encoding exists: 10XXX, 01DDD, 00000, 00001 (PRM 6-69)
bool fcExists(unsigned w) {
    const unsigned f = w & 0x1f;
    return f <= 1 || (f >= 8 && f <= 0x17);
}
bool exists(unsigned op, unsigned w) {
    const unsigned mode = op >> 3 & 7, reg = op & 7;
    if (op & 0x1c0) return false;
    if (!(mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg < 2))) return false; // control alterable
    const unsigned noRw = w & 0xfdff;
    // PMOVE AC0 (001 as PRM 6-52 prints it, and 010 as for the MC68030's TT0), AC1, ACUSR
    if (noRw == 0x0400 || noRw == 0x0800 || noRw == 0x0c00 || noRw == 0x6000) return true;
    return (noRw & 0xffe0) == 0x8000 && fcExists(w); // PTEST
}

void testWords(Tester& t) {
    // Every command word with (A1), and with $xxxx.W; then every operation word with one word of each instruction, and
    // with one of each instruction that only the MC68030 has
    const uint16_t kEa[] = {0xf011, 0xf038}, kWords[] = {0x0400, 0x0e00, 0x6000, 0x8211, 0x0800, 0x4000, 0x4800,
                                                         0x2400, 0x3010, 0x2010, 0x9e11, 0x0500, 0x0900};
    for (int user = 0; user < 2; user++) {
        const uint16_t sr = user ? 0 : 0x2700;
        const auto one = [&](unsigned op, unsigned w) {
            char name[64];
            snprintf(name, sizeof name, "words %04x %04x, %s", op, w, user ? "user" : "supervisor");
            bool ok = true;
            t.start((uint16_t)op, (uint16_t)w, sr, 0x3000, 0x3000);
            t.cpu.step();
            Registers now;
            t.cpu.getRegisters(now);
            const bool good = !user && exists(op, w);
            if (good) {
                ok = check(name, "SSP", now.ssp, SSP);
                check(name, "PC", now.pc > CODE && now.pc < CODE + 12, 1);
            } else {
                const int v = user ? 8 : 11;
                ok = check(name, "PC", now.pc, handler(v));
                check(name, "SSP", now.ssp, SSP - 8);
                check(name, "stacked PC", t.bus.get(SSP - 6, 4), CODE);
                check(name, "format word", t.bus.get(SSP - 2, 2), 4u * (unsigned)v);
            }
            if (memcmp(now.a, t.r.a, sizeof now.a) || memcmp(now.d, t.r.d, sizeof now.d))
                check(name, "a register changed", 1, 0);
            return ok;
        };
        for (uint16_t op : kEa)
            for (unsigned w = 0; w < 0x10000; w++) one(op, w);
        for (unsigned op = 0xf000; op < 0xf200; op++)
            for (uint16_t w : kWords) one(op, w);
        t.set(0, 0);
    }
}

// ---- PMOVE (PRM 6-51, 6-52)

void testPmove(Tester& t) {
    const struct {
        const char* name;
        uint16_t word;
        int size;
        uint32_t bits;
        int field;
    } kRegisters[] = {{"AC0", 0x0400, 4, AC_BITS, 0},
                      {"AC0 (as TT0)", 0x0800, 4, AC_BITS, 0},
                      {"AC1", 0x0c00, 4, AC_BITS, 1},
                      {"ACUSR", 0x6000, 2, 0xee47, 2}};
    const struct {
        uint16_t mode, x, y;
        uint32_t address;
    } kModes[] = {{0x11, 0x4e71, 0x4e71, DATA + 0x100},
                  {0x29, 0x0010, 0x4e71, DATA + 0x110},
                  {0x31, 0x2008, 0x4e71, DATA + 0x10a}, // (8,A1,D2.W)
                  {0x38, 0x3456, 0x4e71, 0x3456},
                  {0x39, 0x0001, 0x2344, 0x12344}};
    for (const auto& x : kRegisters)
        for (const auto& mode : kModes)
            for (int bit = -2; bit < 8 * x.size; bit++) { // all bits, none, each on its own
                char name[64];
                snprintf(name, sizeof name, "PMOVE %s, mode %02x, bit %d", x.name, mode.mode, bit);
                const uint32_t all = x.size == 4 ? 0xffffffffu : 0xffffu;
                const uint32_t value = bit == -2 ? all : bit == -1 ? 0 : 1u << bit;
                t.set(0x00010777, 0x00020666, 0x0001);
                t.bus.put(mode.address, x.size, value);
                t.start((uint16_t)(0xf000 | mode.mode), x.word, 0x2700, mode.x, mode.y);
                t.cpu.step();
                const uint32_t length = mode.mode == 0x11 ? 4 : mode.mode == 0x39 ? 8 : 6;
                check(name, "PC", t.pc(), CODE + length);
                const MmuRegisters m = t.get();
                check(name, "AC0", m.tt0, x.field == 0 ? value & x.bits : 0x00010777);
                check(name, "AC1", m.tt1, x.field == 1 ? value & x.bits : 0x00020666);
                check(name, "ACUSR", m.mmusr, x.field == 2 ? value & x.bits : 0x0001);
                check(name, "TC, CRP and SRP", m.tc | m.crp | m.srp, 0);
                // And back to memory, with the access control off (a write must not depend on it)
                t.bus.put(mode.address - 2, 4, 0x55555555);
                t.bus.put(mode.address + 2, 4, 0x55555555);
                t.start((uint16_t)(0xf000 | mode.mode), (uint16_t)(x.word | 0x200), 0x2700, mode.x, mode.y);
                t.cpu.step();
                check(name, "to memory", t.bus.get(mode.address, x.size), value & x.bits);
                check(name, "after it in memory", t.bus.get(mode.address + (uint32_t)x.size, 2), 0x5555);
                check(name, "bus cycles", (unsigned)t.bus.count, (mode.address & 3) && x.size == 4 ? 2 : 1);
            }
    t.set(0, 0);
}

// ---- PTEST and the match (PRM 1-11 to 1-13, 6-68)

bool matches(uint32_t ac, uint32_t address, unsigned fc, bool read) {
    if (!(ac & 0x8000)) return false;
    for (unsigned b = 0; b < 8; b++) // A31-A24 with the mask, FC with the mask
        if (!(ac >> (16 + b) & 1) && (ac >> (24 + b) & 1) != (address >> (24 + b) & 1)) return false;
    for (unsigned b = 0; b < 3; b++)
        if (!(ac >> b & 1) && (ac >> (4 + b) & 1) != (fc >> b & 1)) return false;
    return (ac & 0x100) || ((ac & 0x200) != 0) == read;
}

uint32_t seed = 1;
uint32_t rnd() {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    return seed ^= seed << 5;
}

void testPtest(Tester& t) {
    unsigned long hits[4] = {};
    for (int i = 0; i < 100000; i++) {
        // Near enough to match often
        const uint32_t address = rnd();
        const unsigned fc = rnd() & 7;
        const bool read = rnd() & 1;
        uint32_t ac[2];
        for (uint32_t& a : ac) {
            a = ((address & 0xff000000u) | fc << 4 | 0x8000u | (rnd() & 0x00000307u) | (rnd() & rnd() & 0x00ff0000u));
            if (rnd() % 4 == 0) a ^= 1u << (24 + rnd() % 8);
            if (rnd() % 4 == 0) a ^= 1u << (4 + rnd() % 3);
            if (rnd() % 8 == 0) a ^= 0x8000;
            a = (a | (rnd() & 0x0400)) & AC_BITS;
        }
        // The function code as 10XXX, in D3, SFC or DFC
        const unsigned form = rnd() % 4;
        const unsigned operand = form == 0 ? 0x10 | fc : form == 1 ? 0x0b : form - 2;
        char name[96];
        snprintf(name, sizeof name, "PTEST%c #%u,$%08x, AC0 %08x, AC1 %08x", read ? 'R' : 'W', fc, (unsigned)address,
                 (unsigned)ac[0], (unsigned)ac[1]);
        // PTEST at $1000: AC0 and AC1 also apply to its own accesses, without an effect
        t.set(ac[0], ac[1], 0xee47);
        t.start(0xf011, (uint16_t)(0x8000 | (read ? 0x200 : 0) | operand));
        t.r.a[1] = address;
        t.r.d[3] = 0xfffffff8u | fc;
        t.load();
        ControlRegisters c;
        t.cpu.getControlRegisters(c);
        c.sfc = form == 2 ? fc : fc ^ 7;
        c.dfc = form == 3 ? fc : fc ^ 7;
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        t.cpu.step();
        const bool m0 = matches(ac[0], address, fc, read), m1 = matches(ac[1], address, fc, read);
        hits[(m0 ? 1 : 0) + (m1 ? 2 : 0)]++;
        const MmuRegisters m = t.get();
        check(name, "ACUSR", m.mmusr, m0 || m1 ? 0x40 : 0); // the other bits: choice
        check(name, "AC0 and AC1", m.tt0 == ac[0] && m.tt1 == ac[1], 1);
        check(name, "PC", t.pc(), CODE + 4);
        check(name, "bus cycles", (unsigned)t.bus.count, 0);
    }
    for (unsigned long n : hits) check("PTEST", "each combination of matches at least 1000 times", n >= 1000, 1);
    t.set(0, 0);
}

// ---- Accesses: no translation, no protection; CI keeps an operand out of the caches (PRM 1-12, 1-13)

void testAccess(Tester& t) {
    for (int i = 0; i < 32; i++) {
        const bool on = i & 1, ci = i & 2, one = i & 4, user = i & 8, readOnly = i & 16;
        char name[96];
        snprintf(name, sizeof name, "MOVE.L (A1),D2 twice: AC%d %s%s%s, %s", one, on ? "on" : "off", ci ? ", CI" : "",
                 readOnly ? ", reads" : "", user ? "user" : "supervisor");
        const uint32_t ac = 0x40000000u | (on ? 0x8000u : 0) | (ci ? 0x400u : 0) | (readOnly ? 0x200u : 0x100u) | 7;
        t.set(one ? 0 : ac, one ? ac : 0);
        t.start(0x2411, 0x2611, user ? 0 : 0x2700, 0x2280); // MOVE.L (A1),D2; (A1),D3; MOVE.L D0,(A1)
        ControlRegisters c;
        t.cpu.getControlRegisters(c);
        c.cacr = 0x0900; // the data cache on and cleared
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        t.bus.put(0x3100, 4, 0x55555555);
        t.r.a[1] = 0x40003100;
        t.load();
        t.cpu.step();
        check(name, "address", t.bus.last, 0x40003100);
        check(name, "function code", (unsigned)t.bus.lastFc, user ? 1 : 5);
        check(name, "bus cycles of the first", (unsigned)t.bus.count, 1);
        t.cpu.step();
        check(name, "bus cycles of both", (unsigned)t.bus.count, on && ci ? 2 : 1);
        t.cpu.step(); // a write is never refused
        check(name, "PC", t.pc(), CODE + 6);
        check(name, "written", t.bus.get(0x3100, 4), 0);
        c.cacr = 0;
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    }
    // CI counts if either register that matches has it, and an entry that is there already is still used
    ControlRegisters c;
    for (int i = 0; i < 4; i++) {
        char name[64];
        snprintf(name, sizeof name, "AC0 %s, AC1 %s", i & 1 ? "CI" : "no CI", i & 2 ? "CI" : "no CI");
        t.set(0x40008107u | (i & 1 ? 0x400 : 0), 0x40008107u | (i & 2 ? 0x400 : 0));
        t.start(0x2411, 0x2611); // MOVE.L (A1),D2; (A1),D3
        t.cpu.getControlRegisters(c);
        c.cacr = 0x0900;
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        t.r.a[1] = 0x40003100;
        t.load();
        t.cpu.step();
        t.cpu.step();
        check(name, "bus cycles of two reads", (unsigned)t.bus.count, i ? 2 : 1);
        t.set(0x40008507u, 0);
        t.start(0x2411, 0x4e71);
        t.r.a[1] = 0x40003100;
        t.load();
        t.cpu.step();
        check(name, "bus cycles of a read with CI after them", (unsigned)t.bus.count, i ? 1 : 0);
    }
    // The instruction cache: a routine at $1200 that changes in memory between two runs
    for (int ci = 0; ci < 2; ci++) {
        const char* const name = ci ? "instructions, CI" : "instructions, no CI";
        t.set(0x00008107u | (ci ? 0x400 : 0), 0);
        t.cpu.getControlRegisters(c);
        c.cacr = 0x0009; // the instruction cache on and cleared
        check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        for (uint32_t pass = 0; pass < 2; pass++) {
            t.start(0x4e71, 0x4e71);
            t.bus.put(0x1200, 4, pass ? 0x70024e71 : 0x70014e71); // MOVEQ #1,D0 or #2,D0
            t.bus.put(0x2200 + 0x20 * pass, 4, 0x4ef81200);       // JMP $1200.W
            t.r.pc = 0x2200 + 0x20 * pass;
            t.load();
            t.cpu.step();
            t.cpu.step();
        }
        Registers now;
        t.cpu.getRegisters(now);
        check(name, "the instruction of the second time", now.d[0], ci ? 2 : 1);
    }
    c.cacr = 0;
    check("setControlRegisters()", "CACR 0", t.cpu.setControlRegisters(c), 1);
    t.set(0, 0);
}

// ---- Cpu: models, registers, states

void testApi() {
    const char* name = "Cpu";
    static Bus bus;
    m68k::Cpu cpu(&bus);
    check(name, "modelAvailable()", m68k::Cpu::modelAvailable(Model::M68EC030), 1);
    check(name, "its value, which saved states have", (unsigned)Model::M68EC030, 5);
    check(name, "setModel()", cpu.setModel(Model::M68EC030), 1);
    check(name, "model()", cpu.model() == Model::M68EC030, 1);
    MmuRegisters m, now;
    m.tt0 = AC_BITS, m.tt1 = 0x12348000, m.mmusr = 0x40;
    check(name, "setMmuRegisters()", cpu.setMmuRegisters(m), 1);
    // TC, CRP and SRP do not exist; each refusal changes nothing
    for (int i = 0; i < 6; i++) {
        MmuRegisters bad;
        if (i == 0) bad.tc = 0x80a07780; // valid on the MC68030
        if (i == 1) bad.crp = 0x7fff000200010000ull;
        if (i == 2) bad.srp = 0x7fff000200010000ull;
        if (i == 3) bad.tt0 = 0x0800;
        if (i == 4) bad.tt1 = 0x0080;
        if (i == 5) bad.mmusr = 0x0008;
        check(name, "a register or bit that does not exist", cpu.setMmuRegisters(bad), 0);
        cpu.getMmuRegisters(now);
        check(name, "AC0, AC1 and ACUSR", now.tt0 == AC_BITS && now.tt1 == 0x12348000 && now.mmusr == 0x40, 1);
    }
    // CACR, CAAR and the caches are those of the MC68030
    ControlRegisters c;
    c.vbr = 0x1000, c.cacr = 0xffffffff, c.caar = 4, c.msp = 0x5000, c.isp = 0x6000;
    check(name, "setControlRegisters()", cpu.setControlRegisters(c), 1);
    cpu.getControlRegisters(c);
    check(name, "CACR", c.cacr, 0x3313);
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);

    CpuState s;
    cpu.saveState(s);
    check(name, "model in the state", s.model == Model::M68EC030, 1);
    m68k::Cpu other(&bus);
    check(name, "loadState()", other.loadState(s), 1);
    check(name, "model after loadState()", other.model() == Model::M68EC030, 1);
    other.getControlRegisters(c);
    check(name, "CACR after loadState()", c.cacr, 0x3313);
    s.cacr = 0x4000;
    check(name, "loadState() with another bit in CACR", other.loadState(s), 0);
    s.cacr = 0;
    s.version = 5;
    check(name, "loadState() of version 5", other.loadState(s), 0);
    s.version = CpuState::VERSION;
    s.ird = s.copOp = 0xf000, s.copState = 1, s.copInternal = 0;
    check(name, "loadState() in a dialog with coprocessor 0", other.loadState(s), 0);

    // A reset clears E of both and leaves the rest
    m.tt0 = m.tt1 = 0x12348777;
    check(name, "setMmuRegisters()", cpu.setMmuRegisters(m), 1);
    cpu.reset();
    cpu.getMmuRegisters(now);
    check(name, "AC0 after a reset", now.tt0, 0x12340777);
    check(name, "AC1 after a reset", now.tt1, 0x12340777);
    // The MC68030 with a TC, then the MC68EC030: nothing of it stays
    check(name, "setModel(68030)", cpu.setModel(Model::M68030), 1);
    cpu.getMmuRegisters(now);
    check(name, "TT0 and TT1 after a change of the model", now.tt0 | now.tt1 | now.mmusr, 0);
    m = MmuRegisters();
    m.tc = 0x80a07780, m.crp = m.srp = 0x7fff000200010000ull;
    check(name, "setMmuRegisters() of the 68030", cpu.setMmuRegisters(m), 1);
    check(name, "setModel()", cpu.setModel(Model::M68EC030), 1);
    cpu.getMmuRegisters(now);
    check(name, "TC, CRP and SRP then", now.tc | now.crp | now.srp, 0);
    check(name, "setModel(68000)", cpu.setModel(Model::M68000), 1);
    check(name, "setMmuRegisters() of the 68000", cpu.setMmuRegisters(MmuRegisters()), 0);
}

// MmuState and Cache030State: with them another Cpu goes on with the caches and the access control of the first. What
// the MC68EC030 does not have is refused (a choice)
void testStates() {
    const char* name = "states";
    static Tester t;
    static Bus bus2;
    t.set(0x40018507u, 0x40008107u); // AC0: $40, $41, reads and writes, CI; AC1: $40 without CI
    ControlRegisters c;
    t.start(0x2411, 0x2611); // MOVE.L (A1),D2; (A1),D3
    t.cpu.getControlRegisters(c);
    c.cacr = 0x0909;
    check(name, "setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    check(name, "setCacheDisabled(true)", t.cpu.setCacheDisabled(true), 1);
    static CpuState s;
    t.cpu.saveState(s);
    m68k::Cpu other(&bus2);
    check(name, "loadState() with CDIS", other.loadState(s), 1);
    check(name, "setCacheDisabled(false)", t.cpu.setCacheDisabled(false), 1);
    t.bus.put(0x3100, 4, 0x01020304);
    t.r.a[1] = 0x50003100; // no match: cached
    t.load();
    t.cpu.step();

    static m68k::MmuState mmu, mmu2;
    static m68k::Cache030State cache, cache2;
    t.cpu.saveState(s);
    check(name, "saveMmuState()", t.cpu.saveMmuState(mmu), 1);
    check(name, "saveCache030State()", t.cpu.saveCache030State(cache), 1);
    check(name, "models", mmu.model == Model::M68EC030 && cache.model == Model::M68EC030, 1);
    check(name, "both caches have an entry", cache.inst.valid != 0 && cache.data.valid != 0, 1);
    check(name, "loadState()", other.loadState(s), 1);
    check(name, "loadCache030State()", other.loadCache030State(cache), 1);
    check(name, "loadMmuState()", other.loadMmuState(mmu), 1);
    MmuRegisters m;
    other.getMmuRegisters(m);
    check(name, "AC0", m.tt0, 0x40018507u);
    check(name, "AC1", m.tt1, 0x40008107u);
    check(name, "saveCache030State() of the other", other.saveCache030State(cache2), 1);
    check(name, "its caches", cache2.inst.valid == cache.inst.valid && cache2.data.valid == cache.data.valid, 1);
    bus2.count = 0; // its memory has another value: D3 comes from the cache
    other.step();
    Registers r;
    other.getRegisters(r);
    check(name, "the read hits in the loaded cache", r.d[3], 0x01020304);

    // Refused, and nothing changes
    for (int i = 0; i < 7; i++) {
        mmu2 = mmu;
        mmu2.registers.tt0 = 0;
        if (i == 0) mmu2.registers.tc = 0x80a07780; // valid on the MC68030
        if (i == 1) mmu2.registers.crp = 0x7fff000200010000ull;
        if (i == 2) mmu2.registers.srp = 0x7fff000200010000ull;
        if (i == 3) mmu2.atcTag[21] = 0x1234500b, mmu2.atcData[21] = 0x00045601;
        if (i == 4) mmu2.atcNext = 1;
        if (i == 5) mmu2.model = Model::M68030;
        if (i == 6) mmu2.version++;
        check(name, "loadMmuState() of what it does not have", other.loadMmuState(mmu2), 0);
        other.getMmuRegisters(m);
        check(name, "AC0 after that", m.tt0, 0x40018507u);
    }
    cache2 = cache;
    cache2.model = Model::M68030;
    check(name, "loadCache030State() of a 68030", other.loadCache030State(cache2), 0);

    // translate(): the logical address, and the cache mode of AC0 and AC1
    const struct {
        uint32_t address;
        m68k::TranslationSource source;
        m68k::CacheMode mode;
    } kCases[] = {{0x40003100, m68k::TranslationSource::Transparent, m68k::CacheMode::Noncachable},
                  {0x41003100, m68k::TranslationSource::Transparent, m68k::CacheMode::Noncachable},
                  {0x50003100, m68k::TranslationSource::None, m68k::CacheMode::WriteThrough}};
    for (const auto& x : kCases)
        for (int write = 0; write < 2; write++) {
            m68k::Translation out;
            check(name, "translate()", other.translate(x.address, 5, write != 0, out), 1);
            check(name, "its address", out.physical, x.address);
            check(name, "its source", (unsigned)out.source, (unsigned)x.source);
            check(name, "its cache mode", (unsigned)out.cacheMode, (unsigned)x.mode);
        }

    // On the MC68030 neither
    check(name, "setModel(68030)", other.setModel(Model::M68030), 1);
    check(name, "loadMmuState() on the 68030", other.loadMmuState(mmu), 0);
    check(name, "loadCache030State() on the 68030", other.loadCache030State(cache), 0);
}

} // namespace

int main() {
    static Tester t;
    testApi();
    testWords(t);
    testPmove(t);
    testPtest(t);
    testAccess(t);
    testStates();
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
