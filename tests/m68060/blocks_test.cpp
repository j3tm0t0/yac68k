// M68060Unit::setBlockMemory(): run() with memory for decoded instructions does what it does without it. Two MC68060s
// run the same programs, one with the memory and one without it, and everything that can be seen is compared: the calls
// of the Bus with their clocks, the registers, the state of the caches and their timing, and the memory. So this says
// nothing about whether the clocks are right: that is in timing_test.cpp and timing_rules_test.cpp.
//
// The programs of tests/equiv060 are longer and have the MMU, exceptions and interrupts; m68060_equiv_test runs some.
// Here is what they seldom or never do: each opcode, the memory that gets full, small and large ones, long waits, a CPU
// that halts, lines of the data cache that push each other out, writes to the Bus that fail, blocks in two pages.
//
// Arguments: the number of random programs, and the first one
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <memory>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

struct Random {
    uint32_t s;
    explicit Random(uint32_t seed) : s(seed * 2654435761u ^ 0x9e3779b9u) {
        if (!s) s = 1;
    }
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s * 0x9e3779b1u >> 4;
    }
    uint32_t below(uint32_t n) { return next() % n; }
    bool oneIn(uint32_t n) { return below(n) == 0; }
};

const uint32_t RAM = 0x100000; // it repeats in the whole address space
const uint32_t HANDLER = 0x800, CODE = 0x10000, DATA = 0x20000, SSP = 0xf000, USP = 0xe000;
const uint32_t TT_ALL = 0xc000; // enabled, user and supervisor
const uint32_t CACR_ALL = 0xa0808000u, CACR_NO_BUFFER = 0x80808000u;

#if defined(__GNUC__) || defined(__clang__) // (the address sanitizer can have the variables elsewhere)
#define stackHere() ((uintptr_t)__builtin_frame_address(0))
#else
uintptr_t stackHere() {
    volatile char here = 0;
    return (uintptr_t)&here;
}
#endif
struct Machine : public m68k::Bus {
    uint8_t ram[RAM];
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(3)];
    uint64_t hash = 0;
    uint64_t calls = 0;
    // What the Bus does
    uint32_t failEvery = 0, writes = 0; // each so many accesses to the data one ends with a bus error
    uint32_t failWith = 0;              // 1: an interrupt also, 2: endRun() also, 3: the page is a fast one from now on
    uint32_t accesses = 0;
    uint32_t snoopEvery = 0;            // or takes the line that it writes to out of the caches
    uint32_t snoopAt = 0;               // if not 0, always this line
    uint32_t badPage = 0xffffffff;      // all accesses to these 64 KB fail
    uintptr_t deepest = ~(uintptr_t)0;  // the lowest address of the stack in a read or write

    Machine() : cpu(this) {}
    void mix(uint64_t v) {
        hash = (hash ^ v) * 0x9fb21c651e98df25ull;
        hash ^= hash >> 32;
    }
    void note(uint32_t a, uint32_t v, int size, int fc, bool write) {
        const uintptr_t here = stackHere();
        if (here < deepest) deepest = here;
        calls++;
        mix((uint64_t)a << 32 | v);
        mix(cpu.cycles() << 8 ^ (uint64_t)(size << 4 | fc | (write ? 8 : 0)));
    }
    uint32_t get(uint32_t a, int size, int fc) {
        if (a >> 16 == badPage || failing(a, fc)) cpu.busError(a, false, fc);
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % RAM];
        note(a, v, size, fc, false);
        if (snoopEvery && a >= DATA && (fc & 3) == 1 && v % snoopEvery == 0) mix(cpu.cacheSnoopWrite(CODE + (v & 0x3f0), 16));
        return v;
    }
    void put(uint32_t a, int size, uint32_t v, int fc) {
        note(a, v, size, fc, true);
        writes++;
        if (a >> 16 == badPage || failing(a, fc)) cpu.busError(a, true, fc);
        if (snoopEvery && writes % snoopEvery == 0) mix(cpu.cacheSnoopWrite(snoopAt ? snoopAt : writes & 1 ? a & ~15u : CODE + (writes * 8 & 0x3f0), 16));
        store(a, size, v);
    }
    bool failing(uint32_t a, int fc) {
        if (!failEvery || a < DATA || (fc & 3) == 2 || ++accesses % failEvery) return false;
        if (failWith == 1) cpu.setIPL(5);
        if (failWith == 2) cpu.endRun();
        if (failWith == 3) (void)fastPage(a >> 16, true);
        return true;
    }
    int interruptAck(int) override {
        cpu.setIPL(0);
        return -1;
    }
    void store(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) % RAM] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)get(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)get(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return get(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { put(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { put(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { put(a, 4, v, fc); }

    // Everything new, the handlers of all exceptions a return to where D7 counts down
    bool start(void* blocks, size_t size) {
        cpu.~Cpu();
        unit.~M68060Unit();
        fpu.~M68060Fpu();
        new (&unit) m68k::M68060Unit();
        new (&fpu) m68k::M68060Fpu();
        new (&cpu) m68k::Cpu(this);
        hash = calls = 0;
        failEvery = failWith = accesses = snoopAt = snoopEvery = writes = 0;
        badPage = 0xffffffff;
        memset(ram, 0, sizeof ram);
        for (uint32_t v = 0; v < 256; v++) store(4 * v, 4, HANDLER);
        store(0, 4, SSP);
        store(4, 4, CODE);
        store(HANDLER, 2, 0x4e73); // rte: a bus error is over then, another exception goes on or comes again
        return unit.setBlockMemory(blocks, size) && cpu.set68060(&unit, &fpu) && cpu.setModel(m68k::Model::M68060) &&
               cpu.setExtension(extension, sizeof extension);
    }
    bool fastPage(uint32_t page, bool on) {
        uint8_t* const p = on ? ram + ((page << 16) % RAM) : nullptr;
        return cpu.setFastPage32(false, page, p, p) && cpu.setFastPage32(true, page, p, p);
    }
    bool control(uint32_t cacr, uint32_t pcr, const m68k::Mmu060Registers& mmu) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = cacr;
        c.dfc = 6;
        m68k::Control060Registers d;
        cpu.getControl060Registers(d);
        d.pcr = (d.pcr & ~3u) | pcr;
        return cpu.setControlRegisters(c) && cpu.setControl060Registers(d) && cpu.setMmu060Registers(mmu);
    }
    void enter(const m68k::Registers& from) {
        m68k::Registers g = from;
        for (int i = 0; i < 2; i++) {
            const uint32_t a = g.pc + 2 * (uint32_t)i;
            g.prefetch[i] = (uint16_t)(ram[a % RAM] << 8 | ram[(a + 1) % RAM]);
        }
        cpu.setRegisters(g);
    }
    // The registers and the clocks, and with `all` the caches and the memory
    uint64_t seen(bool all) {
        m68k::CpuState s;
        cpu.saveState(s);
        for (int i = 0; i < 8; i++) mix((uint64_t)s.d[i] << 32 | s.a[i]);
        mix((uint64_t)s.pc << 32 | s.inactiveSp);
        mix((uint64_t)s.ird << 32 | (uint32_t)s.irc << 16 | (uint32_t)s.curOp);
        mix((uint64_t)s.flagX << 4 | (uint64_t)s.flagN << 3 | (uint64_t)s.flagZ << 2 | (uint64_t)s.flagV << 1 | (uint64_t)s.flagC);
        mix((uint64_t)s.sflag << 8 | (uint64_t)s.halted << 1 | (uint64_t)s.overlap << 2);
        mix((uint64_t)s.holdAddr << 32 | s.holdData);
        mix(cpu.cycles());
        if (!all) return hash;
        m68k::Cache060State c;
        mix(cpu.saveCache060State(c));
        for (int k = 0; k < 2; k++) {
            const m68k::Cache060State::Lines& l = k ? c.data : c.inst;
            for (int i = 0; i < 512; i++) mix((uint64_t)l.tag[i] << 32 | l.data[i][0]);
            for (int i = 0; i < 512; i++) mix((uint64_t)l.data[i][1] << 32 | l.data[i][2]), mix(l.data[i][3]);
            mix(l.counter);
        }
        for (int i = 0; i < 256; i += 2) mix((uint64_t)c.branches.entry[i] << 32 | c.branches.entry[i + 1]);
        mix(c.branches.counter);
        const auto& t = c.timing;
        mix((uint64_t)t.busBusy << 32 | (uint32_t)t.lineBusy);
        mix((uint64_t)t.changed << 48 | (uint64_t)t.quick << 32 | (uint64_t)t.loaded << 16 | (uint64_t)t.pairable);
        mix((uint64_t)t.prevChanged << 48 | (uint64_t)t.prevQuick << 32 | (uint64_t)t.prevLoaded << 16 | (uint64_t)t.lastStall);
        for (uint32_t i = 0; i < RAM; i += 8) {
            uint64_t v;
            memcpy(&v, ram + i, 8);
            if (v) mix(v ^ (uint64_t)i << 40);
        }
        return hash;
    }
};

int failures = 0;
bool same(const char* what, uint32_t number, uint64_t with, uint64_t without) {
    if (with == without) return true;
    if (++failures <= 20) printf("%s %u: with memory for decoded instructions something else happens\n", what, number);
    return false;
}
bool need(const char* what, bool ok) {
    if (!ok && ++failures <= 20) printf("%s failed\n", what);
    return ok;
}

// [0] with the memory, [1] without it
Machine machines[2];
char memory[1 << 20];

m68k::Registers entry(uint32_t pc, bool super) {
    m68k::Registers g = m68k::Registers();
    for (uint32_t i = 0; i < 8; i++) g.d[i] = 0x10 + 4 * i;
    for (uint32_t i = 0; i < 7; i++) g.a[i] = DATA + 0x1000 * i + 0x100;
    g.usp = USP;
    g.ssp = SSP;
    g.sr = super ? 0x2000 : 0;
    g.pc = pc;
    return g;
}

// ---- Each opcode, in a loop that is in the instruction cache ----

void opcodes() {
    static const uint16_t exts[6][4] = {{0x2200, 0x2200, 0x2200, 0x2200}, {0x0130, 0x0008, 0x0010, 0x7001}, {0x1802, 0x0002, 0x2030, 0x7001},
                                        {0x0111, 0x0008, 0x0010, 0x7001}, {0x0004, 0x0020, 0x0010, 0x7001},
                                        {0x0100, 0x0008, 0x0010, 0x7001}};
    bool fresh = true;
    for (uint32_t i = 0; i < 6 * 0x10000u; i++) {
        const uint16_t op = (uint16_t)i, *const ext = exts[i >> 16];
        uint64_t seen[2];
        for (int k = 0; k < 2; k++) {
            Machine& m = machines[k];
            if (fresh) {
                bool ok = m.start(k ? nullptr : memory, k ? 0 : sizeof memory);
                for (uint32_t page = 0; page < 16; page++) ok = m.fastPage(page, true) && ok;
                m68k::Mmu060Registers mmu = m68k::Mmu060Registers();
                mmu.dtt0 = 0x00ff0000 | TT_ALL | 0x20; // copyback
                ok = m.control(CACR_ALL, 1, mmu) && ok;
                need("start()", ok);
            }
            uint32_t p = CODE;
            const uint16_t before[] = {0x7e03, 0x43f8, 0x4000, 0x2649, 0x7204}; // moveq #3,d7; loop: lea $4000.w,a1; movea.l a1,a3; moveq #4,d1
            const uint16_t after[] = {0x5280, 0x2400, 0x4a92, 0x51cf, 0xffe8};  // addq.l #1,d0; move.l d0,d2; tst.l (a2); dbf d7,loop
            for (uint16_t w : before) m.store(p, 2, w), p += 2;
            m.store(p, 2, op), p += 2;
            for (int n = 0; n < 4; n++) m.store(p, 2, ext[n]), p += 2;
            for (uint16_t w : after) m.store(p, 2, w), p += 2;
            m.store(p - 2, 2, (CODE + 2 - (p - 2)) & 0xffff);
            m.store(p, 2, 0x60fe); // bra *
            m.store(HANDLER, 2, 0x60fe);
            need("cacheSnoopWrite()", m.cpu.cacheSnoopWrite(CODE, 64));
            m.enter(entry(CODE, (i >> 16) != 1));
            m.cpu.run(300);
            seen[k] = m.seen((i & 0x3ff) == 0x3ff);
        }
        fresh = machines[0].cpu.halted() || machines[1].cpu.halted() || machines[0].cpu.stopped() || (i & 0x3ff) == 0x3ff;
        if (!same("opcode", i, seen[0], seen[1])) fresh = true;
    }
}

// ---- Random programs ----

struct Writer {
    Random& r;
    uint8_t* const ram;
    uint32_t p;
    uint32_t subs[8]; // subroutines
    uint32_t dataAt[4]; // the parts of the address space that its data are in
    void w(uint32_t v) { ram[p % RAM] = (uint8_t)(v >> 8), ram[(p + 1) % RAM] = (uint8_t)v, p += 2; }
    void l(uint32_t v) { w(v >> 16), w(v & 0xffff); }
    // Few sets of the data cache, and many lines for each
    uint32_t address() {
        uint32_t a = dataAt[r.below(4)] + 0x800 * r.below(8) + 0x10 * r.below(3) + 4 * r.below(4);
        if (r.oneIn(6)) a += 1 + r.below(3);
        return a;
    }
    void one() {
        const uint32_t x = r.below(4), y = r.below(4), a = r.below(4), b = r.below(4), what = r.below(39);
        switch (what) {
        case 0: case 1: case 2: w(0x207c | a << 9), l(address()); break; // movea.l #,An
        case 3: w(0x2010 | x << 9 | a); break;                          // move.l (An),Dn
        case 4: w(0x3018 | x << 9 | a); break;                          // move.w (An)+,Dn
        case 5: w(0x2090 | b << 9 | a); break;                          // move.l (An),(Am)
        case 6: w(0x20d8 | b << 9 | a); break;                          // move.l (An)+,(Am)+
        case 7: w(0x1090 | b << 9 | a); break;                          // move.b (An),(Am)
        case 8: w(0x2080 | b << 9 | x); break;                          // move.l Dn,(Am)
        case 9: w(0x3100 | b << 9 | x); break;                          // move.w Dn,-(Am)
        case 10: w(0x41d0 | b << 9 | a); break;                         // lea (An),Am
        case 11: w(0x41e8 | b << 9 | a), w(4 * r.below(8)); break;      // lea x(An),Am
        case 12: w(0x5888 | a); break;                                  // addq.l #4,An
        case 13: w(0xd080 | y << 9 | x); break;                         // add.l
        case 14: w(0x7000 | x << 9 | r.below(64)); break;               // moveq
        case 15: w(0xd090 | x << 9 | a); break;                         // add.l (An),Dn
        case 16: w(0xd190 | x << 9 | a); break;                         // add.l Dn,(An)
        case 17: w(0x0810 | a), w(r.below(8)); break;                   // btst #,(An)
        case 18: w(0x0890 | a), w(r.below(8)); break;                   // bclr #,(An)
        case 19: w(0x01d0 | x << 9 | a); break;                         // bset Dn,(An)
        case 20: w(0x50d0 | r.below(16) << 8 | a); break;               // scc (An)
        case 21: w(0x4e54), w(0xfff8), w(0x4e5c); break;                // link a4,#-8; unlk a4
        case 22: w(0x4e54), w(0xfff8), w(0x41d0 | b << 9 | a), w(0x4e5c); break;
        case 23: w(0x4850 | a), w(0x588f); break;                       // pea (An); addq.l #4,sp
        case 24: w(0x4c10 | a), w(0x0800 | r.below(4) << 12); break;    // muls.l (An),Dn
        case 25: w(0x48d0 | a), w(0x000f); break;                       // movem.l d0-d3,(An)
        case 26: w(0x4cd0 | a), w(0x000f); break;                       // movem.l (An),d0-d3
        case 27: { // bsr, or jsr if that is too far
            const uint32_t to = subs[r.below(8)];
            if (to - p < 0x8000) w(0x6100), w(to - p);
            else w(0x4eb9), l(to);
            break;
        }
        case 28: w(0x4eb9), l(subs[r.below(8)]); break;                 // jsr
        case 29: w(0x2f00 | x), w(0x201f | y << 9); break;              // move.l Dn,-(sp); move.l (sp)+,Dn
        case 30: w(0x6000 | (2 + r.below(14)) << 8 | 2), w(0x4e71); break; // bcc over nop
        case 31: w(0x2050 | b << 9 | a), w(0x207c | b << 9), l(address()); break; // movea.l (An),Am, and a good one again
        case 32: w(0xe388 | x | r.below(4) << 3); break;                // a shift
        case 33: w(0x4a90 | a); break;                                  // tst.l (An)
        case 34: w(0x0c90 | a), l(r.below(4)); break;                   // cmpi.l
        case 36: w(0x2030 | x << 9 | a), w(0x4000 | r.below(8) << 9 | 4 * r.below(8)); break; // move.l d8(An,d4.x*n),Dn
        case 37: w(0x2180 | b << 9 | x), w(0x4000 | r.below(8) << 9 | 4 * r.below(8)); break; // move.l Dn,d8(Am,d4.x*n)
        case 35: w(0x23d0 | a), l(address()); break;                    // move.l (An),(xxx).L
        default: w(0x2068 | b << 9 | a), w(4), w(0x207c | b << 9), l(address()); break; // movea.l 4(An),Am, the same
        }
    }
};

struct Style {
    uint32_t data[4];   // as Writer::dataAt
    uint8_t mode[2];    // cache modes of 00xxxxxx and of the rest
    uint32_t cacr, pcr;
    uint8_t waits[4][6];
    uint32_t bursts;        // bit n: class n has other waits for the rest of a line; bits 5-4: the class of the code
    uint32_t classes, fast; // of the 64 KB pages: 2 bits, 1 bit (those of the data only)
    uint32_t failEvery, failWith, snoopEvery;
    size_t blocks;
    uint32_t loops, body, runs;
    bool stack; // on the Bus
};

void randomProgram(uint32_t seed) {
    uint64_t seen[2][16];
    uint32_t runs = 0;
    for (int k = 0; k < 2; k++) {
        Random r(seed + 1);
        Machine& m = machines[k];
        Style s;
        static const uint32_t parts[5] = {0x20000, 0x30000, 0x1020000, 0x1030000, 0x1040000};
        for (int i = 0; i < 4; i++) s.data[i] = parts[r.below(5)];
        s.mode[0] = (uint8_t)(r.oneIn(4) ? r.below(4) : 1);
        s.mode[1] = (uint8_t)r.below(4);
        s.cacr = r.oneIn(5) ? CACR_NO_BUFFER : CACR_ALL;
        if (r.oneIn(8)) s.cacr |= 0x08000000; // half of the data cache
        s.pcr = r.oneIn(8) ? 0 : 1;
        const uint32_t most = r.oneIn(4) ? 256 : r.oneIn(2) ? 12 : 3;
        for (auto& c : s.waits)
            for (uint8_t& v : c) v = (uint8_t)r.below(most);
        s.classes = r.next();
        s.bursts = s.classes >> 20;
        s.fast = r.next();
        s.failEvery = r.oneIn(3) ? 3 + r.below(40) : 0;
        s.failWith = r.below(4);
        s.snoopEvery = r.oneIn(4) ? 1 + r.below(20) : 0;
        s.blocks = r.oneIn(4) ? (size_t)m68k::M68060Unit::MIN_BLOCK_MEMORY : r.oneIn(2) ? 700 * 1024 : sizeof memory;
        s.loops = r.oneIn(6) ? 600 : 1 + r.below(30);
        s.body = 2 + r.below(12);
        s.runs = 1 + r.below(16);
        bool ok = m.start(k ? nullptr : memory + seed % 61, k ? 0 : s.blocks - (s.blocks == sizeof memory ? 61 : 0));
        for (int c = 1; c < 4; c++) {
            m68k::BusClass b;
            const uint8_t* const v = s.waits[c];
            b.waits.read8 = v[0], b.waits.read16 = v[1], b.waits.read32 = v[2];
            b.waits.write8 = v[3], b.waits.write16 = v[4], b.waits.write32 = v[5];
            if (s.bursts >> c & 1) b.burstRead = v[0], b.burstWrite = v[3];
            ok = m.cpu.setBusClass(c, b) && ok;
        }
        ok = m.fastPage(0, true) && m.fastPage(1, true) && m.cpu.setPageClass(1, 1, (int)(s.bursts >> 4 & 3)) && ok;
        for (uint32_t i = 0; i < 5; i++) {
            const uint32_t page = parts[i] >> 16;
            ok = m.fastPage(page, s.fast >> i & 1) && m.cpu.setPageClass(page, 1, (int)(s.classes >> 2 * i & 3)) && ok;
        }
        m68k::Mmu060Registers mmu = m68k::Mmu060Registers();
        mmu.dtt0 = TT_ALL | (uint32_t)s.mode[0] << 5;
        mmu.dtt1 = 0x01ff0000 | TT_ALL | (uint32_t)s.mode[1] << 5;
        ok = m.control(s.cacr, s.pcr, mmu) && ok;
        need("the start of a random program", ok);
        m.failEvery = s.failEvery;
        m.failWith = s.failWith;
        m.snoopEvery = s.snoopEvery;
        for (uint32_t a = DATA; a < 0x50000; a += 4) m.store(a, 4, r.next());

        Writer c = {r, m.ram, CODE + 0x8000, {}, {s.data[0], s.data[1], s.data[2], s.data[3]}};
        for (uint32_t& sub : c.subs) {
            c.p += 2 * r.below(8);
            sub = c.p;
            for (uint32_t n = r.below(4); n; n--) {
                const uint32_t q = c.p;
                c.one();
                if (m.ram[q] == 0x61 || (m.ram[q] == 0x4e && m.ram[q + 1] == 0xb9)) c.p = q; // no calls here
            }
            c.w(0x4e75);
        }
        c.p = CODE;
        for (uint32_t n = 0; n < s.loops && c.p < CODE + 0x7e00; n++) {
            c.w(0x7e00 | (2 + r.below(6))); // moveq #n,d7
            const uint32_t top = c.p;
            for (uint32_t i = 1 + r.below(s.body); i; i--) c.one();
            c.w(0x51cf), c.w(top - c.p); // dbf d7,top
        }
        c.w(0x6000), c.w(CODE - c.p);
        m68k::Registers g = entry(CODE, seed & 1);
        for (int i = 0; i < 4; i++) g.a[i] = s.data[i] + 0x10;
        m.enter(g);
        runs = s.runs;
        for (uint32_t i = 0; i < runs; i++) {
            m.mix((uint64_t)m.cpu.run(s.loops > 100 ? 40000 : 1 + r.below(6000)));
            seen[k][i] = m.seen(i + 1 == runs);
        }
    }
    for (uint32_t i = 0; i < runs; i++)
        if (!same("random program", seed, seen[0][i], seen[1][i])) return;
}

// ---- What random programs seldom do. A case is run on both CPUs: with memory of this size, and without ----

typedef void (*Case)(Machine& m, uint32_t arg);
bool begin(Machine& m, uint32_t cacr, uint32_t itt0, uint32_t dtt0) {
    bool ok = true;
    for (uint32_t page = 0; page < 3; page++) ok = m.fastPage(page, true) && ok;
    m68k::Mmu060Registers mmu = m68k::Mmu060Registers();
    mmu.itt0 = itt0;
    mmu.dtt0 = dtt0;
    return need("the start of a case", m.control(cacr, 1, mmu) && ok);
}
void compare(const char* what, Case run, uint32_t count, size_t size) {
    std::unique_ptr<char[]> own(new char[size]);
    for (uint32_t arg = 0; arg < count; arg++) {
        uint64_t seen[2];
        for (int k = 0; k < 2; k++) {
            Machine& m = machines[k];
            need("start()", m.start(k ? nullptr : own.get(), k ? 0 : size));
            run(m, arg);
            seen[k] = m.seen(true);
        }
        if (!same(what, arg, seen[0], seen[1])) return;
    }
}
struct Code {
    Machine& m;
    uint32_t p;
    void w(uint32_t v) { m.store(p, 2, v), p += 2; }
    void l(uint32_t v) { m.store(p, 4, v), p += 4; }
};

// Many short loops of instructions with all registers: more blocks, or more of what they find when they begin (Past),
// than the memory has room for
void manyLoops(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL | 0x20)) return;
    Random r(arg + 77);
    Code c = {m, CODE};
    while (c.p < CODE + 0xff00) {
        c.w(0x7e00 | (2 + r.below(3)));
        const uint32_t top = c.p;
        for (uint32_t i = 1 + r.below(arg & 1 ? 3 : 8); i; i--) {
            const uint32_t x = r.below(7), y = r.below(7);
            switch (r.below(arg & 2 ? 8 : 5)) {
            case 5: c.w(0x2038 | x << 9), c.w(0x4000 + 16 * r.below(0x200)); break; // move.l x.w,Dx: often a miss
            case 6: c.w(0x2039 | x << 9), c.l(0x30000 + 16 * r.below(0x200)); break; // from the Bus
            case 7: c.w(0x4ad0 | 7); break;                    // tas (sp): by execOne()
            case 0: c.w(0xd080 | x << 9 | y); break;           // add.l Dy,Dx
            case 1: c.w(0x41e8 | x << 9 | y), c.w(4); break;   // lea 4(Ay),Ax
            case 2: c.w(0x2000 | x << 9 | y); break;           // move.l Dy,Dx
            case 3: c.w(0x2040 | x << 9 | y); break;           // movea.l Dy,Ax
            default: c.w(0x5880 | y); break;                   // addq.l #4,Dy
            }
        }
        c.w(0x51cf), c.w(top - c.p);
    }
    c.w(0x4ef9), c.l(CODE); // jmp
    m.enter(entry(CODE, true));
    for (int i = 0; i < 40; i++) m.cpu.run(10000);
}

// The CPU halts: an exception whose frame cannot be written, in the middle of a block or as the first instruction
void halting(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL)) return;
    m.badPage = 0x7f;
    Code c = {m, CODE};
    c.w(0x7e03);                  // moveq #3,d7
    const uint32_t top = c.p;
    c.w(0x5287);                  // addq.l #1,d7
    c.w(0x5587);                  // subq.l #2,d7
    c.w(0x2407);                  // move.l d7,d2
    c.w(0x84c7);                  // divu.w d7,d2: at the end by 0
    c.w(0x60f6);                  // bra top
    (void)top;
    m68k::Registers g = entry(CODE, true);
    g.ssp = 0x7f8000;
    m.enter(g);
    m.mix((uint64_t)m.cpu.run(1 + arg));
    m.mix((uint64_t)m.cpu.run(1000));
    need("the CPU halts", m.cpu.halted());
}

// Code in two pages that follow each other in memory; the first one by ITT0, the second one by the MMU, whose entry
// goes away from time to time
void twoPages(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, 0)) return;
    const uint32_t tables = 0x60000, at = 0x1000000 - 2 * (arg % 16);
    bool ok = m.fastPage(9, true) && m.fastPage(0xff, true) && m.fastPage(0x100, true);
    m.store(tables + 4 * 0, 4, (tables + 0x200) | 2);           // 00000000 to 01ffffff
    m.store(tables + 0x200, 4, (tables + 0x400) | 2);           // 00000000
    m.store(tables + 0x200 + 4 * 63, 4, (tables + 0x500) | 2);  // 00fc0000
    m.store(tables + 0x200 + 4 * 64, 4, (tables + 0x600) | 2);  // 01000000
    for (uint32_t i = 0; i < 64; i++) {
        m.store(tables + 0x400 + 4 * i, 4, i << 12 | 0x3d);
        m.store(tables + 0x500 + 4 * i, 4, (0xfc0000 + (i << 12)) | 0x3d);
        m.store(tables + 0x600 + 4 * i, 4, (0x1000000 + (i << 12)) | (arg & 64 ? 0x5d : 0x3d)); // or not cached
    }
    m68k::Mmu060Registers mmu = m68k::Mmu060Registers();
    mmu.tc = 0x8000;
    mmu.srp = mmu.urp = tables;
    if (arg & 16) mmu.itt0 = TT_ALL;
    ok = m.control(CACR_ALL, 1, mmu) && ok;
    need("the translation", ok);
    Code c = {m, at};
    if (arg & 32) c.w(0xf508 | 2);                             // pflush (a2)
    for (int i = 0; i < 12; i++) c.w(i & 1 ? 0xd081 : 0x5282); // add.l d1,d0; addq.l #1,d2
    c.w(0x2032), c.w(0x1800);                                  // move.l (a2,d1.l),d0
    c.w(0xc54c);                                               // exg a2,a4: the next time another page
    c.w(0x4ef9), c.l(at);
    m68k::Registers g = entry(at, true);
    g.a[2] = arg & 128 ? 0x1000000 : 0x5000;
    g.a[4] = 0x6000;
    m.enter(g);
    for (int i = 0; i < 8; i++) {
        m.cpu.run(300 + arg);
        if (i == 4 && (arg & 32)) { // the second page is another one from the next PFLUSH on, with the same code
            memcpy(m.ram + 0x90000, m.ram, 0x1000);
            m.store(tables + 0x600, 4, 0x9003d);
        }
        if (i & 1) ok = m.cpu.setMmu060Registers(mmu) && ok; // (an ATC keeps its entries)
    }
}

// JSR and RTS with an A7 that the instruction before has loaded, while a line of the data cache is still being read
void stackWaits(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL | 0x20)) return;
    m68k::BusClass b;
    b.waits.read32 = (uint8_t)(arg % 7);
    need("setBusClass()", m.cpu.setBusClass(1, b) && m.cpu.setPageClass(DATA >> 16, 2, 1));
    m.store(0x4000, 4, SSP - 0x100);
    m.store(0x4010, 4, SSP - 0x104);
    m.store(0x4004, 4, SSP - 0x100);
    const uint32_t sub = CODE + 0x100;
    Code c = {m, CODE};
    c.w(0x43f9), c.l(DATA);           // lea DATA,a1
    c.w(0x45f8), c.w(0x4000);         // lea $4000.w,a2
    c.w(0x3e3c), c.w(200);            // move.w #200,d7
    const uint32_t top = c.p;
    if (arg & 8) c.w(0x2011);         // move.l (a1),d0: a line
    if (arg & 16) c.w(0x5282);        // addq.l #1,d2
    c.w(arg & 32 ? 0x2e52 : 0x2e6a);  // movea.l (a2),a7, or 4(a2)
    if (!(arg & 32)) c.w(4);
    if (arg & 64) c.w(0x4eb9), c.l(sub); // jsr sub.l
    else c.w(0x6100), c.w(sub - c.p);    // bsr sub
    c.w(0x43e9), c.w(0x810);          // lea $810(a1),a1
    c.w(0x51cf), c.w(top - c.p);      // dbf d7,top
    c.w(0x4ef9), c.l(CODE);
    c.p = sub;
    c.w(0x2229), c.w(0x400);          // move.l $400(a1),d1: another line
    if (arg & 128) c.w(0x5282);
    c.w(0x2e6a), c.w(0x10);           // movea.l $10(a2),a7: where the address to return to is
    c.w(0x4e75);
    m.enter(entry(CODE, true));
    for (int i = 0; i < 4; i++) m.cpu.run(9000 + arg);
}

// Copies from lines that are not in the data cache, which push out dirty ones, to the Bus, where some writes fail: then
// the line is as if it had not been read
void failingCopies(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL | 0x20)) return;
    m.failEvery = 1 + arg % 7;
    m.failWith = arg & 64 ? 3 : 0;
    Code c = {m, CODE};
    const uint32_t top = c.p;
    c.w(0x41f9), c.l(DATA);              // lea DATA,a0
    c.w(0x43f9), c.l(0x1030000);         // lea $1030000,a1: not cached
    c.w(0x3e3c), c.w(100);               // move.w #100,d7
    const uint32_t loop = c.p;
    if (arg & 8) c.w(0x2087);            // move.l d7,(a0)
    c.w(arg & 16 ? 0x22a8 : 0x3368);     // move.l $1000(a0),(a1), or move.w $1000(a0),8(a1)
    c.w(0x1000);
    if (!(arg & 16)) c.w(8);
    c.w(0x2147), c.w(0x2000);            // move.l d7,$2000(a0)
    c.w(0x41e8), c.w(arg & 32 ? 0x810 : 0x800); // lea x(a0),a0
    c.w(0x51cf), c.w(loop - c.p);        // dbf d7,loop
    c.w(0x4ef9), c.l(top);
    m.enter(entry(CODE, true));
    for (int i = 0; i < 6; i++) m.mix((uint64_t)m.cpu.run(5000 + arg));
}

// Copies and other writes to the Bus, whose callback takes a line of the loop out of the instruction cache: some fetch
// their last words before the write, some after it, some while a line of the data cache is still being read
void snoopedCode(Machine& m, uint32_t arg) {
    static const uint16_t moves[8][3] = {
        {0x2303, 0x5283, 0x5283}, // move.l d3,-(a1)
        {0x3303, 0x5283, 0x5283}, // move.w d3,-(a1)
        {0x2318, 0x5283, 0x5283}, // move.l (a0)+,-(a1)
        {0x22d8, 0x5283, 0x5283}, // move.l (a0)+,(a1)+
        {0x22d8, 0x2210, 0x5888}, // move.l (a0)+,(a1)+; move.l (a0),d1; addq.l #4,a0
        {0x2368, 0x0200, 0x0008}, // move.l $200(a0),8(a1)
        {0x2328, 0x0200, 0x5283}, // move.l $200(a0),-(a1)
        {0x23d8, 0x0104, 0x0100}, // move.l (a0)+,$1040100
    };
    if (!begin(m, CACR_ALL, 0, TT_ALL | 0x20)) return;
    m.snoopEvery = 3 + (arg >> 6);
    m.snoopAt = CODE + 0x10 * (arg >> 4 & 3);
    Code c = {m, CODE + 2 * (arg >> 3 & 1)};
    const uint32_t start = c.p;
    c.w(0x41f9), c.l(DATA);              // lea DATA,a0
    c.w(0x43f9), c.l(0x1040800);         // lea $1040800,a1: the Bus
    c.w(0x3e3c), c.w(5 + (arg >> 6));    // move.w #n,d7: the line at CODE is read again after so many passes
    if (arg & 0x100) c.w(0x4e71);
    const uint32_t loop = c.p;
    c.w(0x5888);                         // addq.l #4,a0
    if (arg >= 512) c.w(0x33fc), c.w((uint16_t)arg), c.l(0x1040100); // move.w #arg,$1040100
    else for (int i = 0; i < 3; i++) c.w(moves[arg & 7][i]);
    c.w(0x5282);                         // addq.l #1,d2
    c.w(0x51cf), c.w(loop - c.p);        // dbf d7,loop
    c.w(0x4ef9), c.l(start);
    m.enter(entry(start, true));
    for (int i = 0; i < 6; i++) m.mix((uint64_t)m.cpu.run(3000 + arg));
}

// Shifts and rotates by each count from 0 to 63 in a register, with their flags
void shifts(Machine& m, uint32_t arg) {
    static const uint32_t values[] = {0, 1, 0x7fffffff, 0x80000000, 0xffffffff, 0x40008040, 0x00c0ff01, 0xfffeff7f};
    if (!begin(m, CACR_ALL, 0, TT_ALL | 0x20)) return;
    for (uint32_t i = 0; i < 8; i++) m.store(DATA + 0x8000 + 4 * i, 4, values[i]);
    Code c = {m, CODE};
    c.w(0x41f9), c.l(DATA);               // lea DATA,a0
    c.w(0x43f9), c.l(DATA + 0x8000);      // lea DATA+$8000,a1
    c.w(0x7807);                          // moveq #7,d4
    const uint32_t outer = c.p;
    c.w(0x2619);                          // move.l (a1)+,d3
    c.w(0x7a3f);                          // moveq #63,d5
    const uint32_t inner = c.p;
    c.w(0x2003);                          // move.l d3,d0
    c.w(0xea20 | (arg & 7) << 6 | (arg >> 3) << 3); // the shift of d0 by d5: bits 8-6 direction and size
    c.w(0x42c1);                          // move ccr,d1
    c.w(0x20c0);                          // move.l d0,(a0)+
    c.w(0x30c1);                          // move.w d1,(a0)+
    c.w(0x51cd), c.w(inner - c.p);        // dbf d5,inner
    c.w(0x51cc), c.w(outer - c.p);        // dbf d4,outer
    c.w(0x4ef9), c.l(CODE);
    m.enter(entry(CODE, true));
    for (int i = 0; i < 3; i++) m.cpu.run(20000);
}

// A loop whose backward branch leads to another branch, as often as the bits of a random number say: whether the first one
// takes 0 clocks decides whether the second one can
void branchesToBranches(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL)) return;
    static const uint16_t second[4] = {0x6000, 0x6400, 0x6500, 0x6a00}; // bra, bcc, bcs, bpl
    Random r(arg + 1);
    Code c = {m, CODE};
    c.w(0x223c), c.w((uint16_t)r.next()), c.w((uint16_t)r.next()); // move.l #random,d1
    c.w(0x3e3c), c.w(400);                                         // move.w #400,d7
    const unsigned between = arg >> 2 & 3;
    const uint32_t top = c.p;
    c.w((uint16_t)(second[arg & 3] | 2));                  // top: bxx next
    c.w(0x5280);                                           // addq.l #1,d0
    const uint32_t next = c.p;
    for (unsigned i = 0; i < between; i++) c.w(0x5282);    // next: addq.l #1,d2
    c.w(0x5347);                                           // subq.w #1,d7
    c.w(0x6708);                                           // beq end
    c.w(0xe299);                                           // ror.l #1,d1
    c.w((uint16_t)(0x6500 | ((top - (c.p + 2)) & 0xff)));  // bcs top
    c.w(0x5283);                                           // addq.l #1,d3
    c.w((uint16_t)(0x6000 | ((next - (c.p + 2)) & 0xff))); // bra next
    c.w(0x60fe);                                           // end: bra *
    m.enter(entry(CODE, true));
    for (int i = 0; i < 40; i++) m.mix((uint64_t)m.cpu.run(1 + r.next() % 150)), m.seen(false);
}
// A jump that the branch cache knows leads to a branch whose line is not in the instruction cache any more
void lostTargets(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL)) return;
    static const uint16_t second[4] = {0x6000, 0x6400, 0x6500, 0x6a00}; // bra, bcc, bcs, bpl
    const uint32_t target = CODE + 0x100 + 2 * (arg >> 4 & 7);
    Code c = {m, CODE};
    c.w(0x3e3c), c.w(2000);                             // move.w #2000,d7
    if (arg & 0x80) c.w(0x4e71);
    const uint32_t top = c.p;
    c.w(0x5280);                                        // addq.l #1,d0
    switch (arg >> 2 & 3) {
    case 0: c.w(0x4ef9), c.l(target); break;            // jmp target
    case 1: c.w(0x6000), c.w(target - c.p); break;      // bra target
    case 2: c.w(0x4ef8 | 2), c.w(target - c.p); break;  // jmp (target,pc)
    default: c.w(0x6400), c.w(target - c.p); break;     // bcc target
    }
    c.p = target;
    c.w((uint16_t)(second[arg & 3] | 2));               // target: bxx next
    c.w(0x5281);                                        // addq.l #1,d1
    c.w(0x5282);                                        // next: addq.l #1,d2
    c.w(0x51cf), c.w(top - c.p);                        // dbf d7,top
    c.w(0x60fe);                                        // bra *
    m.enter(entry(CODE, true));
    for (int i = 0; i < 60; i++) {
        m.mix((uint64_t)m.cpu.run(20 + i));
        need("cacheSnoopWrite()", m.cpu.cacheSnoopWrite(target, 1));
        m.seen(false);
    }
}
// MOVEC turns the instruction cache on when the core has the next words from memory, which are not those in the cache; that
// instruction ends in the next line, which is not there
void otherWords(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL)) return;
    const uint32_t at = CODE + 0x10c - 2 * (arg & 1); // of the instruction
    Code c = {m, at - 8};
    const uint32_t top = c.p;
    c.w(0x4e7b), c.w(0x1002);          // movec d1,cacr
    c.w(0x4e7b), c.w(0x0002);          // movec d0,cacr
    c.w(0x263c), c.l(0x12345678);      // move.l #$12345678,d3
    if (arg & 1) c.w(0x5283);          // addq.l #1,d3
    c.w(0x5282);                       // addq.l #1,d2
    c.w(0x60fe);                       // bra *
    m68k::Registers from = entry(top, true);
    from.d[0] = CACR_ALL;
    for (int i = 0; i < 12; i++) {
        const bool other = i >= 4 && (i & 1);
        from.d[1] = other ? CACR_ALL & ~0x8000u : CACR_ALL;
        m.store(at, 2, other ? 0x283c : 0x263c); // (d4)
        if (i >= 4) need("cacheSnoopWrite()", m.cpu.cacheSnoopWrite(CODE + 0x110, 1));
        m.enter(from);
        m.mix((uint64_t)m.cpu.run(60 + (arg >> 1)));
        m.seen(false);
    }
}
// MOVEA, ADDA, SUBA and CMPA wait for their operand between a change of A2 and LEA beside them, which uses it: its stall is
// over then
void waitBetween(Machine& m, uint32_t arg) {
    static const uint16_t ops[8] = {0x2850, 0x3850, 0xd9d0, 0xd8d0, 0x99d0, 0x98d0, 0xb9d0, 0xb8d0}; // <op> (a0),a4
    if (!begin(m, CACR_ALL, 0, arg & 8 ? TT_ALL | 0x20 : TT_ALL)) return;
    Code c = {m, CODE + 2 * (arg >> 7 & 3)};
    c.w(0x41f9), c.l(DATA);              // lea DATA,a0
    c.w(0x4bf9), c.l(0x1040800);         // lea $1040800,a5: the Bus
    c.w(0x3e3c), c.w(200);               // move.w #200,d7
    const uint32_t loop = c.p;
    if (arg & 0x10) c.w(0x2a80);         // move.l d0,(a5)
    if (arg & 0x20) c.w(0x2c28), c.w(4); // move.l 4(a0),d6: a line
    c.w(arg & 0x40 ? 0x2441 : 0xd5c1);   // movea.l d1,a2 or adda.l d1,a2
    c.w(ops[arg & 7]);
    c.w(0x47ea), c.w(4);                 // lea 4(a2),a3
    c.w(0x4e71);                         // nop
    c.w(0x41e8), c.w(8);                 // lea 8(a0),a0
    c.w(0x51cf), c.w(loop - c.p);        // dbf d7,loop
    c.w(0x60fe);                         // bra *
    m.enter(entry(CODE + 2 * (arg >> 7 & 3), true));
    for (int i = 0; i < 6; i++) m.mix((uint64_t)m.cpu.run(1500 + arg));
}
// BSR to a line that is not in the instruction cache, and its push writes into that line before the first fetch of it
void pushToTarget(Machine& m, uint32_t arg) {
    if (!begin(m, CACR_ALL, 0, TT_ALL | (arg & 1 ? 0x20 : 0))) return;
    const uint32_t target = CODE + 0x200;
    Code c = {m, CODE};
    const uint32_t top = c.p;
    uint32_t sp = target + 4 + 2 * (arg >> 1 & 15);
    if (arg & 32) { // the same memory at other addresses, also with other bits 11-4
        uint8_t* const p = m.ram + (CODE & 0xffff0000u) + 0x100;
        need("setFastPage32()", m.cpu.setFastPage32(true, 0x20, p, p));
        sp = 0x200000 + (sp & 0xffff) - 0x100;
    }
    c.w(0x2e7c), c.l(sp);                               // movea.l #.,sp: the push comes 4 bytes below
    c.w(0x6100), c.w(target - c.p);                     // bsr target
    c.w(0x60fe);                                        // bra *
    m68k::Registers from = entry(top, true);
    for (int i = 0; i < 10; i++) {
        for (uint32_t j = 0; j < 24; j++) m.store(target + 2 * j, 2, 0x5280 | (j & 7)); // addq.l #1,Dn
        m.store(target + 48, 2, 0x60fe);                                                // bra *
        need("cacheSnoopWrite()", m.cpu.cacheSnoopWrite(target, 64));
        m.enter(from);
        m.mix((uint64_t)m.cpu.run(150));
        m.seen(false);
    }
}
// The stack that a long run() takes (README, "Speed of the 68060"), in loops of many kinds: with near operands, through
// the core, through the Bus. Where the compiler makes no jumps of the calls from one instruction to the next, it may
// only grow to a limit. What a loop takes is seen here only in its calls of the Bus; the bare metal test sees all of it
void longRun() {
    static const uint16_t kKinds[][6] = { // the last one: how many words
        {0x5280, 0xd480, 0, 0, 0, 2},      // addq.l #1,d0; add.l d0,d2
        {0xc300, 0x5281, 0, 0, 0, 2},      // abcd d0,d1: through the core; addq.l #1,d1
        {0x2211, 0x2401, 0, 0, 0, 2},      // move.l (a1),d1; move.l d1,d2
        {0x4a11, 0x4a51, 0, 0, 0, 2},      // tst.b (a1); tst.w (a1)
        {0x0811, 0x0003, 0, 0, 0, 2},      // btst #3,(a1)
        {0xd291, 0xb291, 0, 0, 0, 2},      // add.l (a1),d1; cmp.l (a1),d1
        {0x2280, 0x2401, 0, 0, 0, 2},      // move.l d0,(a1); move.l d1,d2
        {0x2290, 0x2091, 0, 0, 0, 2},      // move.l (a0),(a1); move.l (a1),(a0)
        {0x2290, 0x2290, 0x2090, 0, 0, 3}, // move.l (a0),(a1) twice; move.l (a0),(a0)
        {0xd191, 0x50d1, 0, 0, 0, 2},      // add.l d0,(a1); st (a1)
        {0x2612, 0x2483, 0, 0, 0, 2},      // move.l (a2),d3; move.l d3,(a2): at 4n + 2
        {0x6702, 0x2280, 0, 0, 0, 2},      // beq.b over the next; move.l d0,(a1)
        {0x6100, 0x0002, 0x588f, 0, 0, 3}, // bsr.w to the next; addq.l #4,sp
        {0x487a, 0x0004, 0x4e75, 0, 0, 3}, // pea *+6; rts
        {0x2080, 0x47ec, 0x0004, 0x2841, 0x2280, 5}, // the writes wait, and the block is left: tests/baremetal/main.cpp
    };
    // Loops inside one block
    static const uint16_t kShort[][3] = {
        {0x5381, 0x66fc, 0x4e71}, // subq.l #1,d1; bne.b
        {0x51c9, 0xfffe, 0x4e71}, // dbf d1 to itself
        {0x5381, 0x6702, 0x60fa}, // subq.l #1,d1; beq.b behind the bra.b; bra.b back to the subq.l
    };
    const uint32_t kinds = 6 * sizeof kKinds / sizeof *kKinds, count = kinds + sizeof kShort / sizeof *kShort;
    const uint64_t limit = (sizeof(void*) > 4 ? 64 : 8) * 1024 + 2048; // (with what the core and note() take)
    for (uint32_t n = 0; n < count; n++) {
        const uint32_t length = n / 2 % 3 == 0 ? 3 : n / 2 % 3 == 1 ? 14 : 120;
        Machine& m = machines[0];
        need("start()", m.start(memory, sizeof memory) && begin(m, CACR_ALL, 0, 0x00ff0000 | TT_ALL | (n & 1 ? 0x40 : 0)));
        Code c = {m, CODE};
        c.w(0x323c), c.w(0x03ff); // move.w #$3ff,d1
        for (uint32_t i = 0; n >= kinds && i < 3; i++) c.w(kShort[n - kinds][i]);
        for (uint32_t i = 0; n < kinds && i < length; i++)
            for (uint32_t k = 0; k < kKinds[n / 6][5]; k++) c.w(kKinds[n / 6][k]);
        c.w(0x51cf), c.w((n < kinds ? CODE + 4 : CODE) - c.p); // dbf d7
        c.w(0x7e7f);                                           // moveq #127,d7
        c.w(0x2280);                                           // move.l d0,(a1): calls the Bus
        c.w(0x6000), c.w(CODE - c.p);
        m68k::Registers g = entry(CODE, true);
        g.a[0] = DATA;
        g.a[1] = 0x1040000;
        g.a[2] = DATA + 0x102;
        m.enter(g);
        m.deepest = ~(uintptr_t)0;
        const uintptr_t here = stackHere();
        m.cpu.run(!n ? 20000000 : n < kinds ? 200000 : 3000000);
        need("a write to the Bus in a long run", m.deepest != ~(uintptr_t)0);
        const uint64_t used = here - m.deepest;
        if (used > limit || getenv("VERBOSE")) printf("a long run() takes %llu bytes of stack (loop %u)\n", (unsigned long long)used, n);
        if (used > limit) failures++;
    }
}
// STOP and an interrupt that ends it: run() passes the time of a stopped CPU at once, step() 4 clocks at a time
void stopped() {
    for (int64_t n = 1; n < 60; n++) {
        for (int k = 0; k < 2; k++) {
            Machine& m = machines[k];
            need("start()", m.start(k ? nullptr : memory, k ? 0 : sizeof memory) && begin(m, CACR_ALL, 0, TT_ALL));
            Code c = {m, CODE};
            c.w(0x4e72), c.w(0x2200); // stop #$2200
            c.w(0x5280);              // addq.l #1,d0
            c.w(0x60fa - 2);          // bra to the stop
            m.enter(entry(CODE, true));
        }
        Machine &a = machines[0], &b = machines[1];
        for (int i = 0; i < 40; i++) {
            const int level = i % 5 == 3 ? 4 : i % 3;
            a.cpu.setIPL(level);
            b.cpu.setIPL(level);
            const uint64_t from = b.cpu.cycles();
            a.cpu.run(n);
            while (b.cpu.cycles() - from < (uint64_t)n) b.cpu.step();
            if (!same("stopped", (uint32_t)(100 * n + i), a.cpu.cycles(), b.cpu.cycles())) return;
        }
        if (!same("stopped, all", (uint32_t)n, a.seen(true), b.seen(true))) return;
    }
}
// The memory given, taken back, too little and given again between two runs: it is used only in between, whatever is in it
void otherMemory() {
    for (int k = 0; k < 2; k++) {
        Machine& m = machines[k];
        need("start()", m.start(nullptr, 0) && begin(m, CACR_ALL, 0, TT_ALL));
        Code c = {m, CODE};
        c.w(0x5280), c.w(0xd280), c.w(0x60fa); // addq.l #1,d0; add.l d0,d1; bra to the addq.l
        m.enter(entry(CODE, true));
    }
    Machine &a = machines[0], &b = machines[1];
    const size_t least = m68k::M68060Unit::MIN_BLOCK_MEMORY;
    for (uint32_t i = 0; i < 24; i++) {
        const bool given = i % 4 == 1 || i % 4 == 2; // without, given, given at another place, taken back
        memset(memory, 0x55, least + 64);
        if (i % 4 == 3 && i % 8 == 7) need("too little", !a.unit.setBlockMemory(memory, least - 1));
        else need("setBlockMemory()", a.unit.setBlockMemory(given ? memory + i : nullptr, given ? least : 0));
        for (int n = 0; n < 3; n++) a.cpu.run(1000 + i), b.cpu.run(1000 + i);
        if (!same("other memory", i, a.seen(true), b.seen(true))) return;
        size_t used = 0;
        for (size_t k = 0; k < least + 64; k++) used += memory[k] != 0x55;
        need("memory that is used only while it is given", (used > 0) == given);
    }
}
void cases() {
    longRun();
    stopped();
    otherMemory();
    m68k::M68060Unit& unit = machines[0].unit;
    need("setBlockMemory() with too little", !unit.setBlockMemory(memory, m68k::M68060Unit::MIN_BLOCK_MEMORY - 1));
    need("setBlockMemory() with nothing", unit.setBlockMemory(nullptr, 0));
    static const size_t sizes[] = {m68k::M68060Unit::MIN_BLOCK_MEMORY, 700 * 1024, 5 << 20, 17 << 20, 34 << 20};
    for (size_t size : sizes) compare("many loops, memory", manyLoops, size == 700 * 1024 ? 60 : 4, size);
    compare("halting", halting, 80, sizeof memory);
    compare("two pages", twoPages, 256, sizeof memory);
    compare("snooped code", snoopedCode, 1024, sizeof memory);
    compare("failing copies", failingCopies, 128, sizeof memory);
    compare("the stack waits", stackWaits, 256, sizeof memory);
    compare("branches to branches", branchesToBranches, 256, sizeof memory);
    compare("lost targets", lostTargets, 256, sizeof memory);
    compare("other words", otherWords, 64, sizeof memory);
    compare("wait between", waitBetween, 512, sizeof memory);
    compare("push to the target", pushToTarget, 64, sizeof memory);
    compare("shifts", shifts, 32, sizeof memory); // (with those of size 3, which are bit fields and shifts of memory)
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t count = argc > 1 ? (uint32_t)strtoul(argv[1], nullptr, 10) : 600;
    const uint32_t first = argc > 2 ? (uint32_t)strtoul(argv[2], nullptr, 10) : 600;
    if (argc <= 2) opcodes(), cases();
    // Those that come to rare places: a wait that changes the time of the pair after it, after each kind of access; a
    // branch at the end of a line that is gone
    static const uint32_t rare[] = {2090, 2599, 2972, 3419, 3715, 3925, 3927, 4080, 4512, 4989, 6894, 7885};
    if (argc <= 2) for (uint32_t seed : rare) randomProgram(seed);
    for (uint32_t i = 0; i < count; i++) randomProgram(first + i);
    if (failures) printf("%d differences\n", failures);
    else printf("the 68060 with memory for decoded instructions: PASS\n");
    return failures != 0;
}
