// What the tests of the MC68040's caches and cache instructions share: a 68040 on a Bus that logs its calls and can
// fail one of them, single instructions, probes for the lines of both caches, and the frame of an access error.
//
// Memory: four banks of 64 KB, chosen by address bits 25-24. Bank 0 has the program and the vectors; banks 1 and 2 have
// cache modes of their own.
#pragma once
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "cache_model.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

namespace model040 {

const uint32_t CODE = 0x2000, SSP = 0x8000, FRAME = 60, DE = 0x80000000, IE = 0x8000;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
inline uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }

static int failures = 0;
static long cases = 0;
static const char* title = "";
// Prints 6 failures for each title and check, and counts the others, so that one error does not hide another
struct Reported {
    char title[96], what[96];
    int count;
};
static Reported reported[200];
static int reports = 0;
inline bool report(const char* what) {
    failures++;
    char t[96], w[96];
    snprintf(t, sizeof t, "%s", title);
    snprintf(w, sizeof w, "%s", what);
    int i = 0;
    while (i < reports && (strcmp(reported[i].title, t) || strcmp(reported[i].what, w))) i++;
    if (i == reports) {
        if (reports == 200) return false;
        memcpy(reported[i].title, t, sizeof t);
        memcpy(reported[i].what, w, sizeof w);
        reported[i].count = 0;
        reports++;
    }
    if (++reported[i].count > 6) return false;
    printf("  %s: %s", title, what);
    return true;
}
// The last lines of a test; what main() returns
inline int summary(const char* name) {
    int known = 0;
    for (int i = 0; i < reports; i++) {
        known += reported[i].count;
        if (reported[i].count > 6)
            printf("  %s: %s: %d failures in all\n", reported[i].title, reported[i].what, reported[i].count);
    }
    if (known < failures) printf("  and %d failures of other checks\n", failures - known);
    printf("%s: %s (%ld cases, %d failures)\n", failures ? "FAIL" : "PASS", name, cases, failures);
    return failures != 0;
}
inline bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (report(what)) printf(": got %llx, want %llx\n", got, want);
    return false;
}
inline bool expect(const char* what, bool ok) {
    if (!ok && report(what)) printf("\n");
    return ok;
}

struct Random {
    uint32_t s = 1;
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    uint32_t below(uint32_t n) { return (next() >> 4) % n; }
};

// ---- The Bus ----

static bool (*inhibit)(uint32_t line) = nullptr; // lines for which cacheInhibit() is true

class Mem : public m68k::Bus {
public:
    Memory memory;
    static const int CALLS = 256;
    Call log[CALLS], fetched[CALLS];
    int count = 0, fetches = 0, asked = 0, askedFetch = 0;
    int failAt = -1;            // the data call that fails, once
    int failNext[2] = {-1, -1}; // those that fail after it
    uint32_t failFetch = 1;     // the fetch from this address fails, each time
    bool locked = false, asking = false, askedRight = true;
    uint32_t askedAddr = 0;
    int askedFc = 0;
    m68k::Cpu* cpu = nullptr;
    int locks = 0; // calls of busLock()
    // Called in each call but those that fail: 'r', 'w' (before the memory changes) or 'i', interruptAck(level)
    void (*device)(char kind, uint32_t a) = nullptr;

    void clear() { count = fetches = asked = askedFetch = 0; }
    // How many calls the log has, and the last one, or the one before it; a broken core can make more than fit
    static int kept(int n) { return n < CALLS ? n : CALLS; }
    int logged() const { return kept(count); }
    const Call& last(int n) const { return log[logged() < n ? 0 : logged() - n]; }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if (asking) askedRight = askedRight && kind == 'r' && size == 4 && a == askedAddr && fc == askedFc;
        asking = false;
        const bool fetch = (fc & 3) == 2;
        int& n = fetch ? fetches : count;
        if (n < CALLS) (fetch ? fetched : log)[n] = Call{kind, size, a, v, fc, locked};
        n++;
        if (fetch ? a != failFetch : n - 1 != failAt) return;
        if (!fetch) failAt = failNext[0], failNext[0] = failNext[1], failNext[1] = -1;
        cpu->busError(a, kind == 'w', fc);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = memory.get(a, size);
        note('r', size, a, v, fc);
        if (device) device('r', a);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        if (device) device('w', a);
        memory.put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    int interruptAck(int level) override {
        if (device) device('i', (uint32_t)level);
        return -1; // autovector
    }
    void busLock(bool on) override {
        locked = on;
        locks++;
    }
    // Asked before the first read of a line, with its address (m68k.h)
    bool cacheInhibit(uint32_t a, int fc) override {
        ((fc & 3) == 2 ? askedFetch : asked)++;
        askedRight = askedRight && !asking;
        asking = true;
        askedAddr = a;
        askedFc = fc;
        return inhibit && inhibit(a & ~15u);
    }
};

static Mem mem;
static m68k::Cpu cpu(&mem);
static m68k::M68040Unit unit;
static m68k::M68040Fpu fpu;
static m68k::Registers regs;

static Mode bankMode[4] = {WRITE_THROUGH, WRITE_THROUGH, WRITE_THROUGH, WRITE_THROUGH};

// Banks 1 and 2 by the transparent translation registers (UM 3-5); 0 and 3 have the default, write-through (UM 4-6)
inline void setModes(Mode one, Mode two) {
    bankMode[1] = one;
    bankMode[2] = two;
    m68k::Mmu040Registers m;
    cpu.getMmu040Registers(m);
    m.dtt0 = 0x0100c000 | (uint32_t)one << 5;
    m.dtt1 = 0x0200c000 | (uint32_t)two << 5;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
}
inline void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
inline void setSpaces(uint32_t sfc, uint32_t dfc) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.sfc = sfc;
    c.dfc = dfc;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
inline void emptyCaches() { // (choice)
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
}
// Empty caches, both off; memory with a pattern, the vectors and handlers of one RTE
inline void fresh() {
    mem.failAt = mem.failNext[0] = mem.failNext[1] = -1;
    mem.failFetch = 1;
    mem.locked = mem.asking = false;
    inhibit = nullptr;
    mem.device = nullptr;
    mem.locks = 0;
    emptyCaches();
    Random r;
    for (auto& bank : mem.memory.m)
        for (int i = 0; i < 0x10000; i += 2) {
            const uint32_t v = r.next();
            bank[i] = (uint8_t)(v >> 8);
            bank[i + 1] = (uint8_t)v;
        }
    for (int v = 0; v < 256; v++) {
        mem.memory.put(4 * (uint32_t)v, 4, handler(v));
        mem.memory.put(handler(v), 2, RTE);
        mem.memory.put(handler(v) + 2, 2, NOP);
    }
    mem.memory.put(0, 4, SSP);
    mem.memory.put(4, 4, CODE);
    cpu.reset();
    m68k::Mmu040Registers m;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
    setModes(WRITE_THROUGH, WRITE_THROUGH);
    setCacr(0);
    memset(&regs, 0, sizeof regs);
    regs.ssp = SSP;
    regs.usp = 0x7000;
    regs.sr = 0x2700;
    mem.clear();
}

// One instruction at CODE with the registers in regs, which are then those after it
inline void exec(std::initializer_list<uint16_t> words) {
    uint32_t a = CODE;
    for (uint16_t w : words) {
        mem.memory.put(a, 2, w);
        a += 2;
    }
    regs.pc = CODE;
    regs.prefetch[0] = (uint16_t)mem.memory.get(CODE, 2);
    regs.prefetch[1] = (uint16_t)mem.memory.get(CODE + 2, 2);
    cpu.setRegisters(regs);
    mem.clear();
    cpu.step();
    cpu.getRegisters(regs);
}
const int B = 1, W = 2, L = 4;
inline uint16_t sizeBits(int size) { return size == B ? 0 : size == W ? 0x40 : 0x80; }
inline uint16_t moveSize(int size) { return size == B ? 0x1000 : size == W ? 0x3000 : 0x2000; }
inline uint32_t low(uint32_t v, int size) { return size == L ? v : v & ((1u << (8 * size)) - 1); }

inline uint32_t load(uint32_t a, int size = L) { // MOVE (A0),D1
    regs.a[0] = a;
    regs.d[1] = 0;
    exec({(uint16_t)(moveSize(size) | 0x210)});
    return regs.d[1];
}
inline void store(uint32_t a, uint32_t v, int size = L) { // MOVE D1,(A0)
    regs.a[0] = a;
    regs.d[1] = v;
    exec({(uint16_t)(moveSize(size) | 0x81)});
}

// The data calls of the last instruction
inline bool calls(const char* what, std::initializer_list<Call> want) {
    bool same = mem.count == (int)want.size();
    int i = 0;
    for (const Call& c : want) same = same && i < mem.logged() && mem.log[i++] == c;
    if (same) return true;
    if (report(what)) {
        printf(":");
        for (i = 0; i < mem.logged() && i < 10; i++)
            printf(" %c%d %lx=%lx/%d%s", mem.log[i].kind, mem.log[i].size, (unsigned long)mem.log[i].addr,
                   (unsigned long)mem.log[i].value, mem.log[i].fc, mem.log[i].lock ? "L" : "");
        printf(", want %d calls\n", (int)want.size());
    }
    return false;
}

const uint32_t WT = 0x0000a000, CB = 0x0100a000, NC = 0x0200a000; // the same set in three banks

inline uint32_t tagged(uint32_t base, int n) { return base + 0x400 * (uint32_t)n; }
inline uint32_t in(uint32_t a, int size = L) { return mem.memory.get(a, size); }
inline void start(Mode one = COPYBACK, Mode two = NONCACHABLE) {
    fresh();
    setModes(one, two);
    setCacr(DE);
    cases++;
}
// The four reads of a line fill, the long word of a first
inline bool filled(const char* what, uint32_t a, int fc = 5) {
    const uint32_t line = a & ~15u, k = a & 12;
    const uint32_t b = line + ((k + 4) & 12), c = line + ((k + 8) & 12), d = line + ((k + 12) & 12);
    return calls(what, {{'r', 4, line + k, in(line + k), fc, false}, {'r', 4, b, in(b), fc, false},
                        {'r', 4, c, in(c), fc, false}, {'r', 4, d, in(d), fc, false}});
}
inline bool none(const char* what) { return calls(what, {}); }
// Whether the line of a is in the cache. A miss changes the cache
inline bool present(uint32_t a) {
    load(a);
    return mem.count == 0;
}
// How many of the lines at a[0..n) are in the cache after setup, which runs again before each probe
template <class F> int remaining(F setup, const uint32_t* a, int n) {
    int hits = 0;
    for (int i = 0; i < n; i++) {
        setup();
        hits += present(a[i]);
    }
    return hits;
}
// ---- Instructions ----

const uint32_t LINE = 0x5050; // of the program: MOVEQ #n,D1 in each word

inline void startCode(uint32_t line) {
    for (uint32_t i = 0; i < 16; i += 2) mem.memory.put(line + i, 2, 0x7200 + i + 1);
}
// JMP (A0) and the instruction at a; the fetches from the line of a are left in the log. Returns D1
inline uint32_t jump(uint32_t a, bool run = true) {
    const uint32_t from = 0x2100;
    mem.memory.put(from, 2, 0x4ed0);
    regs.a[0] = a;
    regs.d[1] = 0;
    regs.pc = from;
    regs.prefetch[0] = 0x4ed0;
    regs.prefetch[1] = (uint16_t)mem.memory.get(from + 2, 2);
    cpu.setRegisters(regs);
    mem.clear();
    cpu.step();
    if (run) cpu.step();
    cpu.getRegisters(regs);
    int n = 0;
    for (int i = 0; i < Mem::kept(mem.fetches); i++)
        if ((mem.fetched[i].addr & ~15u) == (a & ~15u)) mem.fetched[n++] = mem.fetched[i];
    mem.fetches = n;
    return regs.d[1];
}
// The line fill of UM 7-13: the half-line of a first
inline bool fetchedLine(const char* what, uint32_t a, int fc = 6) {
    bool ok = mem.fetches == 4;
    for (int i = 0; ok && i < 4; i++) {
        const uint32_t at = (a & ~15u) + (((a & 8) + 4 * (uint32_t)i) & 12);
        ok = mem.fetched[i] == Call{'r', 4, at, in(at), fc, false};
    }
    return expect(what, ok);
}
inline bool codePresent(uint32_t a) {
    jump(a);
    return mem.fetches == 0;
}

// ---- Access errors ----

const uint32_t V = 0x80;
struct Frame { // of the SSW without bit 7, which is undefined (UM 8-26)
    uint32_t pc, ssw, s3, s2, s1, fa, a3, d3, a2, d2, a1, d1, pd[4];
};
// In the handler of an access error: its frame. The handler is still to run
inline bool faulted(const char* what, Frame& f) {
    if (!check(what, regs.pc, handler(2))) return false;
    const uint32_t s = regs.ssp;
    check("format and vector", in(s + 6, W), 0x7008);
    f = Frame{in(s + 2), in(s + 0x0c, W) & ~0x80u,
              in(s + 0x0e, W), in(s + 0x10, W), in(s + 0x12, W), in(s + 0x14), in(s + 0x18),
              in(s + 0x1c), in(s + 0x20), in(s + 0x24), in(s + 0x28), in(s + 0x2c),
              {0, in(s + 0x30), in(s + 0x34), in(s + 0x38)}};
    f.pd[0] = f.d1; // PD0 is WB1D (UM Figure 8-6)
    return true;
}
inline void handlerRte() { // the RTE of the handler
    cpu.step();
    cpu.getRegisters(regs);
}
inline void next() { // the instruction after it
    mem.clear();
    cpu.step();
    cpu.getRegisters(regs);
}

// ---- The MMU ----

const uint32_t ROOT = 0xc000, POINTERS = 0xc200, PAGES = 0xc400; // the tables, in bank 0
// bits: U and M are set, nothing to update
inline void page(uint32_t logical, uint32_t physical, Mode mode, uint32_t bits = 0x18) {
    mem.memory.put(ROOT + 4 * (logical >> 25), 4, POINTERS | 0x0a);               // U, resident
    mem.memory.put(POINTERS + 4 * (logical >> 18 & 127), 4, PAGES | 0x0a);
    mem.memory.put(PAGES + 4 * (logical >> 12 & 63), 4, physical | bits | (uint32_t)mode << 5 | 1);
}
// Bank 0 with the program and the tables is transparent
inline void startMmu(Mode tables = WRITE_THROUGH) {
    start();
    m68k::Mmu040Registers m;
    m.itt0 = 0x0000c000;
    m.dtt0 = 0x0000c000 | (uint32_t)tables << 5;
    m.srp = m.urp = ROOT;
    m.tc = 0x8000;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
}

} // namespace model040
