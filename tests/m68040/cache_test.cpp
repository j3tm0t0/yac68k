// The instruction and data caches of the MC68040 (M13.9).
//
// 1. Random accesses against a model of the data cache (cache_model.h): the calls of the Bus, their order and values.
// 2. UM Tables 4-3 and 4-4 row by row, without CINV, CPUSH and an alternate master. A read shows whether a line is in
//    the cache (no call) or not (4 reads); a noncachable read pushes a dirty line.
// 3. The accesses with rules of their own: exceptions, table searches, locked ones, MOVES, cache inhibit, bus errors.
// 4. Random programs with caches in all modes, against the same programs without caches.
//
// Sources: UM, the M68040 User's Manual, Rev. 1, section 4; 3-21 (table searches), 7-13 (line reads), 7-37, 7-38 and
// 8-26 to 8-29 (bus errors). Written without reading the core. Choices of yac68k (issue #166), besides those that
// cache_model.h names; a check of one says "(choice)":
// - setModel() to another model and back gives empty caches. UM 4-5: a reset leaves them as they are.
// - Exceptions and table searches don't allocate (UM 4-7), but RTE does. TAS, CAS and CAS2 are noncachable in every
//   mode.
// - Bus errors: see testErrors().
// UM 4-7 also promises that a serialized aligned operand is read once and that accesses keep their order. Here an
// instruction is one step(), without interrupts in it, and the calls of each access are compared, so both noncachable
// modes have the same expectations.
// Which line of the instruction cache is replaced is not checked, only that it is one of the four.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "cache_model.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

namespace {

using namespace model040;

const uint32_t CODE = 0x2000, SSP = 0x8000, FRAME = 60, DE = 0x80000000, IE = 0x8000;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }

int failures = 0;
long cases = 0;
const char* title = "";
bool report(const char* what) {
    if (++failures > 60) return false;
    printf("  %s: %s", title, what);
    return true;
}
bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (report(what)) printf(": got %llx, want %llx\n", got, want);
    return false;
}
bool expect(const char* what, bool ok) {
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

bool (*inhibit)(uint32_t line) = nullptr; // lines for which cacheInhibit() is true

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

    void clear() { count = fetches = asked = askedFetch = 0; }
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
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        memory.put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool on) override { locked = on; }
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

Mem mem;
m68k::Cpu cpu(&mem);
m68k::M68040Unit unit;
m68k::M68040Fpu fpu;
m68k::Registers regs;

Mode bankMode[4] = {WRITE_THROUGH, WRITE_THROUGH, WRITE_THROUGH, WRITE_THROUGH};

// Banks 1 and 2 by the transparent translation registers (UM 3-5); 0 and 3 have the default, write-through (UM 4-6)
void setModes(Mode one, Mode two) {
    bankMode[1] = one;
    bankMode[2] = two;
    m68k::Mmu040Registers m;
    cpu.getMmu040Registers(m);
    m.dtt0 = 0x0100c000 | (uint32_t)one << 5;
    m.dtt1 = 0x0200c000 | (uint32_t)two << 5;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
}
void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
void setSpaces(uint32_t sfc, uint32_t dfc) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.sfc = sfc;
    c.dfc = dfc;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
void emptyCaches() { // (choice)
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(m68k::Model::M68040));
}
// Empty caches, both off; memory with a pattern, the vectors and handlers of one RTE
void fresh() {
    mem.failAt = mem.failNext[0] = mem.failNext[1] = -1;
    mem.failFetch = 1;
    mem.locked = mem.asking = false;
    inhibit = nullptr;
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
void exec(std::initializer_list<uint16_t> words) {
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
uint16_t sizeBits(int size) { return size == B ? 0 : size == W ? 0x40 : 0x80; }
uint16_t moveSize(int size) { return size == B ? 0x1000 : size == W ? 0x3000 : 0x2000; }
uint32_t low(uint32_t v, int size) { return size == L ? v : v & ((1u << (8 * size)) - 1); }

uint32_t load(uint32_t a, int size = L) { // MOVE (A0),D1
    regs.a[0] = a;
    regs.d[1] = 0;
    exec({(uint16_t)(moveSize(size) | 0x210)});
    return regs.d[1];
}
void store(uint32_t a, uint32_t v, int size = L) { // MOVE D1,(A0)
    regs.a[0] = a;
    regs.d[1] = v;
    exec({(uint16_t)(moveSize(size) | 0x81)});
}

// The data calls of the last instruction
bool calls(const char* what, std::initializer_list<Call> want) {
    bool same = mem.count == (int)want.size();
    int i = 0;
    for (const Call& c : want) same = same && i < mem.count && mem.log[i++] == c;
    if (same) return true;
    if (report(what)) {
        printf(":");
        for (i = 0; i < mem.count && i < 10; i++)
            printf(" %c%d %lx=%lx/%d%s", mem.log[i].kind, mem.log[i].size, (unsigned long)mem.log[i].addr,
                   (unsigned long)mem.log[i].value, mem.log[i].fc, mem.log[i].lock ? "L" : "");
        printf(", want %d calls\n", (int)want.size());
    }
    return false;
}

// ---- 1. Random accesses against the model ----

DataCache cache;

uint32_t modelRead(uint32_t a, int size, int fc, bool lock = false, bool past = false) {
    const int first = (int)(0x1000000 - (a & 0xffffff)); // up to the end of the bank
    if (first < size) {
        const uint32_t high = cache.read(a, first, fc, past ? PAST : bankMode[a >> 24 & 3], lock);
        a += (uint32_t)first;
        return high << (8 * (size - first)) |
               cache.read(a, size - first, fc, past ? PAST : bankMode[a >> 24 & 3], lock);
    }
    return cache.read(a, size, fc, past ? PAST : bankMode[a >> 24 & 3], lock);
}
void modelWrite(uint32_t a, uint32_t v, int size, int fc, bool lock = false, bool past = false) {
    v = low(v, size);
    const int first = (int)(0x1000000 - (a & 0xffffff));
    if (first < size) {
        const int rest = size - first;
        cache.write(a, first, v >> (8 * rest), fc, past ? PAST : bankMode[a >> 24 & 3], lock);
        a += (uint32_t)first;
        cache.write(a, rest, low(v, rest), fc, past ? PAST : bankMode[a >> 24 & 3], lock);
        return;
    }
    cache.write(a, size, v, fc, past ? PAST : bankMode[a >> 24 & 3], lock);
}

bool someLines(uint32_t line) { return (line >> 4) % 7 == 3; }

void testRandom(uint32_t seed, int steps, bool inhibiting) {
    title = inhibiting ? "random accesses, some lines inhibited" : "random accesses";
    fresh();
    cache.memory = mem.memory;
    cache.empty();
    if (inhibiting) inhibit = someLines;
    cache.inhibited = inhibit;
    cache.on = true;
    setCacr(DE);
    Random r;
    r.s = seed;
    const Mode kModes[] = {WRITE_THROUGH, COPYBACK, COPYBACK, NONCACHABLE, SERIALIZED};
    setModes(COPYBACK, COPYBACK);
    int bad = 0;
    for (int i = 0; i < steps && bad < 5; i++) {
        cases++;
        if (r.below(60) == 0) {
            const Mode one = kModes[r.below(5)], two = kModes[r.below(5)];
            setModes(one, two);
        }
        if (r.below(150) == 0) {
            cache.on = !cache.on;
            setCacr(cache.on ? DE : 0);
        }
        const int size = 1 << r.below(3);
        auto address = [&](int align) {
            if (r.below(30) == 0 && align == 1) { // two banks
                const uint32_t bank = r.below(3) << 24;
                return (bank | 0xffffff) - r.below(4) + 1;
            }
            const uint32_t bank = r.below(4) << 24, tag = r.below(7) * 0x400, line = r.below(2) * 0x10;
            const uint32_t a = bank | (0xa000 + tag + line + r.below(16));
            return a & ~(uint32_t)(align - 1);
        };
        const int op = (int)r.below(14);
        const uint32_t a0 = address(op == 9 ? size : 1), a1 = address(1), v = r.next(), w = r.next();
        const bool user = r.below(4) == 0;
        const int fc = user ? 1 : 5;
        uint32_t space = 1 + r.below(7);
        for (int k = 0; k < 8; k++) regs.d[k] = r.next();
        regs.a[0] = a0;
        regs.a[1] = a1;
        regs.d[1] = v;
        regs.d[2] = w;
        regs.sr = user ? 0x0700 : 0x2700;
        regs.ssp = SSP;
        m68k::Registers want = regs;
        cache.count = cache.fills = 0;
        const uint16_t z = sizeBits(size);
        const char* name = "";
        const auto merge = [&](uint32_t old, uint32_t x) { return size == L ? x : (old & ~low(~0u, size)) | x; };
        switch (op) {
        case 0:
        case 1:
        case 2:
            name = "MOVE (A0),D1";
            want.d[1] = merge(v, modelRead(a0, size, fc));
            exec({(uint16_t)(moveSize(size) | 0x210)});
            break;
        case 3:
        case 4:
        case 5:
            name = "MOVE D1,(A0)";
            modelWrite(a0, v, size, fc);
            exec({(uint16_t)(moveSize(size) | 0x81)});
            break;
        case 6:
            name = "ADD D1,(A0)";
            modelWrite(a0, modelRead(a0, size, fc) + v, size, fc);
            exec({(uint16_t)(0xd310 | z)});
            break;
        case 7:
            name = "MOVE (A0),(A1)";
            modelWrite(a1, modelRead(a0, size, fc), size, fc);
            exec({(uint16_t)(moveSize(size) | 0x290)});
            break;
        case 8:
            name = "TAS (A0)";
            modelWrite(a0, modelRead(a0, B, fc, true) | 0x80, B, fc, true);
            exec({0x4ad0});
            break;
        case 9: { // CAS.x D1,D2,(A0) writes in every case (UM 7-26)
            name = "CAS D1,D2,(A0)";
            const bool equal = r.below(2) == 0;
            uint32_t compare = v;
            const uint32_t is = modelRead(a0, size, fc, true);
            if (equal) compare = is;
            regs.d[1] = want.d[1] = compare;
            const bool match = low(compare, size) == is;
            modelWrite(a0, match ? w : is, size, fc, true);
            if (!match) want.d[1] = merge(compare, is);
            exec({(uint16_t)(size == B ? 0x0ad0 : size == W ? 0x0cd0 : 0x0ed0), 0x0081});
            break;
        }
        case 10:
            name = "MOVEM.L D0-D3,(A0)";
            for (int k = 0; k < 4; k++) modelWrite(a0 + 4 * (uint32_t)k, regs.d[k], L, fc);
            exec({0x48d0, 0x000f});
            break;
        case 11:
            name = "MOVEM.L (A0),D0-D3";
            for (int k = 0; k < 4; k++) want.d[k] = modelRead(a0 + 4 * (uint32_t)k, L, fc);
            exec({0x4cd0, 0x000f});
            break;
        default: { // MOVES: FC 2 and 6 become data references (UM 8-28); 3, 4 and 7 pass the cache (choice)
            name = op == 12 ? "MOVES (A0),D1" : "MOVES D1,(A0)";
            if (space == 7) space = 4; // no CPU space here
            const bool past = space == 3 || space == 4;
            const int to = past ? (int)space : space & 4 ? 5 : 1;
            setSpaces(space, space);
            regs.sr = want.sr = 0x2700;
            if (op == 12) want.d[1] = merge(v, modelRead(a0, size, to, false, past));
            else modelWrite(a0, v, size, to, false, past);
            exec({(uint16_t)(0x0e10 | z), (uint16_t)(op == 12 ? 0x1000 : 0x1800)});
        }
        }
        bool same = mem.count == cache.count;
        for (int k = 0; same && k < cache.count; k++) same = mem.log[k] == cache.log[k];
        if (!same) {
            bad++;
            if (report(name)) {
                printf(".%d, A0 %lx, A1 %lx, step %d, modes %d %d, cache %d: the calls differ\n", size,
                       (unsigned long)a0,
                       (unsigned long)a1, i, bankMode[1], bankMode[2], cache.on);
                for (int k = 0; k < mem.count || k < cache.count; k++) {
                    for (int m = 0; m < 2; m++) {
                        const Call& c = m ? cache.log[k] : mem.log[k];
                        if (k < (m ? cache.count : mem.count))
                            printf("    %s %c%d %08lx %08lx fc %d%s", m ? "want" : "got ", c.kind, c.size,
                                   (unsigned long)c.addr, (unsigned long)c.value, c.fc, c.lock ? " locked" : "");
                    }
                    printf("\n");
                }
            }
        }
        for (int k = 0; k < 8; k++) check(name, regs.d[k], want.d[k]);
        check("questions to cacheInhibit()", (unsigned)mem.asked, (unsigned)cache.fills);
        check("PC", regs.pc >= CODE && regs.pc < CODE + 8, 1);
        if (i % 256 == 255 || i == steps - 1) {
            for (uint32_t bank = 0; bank < 4; bank++)
                for (uint32_t a = 0xa000; a < 0xc000; a += 4)
                    if (mem.memory.get(bank << 24 | a, 4) != cache.memory.get(bank << 24 | a, 4)) {
                        expect("memory differs", false);
                        a = 0xc000;
                    }
        }
        if (failures > 40) return;
    }
    expect("cacheInhibit() without its read right behind it", mem.askedRight);
    mem.askedRight = true;
}

// ---- 2. UM Table 4-4, the data cache ----

const uint32_t WT = 0x0000a000, CB = 0x0100a000, NC = 0x0200a000; // the same set in three banks

uint32_t tagged(uint32_t base, int n) { return base + 0x400 * (uint32_t)n; }
uint32_t in(uint32_t a, int size = L) { return mem.memory.get(a, size); }
void start(Mode one = COPYBACK, Mode two = NONCACHABLE) {
    fresh();
    setModes(one, two);
    setCacr(DE);
    cases++;
}
// The four reads of a line fill, the long word of a first
bool filled(const char* what, uint32_t a, int fc = 5) {
    const uint32_t line = a & ~15u, k = a & 12;
    const uint32_t b = line + ((k + 4) & 12), c = line + ((k + 8) & 12), d = line + ((k + 12) & 12);
    return calls(what, {{'r', 4, line + k, in(line + k), fc, false}, {'r', 4, b, in(b), fc, false},
                        {'r', 4, c, in(c), fc, false}, {'r', 4, d, in(d), fc, false}});
}
bool none(const char* what) { return calls(what, {}); }
// Whether the line of a is in the cache. A miss changes the cache
bool present(uint32_t a) {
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
uint32_t old[4]; // the four lines of the set
// All four lines valid (dirty: bits 0 to 3 of long words modified, or 0), then an access to a fifth
void fullSet(int dirty) {
    start();
    for (int i = 0; i < 4; i++) {
        old[i] = tagged(CB, i);
        load(old[i]);
        for (uint32_t k = 0; k < 4; k++)
            if (dirty >> k & 1) store(old[i] + 4 * k, 0x11110000 * (uint32_t)(i + 1) + k);
    }
}

void testDataTable() {
    for (uint32_t base : {WT, CB}) {
        title = base == WT ? "Table 4-4, write-through" : "Table 4-4, copyback";
        for (uint32_t k = 0; k < 16; k++) { // I1, V2
            const int size = k & 1 ? B : k & 2 ? W : L;
            start();
            check("I1: data", load(base + k, size), in(base + k, size));
            filled("I1: the line fill", base + k);
            for (uint32_t i = 0; i < 16; i += 4) {
                check("V2: data", load(base + i), in(base + i));
                none("V2: a read hit makes a bus access");
            }
            load(base + 0x10);
            filled("the next line is another one", base + 0x10);
            check("a hit is read from memory", (mem.memory.put(base, 4, 0x12345678), load(base)) != 0x12345678, 1);
        }
        // V1: a miss with a full set replaces one line, D1: and pushes it
        const auto fifth = [&]() {
            fullSet(0);
            load(tagged(base, 4) + 4);
        };
        fifth();
        filled("V1: only the line fill", tagged(base, 4) + 4);
        expect("V1: the new line is valid", present(tagged(base, 4)));
        check("V1: lines that stay", (unsigned)remaining(fifth, old, 4), 3);
    }
    // D1 and D3: the push of one dirty long word, or of the whole line, after the fill
    title = "Table 4-4, a dirty line is replaced";
    for (int write = 0; write < 2; write++) {
        for (int dirty = 1; dirty < 16; dirty++) {
            const uint32_t a = tagged(CB, 4) + 8;
            const auto fifth = [&]() {
                fullSet(dirty);
                write ? store(a, 0xabcd0123) : (void)load(a);
            };
            fullSet(0);
            uint32_t clean[4][4]; // memory before
            for (uint32_t i = 0; i < 16; i++) clean[i / 4][i % 4] = in(old[i / 4] + i % 4 * 4);
            fifth();
            int lost = -1;
            for (int i = 0; i < 4; i++)
                if (mem.count > 4 && (mem.log[4].addr & ~15u) == old[i]) lost = i;
            const bool one = (dirty & (dirty - 1)) == 0;
            check(write ? "D3: number of calls" : "D1: number of calls", (unsigned)mem.count, one ? 5 : 8);
            for (int i = 0; i < 4 && i < mem.count; i++)
                expect("the fill comes first",
                       mem.log[i].kind == 'r' && mem.log[i].addr == (a & ~15u) + ((8 + 4 * i) & 12));
            if (!expect("no line of the set was pushed", lost >= 0)) continue;
            for (int i = 4, k = 0; k < 4; k++) { // the clean long words go too (UM 4-13), in this order (choice)
                if (one && !(dirty >> k & 1)) continue;
                const uint32_t at = old[lost] + 4 * (uint32_t)k;
                const uint32_t v = dirty >> k & 1 ? 0x11110000 * (uint32_t)(lost + 1) + (uint32_t)k : clean[lost][k];
                if (i < mem.count) expect("the push", mem.log[i] == Call{'w', 4, at, v, 5, false});
                i++;
            }
            check("lines that stay", (unsigned)remaining(fifth, old, 4), 3);
            fifth();
            if (write) check("D3: the written data", load(a), 0xabcd0123);
            expect("the new line is there", present(a));
            check("D3: memory of the new line changes only by a push", write && in(a) == 0xabcd0123, 0);
            if (!write) { // D1: the new line is valid, not dirty: a noncachable access finds nothing to push
                setModes(NONCACHABLE, NONCACHABLE);
                load(a);
                calls("D1: the new line is clean", {{'r', 4, a, in(a), 5, false}});
            }
        }
    }
    title = "Table 4-4, writes";
    for (uint32_t k = 0; k < 16; k++) {
        const int size = k & 1 ? B : k & 2 ? W : L;
        const uint32_t v = low(0x89abcdef, size), a = CB + k, word = CB + (k & 12);
        start(); // I3
        const uint32_t before = in(word);
        store(a, v, size);
        filled("I3: the line fill", a);
        check("I3: memory is not written", in(word), before);
        expect("I3: hasDirtyCacheLines()", cpu.hasDirtyCacheLines());
        check("I3: the data in the cache", load(a, size), v);
        none("I3: the line is not there");
        setModes(NONCACHABLE, NONCACHABLE); // D bits: the push has this long word alone
        load(word);
        const uint32_t now = in(word);
        calls("I3: dirty is what was written", {{'w', 4, word, now, 5, false}, {'r', 4, word, now, 5, false}});
        check("I3: pushed data", in(a, size), v);
        expect("hasDirtyCacheLines() after the push", !cpu.hasDirtyCacheLines());

        start(); // V5, D5
        load(CB);
        store(a, v, size);
        none("V5: a copyback write hit makes a bus access");
        store(a, v ^ 1, size);
        none("D5: a copyback write hit makes a bus access");
        check("D5: the data", load(a, size), v ^ 1);
        setModes(NONCACHABLE, NONCACHABLE);
        load(word);
        check("V5, D5: one long word is dirty", (unsigned)mem.count, 2);

        start(); // I4, V4 (a miss is a miss of its own line, whatever else the set has)
        store(WT + k, v, size);
        calls("I4: a write-through miss", {{'w', size, WT + k, v, 5, false}});
        expect("I4: a write-through miss loads the line", !present(WT));

        start(); // V6
        load(WT);
        store(WT + k, v, size);
        calls("V6: a write-through hit", {{'w', size, WT + k, v, 5, false}});
        expect("V6: hasDirtyCacheLines()", !cpu.hasDirtyCacheLines());
        mem.memory.put(WT, 4, 0), mem.memory.put(WT + 4, 4, 0), mem.memory.put(WT + 8, 4, 0);
        mem.memory.put(WT + 12, 4, 0);
        check("V6: the line has the data", load(WT + k, size), v);
        none("V6: the line is gone");

        start(); // D6: the note of the table
        store(CB, 0x01020304);
        setModes(WRITE_THROUGH, NONCACHABLE);
        store(a, v, size);
        calls("D6: a write-through hit", {{'w', size, a, v, 5, false}});
        check("D6: the line has the data", load(a, size), v);
        setModes(NONCACHABLE, NONCACHABLE);
        const uint32_t first = k < 4 ? in(CB) : 0x01020304;
        load(CB);
        if (k >= 4)
            calls("D6: the D bits don't change", {{'w', 4, CB, first, 5, false}, {'r', 4, CB, first, 5, false}});
        else check("D6: the D bits don't change", (unsigned)mem.count, 2);
    }
    // V4, D4: a write-through miss leaves a full set alone
    title = "Table 4-4, V4 and D4";
    for (int dirty = 0; dirty < 16; dirty += 5) {
        const auto miss = [&]() {
            fullSet(dirty);
            store(tagged(WT, 4), 5);
        };
        miss();
        calls("only the write", {{'w', 4, tagged(WT, 4), 5, 5, false}});
        check("lines that stay", (unsigned)remaining(miss, old, 4), 4);
    }
    // UM 4-7: noncachable accesses push a dirty line and invalidate a valid one, before their own bus access
    title = "a noncachable access that hits";
    for (int mode = 2; mode < 4; mode++) {
        for (int write = 0; write < 2; write++) {
            for (int dirty = 0; dirty < 2; dirty++) {
                start();
                dirty ? store(CB + 4, 0x55667788) : (void)load(CB);
                setModes((Mode)mode, NONCACHABLE);
                write ? store(CB + 4, 9) : (void)load(CB + 4);
                const Call own = {write ? 'w' : 'r', 4, CB + 4, write ? 9u : in(CB + 4), 5, false};
                if (dirty) calls("push, then access", {{'w', 4, CB + 4, 0x55667788, 5, false}, own});
                else calls("the access alone", {own});
                setModes(COPYBACK, NONCACHABLE);
                expect("the line is still there", !present(CB)); // for a dirty one a reading of UM 4-7
                start(); // a miss
                setModes((Mode)mode, NONCACHABLE);
                write ? store(CB + 4, 9) : (void)load(CB + 4);
                check("a miss: calls", (unsigned)mem.count, 1);
                setModes(COPYBACK, NONCACHABLE);
                expect("a noncachable access is cached", !present(CB));
            }
        }
    }
    // UM 4-4: the first invalid line is used, so four lines fit whatever the counter is
    title = "invalid lines first";
    for (int moves = 0; moves < 4; moves++) {
        for (int hole = 0; hole < 4; hole++) {
            const auto refill = [&]() {
                fullSet(0);
                for (int i = 0; i < moves; i++) load(old[3]);
                setModes(NONCACHABLE, NONCACHABLE);
                load(old[hole]); // invalidates it
                setModes(COPYBACK, NONCACHABLE);
                load(tagged(CB, 4));
            };
            check("lines that stay", (unsigned)remaining(refill, old, 4), 3);
            refill();
            expect("the hole was not used", !present(old[hole]));
        }
    }
    // UM 4-3: address bits 9-4 choose the set, 31-10 are the tag
    title = "sets and tags";
    start();
    for (uint32_t i = 0; i < 256; i++) load(0x01008000 + 16 * i); // 4 KB
    int hits = 0;
    for (uint32_t i = 0; i < 256; i++) hits += present(0x01008000 + 16 * i);
    check("lines of 4 KB in the cache", (unsigned)hits, 256);
    for (int bit = 10; bit < 26; bit++) {
        if (bit > 15 && bit < 24) continue; // the memory of this test repeats
        start(COPYBACK, COPYBACK);
        load(0x01000000);
        expect("a tag bit is ignored", !present(0x01000000 ^ 1u << bit));
    }
    // UM 4-5: with DE = 0 accesses pass the cache and don't change it
    title = "the data cache is off";
    start();
    store(CB, 0x31323334);
    const uint32_t stale = in(CB);
    setCacr(IE);
    check("a read comes from memory", load(CB), stale);
    calls("a read", {{'r', 4, CB, stale, 5, false}});
    store(CB, 7);
    calls("a write", {{'w', 4, CB, 7, 5, false}});
    load(CB + 0x10);
    check("a miss", (unsigned)mem.count, 1);
    setCacr(DE);
    check("the line is as before", load(CB), 0x31323334);
    none("the line is as before");
    expect("a read was cached with the cache off", !present(CB + 0x10));
    title = "reset"; // UM 4-5: CACR 0, the lines stay
    start();
    store(CB, 0x31323334);
    cpu.reset();
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    check("CACR after a reset", c.cacr, 0);
    setModes(COPYBACK, NONCACHABLE);
    setCacr(DE);
    check("the dirty line after a reset", load(CB), 0x31323334);
    none("the dirty line after a reset");
}

// ---- 2. UM Table 4-3, the instruction cache ----

const uint32_t LINE = 0x5050; // of the program: MOVEQ #n,D1 in each word

void startCode(uint32_t line) {
    for (uint32_t i = 0; i < 16; i += 2) mem.memory.put(line + i, 2, 0x7200 + i + 1);
}
// JMP (A0) and the instruction at a; the fetches from the line of a are left in the log. Returns D1
uint32_t jump(uint32_t a, bool run = true) {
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
    for (int i = 0; i < mem.fetches; i++)
        if ((mem.fetched[i].addr & ~15u) == (a & ~15u)) mem.fetched[n++] = mem.fetched[i];
    mem.fetches = n;
    return regs.d[1];
}
// The line fill of UM 7-13: the half-line of a first
bool fetchedLine(const char* what, uint32_t a, int fc = 6) {
    bool ok = mem.fetches == 4;
    for (int i = 0; ok && i < 4; i++) {
        const uint32_t at = (a & ~15u) + (((a & 8) + 4 * (uint32_t)i) & 12);
        ok = mem.fetched[i] == Call{'r', 4, at, in(at), fc, false};
    }
    return expect(what, ok);
}
bool codePresent(uint32_t a) {
    jump(a);
    return mem.fetches == 0;
}

void testInstructionTable() {
    title = "Table 4-3";
    uint32_t line[5];
    const auto begin = [&](uint32_t cacr) {
        start();
        for (uint32_t i = 0; i < 5; i++) startCode(line[i] = tagged(LINE, (int)i));
        setCacr(cacr);
    };
    for (uint32_t k = 0; k < 16; k += 2) {
        begin(IE);
        check("I1: the instruction", jump(LINE + k), k + 1);
        fetchedLine("I1: the line fill", LINE + k);
        for (uint32_t i = 0; i < 16; i += 2) {
            check("V2: the instruction", jump(LINE + i), i + 1);
            check("V2: fetches of a hit", (unsigned)mem.fetches, 0);
        }
    }
    const auto five = [&]() {
        begin(IE);
        for (uint32_t a : line) jump(a);
    };
    five();
    fetchedLine("V1: the line fill", line[4]);
    int stay = 0;
    for (int i = 0; i < 5; i++) {
        five();
        const bool here = codePresent(line[i]);
        if (i == 4) expect("V1: the new line is not there", here);
        else stay += here;
    }
    check("V1: lines that stay", (unsigned)stay, 3);
    // UM 4-4: a counter that hits advance chooses the line. Which one is left open: the core counts long words
    unsigned victims = 0;
    for (int hits = 0; hits < 4; hits++) {
        for (int i = 0; i < 4; i++) {
            begin(IE);
            for (int k = 0; k < 4; k++) jump(line[k]);
            for (int k = 0; k < hits; k++) jump(line[0]);
            jump(line[4]);
            if (!codePresent(line[i])) victims |= 1u << i;
        }
    }
    expect("V1: always the same line is replaced", (victims & (victims - 1)) != 0);
    begin(IE); // four lines fit
    for (int i = 0; i < 4; i++) jump(line[i]);
    for (int i = 0; i < 4; i++) expect("invalid lines are not used first", codePresent(line[i]));

    title = "the instruction cache";
    begin(IE);
    regs.sr = 0x0700;
    jump(LINE);
    fetchedLine("the function code in user mode", LINE, 2);
    regs.sr = 0x2700; // physical tags: the same line for the supervisor
    expect("a line of user mode is not there in supervisor mode", codePresent(LINE));
    // UM 4-10: it does not see data writes
    begin(IE | DE);
    jump(LINE);
    store(LINE, 0x72557255);
    check("a data write changes a line", jump(LINE), 1);
    setCacr(DE); // UM 4-5: off, it is passed and does not change
    check("the cache is off", jump(LINE), 0x55);
    setCacr(DE | IE);
    check("a fetch with the cache off changes a line", jump(LINE), 1);
    // and a fetch does not see dirty data
    begin(DE);
    const uint32_t code = 0x01000000 | LINE;
    startCode(code);
    store(code, 0x72557255);
    check("a fetch sees dirty data", jump(code), 1);
    setModes(NONCACHABLE, NONCACHABLE);
    load(code); // the push
    check("after the push", jump(code), 0x55);
    begin(IE); // UM 4-5: a reset leaves the lines
    jump(LINE);
    mem.memory.put(LINE, 2, 0x7255);
    cpu.reset();
    setCacr(IE);
    check("the line after a reset", jump(LINE), 1);
    // Noncachable by an ITT (UM 3-5)
    begin(IE);
    m68k::Mmu040Registers m;
    cpu.getMmu040Registers(m);
    m.itt0 = 0x0000c040;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
    for (int i = 0; i < 2; i++) {
        check("a noncachable instruction", jump(LINE), 1);
        expect("a noncachable fetch hits", mem.fetches > 0);
        check("questions to cacheInhibit() for a noncachable fetch", (unsigned)mem.askedFetch, 0);
    }
    m.itt0 = 0;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
    jump(LINE);
    fetchedLine("a noncachable fetch is cached", LINE);
    // TCI (UM 4-12): the whole line is read, and not cached
    title = "an inhibited line of instructions";
    begin(IE);
    inhibit = [](uint32_t l) { return l == LINE; };
    for (int i = 0; i < 2; i++) {
        check("the instruction", jump(LINE + 8), 9);
        expect("cacheInhibit() is not asked", mem.askedFetch > 0);
        expect("not four reads for each line", mem.fetches >= 4 && mem.fetches % 4 == 0);
    }
    inhibit = nullptr;
    jump(LINE);
    fetchedLine("an inhibited line is cached", LINE);
    // Bus errors (UM 4-12, 7-37)
    title = "a bus error in a line of instructions";
    for (uint32_t bad = 0; bad < 16; bad += 4) {
        begin(IE);
        mem.failFetch = LINE + bad;
        jump(LINE + 8, false);
        cpu.step();
        cpu.getRegisters(regs);
        if (bad == 8) { // the first long word, which has the instruction
            check("PC: the access error", regs.pc, handler(2));
            check("SSW", in(regs.ssp + 12, W) & ~0x80u, 0x0106);
            check("fault address", in(regs.ssp + 20), LINE + 8);
            check("stacked PC", in(regs.ssp + 2), LINE + 8);
        } else if (bad == 12) { // UM 4-12: the data of the aborted cycle is ignored; only later instructions need it
            check("D1", regs.d[1], 9);
            cpu.step();
            cpu.step();
            cpu.getRegisters(regs);
            check("PC: the access error", regs.pc, handler(2));
            check("fault address", in(regs.ssp + 20), LINE + 12);
        } else { // nothing needs it
            check("D1", regs.d[1], 9);
        }
        regs.ssp = SSP;
        mem.failFetch = 1;
        jump(LINE + 8);
        fetchedLine("a line with a bus error is cached", LINE + 8);
    }
    // The line that was to be replaced: valid lines are not restored
    const auto failedFifth = [&]() {
        begin(IE);
        for (int i = 0; i < 4; i++) jump(line[i]);
        mem.failFetch = line[4] + 4;
        jump(line[4]);
        regs.ssp = SSP;
        mem.failFetch = 1;
    };
    stay = 0;
    for (int i = 0; i < 4; i++) {
        failedFifth();
        stay += codePresent(line[i]);
    }
    check("lines that stay after a failed fill", (unsigned)stay, 3);
}

// ---- 3. Exceptions, locked accesses, cache inhibit ----

// The calls write these bytes of memory, at the addresses from a on, each one once, and nothing else
bool written(const char* what, uint32_t a, int bytes) {
    int n = 0;
    bool ok = true;
    for (int i = 0; i < mem.count; i++) {
        const Call& c = mem.log[i];
        if (c.kind != 'w') continue;
        ok = ok && c.fc == 5 && c.addr >= a && c.addr + (uint32_t)c.size <= a + (uint32_t)bytes;
        n += c.size;
    }
    return expect(what, ok && n == bytes);
}

void testSpecial() {
    title = "exceptions"; // UM 4-7: they don't allocate, and hit as usual
    const uint32_t vector = 4 * 33, sp = CB + 0x28;
    for (int stackThere = 0; stackThere < 2; stackThere++) {
        for (int vectorThere = 0; vectorThere < 2; vectorThere++) {
            start();
            if (stackThere) load(sp - 8);
            if (vectorThere) load(vector);
            regs.ssp = sp;
            const uint32_t before = in(sp - 8);
            exec({0x4e41}); // TRAP #1
            check("PC", regs.pc, handler(33));
            check("SSP", regs.ssp, sp - 8);
            int reads = 0;
            for (int i = 0; i < mem.count; i++) reads += mem.log[i].kind == 'r';
            if (vectorThere) check("reads, the vector being in the cache", (unsigned)reads, 0);
            else check("reads of the vector: no line", reads == 1 && mem.log[mem.count - 1].addr == vector, 1);
            if (stackThere) {
                check("writes, the stack being in the cache", (unsigned)(mem.count - reads), 0);
                check("memory of the frame", in(sp - 8), before);
            } else {
                written("the frame goes to memory", sp - 8, 8);
                check("the frame in memory", in(sp - 8), 0x27000000);
            }
            regs.ssp = SSP;
            if (stackThere) {
                check("the frame", load(sp - 8), 0x27000000);
                none("the frame is not in the cache");
                check("the frame", load(sp - 4), (CODE + 2) << 16 | 0x84);
            } else {
                expect("the frame allocated a line", !present(sp - 8));
            }
            check("the vector's line", present(vector), vectorThere);
        }
    }
    // The same for an access error, whose handler is found by vector 2
    for (int copyback = 0; copyback < 2; copyback++) {
        start();
        const uint32_t top = copyback ? CB + 0x80 : SSP;
        regs.ssp = top;
        mem.failAt = 0;
        load(NC + 0x40);
        check("PC", regs.pc, handler(2));
        check("SSP", regs.ssp, top - FRAME);
        written("the frame goes to memory", top - FRAME, (int)FRAME);
        check("the vector: no line", (unsigned)mem.count, 1 + 15 + 1);
        regs.ssp = SSP;
        expect("the frame allocated a line", !present(top - 0x10));
        expect("the vector allocated a line", !present(8));
    }
    title = "RTE"; // its reads allocate (choice)
    start();
    mem.memory.put(sp, 4, 0x27000000);
    mem.memory.put(sp + 4, 4, 0x30000000);
    regs.ssp = sp;
    exec({RTE});
    check("PC", regs.pc, 0x3000);
    regs.ssp = SSP;
    expect("the frame is not in the cache", present(sp));

    title = "a locked access"; // noncachable in every mode; the push has the lock (UM 4-13)
    for (int mode = 0; mode < 2; mode++) {
        start((Mode)mode);
        setModes(COPYBACK, NONCACHABLE);
        store(CB, 0x01020304);
        setModes((Mode)mode, NONCACHABLE);
        regs.a[0] = CB + 1;
        exec({0x4ad0});
        calls("TAS on a dirty line", {{'w', 4, CB, 0x01020304, 5, true}, {'r', 1, CB + 1, 2, 5, true},
                                      {'w', 1, CB + 1, 0x82, 5, true}});
        setModes(COPYBACK, NONCACHABLE);
        expect("TAS leaves the line", !present(CB));
    }

    title = "MOVES past the cache"; // (choice)
    start();
    store(CB, 0x01020304);
    setSpaces(3, 3);
    const uint32_t stale = in(CB);
    regs.a[0] = CB;
    exec({0x0e90, 0x1000});
    check("data", regs.d[1], stale);
    calls("the read", {{'r', 4, CB, stale, 3, false}});
    check("the line stays dirty", load(CB), 0x01020304);

    // Cache inhibit (TCI), UM 4-12, 4-13
    title = "an inhibited line";
    const auto inhibited = [](uint32_t l) { return (l & 0xffff) == ((CB + 0x1000) & 0xffff); }; // tag 4
    const uint32_t a = tagged(CB, 4);
    start();
    inhibit = inhibited;
    for (int i = 0; i < 2; i++) {
        check("data", load(a + 4), in(a + 4));
        filled("a read", a + 4);
        check("questions", (unsigned)mem.asked, 1);
    }
    store(a + 6, 0x1234, W); // the line, then the write to memory
    check("calls of a copyback write", (unsigned)mem.count, 5);
    expect("the write goes to memory", mem.log[4] == Call{'w', 2, a + 6, 0x1234, 5, false});
    expect("the line is cached", !present(a));
    for (int dirty = 0; dirty < 2; dirty++) { // the line to be replaced: dirty restored, valid lost
        const auto replace = [&]() {
            fullSet(dirty);
            inhibit = inhibited;
            load(a);
        };
        replace();
        filled("nothing is pushed", a);
        check("lines that stay", (unsigned)remaining(replace, old, 4), dirty ? 4 : 3);
        if (!dirty) continue;
        for (int i = 0; i < 4; i++) {
            replace();
            setModes(NONCACHABLE, NONCACHABLE);
            load(old[i]);
            check("the line is still dirty", (unsigned)mem.count, 2);
        }
    }
    title = "BusClass::cacheInhibit";
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(2)];
    for (int k = 0; k < 9; k++) { // by the class and, if that is 0, by the Bus; 6 to 8 on a fast page
        start();
        expect("setExtension()", cpu.setExtension(ext, sizeof ext));
        m68k::BusClass c;
        c.cacheInhibit = (uint8_t)(k % 3);
        expect("setBusClass()", cpu.setBusClass(1, c) && cpu.setPageClass(CB >> 16, 1, 1));
        const bool fast = k >= 6;
        inhibit = k >= 3 ? [](uint32_t) { return true; } : [](uint32_t) { return false; };
        if (fast) expect("setFastPage32()", cpu.setFastPage32(true, CB >> 16, mem.memory.m[1], mem.memory.m[1]));
        const uint32_t was = load(CB);
        check("data", was, in(CB));
        check("questions", (unsigned)mem.asked, !fast && k % 3 == 0);
        const bool cached = k % 3 == 1 || (k % 3 == 0 && (fast || k < 3));
        mem.memory.put(CB, 4, ~was);
        check("the line is cached", load(CB) == was, cached);
        if (fast) {
            none("a fast page has Bus calls");
            store(CB, 0x01020304);
            check("a copyback write on a fast page", in(CB) == 0x01020304, !cached);
            setModes(NONCACHABLE, NONCACHABLE);
            check("a noncachable read", load(CB), 0x01020304);
            check("the push on a fast page", in(CB), 0x01020304);
            none("the push has Bus calls");
        }
        expect("setExtension(nullptr)", cpu.setExtension(nullptr, 0));
    }
    inhibit = nullptr;

    title = "BusClass::cacheInhibit of whole areas";
    for (int low = 0; low < 2; low++) {
        start();
        expect("setExtension()", cpu.setExtension(ext, sizeof ext));
        m68k::BusClass c;
        c.cacheInhibit = 3;
        expect("setBusClass() takes cacheInhibit 3", !cpu.setBusClass(1, c));
        c.cacheInhibit = 2;
        expect("setBusClass()", cpu.setBusClass(1, c));
        expect("setPageClass()", low ? cpu.setPageClass(0, 1, 1) : cpu.setPageClass(0x100, 256, 1));
        const uint32_t at = low ? 0xa100 : CB, other = low ? NC + 0x100 : 0xa100;
        if (low) setModes(COPYBACK, COPYBACK);
        load(at);
        expect("the line is cached", !present(at));
        load(other);
        expect("a line of the class 0 is inhibited", present(other));
        expect("setExtension(nullptr)", cpu.setExtension(nullptr, 0));
    }

    title = "saveState()"; // it has no caches yet and writes nothing (choice)
    start();
    store(CB, 0x01020304);
    static m68k::CpuState state;
    mem.clear();
    cpu.saveState(state);
    check("Bus calls", (unsigned)mem.count, 0);
    expect("loadState() refused", cpu.loadState(state));
    check("the line after loadState()", load(CB), 0x01020304);
    none("the line after loadState()");
}

// ---- 3. Bus errors ----

const uint32_t V = 0x80;
struct Frame { // of the SSW without bit 7, which is undefined (UM 8-26)
    uint32_t pc, ssw, s3, s2, s1, fa, a3, d3, a1, d1, pd[4];
};
// In the handler of an access error: its frame. The handler is still to run
bool faulted(const char* what, Frame& f) {
    if (!check(what, regs.pc, handler(2))) return false;
    const uint32_t s = regs.ssp;
    check("format and vector", in(s + 6, W), 0x7008);
    f = Frame{in(s + 2), in(s + 0x0c, W) & ~0x80u,
              in(s + 0x0e, W), in(s + 0x10, W), in(s + 0x12, W), in(s + 0x14), in(s + 0x18),
              in(s + 0x1c), in(s + 0x28), in(s + 0x2c), {0, in(s + 0x30), in(s + 0x34), in(s + 0x38)}};
    f.pd[0] = f.d1; // PD0 is WB1D (UM Figure 8-6)
    return true;
}
void handlerRte() { // the RTE of the handler
    cpu.step();
    cpu.getRegisters(regs);
}
void next() { // the instruction after it
    mem.clear();
    cpu.step();
    cpu.getRegisters(regs);
}

// The bus errors of a line fill (UM 4-12, 7-37), of the memory write of a write-through access (7-38), and of a push
// (7-38, 8-26 to 8-29). Choices:
// - A copyback write whose own long word fails in the fill is a failed write: RW = 0 and write-back 1. If another long
//   word fails, there is no exception, and the write goes to memory.
// - After a failed push of a read the instruction starts again; a write is complete, or in write-back 3 if the push
//   came before it.
// - The push error of a line has the address of its first long word.
void testErrors() {
    for (uint32_t base : {WT, CB}) {
        title = base == WT ? "a bus error in the fill of a read, write-through"
                           : "a bus error in the fill of a read, copyback";
        for (uint32_t k = 0; k < 14; k++) {
            for (int size : {1, 2, 4}) {
                for (int bad = 0; bad < 4; bad++) {
                    if (k + (uint32_t)size > 16) continue;
                    const uint32_t a = base + k;
                    const bool uses = bad == 0 || (bad == 1 && (k & 3) + (uint32_t)size > 4);
                    start();
                    mem.failAt = bad;
                    regs.a[0] = a;
                    regs.d[1] = 0;
                    exec({(uint16_t)(moveSize(size) | 0x210)});
                    int reads = 0; // those of the line; the frame comes after them
                    while (reads < mem.count && mem.log[reads].kind == 'r' && (mem.log[reads].addr & ~15u) == base)
                        reads++;
                    check("reads of the line", (unsigned)reads, (unsigned)bad + 1);
                    Frame f;
                    if (uses) {
                        if (faulted("a failed long word of the operand", f)) {
                            check("SSW", f.ssw, 0x0105 | (size == B ? 0x20 : size == W ? 0x40 : 0));
                            check("fault address", f.fa, a);
                            check("stacked PC", f.pc, CODE);
                            check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
                        }
                        handlerRte();
                        check("PC after the RTE", regs.pc, CODE);
                        next();
                        filled("the instruction again", a);
                    } else {
                        check("a failed long word that is not of the operand: PC", regs.pc, CODE + 2);
                        check("other calls", (unsigned)mem.count, (unsigned)reads);
                    }
                    check("data", regs.d[1], in(a, size));
                    if (!uses) {
                        load(a & ~3u);
                        filled("UM 4-12: the fill is repeated", a);
                    }
                }
            }
        }
    }
    title = "a bus error in the fill of a copyback write";
    for (uint32_t k = 0; k < 16; k += 4) {
        for (int bad = 0; bad < 4; bad++) {
            start();
            mem.failAt = bad;
            regs.a[0] = CB + k;
            regs.d[1] = 0x01020304;
            exec({0x2081});
            Frame f;
            if (bad == 0) { // (choice)
                if (faulted("the long word of the operand", f)) {
                    check("SSW", f.ssw, 0x0005);
                    check("fault address", f.fa, CB + k);
                    check("stacked PC", f.pc, CODE + 2);
                    check("write-back 1", f.s1, V | 0x05);
                    check("write-back 1, address", f.a1, CB + k);
                    check("write-back 1, data", f.d1, 0x01020304);
                    check("write-backs 2 and 3", (f.s2 | f.s3) & V, 0);
                }
                regs.ssp = SSP;
            } else {
                check("PC", regs.pc, CODE + 2);
                check("calls", (unsigned)mem.count, (unsigned)bad + 2);
                expect("the write goes to memory",
                       mem.log[mem.count - 1] == Call{'w', 4, CB + k, 0x01020304, 5, false});
            }
            expect("the line is in the cache", !present(CB));
        }
    }
    // The line that was to be replaced: a dirty one is restored, a valid one is not
    title = "a bus error in the fill, and the old line";
    for (int dirty = 0; dirty < 2; dirty++) {
        for (int bad = 0; bad < 4; bad++) {
            const auto fail = [&]() {
                fullSet(dirty);
                mem.failAt = bad;
                load(tagged(CB, 4));
                regs.ssp = SSP;
            };
            fail();
            bool pushed = false;
            for (int i = 0; i < mem.count; i++) pushed = pushed || (mem.log[i].kind == 'w' && mem.log[i].addr >= CB);
            expect("the old line was pushed", !pushed);
            check("lines that stay", (unsigned)remaining(fail, old, 4), dirty ? 4 : 3);
            for (int i = 0; dirty && i < 4; i++) {
                fail();
                setModes(NONCACHABLE, NONCACHABLE);
                load(old[i]);
                check("the line is still dirty", (unsigned)mem.count, 2);
            }
        }
    }
    title = "a bus error of a write-through hit"; // UM 7-38: the line keeps the new data
    {
        start();
        load(WT);
        mem.failAt = 0;
        store(WT + 4, 0x01020304);
        Frame f;
        if (faulted("the write", f)) {
            check("SSW", f.ssw, 0x0005);
            check("write-back 1", f.s1, V | 0x05);
            check("write-back 1, address", f.a1, WT + 4);
        }
        regs.ssp = SSP;
        expect("memory is written", in(WT + 4) != 0x01020304);
        check("the line", load(WT + 4), 0x01020304);
        none("the line is gone");
    }
    title = "a bus error in a push after a fill";
    for (int write = 0; write < 2; write++) {
        for (int dirty = 1; dirty < 16; dirty++) {
            const bool one = (dirty & (dirty - 1)) == 0;
            for (int bad = 0; bad < (one ? 1 : 4); bad++) {
                const uint32_t a = tagged(CB, 4) + 4;
                fullSet(dirty);
                mem.failAt = 4 + bad;
                write ? store(a, 0x01020304) : (void)load(a);
                Frame f;
                if (!faulted("the push", f)) continue;
                const uint32_t line = f.fa & ~15u;
                bool ours = false;
                int which = 0;
                for (int i = 0; i < 4; i++)
                    if (line == old[i]) ours = true, which = i;
                if (!expect("fault address: not a line of the set", ours)) continue;
                const int first = one ? (dirty == 1 ? 0 : dirty == 2 ? 1 : dirty == 4 ? 2 : 3) : 0;
                check("SSW", f.ssw, one ? 0x0000 : 0x0060);
                check("fault address", f.fa, line + 4 * (uint32_t)first);
                check("write-back 1 address (UM 8-26)", f.a1, f.fa);
                check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
                check("stacked PC", f.pc, write ? CODE + 2 : CODE);
                for (uint32_t k = 0; k < 4; k++) {
                    check("push data", f.pd[k],
                          dirty >> k & 1 ? 0x11110000 * (uint32_t)(which + 1) + k : in(line + 4 * k));
                    if (!one || (int)k == first) mem.memory.put(line + 4 * k, 4, f.pd[k]); // the handler (UM 8-29)
                }
                handlerRte();
                if (!write) {
                    next();
                    none("the new line is not valid (UM 7-38)");
                    check("data", regs.d[1], in(a));
                } else {
                    check("PC", regs.pc, CODE + 2);
                    check("the written data", load(a), 0x01020304);
                    none("the new line is not valid (UM 7-38)");
                }
            }
        }
    }
    title = "a bus error in the push before a noncachable access";
    for (int write = 0; write < 2; write++) {
        start();
        store(CB, 0x01020304);
        store(CB + 8, 0x05060708);
        setModes(NONCACHABLE, NONCACHABLE);
        mem.failAt = 2;
        write ? store(CB + 4, 0x090a0b0c) : (void)load(CB + 4);
        Frame f;
        if (faulted("the push", f)) {
            check("SSW", f.ssw, 0x0060);
            check("fault address", f.fa, CB);
            check("write-back 1 address (UM 8-26)", f.a1, f.fa);
            check("write-backs 1 and 2", (f.s1 | f.s2) & V, 0);
            check("push data", f.pd[0], 0x01020304);
            check("push data", f.pd[2], 0x05060708);
            for (uint32_t k = 0; k < 4; k++) mem.memory.put(CB + 4 * k, 4, f.pd[k]);
            check("write-back 3", f.s3, write ? V | 0x05 : 0); // (choice)
            check("stacked PC", f.pc, write ? CODE + 2 : CODE);
            if (write) {
                check("write-back 3, address", f.a3, CB + 4);
                check("write-back 3, data", f.d3, 0x090a0b0c);
                mem.memory.put(f.a3, 4, f.d3);
            }
            handlerRte();
            if (!write) {
                next();
                calls("the read again", {{'r', 4, CB + 4, in(CB + 4), 5, false}});
            }
        }
        setModes(COPYBACK, NONCACHABLE);
        expect("the old line is still there (choice)", !present(CB));
        check("data", load(CB + 8), 0x05060708);
    }
}

// ---- 3. The caches behind the MMU ----

const uint32_t ROOT = 0xc000, POINTERS = 0xc200, PAGES = 0xc400; // the tables, in bank 0
void page(uint32_t logical, uint32_t physical, Mode mode, uint32_t bits = 0x18) { // U and M set: nothing to update
    mem.memory.put(ROOT + 4 * (logical >> 25), 4, POINTERS | 0x0a);               // U, resident
    mem.memory.put(POINTERS + 4 * (logical >> 18 & 127), 4, PAGES | 0x0a);
    mem.memory.put(PAGES + 4 * (logical >> 12 & 63), 4, physical | bits | (uint32_t)mode << 5 | 1);
}
// Bank 0 with the program and the tables is transparent
void startMmu(Mode tables = WRITE_THROUGH) {
    start();
    m68k::Mmu040Registers m;
    m.itt0 = 0x0000c000;
    m.dtt0 = 0x0000c000 | (uint32_t)tables << 5;
    m.srp = m.urp = ROOT;
    m.tc = 0x8000;
    expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
}

void testMmu() {
    title = "cache mode and physical tag by the MMU";
    const uint32_t one = 0x01000000, two = 0x01001000, three = 0x01002000, real = 0x0200a000;
    startMmu();
    page(one, real, COPYBACK);
    page(two, real, WRITE_THROUGH);
    page(three, real, NONCACHABLE);
    load(one + 0x24);
    expect("three reads of descriptors and a line fill", mem.count == 7 && mem.log[3].addr == real + 0x24);
    load(one + 0x24);
    none("the second read");
    load(two + 0x28);
    check("another logical address hits the same line", (unsigned)mem.count, 3); // the table search
    store(one + 0x24, 0x01020304);
    none("a write to a copyback page");
    load(two + 0x24);
    store(two + 0x28, 5);
    calls("a write to a write-through page", {{'w', 4, real + 0x28, 5, 5, false}});
    load(three + 0x1000 * 0 + 0x40); // its descriptors
    load(three + 0x20);
    calls("a noncachable page: the push has the physical address",
          {{'w', 4, real + 0x24, 0x01020304, 5, false}, {'r', 4, real + 0x20, in(real + 0x20), 5, false}});
    title = "an operand on two pages";
    startMmu();
    page(one, real, COPYBACK);
    page(two, 0x0200c000, NONCACHABLE);
    load(one);
    load(two);
    store(one + 0xffe, 0x01020304);
    check("calls", (unsigned)mem.count, 5);
    expect("the first part: a line fill, copyback", mem.log[0].addr == real + 0xffc && mem.log[3].addr == real + 0xff8);
    expect("the second part: a write", mem.log[4] == Call{'w', 2, 0x0200c000, 0x0304, 5, false});

    title = "table searches"; // UM 3-21, 4-7
    const uint32_t descriptor = PAGES;
    startMmu();
    page(one, real, WRITE_THROUGH);
    load(one);
    expect("the searches read long words",
           mem.count == 7 && mem.log[0] == Call{'r', 4, ROOT, in(ROOT), 5, false} &&
               mem.log[1] == Call{'r', 4, POINTERS + 4 * 64, in(POINTERS + 4 * 64), 5, false} &&
               mem.log[2] == Call{'r', 4, descriptor, in(descriptor), 5, false});
    expect("a descriptor was allocated", !present(descriptor));
    startMmu(COPYBACK); // a descriptor in a dirty line: the search hits
    page(one, 0x03000000, WRITE_THROUGH);
    store(descriptor, real | 0x19);
    expect("the descriptor is in memory", in(descriptor) != (real | 0x19));
    check("data by the descriptor in the cache", load(one), in(real));
    check("reads of the search that hits, and the fill", (unsigned)mem.count, 2 + 4);
    // U is clear: the locked update pushes and invalidates the line
    startMmu(COPYBACK);
    page(one, 0x03000000, WRITE_THROUGH);
    store(descriptor, real | 0x01);
    check("data", load(one), in(real));
    int push = -1, update = -1;
    for (int i = 0; i < mem.count; i++) {
        if (mem.log[i] == Call{'w', 4, descriptor, real | 0x01, 5, true}) push = i;
        if (mem.log[i] == Call{'w', 4, descriptor, real | 0x09, 5, true}) update = i;
    }
    expect("the push, then the update, both locked", push >= 0 && update > push);
    check("the descriptor in memory", in(descriptor), real | 0x09);
    expect("the line of the descriptor is still there", !present(descriptor));
}

// ---- 4. Random programs ----

const uint32_t PROGRAM = 0xd000, END = 0xefe0;

class Program {
public:
    explicit Program(uint32_t seed) { r.s = seed; }
    void make() {
        at = PROGRAM;
        for (int n = 0; n < 4; n++) sub[n] = 0xee00 + 0x20 * (uint32_t)n;
        put(0x7e02); // MOVEQ #2,D7: three passes
        const uint32_t top = at;
        while (at < PROGRAM + 0x600) instruction();
        put(0x51cf); // DBF D7
        put((uint16_t)(top - at));
        put(0x4ef9); // JMP END
        put(0);
        put((uint16_t)END);
        for (int n = 0; n < 4; n++) {
            at = sub[n];
            for (int i = 0; i < 2; i++) move();
            put(0x4e75);
        }
        mem.memory.put(END, 4, 0x60fe60fe);
    }

private:
    Random r;
    uint32_t at = 0, sub[4];
    void put(uint16_t w) {
        mem.memory.put(at, 2, w);
        at += 2;
    }
    uint16_t offset() {
        const uint32_t way = r.below(3); // one random number in each full expression: the order of two is not defined
        return (uint16_t)(way * 0x400 + r.below(0x60));
    }
    uint16_t base() { return (uint16_t)r.below(5); }     // A0-A4
    uint16_t data() { return (uint16_t)r.below(7); }     // D0-D6
    void move() {
        static const uint16_t kSize[] = {0x1000, 0x3000, 0x2000};
        const uint16_t size = kSize[r.below(3)];
        const int kind = (int)r.below(3);
        const uint16_t from = kind == 0 ? data() : (uint16_t)(0x28 | base());
        const uint16_t to = kind == 1 ? (uint16_t)(data() << 9) : (uint16_t)(base() << 9 | 0x140);
        put(size | from | to);
        if (from >= 0x28) put(offset());
        if (to & 0x140) put(offset());
    }
    void instruction() {
        const uint16_t z = (uint16_t)(r.below(3) << 6);
        const uint16_t dn = data(), an = base();
        switch (r.below(20)) {
        case 0: put(0xd128 | (uint16_t)(dn << 9) | z | an), put(offset()); break;  // ADD Dn,(d16,An)
        case 1: put(0xb128 | (uint16_t)(dn << 9) | z | an), put(offset()); break;  // EOR
        case 2: put(0xd028 | (uint16_t)(dn << 9) | z | an), put(offset()); break;  // ADD (d16,An),Dn
        case 3: put(0x48e8 | an), put(0x007f), put(offset()); break;                   // MOVEM.L D0-D6,(d16,An)
        case 4: put(0x4ce8 | an), put(0x007f), put(offset()); break;                   // MOVEM.L (d16,An),D0-D6
        case 5: put(0x4ae8 | an), put(offset()); break;                                // TAS
        case 6: put(0x0ee8 | an), put(0x0081), put(offset()); break;                   // CAS.L D1,D2
        case 7: put(0x4be8 | an), put(offset()), put(0x2b00 | dn), put(0x241d); break; // LEA, MOVE -(A5), (A5)+
        case 8: put(0x6100), put((uint16_t)(sub[r.below(4)] - at)); break;                 // BSR.W
        case 9: put(0x4e40 | (uint16_t)r.below(16)); break;                                // TRAP
        case 10: { // Bcc over a word
            put(0x6002 | (uint16_t)((2 + r.below(14)) << 8));
            put(0x5280 | dn);
            break;
        }
        case 11: // MOVE.L #...,D6 and MOVEC D6,DTTn: another mode. Not for the copyback data of a disabled cache
            if (r.below(3)) return move();
            {
                const uint16_t n = (uint16_t)r.below(2);
                put(0x2c3c), put((uint16_t)(0x0100 << n)), put((uint16_t)(0xc000 | r.below(4) << 5));
                put(0x4e7b), put((uint16_t)(0x6006 + n));
            }
            break;
        case 12: // BFINS Dn,(d16,An){o:w}
            put(0xefe8 | an), put((uint16_t)(dn << 12 | r.below(1024))), put(offset());
            break;
        case 13: // LEA, LEA, UNPK -(A5),-(A6),#...
            put(0x4be8 | an), put(offset()), put(0x4de8 | base()), put(offset()), put(0x8d8d), put(0x3030);
            break;
        case 14: // MOVEP
            put((uint16_t)(0x0108 | dn << 9 | r.below(4) << 6 | an)), put(offset());
            break;
        case 15: // BFEXTU (d16,An){o:w},Dn
            put(0xe9e8 | an), put((uint16_t)(dn << 12 | r.below(1024))), put(offset());
            break;
        default: move();
        }
    }
};

// The handler of an access error with nothing but its frame (UM 8-29): the data of a push, or write-backs 1 and 3. The
// write-backs go through the cache, as those of a real handler
void completeWrites() {
    const m68k::Registers inHandler = regs;
    Frame f;
    if (!faulted("the handler", f)) return;
    if ((f.ssw & 0x11f) == 0) { // a push: TT and TM are 0
        const bool line = (f.ssw & 0x60) == 0x60;
        for (uint32_t k = 0; k < 4; k++)
            if (line || k == (f.fa >> 2 & 3)) mem.memory.put((f.fa & ~15u) + 4 * k, 4, f.pd[k]);
        expect("write-back 1 or 2 of a push", !((f.s1 | f.s2) & V));
    }
    for (int k = 0; k < 2; k++) {
        const uint32_t status = k ? f.s3 : f.s1, a = k ? f.a3 : f.a1, d = k ? f.d3 : f.d1;
        if (!(status & V)) continue;
        const int size = (status & 0x60) == 0x20 ? B : (status & 0x60) == 0x40 ? W : L;
        uint32_t v = d;
        if (!k) // UM Table 8-5: each byte is where it is on the bus
            for (int i = 0; i < size; i++) v = v << 8 | (d >> (24 - 8 * ((a + (uint32_t)i) & 3)) & 0xff);
        store(a, low(v, size), size);
    }
    regs = inHandler;
    cpu.setRegisters(regs);
}

long allCalls[2], allFetches[2], allErrors = 0; // of the programs without and with caches

void testPrograms(uint32_t seed, bool inhibiting, bool failing) {
    title = failing      ? "a random program with bus errors"
            : inhibiting ? "a random program, some lines inhibited"
                         : "a random program";
    int errors = 0;
    static Memory first, off;
    m68k::Registers end[2];
    int count[2] = {0, 0}, fetches[2] = {0, 0};
    for (int cached = 0; cached < 2; cached++) {
        start(COPYBACK, COPYBACK);
        Program p(seed);
        p.make();
        if (inhibiting) inhibit = someLines;
        if (!cached) first = mem.memory;
        expect("the programs differ", !memcmp(&first, &mem.memory, sizeof first));
        setCacr(cached ? DE | IE : 0);
        const uint32_t banks[] = {0x0000a000, 0x0100a000, 0x0100a040, 0x0200a000, 0x0300a000};
        for (int i = 0; i < 5; i++) regs.a[i] = banks[i];
        for (int i = 0; i < 7; i++) regs.d[i] = 0x01234567u * (uint32_t)(i + 1);
        regs.sr = 0x2000;
        regs.pc = PROGRAM;
        regs.prefetch[0] = (uint16_t)in(PROGRAM, W);
        regs.prefetch[1] = (uint16_t)in(PROGRAM + 2, W);
        cpu.setRegisters(regs);
        mem.clear();
        int steps = 0;
        Random r;
        r.s = seed;
        if (failing && cached) mem.failAt = (int)r.below(30);
        do {
            cpu.step();
            cpu.getRegisters(regs);
            if (regs.pc == handler(2)) {
                completeWrites();
                errors++;
            }
            if (failing && cached && mem.failAt < 0) mem.failAt = mem.count + (int)r.below(60);
        } while (regs.pc != END && ++steps < 20000 && !cpu.halted());
        mem.failAt = -1;
        check("PC at the end", regs.pc, END);
        end[cached] = regs;
        count[cached] = mem.count;
        fetches[cached] = mem.fetches;
        if (!cached) {
            off = mem.memory;
            continue;
        }
        // A noncachable read pushes each dirty line (UM 4-7)
        inhibit = nullptr;
        setCacr(DE);
        setModes(NONCACHABLE, NONCACHABLE);
        regs.ssp = SSP;
        regs.sr = 0x2700;
        for (uint32_t bank = 1; bank < 3; bank++)
            for (uint32_t a = 0x9f00; a < 0xb200; a += 16) load(bank << 24 | a);
    }
    cases++;
    for (int i = 0; i < 8; i++) check("Dn", end[1].d[i], end[0].d[i]);
    for (int i = 0; i < 7; i++) check("An", end[1].a[i], end[0].a[i]);
    check("SSP", end[1].ssp, end[0].ssp);
    check("SR", end[1].sr, end[0].sr);
    for (uint32_t a = CODE; a < CODE + 8; a += 2) mem.memory.put(a, 2, off.get(a, 2)); // of load()
    if (failing) memcpy(&mem.memory.m[0][SSP - 0x200], &off.m[0][SSP - 0x200], 0x200); // frames below the stack
    expect("memory differs", !memcmp(&off, &mem.memory, sizeof off));
    allErrors += errors;
    if (failing || inhibiting) return; // with errors, the calls were counted anew after each
    for (int i = 0; i < 2; i++) allCalls[i] += count[i], allFetches[i] += fetches[i];
}

// Pushes that fail in other places, and the unlocked write of a descriptor
void testMorePushes() {
    const uint32_t one = 0x01000000, real = 0x0200a000, descriptor = PAGES;
    title = "the M bit of a descriptor in the cache"; // UM 3-21, Table 3-1: a write, not locked, write-through
    for (int dirty = 0; dirty < 2; dirty++) {
        startMmu(COPYBACK);
        page(one, real, NONCACHABLE, 0x08);
        load(descriptor);
        if (dirty) store(descriptor + 4, 0x11223344);
        store(one, 5);
        const uint32_t set = real | 0x79;
        expect("no write to memory",
               mem.count > 1 && mem.log[mem.count - 2] == Call{'w', 4, descriptor, set, 5, false});
        check("the line has the M bit", load(descriptor), set);
        none("the line is gone");
        check("hasDirtyCacheLines()", cpu.hasDirtyCacheLines(), dirty);
    }
    for (uint32_t cacr : {DE, 0u}) { // a miss, and the cache off
        startMmu(COPYBACK);
        setCacr(cacr);
        page(one, real, NONCACHABLE, 0x08);
        store(one, 5);
        check("the descriptor in memory", in(descriptor), real | 0x79);
        setCacr(DE);
        expect("the write of the M bit makes a line", !cpu.hasDirtyCacheLines() && !present(descriptor));
    }

    title = "a push that fails in a table search"; // a bus error of the search (8-26: ATC); the line stays (choice)
    startMmu(COPYBACK);
    page(one, 0x03000000, WRITE_THROUGH);
    store(descriptor, real | 0x01);
    mem.failAt = 2; // after the reads of the root and pointer descriptors
    load(one);
    Frame f;
    if (faulted("the access", f)) {
        check("SSW", f.ssw, 0x0505);
        check("fault address", f.fa, one);
        check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
        check("stacked PC", f.pc, CODE);
    }
    regs.ssp = SSP;
    check("the descriptor", load(descriptor), real | 0x01);
    none("the line of the descriptor is gone");
    expect("the line of the descriptor is clean", cpu.hasDirtyCacheLines());

    title = "a push that fails before TAS"; // UM 4-13: in the lock
    start();
    store(CB, 0x01020304);
    regs.a[0] = CB + 1;
    mem.failAt = 0;
    exec({0x4ad0});
    if (faulted("the push", f)) {
        check("SSW", f.ssw, 0x0200);
        check("fault address", f.fa, CB);
        check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
        check("stacked PC", f.pc, CODE);
        check("push data", f.pd[0], 0x01020304);
        mem.memory.put(CB, 4, f.pd[0]);
        handlerRte();
        next();
        check("the byte", in(CB, L), 0x01820304);
    }

    title = "a push that fails in MOVEM"; // UM 8-25: CM; the instruction starts again
    for (int write = 0; write < 2; write++) {
        fullSet(1);
        const uint32_t a = tagged(CB, 4);
        const uint32_t was[] = {in(a), in(a + 4)};
        regs.a[0] = a;
        regs.d[2] = 0x21222324;
        regs.d[3] = 0x31323334;
        mem.failAt = 4;
        exec({(uint16_t)(write ? 0x48d0 : 0x4cd0), 0x000c});
        if (!faulted("the push", f)) continue;
        check("SSW", f.ssw, 0x1000);
        check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
        check("stacked PC", f.pc, CODE);
        check("effective address", in(regs.ssp + 8), a);
        mem.memory.put(f.fa, 4, f.pd[0]);
        handlerRte(); // the core runs the MOVEM in the same step
        check("PC", regs.pc, CODE + 4);
        check("D2", regs.d[2], write ? 0x21222324 : was[0]);
        check("D3", regs.d[3], write ? 0x31323334 : was[1]);
        check("the operand", load(a + 4), write ? 0x31323334 : was[1]);
        none("the new line is not valid");
    }

    // The frame lies on dirty lines of a noncachable page, which are pushed in their turn: PD0 to PD3 are of the first
    title = "a push that fails, and pushes under its frame";
    start();
    for (uint32_t k = 0; k < 0x80; k += 4) store(CB + 0x100 + k, 0x44440000 + k);
    for (uint32_t k = 0; k < 16; k += 4) store(CB + k, 0x01020304 + k);
    setModes(NONCACHABLE, NONCACHABLE);
    regs.ssp = CB + 0x180;
    mem.failAt = 0;
    load(CB);
    if (faulted("the push", f)) {
        for (uint32_t k = 0; k < 4; k++) check("push data", f.pd[k], 0x01020304 + 4 * k);
        check("fault address", f.fa, CB);
        check("SSP", regs.ssp, CB + 0x180 - FRAME);
    }

    title = "a push that fails in a write to two lines"; // the rest of the write is in write-back 3 (choice)
    fullSet(1);
    const uint32_t a = tagged(CB, 4) + 14;
    mem.failAt = 4;
    store(a, 0x01020304);
    if (faulted("the push", f)) {
        check("SSW", f.ssw, 0);
        check("write-backs 1 and 2", (f.s1 | f.s2) & V, 0);
        check("stacked PC", f.pc, CODE + 2);
        const uint32_t back = f.a3, d = f.d3, status = f.s3;
        mem.memory.put(f.fa, 4, f.pd[0]);
        if (status & V) store(back, d, (status & 0x60) == 0x40 ? W : L);
        check("the operand", load(a), 0x01020304);
    }

    // The two bytes of UNPK, the second below the first: with a push that comes before them, both are in write-back 3
    // as a word (choice)
    title = "a push that fails before the bytes of UNPK";
    start();
    store(CB, 0x01020304);
    mem.memory.put(0xb001, 1, 0x57);
    setModes(NONCACHABLE, NONCACHABLE);
    regs.a[0] = 0xb002;
    regs.a[1] = CB + 4;
    mem.failAt = 4; // after the line fill of the source
    exec({0x8388, 0x3030}); // UNPK -(A0),-(A1),#$3030
    if (faulted("the push", f)) {
        check("SSW", f.ssw, 0);
        check("fault address", f.fa, CB);
        check("write-back 3", f.s3, V | 0x45);
        check("write-back 3, address", f.a3, CB + 2);
        check("write-back 3, data", f.d3 & 0xffff, 0x3537);
        check("A1", regs.a[1], CB + 2);
    }

    // A bit field of 5 bytes. Its read leaves no line, for a bus error in a long word that it does not need; so the
    // write fills the line, and then the push fails
    title = "a push that fails in the write of a bit field";
    for (uint32_t k = 13; k < 16; k++) {
        const uint32_t field = tagged(CB, 4) + k;
        fullSet(1);
        const uint32_t before = in(field, B), after = in(field + 4, B);
        regs.a[0] = field;
        regs.d[1] = 0x12345678;
        mem.failAt = 3; // the part in the first line is read in one or two pieces; then four calls read the next line
        mem.failNext[0] = k == 13 ? 7 : 12;
        mem.failNext[1] = 16;
        if (k > 13) mem.failNext[1] = -1;
        exec({0xefd0, 0x1100}); // BFINS D1,(A0){4:32}
        if (!faulted("the push", f)) continue;
        check("SSW", f.ssw, 0);
        check("write-backs 1 and 2", (f.s1 | f.s2) & V, 0);
        // The bytes in the next line: 2, 4, or 3 with the one before them as a long word (choice)
        const int size = k == 13 ? W : L;
        check("write-back 3", f.s3, V | (size == W ? 0x45 : 0x05));
        check("write-back 3, address", f.a3, field + 5 - (uint32_t)size);
        check("stacked PC", f.pc, CODE + 4);
        mem.memory.put(f.fa, 4, f.pd[0]);
        const m68k::Registers inHandler = regs;
        store(f.a3, f.d3, size);
        regs = inHandler;
        regs.pc = handler(2);
        regs.prefetch[0] = RTE;
        regs.prefetch[1] = NOP;
        cpu.setRegisters(regs);
        handlerRte();
        check("the first byte", load(field, B), (before & 0xf0) | 1);
        check("bytes 1 to 3", load(field + 1, W) << 8 | load(field + 3, B), 0x234567);
        check("the last byte", load(field + 4, B), 0x80 | (after & 15));
    }

    title = "a failed fetch after JSR or BSR, whose write fails"; // the fetch is forgotten, the write is not
    for (int k = 0; k < 4; k++) {
        const uint32_t target = CODE + 0x40;
        start();
        setCacr(k & 1 ? DE | IE : 0);
        mem.memory.put(CODE + 2, 2, k & 2 ? 0x613c : 0x4e90); // BSR.B, JSR (A0)
        regs.a[0] = target;
        mem.memory.put(target, 2, NOP);
        mem.failFetch = CODE + 4;
        exec({NOP});
        check("PC", regs.pc, CODE + 2);
        mem.clear();
        mem.failAt = 0;
        cpu.step();
        cpu.getRegisters(regs);
        if (faulted("the write", f)) {
            check("SSW", f.ssw, 0x0005);
            check("fault address", f.fa, SSP - 4);
            check("stacked PC", f.pc, target);
            check("write-back 1, data", f.d1, CODE + 4);
        }
    }

    title = "a push that fails under the frame of an access error"; // a double bus fault
    start();
    for (uint32_t k = 0; k < 0x100; k += 4) store(CB + k, k);
    setModes(NONCACHABLE, NONCACHABLE);
    regs.ssp = CB + 0x100;
    mem.failAt = 0;
    mem.failNext[0] = 1;
    load(NC + 0x40);
    expect("the CPU goes on", cpu.halted());

    title = "table searches"; // the locked update of a descriptor that is not in the cache, and with the cache off
    for (uint32_t cacr : {DE, 0u}) {
        startMmu(COPYBACK);
        setCacr(cacr);
        page(one, real, WRITE_THROUGH, 0);
        check("data", load(one), in(real));
        check("the descriptor", in(descriptor), real | 0x09);
        if (!cacr) continue;
        check("calls", (unsigned)mem.count, 3 + 2 + 4);
        expect("a table search makes a line", !present(descriptor));
    }

    title = "a push that fails, and an operand on two pages";
    startMmu();
    for (uint32_t i = 0; i < 6; i++) page(one + (i << 12), 0x02000000 + (i << 12), COPYBACK);
    for (uint32_t i = 0; i < 4; i++) store(one + (i << 12) + 0xffc, i); // the set of the last line of a page
    load(one + 0x5000);                                                // its descriptors
    load(one + 0x4000);
    mem.failAt = -1;
    regs.a[0] = one + 0x4ffe;
    regs.d[1] = 0x01020304;
    mem.memory.put(CODE, 2, 0x2081);
    mem.clear();
    mem.failAt = 4;
    exec({0x2081});
    if (faulted("the push", f)) {
        check("SSW", f.ssw, 0);
        check("write-backs 1 and 2", (f.s1 | f.s2) & V, 0);
        check("write-back 3", f.s3 & V, V);
        mem.memory.put(f.fa, 4, f.pd[f.fa >> 2 & 3]);
        store(f.a3, f.d3, (f.s3 & 0x60) == 0x40 ? W : L);
        check("the operand", load(one + 0x4ffe), 0x01020304);
    }
}

} // namespace

int main() {
    mem.cpu = &cpu;
    cpu.set68040(&unit, &fpu);
    for (uint32_t seed = 1; seed <= 8; seed++) testRandom(seed * 7919, 6000, seed % 2 == 0);
    testDataTable();
    testInstructionTable();
    testSpecial();
    testErrors();
    testMmu();
    testMorePushes();
    for (uint32_t seed = 1; seed <= 200; seed++) testPrograms(seed * 104729, seed % 4 == 0, seed % 2 == 0);
    title = "random programs";
    expect("the data cache saves no calls", allCalls[1] < allCalls[0]);
    expect("the instruction cache saves few fetches", 2 * allFetches[1] < allFetches[0]);
    expect("few bus errors", allErrors > 1000);
    printf("  programs: %ld data calls and %ld fetches without caches, %ld and %ld with them; %ld access errors\n",
           allCalls[0], allFetches[0], allCalls[1], allFetches[1], allErrors);
    printf("%s: m68040 caches (%ld cases, %d failures)\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
