// The random programs of fast_path_test.cpp in tests/m68030, tests/m68040 and tests/m68060, for a model with an MMU:
// the memory, the Bus, what the host changes while a program runs, and the comparison of the runs.
//
// Memory: physical pages of 64 KB, 0 to 31 and $0100 (above 16 MB). Page 0 has the code, vectors and stacks, page 16
// the translation tables and page 7 a device: these two always go through the Bus, so that the calls show each table
// search (so which entry of the ATC was replaced) and each device access. The others are fast pages or not, and change
// while the program runs. When a page changes, its bytes move to another host buffer and the old one is overwritten.
//
// The program: blocks of 64 bytes. A block starts with LEA next,A6; every exception goes to a handler that resets the
// stack and jumps to (A6), also TRAP #0, which ends the blocks that run in user mode.
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "yac68k/m68k.h"

namespace {

struct Record { // after a step
    uint32_t pc;
    uint16_t sr;
    uint32_t mmusr;
    uint64_t cycles;
    uint32_t registers;           // a hash of D0-D7, A0-A6, the stack pointers, control and MMU registers
    uint32_t atc;                 // a hash of the ATC and what decides its next replacement
    uint32_t allCalls, someCalls; // hashes of the Bus calls so far: all, and those to the device and the tables
};
struct Result {
    std::vector<Record> records;
    uint32_t memory = 0; // a hash of the memory at the end
    uint32_t halts = 0, searches = 0, translated = 0; // double faults, accesses of table searches, steps with TC.E = 1
};

const uint32_t CODE = 0x1000, BLOCK = 64, BLOCKS = 300, CONSTANTS = 0x7000, HANDLER = 0x800, TABLES = 0x100000;
const uint32_t DEVICE = 7, HIGH = 0x100;
const int PAGES = 33; // the physical pages 0 to 31, and HIGH as number 32

struct Random {
    uint32_t s;
    explicit Random(uint32_t seed) : s(seed * 2654435761u + 0x9e3779b9u) {
        if (!s) s = 1;
    }
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    uint32_t below(uint32_t n) { return (next() >> 8) % n; }
    bool chance(uint32_t percent) { return below(100) < percent; }
};

inline void mix(uint32_t& h, uint32_t v) {
    for (int i = 0; i < 4; i++) h = (h ^ (v >> (8 * i) & 0xff)) * 16777619u;
}
inline m68k::detail::CpuCore* coreOf(m68k::Cpu& cpu) { // the first member of Cpu
    return YAC68K_LAUNDER(reinterpret_cast<m68k::detail::CpuCore*>(&cpu));
}

class Machine;
// What differs between the models
class Tested {
public:
    virtual ~Tested() {}
    virtual bool select(m68k::Cpu& cpu) const = 0;                    // change to the model
    virtual void build(Machine& m, Random& r) const = 0;              // tables, vectors, handler and program
    virtual void toggle(m68k::Cpu& cpu, Random& r) const = 0;         // the host enables or disables a TTx
    virtual void turnOff(m68k::Cpu& cpu) const = 0;                   // the host clears TC.E
    // MMUSR, the MMU registers and the ATC after a step; with all, also what takes long. Returns TC.E
    virtual bool note(m68k::Cpu& cpu, Record& rec, bool all) const = 0;
    // Whether an access to the device page has a bus error
    virtual bool fails(uint32_t a, bool write) const {
        (void)write;
        return (a & 0x1f0) == 0x120;
    }
};

// [page][0, 1]: its two buffers; [page][2]: where the writes of a shadowed page go
uint8_t host[PAGES][3][0x10000];
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(2)];

class Machine : public m68k::Bus {
public:
    m68k::Cpu cpu;
    const Tested& model;
    Random events; // what the host does while the program runs
    int current[PAGES];
    const bool fastPages, shadows;
    uint32_t allCalls = 2166136261u, someCalls = 2166136261u; // every call; those to the device and the tables
    uint32_t searches = 0;
    bool inCallback = false;

    Machine(const Tested& tested, uint32_t seed, bool fast, bool shadow)
        : cpu(this), model(tested), events(seed ^ 0x5a5a5a5a), fastPages(fast), shadows(shadow) {
        for (int i = 0; i < PAGES; i++) current[i] = 0;
    }

    static int number(uint32_t a) {
        const uint32_t page = a >> 16;
        return page < 32 ? (int)page : page == HIGH ? 32 : -1;
    }
    uint8_t get(uint32_t a) const {
        const int n = number(a);
        return n < 0 ? 0xff : host[n][current[n]][a & 0xffff];
    }
    void put(uint32_t a, uint8_t v) {
        const int n = number(a);
        if (n >= 0) host[n][current[n]][a & 0xffff] = v;
    }
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | get(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) put(a + (uint32_t)i, (uint8_t)(v >> (8 * (n - 1 - i))));
    }

    void call(uint32_t kind, uint32_t a, uint32_t v, int fc) {
        mix(allCalls, kind << 8 | (uint32_t)fc), mix(allCalls, a), mix(allCalls, v);
        const uint32_t page = a >> 16;
        if (kind >= 32 || (page != DEVICE && page != TABLES >> 16)) return;
        if (page == TABLES >> 16) searches++;
        mix(someCalls, kind << 8 | (uint32_t)fc), mix(someCalls, a), mix(someCalls, v);
    }
    void access(uint32_t kind, uint32_t a, uint32_t v, int fc, bool write) {
        call(kind, a, v, fc);
        if (a >> 16 == TABLES >> 16 && events.below(1000) == 0) { // in the middle of a search
            if (events.chance(50)) model.turnOff(cpu);
            else model.toggle(cpu, events);
        }
        if (a >> 16 != DEVICE) return;
        if (events.chance(10)) change(); // in the middle of an instruction
        if (model.fails(a, write)) cpu.busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        access(1, a, get(a, 1), fc, false);
        return get(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        access(2, a, get(a, 2), fc, false);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        access(4, a, get(a, 4), fc, false);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        access(17, a, v, fc, true);
        put(a, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        access(18, a, v, fc, true);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        access(20, a, v, fc, true);
        put(a, 4, v);
    }
    int portWidth(uint32_t a, int fc) override {
        call(32, a, 0, fc);
        return 32;
    }
    bool cacheInhibit(uint32_t a, int fc) override {
        call(33, a, 0, fc);
        return false;
    }
    void busLock(bool on) override { call(34, on, 0, 0); }

    // ---- what the host changes

    void mapPage(int n, bool supervisor, int kind) { // 0: none, 1: read only, 2: both, 3: writes go elsewhere
        const uint32_t page = n == 32 ? HIGH : (uint32_t)n;
        if (!fastPages || page == DEVICE || page == TABLES >> 16) kind = 0;
        if (kind == 3 && !shadows) kind = 2;
        uint8_t* const p = host[n][current[n]];
        cpu.setFastPage32(supervisor, page, kind ? p : nullptr, kind == 2 ? p : kind == 3 ? host[n][2] : nullptr);
    }
    static int anyKind(Random& r) { return r.chance(60) ? 2 : (int)r.below(4); }
    static int dataPage(Random& r) { return r.chance(15) ? 32 : 1 + (int)r.below(6); }
    void change() {
        const uint32_t what = events.below(100);
        if (what < 50) {
            const int n = events.chance(10) ? 0 : dataPage(events);
            uint8_t* const from = host[n][current[n]];
            current[n] ^= 1;
            memcpy(host[n][current[n]], from, 0x10000);
            memset(from, 0xa5, 0x10000);
            const int s = anyKind(events), u = anyKind(events);
            mapPage(n, true, n == 0 && s == 3 ? 2 : s);
            mapPage(n, false, n == 0 && u == 3 ? 2 : u);
        } else if (what < 70) {
            m68k::BusClass c;
            static const uint8_t kWidths[6] = {0, 0, 32, 32, 16, 8};
            c.portWidth = kWidths[events.below(6)];
            c.waits.read8 = (uint8_t)events.below(4), c.waits.read16 = (uint8_t)events.below(5);
            c.waits.read32 = (uint8_t)events.below(6), c.waits.write8 = (uint8_t)events.below(7);
            c.waits.write16 = (uint8_t)events.below(8), c.waits.write32 = (uint8_t)events.below(9);
            c.cacheInhibit = (uint8_t)events.below(3);
            if (c.portWidth == 32) c.termination = (uint8_t)events.below(3); // 2: the 68030 can burst
            cpu.setBusClass((int)events.below(4), c);
        } else if (what < 86) {
            const int n = dataPage(events);
            cpu.setPageClass(n == 32 ? HIGH : (uint32_t)n, 1, (int)events.below(4));
        } else if (what < 90) {
            cpu.clearFastPages();
        } else {
            // Without a block, or with a new one: the classes and the fast page HIGH go
            if (events.chance(30)) cpu.setExtension(nullptr, 0);
            else cpu.setExtension(extension, sizeof extension);
        }
    }
    // Between two instructions also what a callback must not do
    void changeOutside() {
        const uint32_t what = events.below(100);
        if (what < 75) return change();
        if (what < 80) {
            m68k::CpuState s;
            cpu.saveState(s);
            (void)!cpu.loadState(s);
        } else if (what < 85) {
            m68k::Registers r;
            cpu.getRegisters(r);
            cpu.setRegisters(r);
        } else if (what < 90) {
            cpu.setCacheDisabled(events.chance(50));
        } else if (what < 97) {
            model.toggle(cpu, events);
        } else {
            restart();
        }
    }
    void restart() { // reset() does not flush the ATC
        put(4, 4, CODE + BLOCK * events.below(BLOCKS));
        cpu.reset();
    }
};

struct Writer {
    Machine& m;
    uint32_t at;
    void word(uint32_t v) {
        m.put(at, 2, v);
        at += 2;
    }
    void words(uint32_t a, uint32_t b) { word(a), word(b); }
    void absolute(uint32_t op, uint32_t a) { word(op), word(a >> 16), word(a & 0xffff); }
    void absolute(uint32_t op, uint32_t ext, uint32_t a) { word(op), word(ext), word(a >> 16), word(a & 0xffff); }
};

// fastPath: false for the reference. shadows: some fast pages have a write pointer other than the read pointer
inline Result run(const Tested& model, uint32_t seed, int steps, bool fastPath, bool fastPages, bool shadows) {
    using namespace m68k;
    Random r(seed);
    static_assert(sizeof host == PAGES * 3 * 0x10000, "no padding");
    memset(host, 0, sizeof host);
    Machine m(model, seed, fastPages, shadows);
    Result out;
    if (!model.select(m.cpu)) return out;
    coreOf(m.cpu)->xlatOff_ = !fastPath;
    for (uint32_t page = 1; page < 7; page++)
        for (uint32_t i = 0; i < 0x10000; i += 4) m.put(page << 16 | i, 4, r.next());
    for (uint32_t i = 0; i < 0x10000; i += 4) m.put(HIGH << 16 | i, 4, r.next());
    model.build(m, r);
    m.cpu.setExtension(extension, sizeof extension);
    for (int n = 0; n < PAGES; n++) m.mapPage(n, true, 2), m.mapPage(n, false, 2);
    m.cpu.reset();
    Registers start;
    m.cpu.getRegisters(start);
    start.usp = 0xd000;
    m.cpu.setRegisters(start);
    for (int i = 0; i < steps; i++) {
        if (m.cpu.halted()) out.halts++, m.restart();
        else if (m.events.chance(1)) m.changeOutside();
        m.cpu.step();
        Registers g;
        m.cpu.getRegisters(g);
        Record rec;
        rec.pc = g.pc, rec.sr = g.sr, rec.cycles = m.cpu.cycles();
        rec.registers = rec.atc = 2166136261u;
        for (int k = 0; k < 8; k++) mix(rec.registers, g.d[k]);
        for (int k = 0; k < 7; k++) mix(rec.registers, g.a[k]);
        mix(rec.registers, g.usp), mix(rec.registers, g.ssp);
        ControlRegisters c;
        m.cpu.getControlRegisters(c);
        for (uint32_t v : {c.vbr, c.sfc, c.dfc, c.cacr, c.caar, c.msp, c.isp}) mix(rec.registers, v);
        rec.allCalls = m.allCalls, rec.someCalls = m.someCalls;
        if (model.note(m.cpu, rec, i % 50 == 0 || i == steps - 1)) out.translated++;
        out.records.push_back(rec);
    }
    out.searches = m.searches;
    out.memory = 2166136261u;
    for (int n = 0; n < PAGES; n++) {
        for (int part = 0; part < 2; part++) {
            const uint8_t* p = part ? host[n][2] : host[n][m.current[n]];
            for (int i = 0; i < 0x10000; i++) out.memory = (out.memory ^ p[i]) * 16777619u;
        }
    }
    return out;
}

inline bool same(const Result& a, const Result& b, bool allCalls, uint32_t seed, const char* what) {
    for (size_t i = 0; i < a.records.size() && i < b.records.size(); i++) {
        const Record &x = a.records[i], &y = b.records[i];
        if (x.pc == y.pc && x.sr == y.sr && x.mmusr == y.mmusr && x.cycles == y.cycles && x.registers == y.registers &&
            x.atc == y.atc && x.someCalls == y.someCalls && (!allCalls || x.allCalls == y.allCalls))
            continue;
        printf("FAIL seed %u, %s, step %u after pc %08x:\n", (unsigned)seed, what, (unsigned)i,
               (unsigned)(i ? a.records[i - 1].pc : 0));
        const Record* both[2] = {&x, &y};
        for (int k = 0; k < 2; k++)
            printf("  pc %08x sr %04x mmusr %08x cycles %llu registers %08x atc %08x calls %08x %08x\n",
                   (unsigned)both[k]->pc, both[k]->sr, (unsigned)both[k]->mmusr, (unsigned long long)both[k]->cycles,
                   (unsigned)both[k]->registers, (unsigned)both[k]->atc, (unsigned)both[k]->allCalls,
                   (unsigned)both[k]->someCalls);
        return false;
    }
    if (a.records.size() == b.records.size() && a.memory == b.memory) return true;
    printf("FAIL seed %u, %s: the memory at the end\n", (unsigned)seed, what);
    return false;
}

// Arguments: [programs, default 300 [first seed, default 1]]
inline int compareRuns(const Tested& model, int argc, char** argv) {
    const int programs = argc > 1 ? atoi(argv[1]) : 300, steps = 4000;
    const uint32_t first = argc > 2 ? (uint32_t)atoi(argv[2]) : 1;
    int failures = 0;
    uint64_t halts = 0, searches = 0, translated = 0;
    for (int i = 0; i < programs && failures < 5; i++) {
        const uint32_t seed = first + (uint32_t)i;
        const bool also = i % 4 == 0; // a shadowed page is not the same without fast pages
        const Result fast = run(model, seed, steps, true, true, !also);
        if (!same(fast, run(model, seed, steps, false, true, !also), true, seed, "without the fast path"))
            failures++;
        if (also && !same(fast, run(model, seed, steps, true, false, false), false, seed, "without fast pages"))
            failures++;
        halts += fast.halts, searches += fast.searches, translated += fast.translated;
    }
    const uint64_t all = (uint64_t)programs * (uint64_t)steps;
    printf("%d programs of %d steps: %llu steps with the MMU on, %llu accesses of table searches, %llu double faults\n",
           programs, steps, (unsigned long long)translated, (unsigned long long)searches, (unsigned long long)halts);
    // The programs have to do what they are for
    if (!failures && (translated < all / 2 || searches < all / 20 || halts > all / 100)) {
        printf("FAIL the programs do not translate enough\n");
        failures++;
    }
    return failures ? 1 : 0;
}

} // namespace
