// The fast path of translated accesses of the MC68030 (src/m68030_mmu.inc) changes no result: random programs run with
// it and without it (CpuCore::xlatOff_), and after each instruction the registers, the clocks, the ATC with its history
// bits and all Bus calls have to be the same, and the memory at the end. The programs change what the path relies on:
// TC, TT0, TT1 and the root pointers with and without FD, PFLUSH, PLOAD, more pages than the ATC holds, the fast pages,
// bus classes and extension block (also from a Bus callback in the middle of an instruction), reset, saved states, both
// caches.
//
// A quarter of the programs also runs without fast pages: the same registers, clocks and memory, and the same calls for
// the tables and the device.
//
// Memory: physical pages of 64 KB, 0 to 31 and $0100 (above 16 MB). Page 0 has the code, vectors and stacks, page 16
// the translation tables and page 7 a device: these two always go through the Bus, so that the calls show each table
// search (so which entry of the ATC was replaced) and each device access. The others are fast pages or not, and change
// while the program runs. When a page changes, its bytes move to another host buffer and the old one is overwritten.
//
// The program: blocks of 64 bytes. A block starts with LEA next,A6; every exception goes to a handler that resets the
// stack and jumps to (A6), also TRAP #0, which ends the blocks that run in user mode.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "yac68k/m68k.h"

namespace {

struct Record { // after a step
    uint32_t pc;
    uint16_t sr, mmusr;
    uint64_t cycles;
    uint32_t registers;           // a hash of D0-D7, A0-A6, the stack pointers, control and MMU registers
    uint32_t atc;                 // a hash of the entries, the history bits and the next one to replace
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

struct Config {
    int ps, tia, tib;
};
// IS = 8, so that the tables cover 16 MB; they map the first MB
const Config kConfigs[4] = {{12, 6, 6}, {8, 8, 8}, {15, 4, 5}, {13, 5, 6}};

// [page][0, 1]: its two buffers; [page][2]: where the writes of a shadowed page go
uint8_t host[PAGES][3][0x10000];
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(2)];

class Machine : public m68k::Bus {
public:
    m68k::Cpu cpu;
    Random events; // what the host does while the program runs
    int current[PAGES];
    const bool fastPages, shadows;
    uint32_t allCalls = 2166136261u, someCalls = 2166136261u; // every call; those to the device and the tables
    uint32_t searches = 0;
    bool inCallback = false;

    Machine(uint32_t seed, bool fast, bool shadow) : cpu(this), events(seed ^ 0x5a5a5a5a), fastPages(fast),
                                                     shadows(shadow) {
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

    static void mix(uint32_t& h, uint32_t v) {
        for (int i = 0; i < 4; i++) h = (h ^ (v >> (8 * i) & 0xff)) * 16777619u;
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
        if (a >> 16 == TABLES >> 16 && events.below(2000) == 0) { // in the middle of a search
            m68k::MmuRegisters m;
            cpu.getMmuRegisters(m);
            m.tc &= 0x7fffffffu;
            (void)!cpu.setMmuRegisters(m);
        }
        if (a >> 16 != DEVICE) return;
        if (events.chance(10)) change(); // in the middle of an instruction
        if ((a & 0x1f0) == 0x120) cpu.busError(a, write, fc);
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
            m68k::MmuRegisters m;
            cpu.getMmuRegisters(m);
            m.tt0 ^= events.chance(50) ? 0x8000u : 0u;
            m.tt1 ^= events.chance(50) ? 0x8000u : 0u;
            (void)!cpu.setMmuRegisters(m);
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

// Constants for PMOVE from memory
const uint32_t ZERO = CONSTANTS, TTS = CONSTANTS + 0x10, TCS = CONSTANTS + 0x80, ROOTS = CONSTANTS + 0x100;

void buildTables(Machine& m, Random& r) {
    uint32_t at = TABLES;
    for (int c = 0; c < 4; c++) {
        const Config& k = kConfigs[c];
        for (int tree = 0; tree < 2; tree++) {
            const uint32_t root = at, entries = 1u << k.tia, perTable = 1u << k.tib;
            at += entries * 4;
            m.put(ROOTS + (uint32_t)(c * 2 + tree) * 8, 4, 0x7fff0002); // no limit, short descriptors
            m.put(ROOTS + (uint32_t)(c * 2 + tree) * 8 + 4, 4, root);
            const uint32_t tables = ((1u << 20 >> k.ps) + perTable - 1) / perTable;
            for (uint32_t t = 0; t < entries; t++) m.put(root + t * 4, 4, 0);
            for (uint32_t t = 0; t < tables; t++) {
                m.put(root + t * 4, 4, at | 2 | (r.chance(50) ? 8u : 0u) | (t && r.chance(5) ? 4u : 0u));
                for (uint32_t i = 0; i < perTable; i++, at += 4) {
                    const uint32_t la = (t * perTable + i) << k.ps, page = la >> 16;
                    uint32_t d = 1;
                    if (page == 0) {
                        d |= la;
                    } else {
                        uint32_t frame = (r.chance(12) ? DEVICE : 1 + r.below(6)) << 16;
                        if (r.chance(12)) frame = HIGH << 16;
                        d |= (frame | (r.next() & 0xffff)) & (0u - (1u << k.ps));
                        if (r.chance(15)) d |= 4;          // WP
                        if (r.chance(10)) d |= 0x40;       // CI
                        if (r.chance(8)) d &= ~(uint32_t)3; // invalid
                    }
                    if (r.chance(50)) d |= 8;
                    if (r.chance(30)) d |= 0x18; // U and M
                    m.put(at, 4, d);
                }
            }
        }
    }
}

void buildProgram(Machine& m, Random& r) {
    for (uint32_t v = 0; v < 256; v++) m.put(v * 4, 4, HANDLER);
    m.put(0, 4, 0x8000), m.put(4, 4, CODE);
    Writer h = {m, HANDLER};
    h.absolute(0x2e7c, 0x8000); // MOVEA.L #$8000,A7
    h.word(0x4ed6);             // JMP (A6)
    m.put(ZERO, 4, 0);
    for (uint32_t i = 0; i < 8; i++) {
        // Base and mask 0: A31-A24 = 0, all addresses of the program; random E, CI, R/W, RWM, function code and mask
        const uint32_t tt = (r.chance(60) ? 0x8000u : 0u) | (r.chance(20) ? 0x400u : 0u) | (r.next() & 0x377);
        m.put(TTS + i * 4, 4, r.chance(70) ? tt & ~4u & ~0x40u : tt); // more often for the user spaces only
    }
    for (uint32_t c = 0; c < 4; c++) {
        const Config& k = kConfigs[c];
        const uint32_t tc = 0x80080000u | (uint32_t)k.ps << 20 | (uint32_t)k.tia << 12 | (uint32_t)k.tib << 8;
        m.put(TCS + c * 4, 4, tc), m.put(TCS + 16 + c * 4, 4, tc | 0x02000000); // SRE
    }
    // The pages of the operands: more than the ATC holds, some much more often than others
    uint32_t pool[48];
    for (uint32_t& p : pool) p = 0x10000 + (r.below(0xf0000) & ~0xffu);
    for (uint32_t b = 0; b < BLOCKS; b++) {
        Writer w = {m, CODE + b * BLOCK};
        const uint32_t end = w.at + BLOCK, next = CODE + (b + 1) % BLOCKS * BLOCK;
        w.words(0x4df8, next); // LEA next,A6
        if (b == 0 || r.chance(6)) {
            // Another tree: translation off (the code is mapped 1:1), the root pointers, TC. FD = 1 half of the time
            const uint32_t c = r.below(4);
            w.absolute(0xf039, 0x4000 | (r.chance(50) ? 0x100u : 0u), ZERO);
            w.absolute(0xf039, 0x4c00 | (r.chance(50) ? 0x100u : 0u), ROOTS + (c * 2 + r.below(2)) * 8);
            w.absolute(0xf039, 0x4800 | (r.chance(50) ? 0x100u : 0u), ROOTS + (c * 2 + r.below(2)) * 8);
            w.absolute(0xf039, 0x4000 | (r.chance(50) ? 0x100u : 0u), TCS + (c + 4 * r.below(2)) * 4);
            w.word(0x4ed6);
            continue;
        }
        const bool user = r.chance(35);
        if (user) w.words(0x46fc, 0x0000); // MOVE #0,SR
        while (w.at + 12 <= end) {
            uint32_t la = pool[r.chance(60) ? r.below(10) : r.below(48)];
            const uint32_t where = r.below(8);
            if (where == 0) la = (la & ~0xffu) - 1 - r.below(3);          // across the end of a page of 256 bytes
            else if (where == 1) la = (la & ~0xfffu) + 0x1000 - r.below(4); // of 4 KB
            else if (where == 2) la = (la & ~0xffffu) + 0x10000 - r.below(4); // of 64 KB
            else if (where < 6) la += r.below(64) * 4;
            else la += r.below(256);
            const uint32_t fc = 0x10 | r.below(7);
            static const uint16_t kPlain[] = {0x2239, 0x3239, 0x1239, 0x23c1, 0x33c1, 0x13c1, 0x52b9, 0xd179,
                                              0x2239, 0x23c2, 0x4279, 0x4aba, 0x2439, 0x4ab9, 0x4639};
            const uint32_t op = r.below(user ? 80 : 100);
            if (op < 50) {
                const uint16_t code = kPlain[r.below(sizeof kPlain / sizeof kPlain[0])];
                if (code == 0x4aba) w.words(code, r.below(0x1000)); // TST.L (d16,PC)
                else w.absolute(code, la);
            } else if (op < 54) w.absolute(0x48f9, 0x000f, la);     // MOVEM.L D0-D3,la
            else if (op < 58) w.absolute(0x4cf9, 0x000f, la);       // MOVEM.L la,D0-D3
            else if (op < 61) w.absolute(0x4af9, la);               // TAS
            else if (op < 64) w.absolute(0x0ef9, 0x0040, la);       // CAS.L D0,D1,la
            else if (op < 68) w.absolute(0xe9f9, 0x20c0, la);       // BFEXTU la{3:32},D2
            else if (op < 71) w.absolute(0xeff9, 0x1154, la);       // BFINS D1,la{5:20}
            else if (op < 76) w.absolute(0x4879, la);               // PEA
            else if (op < 78) w.word(0x201f);                       // MOVE.L (A7)+,D0
            else if (op < 80) w.word(0x5282);                       // ADDQ.L #1,D2
            // Privileged from here on
            else if (op < 84) w.absolute(0x0eb9, r.chance(50) ? 0x1000 : 0x1800, la); // MOVES.L
            else if (op < 86) w.word(0x7000 | r.below(7)), w.words(0x4e7b, r.below(2)); // MOVEC to SFC, DFC
            else if (op < 87) w.words(0xf000, 0x2400);                                  // PFLUSHA
            else if (op < 89) w.words(0xf000, 0x3000 | r.below(8) << 5 | fc);           // PFLUSH FC,#mask
            else if (op < 91) w.absolute(0xf039, 0x3800 | r.below(8) << 5 | fc, la);    // PFLUSH FC,#mask,la
            else if (op < 93) w.absolute(0xf039, 0x2000 | r.below(2) << 9 | fc, la);    // PLOADW, PLOADR
            else if (op < 96) w.absolute(0xf039, 0x8000 | (r.chance(70) ? 0 : 7u << 10) | r.below(2) << 9 | fc, la);
            else if (op < 98) // PMOVE TTS,TT0 or TT1, with or without FD
                w.absolute(0xf039, 0x0800 | r.below(2) << 10 | r.below(2) << 8, TTS + r.below(8) * 4);
            else { // MOVEC to CACR
                static const uint32_t kCacr[] = {0, 0, 1, 0x100, 0x2101, 0x0301, 0x0103, 0x0808, 0x2909};
                w.absolute(0x203c, kCacr[r.below(sizeof kCacr / sizeof kCacr[0])]);
                w.words(0x4e7b, 0x0002);
            }
        }
        w.word(user ? 0x4e40 : 0x4ed6); // TRAP #0 or JMP (A6)
    }
}

// fastPath: false for the reference. shadows: some fast pages have a write pointer other than the read pointer
Result run(uint32_t seed, int steps, bool fastPath, bool fastPages, bool shadows) {
    using namespace m68k;
    Random r(seed);
    static_assert(sizeof host == PAGES * 3 * 0x10000, "no padding");
    memset(host, 0, sizeof host);
    Machine m(seed, fastPages, shadows);
    Result out;
    if (!m.cpu.setModel(Model::M68030)) return out;
    // The core is the first member of Cpu
    detail::CpuCore* const core = YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(&m.cpu));
    core->xlatOff_ = !fastPath;
    for (uint32_t page = 1; page < 7; page++)
        for (uint32_t i = 0; i < 0x10000; i += 4) m.put(page << 16 | i, 4, r.next());
    for (uint32_t i = 0; i < 0x10000; i += 4) m.put(HIGH << 16 | i, 4, r.next());
    buildTables(m, r);
    buildProgram(m, r);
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
        MmuRegisters mmu;
        m.cpu.getMmuRegisters(mmu);
        Record rec;
        rec.pc = g.pc, rec.sr = g.sr, rec.mmusr = mmu.mmusr, rec.cycles = m.cpu.cycles();
        rec.registers = 2166136261u;
        for (int k = 0; k < 8; k++) Machine::mix(rec.registers, g.d[k]);
        for (int k = 0; k < 7; k++) Machine::mix(rec.registers, g.a[k]);
        Machine::mix(rec.registers, g.usp), Machine::mix(rec.registers, g.ssp);
        ControlRegisters c;
        m.cpu.getControlRegisters(c);
        for (uint32_t v : {c.vbr, c.sfc, c.dfc, c.cacr, c.caar, c.msp, c.isp}) Machine::mix(rec.registers, v);
        for (uint32_t v : {mmu.tc, mmu.tt0, mmu.tt1, (uint32_t)(mmu.crp >> 32), (uint32_t)mmu.crp,
                           (uint32_t)(mmu.srp >> 32), (uint32_t)mmu.srp})
            Machine::mix(rec.registers, v);
        rec.atc = 2166136261u;
        for (int k = 0; k < detail::CpuCore::ATC_ENTRIES; k++)
            Machine::mix(rec.atc, core->atcTag_[k]), Machine::mix(rec.atc, core->atcData_[k]);
        Machine::mix(rec.atc, core->atcUsed_), Machine::mix(rec.atc, core->atcNext_);
        rec.allCalls = m.allCalls, rec.someCalls = m.someCalls;
        out.records.push_back(rec);
        if (mmu.tc & 0x80000000u) out.translated++;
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

bool same(const Result& a, const Result& b, bool allCalls, uint32_t seed, const char* what) {
    for (size_t i = 0; i < a.records.size() && i < b.records.size(); i++) {
        const Record &x = a.records[i], &y = b.records[i];
        if (x.pc == y.pc && x.sr == y.sr && x.mmusr == y.mmusr && x.cycles == y.cycles && x.registers == y.registers &&
            x.atc == y.atc && x.someCalls == y.someCalls && (!allCalls || x.allCalls == y.allCalls))
            continue;
        printf("FAIL seed %u, %s, step %u after pc %08x:\n", (unsigned)seed, what, (unsigned)i,
               (unsigned)(i ? a.records[i - 1].pc : 0));
        const Record* both[2] = {&x, &y};
        for (int k = 0; k < 2; k++)
            printf("  pc %08x sr %04x mmusr %04x cycles %llu registers %08x atc %08x calls %08x %08x\n",
                   (unsigned)both[k]->pc,
                   both[k]->sr, both[k]->mmusr, (unsigned long long)both[k]->cycles, (unsigned)both[k]->registers,
                   (unsigned)both[k]->atc, (unsigned)both[k]->allCalls, (unsigned)both[k]->someCalls);
        return false;
    }
    if (a.records.size() == b.records.size() && a.memory == b.memory) return true;
    printf("FAIL seed %u, %s: the memory at the end\n", (unsigned)seed, what);
    return false;
}

} // namespace

// fast_path_test [programs, default 300 [first seed, default 1]]
int main(int argc, char** argv) {
    const int programs = argc > 1 ? atoi(argv[1]) : 300, steps = 4000;
    const uint32_t first = argc > 2 ? (uint32_t)atoi(argv[2]) : 1;
    int failures = 0;
    uint64_t halts = 0, searches = 0, translated = 0;
    for (int i = 0; i < programs && failures < 5; i++) {
        const uint32_t seed = first + (uint32_t)i;
        const bool also = i % 4 == 0; // a shadowed page is not the same without fast pages
        const Result fast = run(seed, steps, true, true, !also);
        if (!same(fast, run(seed, steps, false, true, !also), true, seed, "without the fast path"))
            failures++;
        if (also && !same(fast, run(seed, steps, true, false, false), false, seed, "without fast pages"))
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
