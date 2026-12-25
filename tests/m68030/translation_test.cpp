// MC68030: address translation, the table search and the ATC (M12.3), with lists of Bus calls computed by hand from
// the MC68030 User's Manual, third edition ("UM30"), section 9.
//
// Each case runs one instruction at 0x1000 in supervisor mode and compares the Bus calls other than the program
// fetches (FC 6) with a list. TT0 maps the supervisor spaces at 0x00xxxxxx as they are (code, vectors, stack); the
// cases use other addresses, or the user spaces through MOVES with SFC / DFC. A bus error goes to a handler at
// 0x3000 and stacks the 68020's $B frame for now (#140), whose data cycle fault address holds the logical address.
//
// The choices that src/m68030_mmu.inc lists where the manual is unclear are tested as yac68k makes them; each such
// case says so.
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond)) {                                                                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                               \
            printf(__VA_ARGS__);                                                                                      \
            printf("\n");                                                                                             \
            failures++;                                                                                               \
        }                                                                                                             \
    } while (0)

typedef std::vector<std::string> Log;

const uint32_t SYSTEM_TT = 0x00008143; // base $00, mask $00, E, RWM, FC base 4, FC mask 3: FC 4 to 7
const uint32_t HANDLER = 0x3000, STACK = 0x8000;
const char* const LOCK = "lock";
const char* const UNLOCK = "unlock";

// 16 MB of memory, mirrored; 32-bit ports. berrAt: Cpu::busError() at the next access there (only a write with
// berrOnWriteOnly)
class TestBus : public m68k::Bus {
public:
    std::vector<uint8_t> mem = std::vector<uint8_t>(1 << 24);
    Log log;
    bool logging = false;
    m68k::Cpu* cpu = nullptr;
    uint32_t berrAt = 0xffffffff;
    bool berrOnWriteOnly = false;

    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | mem[(a + (uint32_t)i) & 0xffffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) mem[(a + (uint32_t)i) & 0xffffff] = (uint8_t)v;
    }
    void record(const char* kind, uint32_t a, uint32_t v, int fc) {
        if (!logging || fc == 6) return;
        char b[64];
        snprintf(b, sizeof b, "%s %08x %08x fc%d", kind, a, v, fc);
        log.push_back(b);
    }
    void fault(uint32_t a, bool write, int fc) {
        if (a != berrAt || (berrOnWriteOnly && !write)) return;
        berrAt = 0xffffffff;
        record("berr", a, 0, fc);
        cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r8", a, get(a, 1), fc);
        return (uint8_t)get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r16", a, get(a, 2), fc);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r32", a, get(a, 4), fc);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        fault(a, true, fc);
        record("w8", a, v, fc);
        put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        fault(a, true, fc);
        record("w16", a, v, fc);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        fault(a, true, fc);
        record("w32", a, v, fc);
        put(a, 4, v);
    }
    uint8_t tasRead(uint32_t a, int fc) override {
        record("tasr", a, get(a, 1), fc);
        return (uint8_t)get(a, 1);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        record("tasw", a, v, fc);
        put(a, 1, v);
    }
    void busLock(bool locked) override {
        if (logging) log.push_back(locked ? LOCK : UNLOCK);
    }
};

std::string call(const char* kind, uint32_t a, uint32_t v, int fc) {
    char b[64];
    snprintf(b, sizeof b, "%s %08x %08x fc%d", kind, a, v, fc);
    return b;
}
std::string r32(uint32_t a, uint32_t v, int fc = 5) { return call("r32", a, v, fc); }
std::string w32(uint32_t a, uint32_t v, int fc = 5) { return call("w32", a, v, fc); }

class Rig {
public:
    TestBus bus;
    m68k::Cpu cpu{&bus};
    bool ok = true;

    Rig() {
        bus.cpu = &cpu;
        ok = cpu.setModel(m68k::Model::M68030);
        bus.put(0, 4, STACK);
        bus.put(4, 4, 0x1000);
        bus.put(8, 4, HANDLER); // bus error
        bus.put(HANDLER, 2, 0x4e71);
        cpu.reset();
        if (ok) spaces(5, 5); // MOVES in supervisor data space unless a case says otherwise
    }
    // TC, CRP, SRP, TT0, TT1; also flushes the ATC
    bool mmu(uint32_t tc, uint64_t crp, uint64_t srp = 0x7fff000100000000ull, uint32_t tt0 = SYSTEM_TT,
             uint32_t tt1 = 0) {
        m68k::MmuRegisters m;
        m.tc = tc;
        m.crp = crp;
        m.srp = srp;
        m.tt0 = tt0;
        m.tt1 = tt1;
        return cpu.setMmuRegisters(m);
    }
    void spaces(int sfc, int dfc) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = (uint32_t)sfc;
        c.dfc = (uint32_t)dfc;
        CHECK(cpu.setControlRegisters(c), "setControlRegisters");
    }
    void reg(bool address, int n, uint32_t v) {
        m68k::Registers r;
        cpu.getRegisters(r);
        if (address) r.a[n] = v;
        else r.d[n] = v;
        cpu.setRegisters(r);
    }
    uint32_t d(int n) {
        m68k::Registers r;
        cpu.getRegisters(r);
        return r.d[n];
    }
    // One instruction at 0x1000 in supervisor mode; the Bus calls without the program fetches
    Log run(std::initializer_list<uint16_t> words) {
        uint32_t a = 0x1000;
        for (uint16_t w : words) {
            bus.put(a, 2, w);
            a += 2;
        }
        bus.put(a, 2, 0x4e71);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.pc = 0x1000;
        r.sr = 0x2700;
        r.ssp = STACK;
        r.prefetch[0] = (uint16_t)bus.get(0x1000, 2);
        r.prefetch[1] = (uint16_t)bus.get(0x1002, 2);
        cpu.setRegisters(r);
        bus.log.clear();
        bus.logging = true;
        cpu.step();
        bus.logging = false;
        return bus.log;
    }
    bool faulted() { return cpu.pc() == HANDLER; }
    // The data cycle fault address (+$10) of the $B frame of the last bus error
    uint32_t faultAddress() {
        m68k::Registers r;
        cpu.getRegisters(r);
        return bus.get(r.ssp + 0x10, 4);
    }
};

// The calls of a bus error frame and its vector, at the end of a log: dropped before comparing
Log withoutFrame(Log log) {
    while (!log.empty() && (log.back().find(" 00007f") != std::string::npos ||
                            log.back().find(" 00000008 ") != std::string::npos))
        log.pop_back();
    return log;
}

void same(const char* name, const Log& got, const Log& want) {
    if (got == want) return;
    failures++;
    printf("FAIL %s\n  got:\n", name);
    for (const std::string& s : got) printf("    %s\n", s.c_str());
    printf("  want:\n");
    for (const std::string& s : want) printf("    %s\n", s.c_str());
}

const uint16_t MOVES_L_READ[] = {0x0e90, 0x1000};  // MOVES.L (A0),D1
const uint16_t MOVES_L_WRITE[] = {0x0e90, 0x1800}; // MOVES.L D1,(A0)
Log movesRead(Rig& r, uint32_t la) {
    r.reg(true, 0, la);
    return r.run({MOVES_L_READ[0], MOVES_L_READ[1]});
}
Log movesWrite(Rig& r, uint32_t la, uint32_t v) {
    r.reg(true, 0, la);
    r.reg(false, 1, v);
    return r.run({MOVES_L_WRITE[0], MOVES_L_WRITE[1]});
}

// A root pointer: L/U, LIMIT, DT and the table address
uint64_t root(bool lower, uint32_t limit, int dt, uint32_t table) {
    return (uint64_t)((lower ? 0x80000000u : 0) | limit << 16 | (uint32_t)dt) << 32 | table;
}
const uint32_t NO_LIMIT = 0x7fff;

// TC: E, SRE, FCL, PS, IS, TIA to TID
uint32_t tcOf(bool sre, bool fcl, int ps, int is, int tia, int tib, int tic = 0, int tid = 0) {
    return 0x80000000u | (sre ? 0x02000000u : 0) | (fcl ? 0x01000000u : 0) | (uint32_t)ps << 20 | (uint32_t)is << 16 |
           (uint32_t)tia << 12 | (uint32_t)tib << 8 | (uint32_t)tic << 4 | (uint32_t)tid;
}

// ---- TT0 / TT1 (UM30 9-16, 9-17, 9-57 to 9-59) ----
// The tables map every address 2 MB up (a root pointer with DT = 1, UM30 9-53): a transparent access goes to the
// logical address, a translated one 2 MB up, after a table search that reads nothing (no Bus calls).
void transparentTranslation() {
    const uint64_t up = root(false, NO_LIMIT, 1, 0x00200000);
    const uint32_t tc = tcOf(false, false, 12, 0, 10, 10);
    const uint32_t la = 0x50000010, moved = 0x50200010;
    struct Case {
        const char* name;
        uint32_t tt1;
        int fc;
        bool write;
        bool transparent;
    } cases[] = {
        {"E = 0", 0x50000210, 1, false, false},
        {"read, R/W = 1, FC 1", 0x50008210, 1, false, true},
        {"write, R/W = 1", 0x50008210, 1, true, false},
        {"write, R/W = 0", 0x50008010, 1, true, true},
        {"read, R/W = 0", 0x50008010, 1, false, false},
        {"write, RWM = 1", 0x50008110, 1, true, true},
        {"read, RWM = 1", 0x50008110, 1, false, true},
        {"another A31-A24", 0x51008110, 1, false, false},
        {"another A31-A24, masked", 0x51018110, 1, false, true},
        {"another FC", 0x50008110, 2, false, false},
        {"another FC, masked", 0x50008113, 2, false, true},
    };
    for (const Case& c : cases) {
        Rig r;
        CHECK(r.mmu(tc, up, 0x7fff000100000000ull, SYSTEM_TT, c.tt1), "%s: setMmuRegisters", c.name);
        r.spaces(c.fc, c.fc);
        const uint32_t pa = c.transparent ? la : moved;
        Log want;
        want.push_back(call(c.write ? "w32" : "r32", pa, c.write ? 0x12345678 : 0, c.fc));
        same(c.name, c.write ? movesWrite(r, la, 0x12345678) : movesRead(r, la), want);
    }
    // The same in TT0 (with the system spaces in TT1)
    {
        Rig r;
        CHECK(r.mmu(tc, up, 0x7fff000100000000ull, 0x50008110, SYSTEM_TT), "TT0");
        r.spaces(1, 1);
        same("TT0", movesRead(r, la), {r32(la, 0, 1)});
    }
    // TC.E = 0: as it is, with or without a TTx enabled
    {
        Rig r;
        CHECK(r.mmu(tc & ~0x80000000u, up, 0x7fff000100000000ull, SYSTEM_TT, 0x60008110), "E = 0");
        r.spaces(1, 1);
        same("TC.E = 0, TT1 not matching", movesRead(r, la), {r32(la, 0, 1)});
        CHECK(r.mmu(tc & ~0x80000000u, up, 0x7fff000100000000ull, 0, 0), "nothing enabled");
        same("TC.E = 0, no TTx", movesRead(r, la), {r32(la, 0, 1)});
    }
    // Read-modify-write: TAS matches only with RWM = 1, whatever R/W says; inside its lock, the table search makes no
    // lock calls of its own
    for (uint32_t tt1 : {0x50008250u, 0x50008050u, 0x50008150u}) {
        Rig r;
        CHECK(r.mmu(tc, up, 0x7fff000100000000ull, SYSTEM_TT, tt1), "TAS");
        r.reg(true, 0, la);
        const uint32_t pa = (tt1 & 0x100) ? la : moved;
        same("TAS and RWM", r.run({0x4ad0}),
             {LOCK, call("tasr", pa, 0, 5), call("tasw", pa, 0x80, 5), UNLOCK});
    }
    // The same for CAS, whose cycles are the ordinary read and write inside the lock: its write cycle is part of the
    // read-modify-write, so R/W = 0 (writes) with RWM = 0 does not match it either
    for (uint32_t tt1 : {0x50008250u, 0x50008050u, 0x50008150u}) {
        Rig r;
        CHECK(r.mmu(tc, up, 0x7fff000100000000ull, SYSTEM_TT, tt1), "CAS");
        r.reg(false, 2, 0);          // Dc: equal to the operand
        r.reg(false, 3, 0x55667788); // Du
        r.reg(true, 0, la);
        const uint32_t pa = (tt1 & 0x100) ? la : moved;
        same("CAS and RWM", r.run({0x0ed0, 0x00c2}), {LOCK, r32(pa, 0, 5), w32(pa, 0x55667788, 5), UNLOCK});
    }
}

// ---- Root pointer with DT = 1: physical = logical + table address; its limit on TIA (UM30 9-53) ----
void rootPage() {
    const uint32_t tc = tcOf(false, false, 12, 0, 10, 10);
    struct Case {
        bool lower;
        uint32_t limit;
        uint32_t la;
        bool fault;
    } cases[] = {
        {false, 0x100, 0x40000000, false}, // TIA index $100 <= $100
        {false, 0x100, 0x40400000, true},  // $101 > $100
        {true, 0x100, 0x40000000, false},  // $100 >= $100
        {true, 0x101, 0x40000000, true},   // $100 < $101
    };
    for (const Case& c : cases) {
        for (bool fcl : {false, true}) { // the limit applies with FCL too
            Rig r;
            CHECK(r.mmu(tcOf(false, fcl, 12, 0, 10, 10), root(c.lower, c.limit, 1, 0x00300000)), "root DT 1");
            Log got = movesRead(r, c.la + 0x124);
            if (c.fault) {
                same("root limit", withoutFrame(got), {});
                CHECK(r.faulted() && r.faultAddress() == c.la + 0x124, "root limit: bus error at the logical address");
            } else {
                same("root DT 1", got, {r32(c.la + 0x300124, 0)});
            }
        }
    }
    // Initial shift: the IS bits are added too (a choice, src/m68030_mmu.inc)
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 4, 8, 8), root(false, NO_LIMIT, 1, 0x00300000)), "IS 4");
        same("root DT 1 with IS", movesRead(r, 0x40000044), {r32(0x40300044, 0)});
    }
    // Table address bits below the page size are not used: the entry holds a page frame (a choice,
    // src/m68030_mmu.inc)
    {
        Rig r;
        CHECK(r.mmu(tc, root(false, NO_LIMIT, 1, 0x00200f00)), "unaligned");
        same("root DT 1, table address not page aligned", movesRead(r, 0x40000234), {r32(0x40200234, 0)});
    }
    // The zero CPU root pointer of a change of model (DT = 0) with TC enabled: no search, B
    {
        Rig r;
        CHECK(r.mmu(tc, 0), "CRP 0 kept");
        same("root DT 0", withoutFrame(movesRead(r, 0x40000234)), {});
        CHECK(r.faulted() && r.faultAddress() == 0x40000234, "root DT 0: bus error");
    }
}

// ---- Short tables: PS 4 KB, TIA 10, TIB 10; root at $10000 ----
// la $40801234: A index $102, B index $001, offset $234
struct ShortTables {
    Rig r;
    static const uint32_t ROOT = 0x10000, B = 0x11000;
    static const uint32_t LA = 0x40801234;
    ShortTables(uint32_t page = 0x00222001) {
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ROOT)), "short tables");
        r.bus.put(ROOT + 0x102 * 4, 4, B | 2);
        r.bus.put(B + 1 * 4, 4, page);
    }
};

void shortTables() {
    // A write: U in the table descriptor, U and M in the page descriptor, then the access (UM30 9-32, figure 9-29)
    {
        ShortTables t;
        same("write", movesWrite(t.r, ShortTables::LA, 0xcafef00d),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              UNLOCK, w32(0x222234, 0xcafef00d)});
        same("write, ATC hit", movesWrite(t.r, ShortTables::LA, 1), {w32(0x222234, 1)});
        same("read, ATC hit", movesRead(t.r, ShortTables::LA + 0x100), {r32(0x222334, 0)});
        same("other page of the table", withoutFrame(movesRead(t.r, ShortTables::LA - 0x1000)),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11000, 0), UNLOCK});
        CHECK(t.r.faulted() && t.r.faultAddress() == ShortTables::LA - 0x1000, "invalid descriptor: bus error");
    }
    // A read sets U only; a later write searches again to set M (UM30 9-19)
    {
        ShortTables t;
        same("read", movesRead(t.r, ShortTables::LA),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222009),
              UNLOCK, r32(0x222234, 0)});
        same("write after a read", movesWrite(t.r, ShortTables::LA, 2),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222009), w32(0x11004, 0x222019), UNLOCK, w32(0x222234, 2)});
    }
    // U and M already set: nothing is written back
    {
        ShortTables t(0x00222019);
        t.r.bus.put(ShortTables::ROOT + 0x102 * 4, 4, ShortTables::B | 0xa);
        same("U and M set", movesWrite(t.r, ShortTables::LA, 3),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222019), UNLOCK, w32(0x222234, 3)});
    }
    // WP in the page descriptor: no M; a write takes a bus error at once, without a search (UM30 9-19)
    {
        ShortTables t(0x00222005);
        same("read of a WP page", movesRead(t.r, ShortTables::LA),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222005), w32(0x11004, 0x22200d),
              UNLOCK, r32(0x222234, 0)});
        same("write to a WP page", withoutFrame(movesWrite(t.r, ShortTables::LA, 4)), {});
        CHECK(t.r.faulted() && t.r.faultAddress() == ShortTables::LA, "WP: bus error");
    }
    // WP in the table descriptor protects the page; M is not set (UM30 9-21, 9-22)
    {
        ShortTables t;
        t.r.bus.put(ShortTables::ROOT + 0x102 * 4, 4, ShortTables::B | 6);
        same("write under a WP table", withoutFrame(movesWrite(t.r, ShortTables::LA, 5)),
             {LOCK, r32(0x10408, 0x11006), w32(0x10408, 0x1100e), r32(0x11004, 0x222001), w32(0x11004, 0x222009),
              UNLOCK});
        CHECK(t.r.faulted(), "WP table: bus error");
    }
    // Cpu::busError() during the search ends it: the entry gets B, the bus error is taken on the retry (UM30 9-32)
    {
        ShortTables t;
        t.r.bus.berrAt = 0x11004;
        same("bus error in the search", withoutFrame(movesRead(t.r, ShortTables::LA)),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), call("berr", 0x11004, 0, 5), UNLOCK});
        CHECK(t.r.faulted() && t.r.faultAddress() == ShortTables::LA, "bus error in the search: at the logical address");
        // The entry keeps B until it is flushed
        same("entry with B", withoutFrame(movesRead(t.r, ShortTables::LA)), {});
        CHECK(t.r.faulted(), "entry with B: bus error");
    }
    // Cpu::busError() at the write of U and M ends the search the same way; after a flush the search runs again
    {
        ShortTables t;
        t.r.bus.put(ShortTables::ROOT + 0x102 * 4, 4, ShortTables::B | 0xa); // U set: no write there
        t.r.bus.berrAt = 0x11004;
        t.r.bus.berrOnWriteOnly = true;
        same("bus error at the write of U and M", withoutFrame(movesWrite(t.r, ShortTables::LA, 6)),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222001), call("berr", 0x11004, 0, 5), UNLOCK});
        CHECK(t.r.faulted() && t.r.faultAddress() == ShortTables::LA, "bus error at the write: logical address");
        t.r.bus.berrOnWriteOnly = false;
        same("its entry has B", withoutFrame(movesWrite(t.r, ShortTables::LA, 6)), {});
        CHECK(t.r.faulted(), "entry with B after a write fault");
        CHECK(t.r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT)), "flush");
        same("after a flush", movesWrite(t.r, ShortTables::LA, 6),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019), UNLOCK,
              w32(0x222234, 6)});
    }
    // An operand across two pages: each bus cycle is translated, the second page searched between the cycles
    {
        ShortTables t;
        t.r.bus.put(ShortTables::B + 2 * 4, 4, 0x00555001);
        same("across pages", movesWrite(t.r, 0x40801ffe, 0x11223344),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              UNLOCK, call("w16", 0x222ffe, 0x1122, 5), LOCK, r32(0x10408, 0x1100a), r32(0x11008, 0x555001),
              w32(0x11008, 0x555019), UNLOCK, call("w16", 0x555000, 0x3344, 5)});
    }
    // An instruction fetch is translated like a data access (FC 6 supervisor program, which TT0 maps only below 16 MB)
    {
        ShortTables t;
        // TT0: FC 5 below 16 MB (vectors, stack), TT1: FC 6 below 16 MB (the code at $1000 and the handler)
        CHECK(t.r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT),
                      root(false, NO_LIMIT, 1, 0), 0x00008150, 0x00008160),
              "program translated");
        t.r.bus.put(0x222234, 2, 0x7205); // MOVEQ #5,D1
        t.r.bus.put(0x222236, 2, 0x4e71);
        m68k::Registers regs;
        t.r.cpu.getRegisters(regs);
        regs.pc = ShortTables::LA - 4;
        regs.prefetch[0] = 0x4e71;
        regs.prefetch[1] = 0x4e71;
        t.r.cpu.setRegisters(regs);
        t.r.cpu.step(); // NOP; the prefetch of the long word at LA searches the tables with FC 6
        t.r.cpu.step(); // NOP
        t.r.cpu.step(); // MOVEQ
        CHECK(t.r.d(1) == 5, "fetched through the tables: D1 = %x", t.r.d(1));
    }
}

// ---- Four levels, short descriptors: PS 256, TIA..TID 6 ----
void fourLevels() {
    Rig r;
    CHECK(r.mmu(tcOf(false, false, 8, 0, 6, 6, 6, 6), root(false, NO_LIMIT, 2, 0x10000)), "four levels");
    // la $c1041804: indexes $30, $10, $10, $18; offset $04
    r.bus.put(0x10000 + 0x30 * 4, 4, 0x11002);
    r.bus.put(0x11000 + 0x10 * 4, 4, 0x12002);
    r.bus.put(0x12000 + 0x10 * 4, 4, 0x13002);
    r.bus.put(0x13000 + 0x18 * 4, 4, 0x00777701);
    same("four levels", movesRead(r, 0xc1041804),
         {LOCK, r32(0x100c0, 0x11002), w32(0x100c0, 0x1100a), r32(0x11040, 0x12002), w32(0x11040, 0x1200a),
          r32(0x12040, 0x13002), w32(0x12040, 0x1300a), r32(0x13060, 0x777701), w32(0x13060, 0x777709), UNLOCK,
          r32(0x777704, 0)});
}

// ---- Long descriptors: limits, S, function code lookup, SRE ----
// PS 4 KB, IS 4, TIA 8, TIB 8; la $0a345678: A index $a3, B index $45, offset $678
void longTables() {
    const uint32_t la = 0x0a345678;
    // Function code lookup with the CPU root pointer: FC level at $10000 (long), A table at $12000 (long)
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, true, 12, 4, 8, 8), root(true, 0x7fff, 3, 0x10000)), "FCL"); // root limit unused
        r.spaces(1, 1);
        r.bus.put(0x10008, 4, 0x00107c03); // FC 1: upper limit $10 on TIA
        r.bus.put(0x1000c, 4, 0x00012000);
        same("FC level limit", withoutFrame(movesRead(r, la)),
             {LOCK, r32(0x10008, 0x00107c03), r32(0x1000c, 0x12000), w32(0x10008, 0x00107c0b), UNLOCK});
        CHECK(r.faulted() && r.faultAddress() == la, "FC level limit: bus error");
    }
    // A long table descriptor with S = 1 at level A: a user access sets no U from there on and gets B; the page
    // descriptor below is still read (UM30 9-21, figure 9-25). No U in the descriptor with S = 1 is a choice (figure
    // 9-29 can be read as setting it; README, the table search)
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, true, 12, 4, 8, 8), root(false, NO_LIMIT, 3, 0x10000)), "S");
        r.bus.put(0x10008, 4, 0x7fff7c03); // FC 1
        r.bus.put(0x1000c, 4, 0x00012000);
        r.bus.put(0x10028, 4, 0x7fff7c03); // FC 5
        r.bus.put(0x1002c, 4, 0x00012000);
        r.bus.put(0x12000 + 0xa3 * 8, 4, 0x7fff7d02); // S, short page table at $13000
        r.bus.put(0x12000 + 0xa3 * 8 + 4, 4, 0x00013000);
        r.bus.put(0x13000 + 0x45 * 4, 4, 0x00444001);
        r.spaces(1, 1);
        same("user access under S", withoutFrame(movesRead(r, la)),
             {LOCK, r32(0x10008, 0x7fff7c03), r32(0x1000c, 0x12000), w32(0x10008, 0x7fff7c0b), r32(0x12518, 0x7fff7d02),
              r32(0x1251c, 0x13000), r32(0x13114, 0x444001), UNLOCK});
        CHECK(r.faulted(), "S: bus error");
        r.spaces(5, 5);
        same("supervisor access under S", movesWrite(r, la, 7),
             {LOCK, r32(0x10028, 0x7fff7c03), r32(0x1002c, 0x12000), w32(0x10028, 0x7fff7c0b), r32(0x12518, 0x7fff7d02),
              r32(0x1251c, 0x13000), w32(0x12518, 0x7fff7d0a), r32(0x13114, 0x444001), w32(0x13114, 0x444019), UNLOCK,
              w32(0x444678, 7)});
    }
    // S in a long page descriptor itself: no U, B (a choice: its own S counts, src/m68030_mmu.inc)
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 4, 8, 8), root(false, NO_LIMIT, 3, 0x10000)), "S page");
        r.bus.put(0x10000 + 0xa3 * 8, 4, 0x7fff7c03); // long table at $12000
        r.bus.put(0x10000 + 0xa3 * 8 + 4, 4, 0x12000);
        r.bus.put(0x12000 + 0x45 * 8, 4, 0x0000fd01); // S, page
        r.bus.put(0x12000 + 0x45 * 8 + 4, 4, 0x00444000);
        r.spaces(2, 2);
        same("user access to an S page", withoutFrame(movesRead(r, la)),
             {LOCK, r32(0x10518, 0x7fff7c03), r32(0x1051c, 0x12000), w32(0x10518, 0x7fff7c0b), r32(0x12228, 0xfd01),
              r32(0x1222c, 0x444000), UNLOCK});
        CHECK(r.faulted(), "S page: bus error");
        r.spaces(1, 1); // a user write: no M either
        same("user write to an S page", withoutFrame(movesWrite(r, la, 8)),
             {LOCK, r32(0x10518, 0x7fff7c0b), r32(0x1051c, 0x12000), r32(0x12228, 0xfd01), r32(0x1222c, 0x444000),
              UNLOCK});
        CHECK(r.faulted(), "S page, write: bus error");
    }
    // Limits of a long table descriptor on the next index, upper and lower; without FCL the root's limit on TIA
    struct Limit {
        uint64_t root;
        uint32_t a;
        bool fault;
    } limits[] = {
        {root(false, 0xa2, 3, 0x10000), 0x7fff7c03, true},  // root: $a3 > $a2
        {root(true, 0xa4, 3, 0x10000), 0x7fff7c03, true},   // root: $a3 < $a4
        {root(true, 0xa3, 3, 0x10000), 0x00457c03, false},  // root $a3 >= $a3; A: $45 <= $45
        {root(false, NO_LIMIT, 3, 0x10000), 0x00447c03, true},  // A: $45 > $44
        {root(false, NO_LIMIT, 3, 0x10000), 0x80467c03, true},  // A: $45 < $46
        {root(false, NO_LIMIT, 3, 0x10000), 0x80457c03, false}, // A: $45 >= $45
    };
    for (const Limit& l : limits) {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 4, 8, 8), l.root), "limits");
        r.bus.put(0x10000 + 0xa3 * 8, 4, l.a);
        r.bus.put(0x10000 + 0xa3 * 8 + 4, 4, 0x12000);
        r.bus.put(0x12000 + 0x45 * 8, 4, 0x0000fc09); // U already set
        r.bus.put(0x12000 + 0x45 * 8 + 4, 4, 0x00444000);
        Log got = withoutFrame(movesRead(r, la));
        CHECK(r.faulted() == l.fault, "limit %08x: fault %d", l.a, (int)r.faulted());
        if (!l.fault) {
            same("within the limits", got,
                 {LOCK, r32(0x10518, l.a), r32(0x1051c, 0x12000), w32(0x10518, l.a | 8), r32(0x12228, 0xfc09),
                  r32(0x1222c, 0x444000), UNLOCK, r32(0x444678, 0)});
        }
    }
    // The supervisor root pointer for FC 5 with SRE, the CPU root pointer without it (UM30 table 9-2)
    for (bool sre : {false, true}) {
        Rig r;
        CHECK(r.mmu(tcOf(sre, false, 12, 4, 8, 8), root(false, NO_LIMIT, 1, 0x00100000),
                    root(false, NO_LIMIT, 1, 0x00200000)),
              "SRE");
        r.spaces(5, 5);
        same("SRE", movesRead(r, la), {r32(la + (sre ? 0x200000 : 0x100000), 0)});
        r.spaces(1, 1);
        same("SRE, user", movesRead(r, la), {r32(la + 0x100000, 0, 1)});
    }
}

// ---- Early termination (UM30 9-33, 9-34) ----
void earlyTermination() {
    // Short, at level A: page address + the B index and the offset. PS 4 KB, TIA 10, TIB 10: la $40801234
    {
        ShortTables t;
        t.r.bus.put(ShortTables::ROOT + 0x102 * 4, 4, 0x00600001);
        same("early, short", movesRead(t.r, ShortTables::LA),
             {LOCK, r32(0x10408, 0x600001), w32(0x10408, 0x600009), UNLOCK, r32(0x601234, 0)});
    }
    // Long, at level A, with its limit on the B index (UM30 9-22); IS 4, TIA 8, TIB 8: la $0a345678 (B index $45)
    for (uint32_t status : {0x80457c01u, 0x80467c01u, 0x00447c01u}) {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 4, 8, 8), root(false, NO_LIMIT, 3, 0x10000)), "early long");
        r.bus.put(0x10000 + 0xa3 * 8, 4, status);
        r.bus.put(0x10000 + 0xa3 * 8 + 4, 4, 0x00600000);
        const bool fault = status != 0x80457c01u;
        Log got = withoutFrame(movesRead(r, 0x5a345678));
        Log want = {LOCK, r32(0x10518, status), r32(0x1051c, 0x600000), w32(0x10518, status | 8), UNLOCK};
        // The IS bits stay (a choice: UM30 9-34; 9-33 and 9-10 can be read as clearing them; README, the table search)
        if (!fault) want.push_back(r32(0x50645678, 0));
        same("early, long", got, want);
        CHECK(r.faulted() == fault, "early long %08x: fault", status);
    }
    // At the function code level (long, its limit on TIA: a choice, src/m68030_mmu.inc)
    for (uint32_t status : {0x00a37c01u, 0x00a27c01u}) {
        Rig r;
        CHECK(r.mmu(tcOf(false, true, 12, 4, 8, 8), root(false, NO_LIMIT, 3, 0x10000)), "early FC");
        r.spaces(1, 1);
        r.bus.put(0x10008, 4, status);
        r.bus.put(0x1000c, 4, 0x00600000);
        Log want = {LOCK, r32(0x10008, status), r32(0x1000c, 0x600000), w32(0x10008, status | 8), UNLOCK};
        if (status == 0x00a37c01u) want.push_back(r32(0x0a945678, 0, 1));
        same("early at the FC level", withoutFrame(movesRead(r, 0x0a345678)), want);
    }
}

// ---- Indirect descriptors (UM30 9-27, 9-34, 9-37) ----
void indirect() {
    // PS 256, TIA 12, TIB 12; la $12345678: A index $123, B index $456, offset $78
    struct Case {
        const char* name;
        uint32_t a;       // the level A descriptor: a table of short (2) or long (3) descriptors at $14000
        uint32_t b[2];    // the indirect descriptor (one or two long words)
        uint32_t page[2]; // the page descriptor it points to
        bool fault;
    } cases[] = {
        {"short to short", 0x14002, {0x00150002, 0}, {0x00777041, 0}, false},
        {"short to long", 0x14002, {0x00150003, 0}, {0x0000fc01, 0x00777000}, false},
        {"long to short", 0x14003, {0x00000002, 0x00150000}, {0x00777041, 0}, false},
        {"to an invalid descriptor", 0x14002, {0x00150002, 0}, {0x00777040, 0}, true},
        {"to a table descriptor", 0x14002, {0x00150002, 0}, {0x00777042, 0}, true},
    };
    for (const Case& c : cases) {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 8, 0, 12, 12), root(false, NO_LIMIT, 2, 0x10000)), "indirect");
        r.bus.put(0x10000 + 0x123 * 4, 4, c.a);
        const bool longB = (c.a & 3) == 3, longPage = (c.b[0] & 3) == 3;
        const uint32_t pb = 0x14000 + 0x456 * (longB ? 8 : 4);
        r.bus.put(pb, 4, c.b[0]);
        r.bus.put(pb + 4, 4, c.b[1]);
        r.bus.put(0x150000, 4, c.page[0]);
        r.bus.put(0x150004, 4, c.page[1]);
        Log want = {LOCK, r32(0x1048c, c.a), w32(0x1048c, c.a | 8), r32(pb, c.b[0])};
        if (longB) want.push_back(r32(pb + 4, c.b[1]));
        want.push_back(r32(0x150000, c.page[0]));
        if (longPage) want.push_back(r32(0x150004, c.page[1]));
        if (!c.fault) want.push_back(w32(0x150000, c.page[0] | 0x18)); // the indirect descriptor is not written
        want.push_back(UNLOCK);
        if (!c.fault) want.push_back(w32(0x777078, 9));
        same(c.name, withoutFrame(movesWrite(r, 0x12345678, 9)), want);
        CHECK(r.faulted() == c.fault, "%s: fault", c.name);
    }
}

// ---- TAS, CAS and CAS2 on pages not in the ATC: a search inside the lock, M set (UM30 8-7, 9-4, 9-15) ----
void readModifyWrite() {
    {
        ShortTables t;
        t.r.reg(false, 2, 0);          // Dc
        t.r.reg(false, 3, 0x55667788); // Du
        t.r.reg(true, 0, ShortTables::LA);
        same("CAS", t.r.run({0x0ed0, 0x00c2}),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              r32(0x222234, 0), w32(0x222234, 0x55667788), UNLOCK});
    }
    {
        ShortTables t;
        t.r.bus.put(ShortTables::B + 2 * 4, 4, 0x00555001);
        t.r.reg(false, 2, 0);
        t.r.reg(false, 4, 0);
        t.r.reg(false, 3, 1);
        t.r.reg(false, 5, 2);
        t.r.reg(true, 0, ShortTables::LA);
        t.r.reg(true, 1, ShortTables::LA + 0x1000);
        same("CAS2", t.r.run({0x0efc, 0x80c2, 0x9144}),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              r32(0x222234, 0), r32(0x10408, 0x1100a), r32(0x11008, 0x555001), w32(0x11008, 0x555019),
              r32(0x555234, 0), w32(0x222234, 1), w32(0x555234, 2), UNLOCK});
    }
    // Cpu::busError() in the search for the second operand of CAS2: B, a bus error at its logical address, one pair
    // of lock calls; the entry keeps B until a flush
    {
        ShortTables t;
        t.r.bus.put(ShortTables::B + 2 * 4, 4, 0x00555001);
        t.r.bus.berrAt = 0x11008;
        t.r.reg(false, 2, 0);
        t.r.reg(false, 4, 0);
        t.r.reg(false, 3, 1);
        t.r.reg(false, 5, 2);
        t.r.reg(true, 0, ShortTables::LA);
        t.r.reg(true, 1, ShortTables::LA + 0x1000);
        same("CAS2, bus error in the second search", withoutFrame(t.r.run({0x0efc, 0x80c2, 0x9144})),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              r32(0x222234, 0), r32(0x10408, 0x1100a), call("berr", 0x11008, 0, 5), UNLOCK});
        CHECK(t.r.faulted() && t.r.faultAddress() == ShortTables::LA + 0x1000, "CAS2: bus error at operand 2");
        t.r.reg(true, 0, ShortTables::LA);
        t.r.reg(true, 1, ShortTables::LA + 0x1000);
        same("CAS2, operand 2 with B", withoutFrame(t.r.run({0x0efc, 0x80c2, 0x9144})),
             {LOCK, r32(0x222234, 0), UNLOCK});
        CHECK(t.r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT)), "flush");
        t.r.reg(true, 0, ShortTables::LA);
        t.r.reg(true, 1, ShortTables::LA + 0x1000);
        same("CAS2 after a flush", t.r.run({0x0efc, 0x80c2, 0x9144}),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222019), r32(0x222234, 0), r32(0x10408, 0x1100a),
              r32(0x11008, 0x555001), w32(0x11008, 0x555019), r32(0x555234, 0), w32(0x222234, 1), w32(0x555234, 2),
              UNLOCK});
    }
    // A read-modify-write on a WP page: a bus error at the read, and the lock is released
    {
        ShortTables t(0x00222005);
        t.r.reg(true, 0, ShortTables::LA);
        same("TAS on a WP page", withoutFrame(t.r.run({0x4ad0})),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222005), w32(0x11004, 0x22200d),
              UNLOCK});
        CHECK(t.r.faulted(), "TAS on a WP page: bus error");
    }
}

// ---- The ATC: 22 entries, an invalid one first; then yac68k's replacement (src/m68030_mmu.inc) ----
void atc() {
    ShortTables t;
    for (uint32_t i = 0; i < 32; i++) t.r.bus.put(ShortTables::B + i * 4, 4, (0x00300000 + i * 0x1000) | 9);
    const uint32_t base = 0x40800000;
    auto searched = [&](uint32_t page) {
        Log l = movesRead(t.r, base + page * 0x1000);
        return !l.empty() && l[0] == LOCK;
    };
    for (uint32_t i = 0; i < 22; i++) CHECK(searched(i), "page %u: search", i);
    for (uint32_t i = 0; i < 22; i++) CHECK(!searched(i), "page %u: hit", i);
    // All entries valid and used: the pointer clears every history bit and comes back to entry 0, page 0
    CHECK(searched(22), "page 22: search");
    // Page 1 used again: the next search skips entry 1 (clearing its bit) and replaces entry 2, page 2. Round-robin
    // would replace page 1
    CHECK(!searched(1), "page 1: hit");
    CHECK(searched(0), "page 0: replaced by page 22");
    CHECK(!searched(1), "page 1: kept");
    CHECK(searched(2), "page 2: replaced by page 0");
    // setMmuRegisters() flushes it (UM30 9-61)
    CHECK(t.r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT)), "flush");
    CHECK(searched(2), "after a flush: search");
    // (A change of model flushes it too, but cannot be seen here: it clears the registers, and setMmuRegisters(),
    // which flushes, enables translation again. pmmu_cases_test sees it with PMOVE FD = 1 and PTEST)
    // Entries per function code: the same page in another space is another entry
    t.r.spaces(1, 1);
    CHECK(searched(2), "FC 1: search");
}

// ---- The time of a table search, on top of the instruction: the formula of UM30 11-54 / 11-55 (README) ----
void searchTime() {
    enum { READ, FAULT, PREFETCH };
    for (int kind : {READ, FAULT, PREFETCH}) {
        static const char* const names[] = {"time: read", "time: a search that ends in a bus error", "time: prefetch"};
        // TIA $100, TIB 0. JSR reads the first word of its target before the push and the second one after it, so that
        // the target at the end of a page has a search before the push and one after it
        const uint32_t la = kind == PREFETCH ? 0x40000ffe : 0x40000010;
        Rig r;
        r.bus.put(0x11004, 4, 0x00201009);                      // TIB 1
        r.bus.put(0x10400, 4, 0x0001100a);                      // short table, U set: no write in the search
        r.bus.put(0x11000, 4, kind == FAULT ? 0 : 0x00200009u); // the page, U set, or invalid
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, 0x10000)), "%s", names[kind]);
        unsigned long long clocks[2];
        int overlap[2];
        for (int hit = 0; hit < 2; hit++) {
            r.run({0x4e71}); // no overlap from the instruction before
            r.reg(true, 0, la);
            const unsigned long long before = (unsigned long long)r.cpu.cycles();
            const Log log = kind == PREFETCH ? r.run({0x4e90}) : r.run({0x2210}); // JSR (A0), MOVE.L (A0),D1
            clocks[hit] = (unsigned long long)r.cpu.cycles() - before;
            bool searched = false;
            for (const std::string& s : log) searched = searched || s == r32(0x10400, 0x0001100a);
            CHECK(searched == !hit, "%s: search in run %d", names[kind], hit);
            CHECK(r.faulted() == (kind == FAULT), "%s: bus error in run %d", names[kind], hit);
            m68k::CpuState st;
            r.cpu.saveState(st);
            overlap[hit] = st.overlap;
        }
        // 7 + 8 + 8, and two short descriptors of 3 + bus each, where bus is 3: the cycles are asynchronous (the default
        // bus class; UM30 7-28). The prefetch has two searches
        const unsigned long long search = (kind == PREFETCH ? 2 : 1) * (7 + 8 + 8 + 2 * (3 + 3));
        CHECK(clocks[0] == clocks[1] + search, "%s: %llu clocks, without the search %llu", names[kind], clocks[0],
              clocks[1]);
        // The search after the push ends the write: JSR's tail 0 without the wait state of its push (UM30 11-19
        // rule 3a adds it only when the write is the instruction's last bus activity)
        if (kind == PREFETCH)
            CHECK(overlap[0] == 0 && overlap[1] == 1, "%s: overlap %d, %d", names[kind], overlap[0], overlap[1]);
    }
}

} // namespace

int main() {
    {
        Rig r;
        if (!r.ok) {
            printf("SKIP: no MC68030 in this build\n");
            return 0;
        }
    }
    transparentTranslation();
    rootPage();
    shortTables();
    fourLevels();
    longTables();
    earlyTermination();
    indirect();
    readModifyWrite();
    atc();
    searchTime();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("translation_test: all passed\n");
    return 0;
}
