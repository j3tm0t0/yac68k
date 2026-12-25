// The instruction and data caches of the MC68060 (M14.9), written from the M68060 User's Manual (UM60) section 5 and
// sections 5 and 6 of the M14 design (issue #18), without reading the core.
//
// 1. Table 5-3 (data cache) row by row, in copyback (C) and writethrough (W) mode: the calls of the Bus, their order
//    and values. Whether a line is in the cache is probed with a read under NAD, which does not allocate (UM60 5-5):
//    no call is a hit.
// 2. Table 5-2 (instruction cache) row by row.
// 3. The bits of CACR (UM60 5-5, 5-6): EDC, NAD, NAI, FOC, DPI, EBC, CABC, CUBC, and what reset does to the caches.
// 4. CINV and CPUSH with their scopes, MOVE16, and the accesses with rules of their own (UM60 5-4, 5-8, 5-9):
//    cache-inhibited accesses that hit, TAS, exception stacking and vector fetches, CDIS.
// 5. Random accesses against a small model of the data cache written here.
// 6. Access errors with the caches and buffers: buffered writes (SBE), pushes (PBE), precise writes, line reads,
//    several in one instruction (UM60 8-21 to 8-28, design section 6).
// 7. BUSCR.L, FIC, hasDirtyCacheLines() and loadState().
// 8. cacheSnoopRead() and cacheSnoopWrite() on every part of both caches (choice: as on the 68040, with whole lines).
//
// Memory: four banks of 64 KB, chosen by address bits 25-24. Bank 0 has the program, the vectors and the stack, in the
// default mode of TCR (DCO = 0: writethrough, UM60 4-5). Banks 1 and 2 have their mode from DTT0 and DTT1.
//
// Choices of the design or of this test (a check of one says "(choice)"):
// - A line read is four read32() calls from the long word of the first byte needed, in wrap order (UM60 5-12).
// - A push is four write32() calls from the base of the line up (design: one dirty bit per line, whole lines).
// - A replacement pushes after the new line was read (UM60 5-13, 5-14: the push buffer).
// - Which line of a full set is replaced is not checked, only that it is one of the four.
// - setModel() to another model and back gives empty caches, as on the 68040.
// - A read or write that does not allocate (NAD, EDC = 0) makes the bus cycles of the operand, as a cache-inhibited one.
// - FOC: 64 sets, address bits 9-4 (design section 4).
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <string>
#include <vector>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;
const char* title = "";
int printedHere = 0;
const char* printedTitle = nullptr;

bool report() {
    failures++;
    if (printedTitle != title) printedTitle = title, printedHere = 0;
    return ++printedHere <= 6;
}
bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (report()) printf("  %s: %s: got %llx, want %llx\n", title, what, got, want);
    return false;
}
bool expect(const char* what, bool ok) {
    if (!ok && report()) printf("  %s: %s\n", title, what);
    return ok;
}
bool same(const char* what, const std::string& got, const std::string& want) {
    if (got == want) return true;
    if (report()) printf("  %s: %s:\n    got  %s\n    want %s\n", title, what, got.c_str(), want.c_str());
    return false;
}

// ---- Addresses ----

const uint32_t CODE = 0x2000, SSP = 0x8000, BANK1 = 0x01000000, BANK2 = 0x02000000;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }

// CACR (UM60 Figure 5-5)
const uint32_t EDC = 1u << 31, NAD = 1u << 30, ESB = 1u << 29, DPI = 1u << 28, FOC = 1u << 27, EBC = 1u << 23,
               CABC = 1u << 22, CUBC = 1u << 21, EIC = 1u << 15, NAI = 1u << 14, FIC = 1u << 13;
// Cache modes (UM60 4-5, 4-7)
enum Mode { WRITETHROUGH = 0, COPYBACK = 1, PRECISE = 2, IMPRECISE = 3 };

// ---- The Bus ----

struct Call {
    char kind; // 'r', 'w'
    int size;
    uint32_t addr, value;
    int fc;
    bool locked;
};

class Mem : public m68k::Bus {
public:
    uint8_t m[4][0x10000];
    std::vector<Call> log, fetched;
    bool locked = false;
    uint32_t inhibitLine = 1; // cacheInhibit() is true for the line at this address
    int asked = 0;

    uint8_t& at(uint32_t a) { return m[(a >> 24) & 3][a & 0xffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) at(a + (uint32_t)i) = (uint8_t)v;
    }
    // Data calls that fail once (Cpu::busError()): a read ('r') or write ('w') that includes the byte at addr
    struct Fail {
        char kind;
        uint32_t addr;
    };
    std::vector<Fail> fails;
    m68k::Cpu* cpu = nullptr;
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        ((fc & 3) == 2 ? fetched : log).push_back(Call{kind, size, a, v, fc, locked});
        if ((fc & 3) == 2) return;
        for (size_t i = 0; i < fails.size(); i++)
            if (fails[i].kind == kind && fails[i].addr - a < (uint32_t)size) {
                fails.erase(fails.begin() + (long)i);
                cpu->busError(a, kind == 'w', fc);
            }
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool on) override { locked = on; }
    bool cacheInhibit(uint32_t a, int) override { // TCI (UM60 5-12)
        asked++;
        return (a & ~15u) == inhibitLine;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);
m68k::M68060Unit unit;
m68k::M68060Fpu fpu;
m68k::Model model = m68k::Model::M68060; // main() runs all tests on the MC68LC060 and MC68EC060 too
Mode bankMode[4] = {WRITETHROUGH, WRITETHROUGH, WRITETHROUGH, WRITETHROUGH};

// The data calls as text: "r4 1000048 w4 1000040=12345678"; with values of writes
std::string text(const std::vector<Call>& calls) {
    std::string s;
    char b[64];
    for (const Call& c : calls) {
        if (c.kind == 'w') snprintf(b, sizeof b, "%sw%d %x=%x", s.empty() ? "" : " ", c.size, c.addr, c.value);
        else snprintf(b, sizeof b, "%sr%d %x", s.empty() ? "" : " ", c.size, c.addr);
        s += b;
    }
    return s;
}
std::string calls() { return text(mem.log); }
// The four read32() of a line read for the byte at a (choice: wrap order)
std::string lineRead(uint32_t a) {
    std::string s;
    char b[32];
    for (uint32_t i = 0; i < 16; i += 4) {
        snprintf(b, sizeof b, "%sr4 %x", i ? " " : "", (a & ~15u) | ((a + i) & 12));
        s += b;
    }
    return s;
}
// The four write32() of a push of the line at a with the values v (choice: from the base up)
std::string push(uint32_t a, const uint32_t* v) {
    std::string s;
    char b[48];
    for (uint32_t i = 0; i < 4; i++) {
        snprintf(b, sizeof b, "%sw4 %x=%x", i ? " " : "", (a & ~15u) + 4 * i, v[i]);
        s += b;
    }
    return s;
}
std::string join(const std::string& a, const std::string& b) { return a.empty() ? b : b.empty() ? a : a + " " + b; }

// ---- The CPU ----

void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
uint32_t cacr() {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    return c.cacr;
}
// Banks 1 and 2 by DTT0 and DTT1: base 31-24, E, S = 1x (both modes), CM (UM60 4-6, 4-7)
void setModes(Mode one, Mode two) {
    bankMode[1] = one;
    bankMode[2] = two;
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.dtt0 = 0x0100c000 | (uint32_t)one << 5;
    r.dtt1 = 0x0200c000 | (uint32_t)two << 5;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}
// Bank 0 and 3: the default mode of TCR (DCO, UM60 4-5)
void setDefault(Mode m) {
    bankMode[0] = bankMode[3] = m;
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.tc = (r.tc & ~0x300u) | (uint32_t)m << 8;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}
void setMode(uint32_t a, Mode m) { setModes((a >> 24 & 3) == 1 ? m : bankMode[1], (a >> 24 & 3) == 2 ? m : bankMode[2]); }

void emptyCaches() { // (choice)
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(model));
}

uint32_t pattern(uint32_t a) { return (a & 0xffff) * 0x01010101u ^ (a >> 24) * 0x11111111u; }

// Empty caches, both off; memory with a pattern; the vectors and handlers in bank 0
void fresh(const char* name) {
    title = name;
    mem.fails.clear();
    bankMode[0] = bankMode[3] = WRITETHROUGH;
    mem.inhibitLine = 1;
    mem.locked = false;
    emptyCaches();
    m68k::Control060Registers c6;
    cpu.getControl060Registers(c6);
    c6.buscr = 0;
    expect("setControl060Registers() refused", cpu.setControl060Registers(c6));
    for (uint32_t bank = 0; bank < 4; bank++)
        for (uint32_t a = 0; a < 0x10000; a += 4) mem.put(bank << 24 | a, 4, pattern(bank << 24 | a));
    for (int v = 0; v < 256; v++) {
        mem.put(4 * (uint32_t)v, 4, handler(v));
        mem.put(handler(v), 2, RTE);
        mem.put(handler(v) + 2, 2, NOP);
    }
    mem.put(0, 4, SSP);
    mem.put(4, 4, CODE);
    for (uint32_t a = CODE; a < CODE + 0x100; a += 2) mem.put(a, 2, NOP);
    m68k::Mmu060Registers r;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
    setModes(WRITETHROUGH, WRITETHROUGH);
    setCacr(0);
    mem.log.clear();
    mem.fetched.clear();
}

// One instruction at CODE in supervisor mode with A0, A1, D1 as given; the logs have its calls
m68k::Registers regs;
void run(std::initializer_list<uint16_t> words, uint32_t a0, uint32_t a1 = 0, uint32_t d1 = 0) {
    uint32_t a = CODE;
    for (uint16_t w : words) mem.put(a, 2, w), a += 2;
    mem.put(a, 2, NOP);
    mem.put(a + 2, 2, NOP);
    cpu.getRegisters(regs);
    regs.pc = CODE;
    regs.sr = 0x2700;
    regs.ssp = SSP;
    regs.a[0] = a0;
    regs.a[1] = a1;
    regs.d[1] = d1;
    regs.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    regs.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(regs);
    mem.log.clear();
    mem.fetched.clear();
    cpu.step();
    cpu.getRegisters(regs);
}
uint32_t readL(uint32_t a) { // MOVE.L (A0),D0
    run({0x2010}, a);
    return regs.d[0];
}
void writeL(uint32_t a, uint32_t v) { run({0x2081}, a, 0, v); } // MOVE.L D1,(A0)
void writeB(uint32_t a, uint8_t v) { run({0x1081}, a, 0, v); }  // MOVE.B D1,(A0)

// Whether the line of a is in the data cache: a read under NAD in copyback mode does not change the caches (UM60 5-5,
// Table 5-3 CV2, CD2). Its value too
bool cached(uint32_t a, uint32_t* value = nullptr) {
    const uint32_t c = cacr();
    const Mode m = bankMode[a >> 24 & 3];
    setMode(a, COPYBACK);
    setCacr(c | EDC | NAD);
    const uint32_t v = readL(a & ~3u);
    const bool hit = mem.log.empty();
    setCacr(c);
    setMode(a, m);
    if (value) *value = v;
    mem.log.clear();
    return hit;
}
// The data of the line of a in the cache, by probes; false if it is not there
bool lineData(uint32_t a, uint32_t* v) {
    for (uint32_t i = 0; i < 4; i++)
        if (!cached((a & ~15u) + 4 * i, &v[i])) return false;
    return true;
}

// CINV and CPUSH (UM60 5-6, PRM): cache 1 data, 2 instructions, 3 both; scope 1 line, 2 page, 3 all
void cinv(int cache, int scope, uint32_t a) { run({(uint16_t)(0xf400 | cache << 6 | scope << 3)}, a); }
void cpush(int cache, int scope, uint32_t a) { run({(uint16_t)(0xf420 | cache << 6 | scope << 3)}, a); }

// The line at a + way * $800 (the same set, another tag) for way 0 to 4
uint32_t way(uint32_t a, int w) { return a + 0x800u * (uint32_t)w; }

// ---- 1. Table 5-3 ----

const uint32_t A = BANK1 + 0x40; // set 4

void testReadMiss() {
    for (Mode m : {COPYBACK, WRITETHROUGH}) {
        fresh(m == COPYBACK ? "CI1: read miss, invalid" : "WI1: read miss, invalid");
        setMode(A, m);
        setCacr(EDC);
        check("the value", readL(A + 8), mem.get(A + 8, 4));
        same("a line read", calls(), lineRead(A + 8));
        readL(A + 8);
        same("then a hit", calls(), "");
        check("the line is valid", cached(A), true);

        // V1: a full set of valid lines; one of them is replaced, without a push
        title = m == COPYBACK ? "CV1: read miss, valid" : "WV1: read miss, valid";
        for (int w = 1; w < 4; w++) readL(way(A, w));
        readL(way(A, 4) + 4);
        same("a line read", calls(), lineRead(way(A, 4) + 4));
        int kept = 0;
        for (int w = 0; w < 4; w++) kept += cached(way(A, w));
        check("one of the four replaced", (unsigned)kept, 3);
        check("the new line is valid", cached(way(A, 4)), true);
    }
    // CD1: a full set of dirty lines: the new line is read, then the replaced one pushed, and the new one is valid
    fresh("CD1: read miss, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    uint32_t data[4][4];
    for (int w = 0; w < 4; w++) {
        readL(way(A, w));
        writeL(way(A, w) + 4, 0x10000000u * (uint32_t)(w + 1) + 0x1234);
        same("a write hit in copyback mode", calls(), "");
        for (uint32_t i = 0; i < 4; i++) data[w][i] = mem.get(way(A, w) + 4 * i, 4);
        data[w][1] = 0x10000000u * (uint32_t)(w + 1) + 0x1234;
    }
    readL(way(A, 4));
    int pushed = -1;
    for (int w = 0; w < 4; w++)
        if (calls() == join(lineRead(way(A, 4)), push(way(A, w), data[w]))) pushed = w;
    if (expect("the new line read, then one dirty line pushed", pushed >= 0)) {
        check("memory has the pushed data", mem.get(way(A, pushed) + 4, 4), data[pushed][1]);
        check("the pushed line is gone", cached(way(A, pushed)), false);
        check("the new line is valid", cached(way(A, 4)), true);
        cpush(1, 1, way(A, 4));
        same("the new line is clean", calls(), "");
    } else {
        printf("    got %s\n", calls().c_str());
    }
}

void testReadHit() {
    for (Mode m : {COPYBACK, WRITETHROUGH}) {
        fresh(m == COPYBACK ? "CV2: read hit" : "WV2: read hit");
        setMode(A, m);
        setCacr(EDC);
        readL(A);
        check("the value", readL(A + 12), mem.get(A + 12, 4));
        same("no call", calls(), "");
    }
    // CD2: a read hit on a dirty line in copyback mode: no call, still dirty
    fresh("CD2: read hit, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    readL(A);
    writeL(A, 0xcafef00d);
    check("the value", readL(A), 0xcafef00d);
    same("no call", calls(), "");
    check("memory is old", mem.get(A, 4), pattern(A));
    uint32_t v[4];
    lineData(A, v);
    cpush(1, 1, A);
    same("still dirty: CPUSH pushes it", calls(), push(A, v));
    // A writethrough read that hits a dirty line pushes it, and the line stays valid (UM60 5-10; design section 5)
    fresh("writethrough read hit, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    readL(A);
    writeL(A + 8, 0x600df00d);
    lineData(A, v);
    setMode(A, WRITETHROUGH);
    check("the value", readL(A + 8), 0x600df00d);
    same("the line pushed", calls(), push(A, v));
    readL(A + 8);
    same("then a hit", calls(), "");
    cpush(1, 1, A);
    same("clean: CPUSH writes nothing", calls(), "");
}

void testWriteMiss() {
    // CI3: copyback write miss: the line is read and written in the cache, no write on the bus; dirty
    fresh("CI3: copyback write miss, invalid");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 4, 0x11223344);
    same("a line read and no write", calls(), lineRead(A + 4));
    check("memory is old", mem.get(A + 4, 4), pattern(A + 4));
    uint32_t v[4];
    expect("the line is in the cache", lineData(A, v));
    check("with the new data", v[1], 0x11223344);
    cpush(1, 1, A);
    same("dirty: CPUSH pushes it", calls(), push(A, v));
    // CV3: a full set of valid lines: one of them replaced without a push
    fresh("CV3: copyback write miss, valid");
    setMode(A, COPYBACK);
    setCacr(EDC);
    for (int w = 0; w < 4; w++) readL(way(A, w));
    writeB(way(A, 4) + 5, 0x77);
    same("a line read and no write", calls(), lineRead(way(A, 4) + 5));
    int kept = 0;
    for (int w = 0; w < 4; w++) kept += cached(way(A, w));
    check("one of the four replaced", (unsigned)kept, 3);
    expect("the new line is in the cache", lineData(way(A, 4), v));
    check("with the byte", v[1] >> 16 & 0xff, 0x77);
    // CD3: a full set of dirty lines: line read, push of one, the write in the cache
    fresh("CD3: copyback write miss, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    uint32_t data[4][4];
    for (int w = 0; w < 4; w++) {
        writeL(way(A, w), 0xd0000000u + (uint32_t)w);
        lineData(way(A, w), data[w]);
    }
    writeL(way(A, 4) + 12, 0xabcdef01);
    int pushed = -1;
    for (int w = 0; w < 4; w++)
        if (calls() == join(lineRead(way(A, 4) + 12), push(way(A, w), data[w]))) pushed = w;
    if (!expect("the new line read, then one dirty line pushed", pushed >= 0)) printf("    got %s\n", calls().c_str());
    check("memory is old at the new line", mem.get(way(A, 4) + 12, 4), pattern(way(A, 4) + 12));
    lineData(way(A, 4), v);
    check("the write is in the cache", v[3], 0xabcdef01);
    // WI3, WV3, WD3: writethrough write miss: only the write, no state changes
    for (int k = 0; k < 3; k++) {
        static const char* const names[] = {"WI3: writethrough write miss, invalid", "WV3: writethrough write miss, valid",
                                            "WD3: writethrough write miss, dirty"};
        fresh(names[k]);
        setMode(A, k == 2 ? COPYBACK : WRITETHROUGH);
        setCacr(EDC);
        if (k > 0)
            for (int w = 0; w < 4; w++) {
                readL(way(A, w));
                if (k == 2) writeL(way(A, w), 0xd0000000u + (uint32_t)w);
            }
        setMode(A, WRITETHROUGH);
        writeL(way(A, 4) + 8, 0x55667788);
        char want[48];
        snprintf(want, sizeof want, "w4 %x=55667788", way(A, 4) + 8);
        same("only the write", calls(), want);
        check("memory", mem.get(way(A, 4) + 8, 4), 0x55667788);
        check("not allocated", cached(way(A, 4)), false);
        for (int w = 0; w < 4; w++) check("the set is as before", cached(way(A, w)), k > 0);
        if (k == 2) {
            cpush(1, 3, 0);
            check("the four lines still dirty: CPUSHA pushes 16 long words", (unsigned)mem.log.size(), 16);
        }
    }
}

void testWriteHit() {
    // CV4: copyback write hit on a valid line: no call, dirty
    fresh("CV4: copyback write hit, valid");
    setMode(A, COPYBACK);
    setCacr(EDC);
    readL(A);
    writeL(A + 12, 0x0badcafe);
    same("no call", calls(), "");
    uint32_t v[4];
    lineData(A, v);
    check("the cache has it", v[3], 0x0badcafe);
    cpush(1, 1, A);
    same("dirty: pushed", calls(), push(A, v));
    // CD4: copyback write hit on a dirty line: no call, still dirty
    fresh("CD4: copyback write hit, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A, 1);
    writeL(A + 4, 2);
    same("no call", calls(), "");
    lineData(A, v);
    cpush(1, 1, A);
    same("dirty: pushed", calls(), push(A, v));
    // WV4: writethrough write hit on a valid line: the write on the bus and in the cache, still valid
    fresh("WV4: writethrough write hit, valid");
    setCacr(EDC);
    readL(A);
    writeL(A + 4, 0x13572468);
    same("the write", calls(), "w4 1000044=13572468");
    lineData(A, v);
    check("the cache has it", v[1], 0x13572468);
    cpush(1, 1, A);
    same("clean", calls(), "");
    // WD4: writethrough write hit on a dirty line: push, then the write; valid
    fresh("WD4: writethrough write hit, dirty");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 8, 0x24681357);
    lineData(A, v);
    setMode(A, WRITETHROUGH);
    writeB(A + 1, 0x99);
    same("push, then the write", calls(), join(push(A, v), "w1 1000041=99"));
    lineData(A, v);
    check("the cache has the byte", v[0] >> 16 & 0xff, 0x99);
    cpush(1, 1, A);
    same("valid, not dirty", calls(), "");
}

void testCinvCpush() {
    for (int dirty = 0; dirty < 3; dirty++) {
        static const char* const inv[] = {"CI5 / WI5: CINV, invalid", "CV5 / WV5: CINV, valid", "CD5: CINV, dirty"};
        fresh(inv[dirty]);
        setMode(A, COPYBACK);
        setCacr(EDC);
        if (dirty) readL(A);
        if (dirty == 2) writeL(A, 0x5a5a5a5a);
        cinv(1, 1, A + 6);
        same("no call (dirty data lost)", calls(), "");
        check("invalid", cached(A), false);
        check("memory is old", mem.get(A, 4), pattern(A));

        static const char* const psh[] = {"CI6 / WI6: CPUSH, invalid", "CV6 / WV6: CPUSH, valid", "CD6: CPUSH, dirty"};
        for (int dpi = 0; dpi < 2; dpi++) {
            fresh(psh[dirty]);
            setMode(A, COPYBACK);
            setCacr(EDC | (dpi ? DPI : 0));
            if (dirty) readL(A);
            if (dirty == 2) writeL(A, 0x5a5a5a5a);
            uint32_t v[4] = {};
            if (dirty) lineData(A, v);
            cpush(1, 1, A + 6);
            same(dpi ? "DPI = 1: a push if dirty" : "a push if dirty", calls(), dirty == 2 ? push(A, v) : "");
            // DPI: "CPUSHed lines remain valid in the cache" (UM60 5-5); it affects only the data cache
            check("valid with DPI, otherwise invalid", cached(A), dpi && dirty);
            if (dirty == 2) check("memory has the data", mem.get(A, 4), 0x5a5a5a5a);
        }
    }
    // Scopes: a page (4 KB with TCR.P = 0) and all; both caches; the other cache untouched
    fresh("CINVP / CPUSHP / CPUSHA");
    setMode(A, COPYBACK);
    setCacr(EDC);
    const uint32_t same4k = A + 0x400, other = A + 0x1000;
    for (uint32_t a : {A, same4k, other}) writeL(a, a);
    cinv(1, 2, A + 0x123);
    check("CINVP: the line", cached(A), false);
    check("CINVP: the page", cached(same4k), false);
    check("CINVP: not another page", cached(other), true);
    same("CINVP: nothing pushed", calls(), "");
    for (uint32_t a : {A, same4k}) writeL(a, a);
    cpush(1, 2, A + 0x123);
    check("CPUSHP: two lines pushed", (unsigned)mem.log.size(), 8);
    check("CPUSHP: not another page", cached(other), true);
    cpush(2, 3, 0);
    same("CPUSHA of the instruction cache is CINVA: no push", calls(), "");
    check("and the data cache is kept", cached(other), true);
    cpush(1, 3, 0);
    check("CPUSHA: the dirty line pushed", (unsigned)mem.log.size(), 4);
    check("CPUSHA: invalid", cached(other), false);
}

// ---- 2. Table 5-2: the instruction cache ----

// NOPs at line l, run from there: the fetch calls of line l
std::string fetchLine(uint32_t l, int steps = 4) {
    regs.pc = l;
    regs.sr = 0x2700;
    regs.prefetch[0] = regs.prefetch[1] = NOP;
    cpu.setRegisters(regs);
    mem.fetched.clear();
    for (int i = 0; i < steps; i++) cpu.step();
    std::vector<Call> mine;
    for (const Call& c : mem.fetched)
        if ((c.addr & ~15u) == l) mine.push_back(c);
    return text(mine);
}

void testInstructionCache() {
    const uint32_t L = CODE + 0x80;
    fresh("I1: read miss");
    setCacr(EIC);
    // The prefetch words of the first instruction come from the registers; the rest of the line is fetched
    std::string first = fetchLine(L);
    expect("a line read", !first.empty() && first.find("r4") != std::string::npos);
    for (const Call& c : mem.fetched)
        if ((c.addr & ~15u) == L) check("supervisor program space", (unsigned)c.fc, 6);
    title = "V2: read hit";
    same("no fetch", fetchLine(L), "");
    title = "V3: CINV";
    cinv(2, 1, L);
    expect("fetched again", !fetchLine(L).empty());
    title = "V3: CPUSH of the instruction cache";
    cpush(2, 1, L);
    expect("fetched again", !fetchLine(L).empty());
    title = "CPUSH of the data cache only";
    cpush(1, 1, L);
    same("the instruction cache is kept", fetchLine(L), "");
    // I6: TCI on the first long word: not cached
    fresh("I6: TCI");
    setCacr(EIC);
    mem.inhibitLine = L;
    fetchLine(L);
    mem.inhibitLine = 1;
    expect("fetched again", !fetchLine(L).empty());
    // NAI: hits are used, a miss does not allocate (UM60 5-6)
    fresh("NAI");
    setCacr(EIC);
    fetchLine(L);
    setCacr(EIC | NAI);
    same("a hit", fetchLine(L), "");
    cinv(2, 1, L);
    fetchLine(L);
    expect("not allocated", !fetchLine(L).empty());
    // EIC = 0: no cache
    fresh("EIC = 0");
    fetchLine(L);
    expect("fetched each time", !fetchLine(L).empty());
}

// ---- 3. CACR ----

void testCacr() {
    fresh("CACR");
    setCacr(0xffffffff);
    // CABC and CUBC read as 0, and the reserved bits (UM60 5-5, 5-6)
    check("the bits that are kept", cacr(), EDC | NAD | ESB | DPI | FOC | EBC | EIC | NAI | FIC);
    setCacr(CABC | CUBC);
    check("CABC and CUBC read 0", cacr(), 0);

    fresh("EDC = 0");
    setMode(A, COPYBACK);
    readL(A);
    same("the operand only", calls(), "r4 1000040");
    writeL(A, 1);
    same("the write", calls(), "w4 1000040=1");
    setCacr(EDC);
    check("nothing cached", cached(A), false);

    fresh("NAD");
    setMode(A, COPYBACK);
    setCacr(EDC | NAD);
    readL(A + 4);
    same("a read miss: the operand only", calls(), "r4 1000044");
    writeL(A + 4, 7);
    same("a copyback write miss: the write only", calls(), "w4 1000044=7");
    setCacr(EDC);
    check("not allocated", cached(A), false);
    readL(A);
    setCacr(EDC | NAD);
    readL(A + 8);
    same("a hit is used", calls(), "");
    writeL(A + 8, 9);
    same("a copyback write hit is in the cache", calls(), "");

    // FOC: half the data cache. Lines $400 apart share a set then (choice: index bits 9-4)
    for (int half = 0; half < 2; half++) {
        fresh(half ? "FOC = 1" : "FOC = 0");
        setMode(A, COPYBACK);
        setCacr(EDC | (half ? FOC : 0));
        const uint32_t lines[5] = {A, A + 0x400, A + 0x800, A + 0xc00, A + 0x1000};
        for (uint32_t l : lines) readL(l);
        int kept = 0;
        for (uint32_t l : lines) kept += cached(l);
        check("lines kept of five", (unsigned)kept, half ? 4 : 5);
    }

    // Reset clears CACR, not the caches (UM60 5-5, 5-6)
    fresh("reset");
    setMode(A, COPYBACK);
    setCacr(EDC);
    readL(A);
    cpu.reset();
    check("CACR", cacr(), 0);
    setModes(COPYBACK, WRITETHROUGH); // the probe needs the mode of bank 1 again
    check("the line is still there", cached(A), true);
}

// ---- 4. Special accesses ----

void testSpecial() {
    // A cache-inhibited access that hits: a dirty line is pushed and invalidated, a valid one invalidated (UM60 5-4)
    for (int dirty = 0; dirty < 2; dirty++) {
        for (Mode m : {PRECISE, IMPRECISE}) {
            fresh(dirty ? "cache-inhibited access, dirty line" : "cache-inhibited access, valid line");
            setMode(A, COPYBACK);
            setCacr(EDC);
            readL(A);
            if (dirty) writeL(A + 4, 0x31415926);
            uint32_t v[4];
            lineData(A, v);
            setMode(A, m);
            check("the value", readL(A + 4), dirty ? 0x31415926 : pattern(A + 4));
            same("push if dirty, then the read", calls(), join(dirty ? push(A, v) : "", "r4 1000044"));
            setMode(A, COPYBACK);
            check("invalid", cached(A), false);
        }
    }
    // TAS on a hit: a dirty line is pushed and invalidated; then the locked read and write bypass (UM60 5-5)
    for (int dirty = 0; dirty < 2; dirty++) {
        fresh(dirty ? "TAS, dirty line" : "TAS, valid line");
        setMode(A, COPYBACK);
        setCacr(EDC);
        readL(A);
        if (dirty) writeB(A + 2, 0x05);
        uint32_t v[4];
        lineData(A, v);
        run({0x4ad0}, A + 2); // TAS (A0)
        const size_t n = dirty && mem.log.size() >= 4 ? 4 : 0;
        std::vector<Call> rest(mem.log.begin() + (long)n, mem.log.end());
        if (dirty) same("the push", text(std::vector<Call>(mem.log.begin(), mem.log.begin() + (long)n)), push(A, v));
        char want[48];
        snprintf(want, sizeof want, "r1 1000042 w1 1000042=%x", (dirty ? 0x05 : pattern(A) >> 8 & 0xff) | 0x80);
        same("the locked read and write", text(rest), want);
        for (const Call& c : rest) check("locked", c.locked, true);
        check("invalid", cached(A), false);
    }
    // TAS on a miss does not allocate
    fresh("TAS, miss");
    setMode(A, COPYBACK);
    setCacr(EDC);
    run({0x4ad0}, A + 2);
    check("not allocated", cached(A), false);

    // MOVE16: no allocation on a miss; a source hit is read from the cache; a destination hit invalidates the line
    fresh("MOVE16");
    setMode(A, COPYBACK);
    setModes(COPYBACK, COPYBACK);
    setCacr(EDC);
    const uint32_t src = A, dst = BANK2 + 0x80;
    run({0xf620, 0x9000}, src, dst); // MOVE16 (A0)+,(A1)+
    std::string want;
    for (uint32_t i = 0; i < 16; i += 4) {
        char b[48];
        snprintf(b, sizeof b, " w4 %x=%x", dst + i, pattern(src + i));
        want += b;
    }
    same("a line read and a line write", calls(), lineRead(src) + want);
    check("the source is not allocated", cached(src), false);
    check("the destination is not allocated", cached(dst), false);
    readL(src);
    readL(dst);
    run({0xf620, 0x9000}, src, dst);
    same("a source hit: no read; a destination hit: the write", calls(), want.substr(1));
    check("the destination line is invalid", cached(dst), false);
    check("the source line is kept", cached(src), true);

    // Exception stacking and the vector fetch do not allocate on a miss (UM60 5-9), on a copyback page, where another
    // write that misses makes a line
    fresh("exception");
    setDefault(COPYBACK);
    setCacr(EDC);
    run({0x4e40}, 0); // TRAP #0
    check("the handler", regs.pc, handler(32));
    check("the stack is not allocated", cached(SSP - 8), false);
    check("the vector is not allocated", cached(32 * 4), false);
    // ... but a hit is used: the stack line in the cache gets the frame
    mem.put(SSP - 8, 4, 0xdeadbeef); // not the frame of the first TRAP
    readL(SSP - 16);
    run({0x4e40}, 0);
    same("only the vector is read", calls(), "r4 80");
    uint32_t v;
    expect("the stack line is still cached", cached(SSP - 8, &v));
    check("the frame in the cached line", v >> 16, 0x2700);

    // CDIS: the caches are not used and keep their lines (UM60 5-6)
    fresh("CDIS");
    setMode(A, COPYBACK);
    setCacr(EDC);
    readL(A);
    writeL(A + 4, 0x12121212);
    expect("setCacheDisabled(true)", cpu.setCacheDisabled(true));
    check("memory's value", readL(A + 4), pattern(A + 4));
    same("a bus read", calls(), "r4 1000044");
    writeL(A + 8, 0x34343434);
    same("a bus write", calls(), "w4 1000048=34343434");
    expect("setCacheDisabled(false)", cpu.setCacheDisabled(false));
    uint32_t w[4];
    expect("the line is kept", lineData(A, w));
    check("with its dirty data", w[1], 0x12121212);
    check("and without the write of CDIS", w[2], pattern(A + 8));
}

// MOVE16 and dirty lines: the general rules of UM60 5-10 and 5-14 beside those of 5-9. A read hit on a write-through
// page pushes the line, which stays valid; a write to any page but a copyback one pushes it before its own writes
void testMove16Dirty() {
    const uint32_t src = A, dst = BANK2 + 0x80;
    static const char* const names[] = {"writethrough", "copyback", "precise", "imprecise"};
    for (Mode m : {WRITETHROUGH, COPYBACK, PRECISE, IMPRECISE}) {
        uint32_t old[4], now[4];
        // The source: bank 1 has the dirty line
        static std::string name;
        name = std::string("MOVE16 from a dirty line, ") + names[m];
        fresh(name.c_str());
        setModes(COPYBACK, WRITETHROUGH);
        setCacr(EDC);
        writeL(src + 4, 0x51525354);
        expect("the line is dirty", cpu.hasDirtyCacheLines());
        for (uint32_t i = 0; i < 4; i++) old[i] = i == 1 ? 0x51525354 : pattern(src + 4 * i);
        setModes(m, WRITETHROUGH);
        run({0xf620, 0x9000}, src, dst); // MOVE16 (A0)+,(A1)+
        const std::string pushed = m == COPYBACK ? "" : push(src, old);
        const std::string read = m == PRECISE || m == IMPRECISE ? lineRead(src) : "";
        same("push, read, write", calls(), join(join(pushed, read), push(dst, old)));
        check("still dirty", cpu.hasDirtyCacheLines(), m == COPYBACK);
        check("the line is kept", cached(src), m == COPYBACK || m == WRITETHROUGH);

        // The destination: bank 2 has the dirty line
        name = std::string("MOVE16 to a dirty line, ") + names[m];
        fresh(name.c_str());
        setModes(WRITETHROUGH, COPYBACK);
        setCacr(EDC);
        writeL(dst + 8, 0x61626364);
        for (uint32_t i = 0; i < 4; i++) {
            old[i] = i == 2 ? 0x61626364 : pattern(dst + 4 * i);
            now[i] = pattern(src + 4 * i);
        }
        setModes(WRITETHROUGH, m);
        run({0xf620, 0x9000}, src, dst);
        same("read, push, write", calls(),
             join(join(lineRead(src), m == COPYBACK ? "" : push(dst, old)), push(dst, now)));
        check("nothing dirty", cpu.hasDirtyCacheLines(), false);
        check("the line is invalid", cached(dst), false);
    }
}

// ---- 5. Random accesses against a model of the data cache ----

// A model of the data cache from Table 5-3: lines with tag, valid, dirty and data; a set of four
struct ModelCache {
    struct Line {
        uint32_t tag = 0; // the address of the line
        bool valid = false, dirty = false;
        uint32_t d[4] = {0, 0, 0, 0};
    };
    Line set[128][4];
    bool half = false, noAllocate = false;
    std::vector<Call> calls;
    Mem* bus = nullptr;
    int index(uint32_t a) const { return (int)((a >> 4) & (half ? 63 : 127)); }
    Line* find(uint32_t a) {
        for (Line& l : set[index(a)])
            if (l.valid && l.tag == (a & ~15u)) return &l;
        return nullptr;
    }
    void pushLine(Line& l) {
        for (uint32_t i = 0; i < 4; i++) {
            calls.push_back(Call{'w', 4, l.tag + 4 * i, l.d[i], 5, false});
            bus->put(l.tag + 4 * i, 4, l.d[i]);
        }
        l.dirty = false;
    }
    // A line read for a; the line that it replaced is one of those of the set (the core's choice is learnt from its
    // calls: victim gives the way, or -1 for "the first invalid one")
    Line& fill(uint32_t a, int victim) {
        Line* free = nullptr;
        for (Line& l : set[index(a)])
            if (!l.valid && !free) free = &l;
        Line& l = free ? *free : set[index(a)][victim < 0 ? 0 : victim];
        Line old = l;
        for (uint32_t i = 0; i < 16; i += 4) {
            const uint32_t x = (a & ~15u) | ((a + i) & 12);
            calls.push_back(Call{'r', 4, x, bus->get(x, 4), 5, false});
        }
        for (uint32_t i = 0; i < 4; i++) l.d[i] = bus->get((a & ~15u) + 4 * i, 4);
        if (old.valid && old.dirty) pushLine(old);
        l.tag = a & ~15u;
        l.valid = true;
        l.dirty = false;
        return l;
    }
};

// Random long word accesses to two banks in copyback and writethrough mode; the full set's victim is taken from the
// core (the replacement is not documented), everything else is compared
void testRandom() {
    fresh("random accesses");
    setModes(COPYBACK, WRITETHROUGH);
    setCacr(EDC);
    ModelCache model;
    model.bus = &mem;
    uint32_t s = 12345;
    auto rnd = [&s](uint32_t n) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return (s >> 4) % n;
    };
    for (int step = 0; step < 4000; step++) {
        const uint32_t bank = 1 + rnd(2);
        const uint32_t a = bank << 24 | (uint32_t)rnd(8) << 11 | (uint32_t)rnd(4) << 4 | (uint32_t)rnd(4) << 2;
        const bool cb = bank == 1;
        const int op = (int)rnd(10);
        model.calls.clear();
        if (op < 5) {
            ModelCache::Line* l = model.find(a);
            uint32_t want;
            if (l && l->dirty && !cb) model.pushLine(*l);
            const uint32_t got = readL(a);
            const std::vector<Call> core = mem.log;
            if (!l) {
                int victim = -1;
                for (int w = 0; w < 4; w++)
                    if (!model.set[model.index(a)][w].valid) victim = w;
                if (victim < 0) {
                    // the line that the core pushed, else the first that it no longer has; probes don't allocate
                    for (int w = 0; w < 4 && victim < 0; w++)
                        for (const Call& c : mem.log)
                            if (c.kind == 'w' && (c.addr & ~15u) == model.set[model.index(a)][w].tag) victim = w;
                    for (int w = 0; w < 4 && victim < 0; w++)
                        if (!cached(model.set[model.index(a)][w].tag)) victim = w;
                }
                l = &model.fill(a, victim < 0 ? 0 : victim);
            }
            mem.log = core;
            want = l->d[(a >> 2) & 3];
            check("read: the value", got, want);
        } else {
            const uint32_t v = s;
            ModelCache::Line* l = model.find(a);
            if (cb) {
                if (!l) {
                    int victim = -1;
                    writeL(a, v);
                    const std::vector<Call> core = mem.log;
                    for (int w = 0; w < 4; w++)
                        if (!model.set[model.index(a)][w].valid) victim = w;
                    if (victim < 0) {
                        for (int w = 0; w < 4 && victim < 0; w++)
                            for (const Call& c : mem.log)
                                if (c.kind == 'w' && (c.addr & ~15u) == model.set[model.index(a)][w].tag) victim = w;
                        for (int w = 0; w < 4 && victim < 0; w++)
                            if (!cached(model.set[model.index(a)][w].tag)) victim = w;
                    }
                    // the model's memory is the Bus's, which has the core's push already: the model's push writes the
                    // same data again
                    l = &model.fill(a, victim < 0 ? 0 : victim);
                    mem.log = core;
                } else {
                    writeL(a, v);
                }
                l->d[(a >> 2) & 3] = v;
                l->dirty = true;
            } else {
                if (l && l->dirty) model.pushLine(*l);
                writeL(a, v);
                model.calls.push_back(Call{'w', 4, a, v, 5, false});
                if (l) l->d[(a >> 2) & 3] = v;
            }
        }
        if (!same("the calls", calls(), text(model.calls))) break;
    }
}


// ---- 6. Access errors (UM60 8-21 to 8-28; design section 6) ----
//
// The frame $4 (8-21): SR, PC, format and vector, the fault address (+8), the FSLW (+$0C, Figure 8-6). Rule 1: a
// precise error restarts the instruction (stacked PC the instruction). Rule 2: a bus error on a write that went to
// the store buffer (ESB = 1 and the page writethrough or cache-inhibited imprecise), or on a push, comes after the
// instruction: stacked PC the next one, SBE or PBE, the write lost (8-27, 8-28). Choices of the design (issue #18) and
// of the core (issue #194), marked "(choice)" where checked:
// - A copyback write that goes to memory (EDC = 0, or NAD on a miss) is buffered too; MOVES is not (not checked).
// - A push error: SIZE = 11, TT = TM = 0, the fault address the physical address of the line; the push ends at once
//   (8-27), the line is as after a good push; CPUSH goes on with the other lines.
// - MOVE16's write is a push (8-27): PBE, SIZE = 11, TT = 01; on a precise page a precise write.
// - Two kinds in one instruction: both bits set, the first one described. A later fault of the same instruction, or
//   an odd target: the frame of the buffered write, stacked PC this instruction.
// - Exception processing writes nothing into the buffer: a bus error there is precise, and the exception comes again
//   after RTE.
// - A line read: an exception only if the long word that the operand needs failed; the line is not kept. A copyback
//   write miss whose line read fails: RE, RW = 01 (11 if the instruction reads the operand too), restart.

const uint32_t MA = 1u << 27, LK = 1u << 25, PBE = 1u << 14, SBE = 1u << 13, RE = 1u << 5, WE = 1u << 4;
const uint32_t KINDS = PBE | SBE | RE | WE;
uint32_t rwOf(uint32_t fslw) { return fslw >> 23 & 3; }   // 1 write, 2 read, 3 both
uint32_t sizeOf(uint32_t fslw) { return fslw >> 21 & 3; } // 0 byte, 1 word, 2 long, 3 line
uint32_t ttOf(uint32_t fslw) { return fslw >> 19 & 3; }
uint32_t tmOf(uint32_t fslw) { return fslw >> 16 & 7; }

struct Frame {
    uint16_t sr, format;
    uint32_t pc, addr, fslw;
};
Frame frame() {
    const uint32_t sp = regs.ssp;
    return Frame{(uint16_t)mem.get(sp, 2), (uint16_t)mem.get(sp + 6, 2), mem.get(sp + 2, 4), mem.get(sp + 8, 4),
                 mem.get(sp + 12, 4)};
}

// Every opcode with a scope: all registers, the caches that it names and no other. The line of A is in both caches, in
// the data cache dirty
void testCacheOpcodes() {
    fresh("CINV and CPUSH, every opcode");
    for (uint32_t op = 0xf400; op < 0xf500; op++) {
        if (!(op & 0x18)) continue; // scope 0: line F (exceptions_test)
        static char name[32];
        snprintf(name, sizeof name, "opcode %04x", op);
        title = name;
        emptyCaches();
        setModes(COPYBACK, WRITETHROUGH);
        for (uint32_t i = 0; i < 16; i += 2) mem.put(A + i, 2, NOP);
        setCacr(EIC);
        fetchLine(A);
        setCacr(EDC);
        writeL(A + 12, 0x12345678);
        const uint32_t dirty[4] = {0x4e714e71, 0x4e714e71, 0x4e714e71, 0x12345678};

        cpu.getRegisters(regs);
        mem.put(CODE, 2, op);
        regs.pc = CODE;
        regs.sr = 0x2700;
        for (uint32_t& a : regs.a) a = BANK2; // the other registers: another line and page
        regs.ssp = BANK2;
        ((op & 7) == 7 ? regs.ssp : regs.a[op & 7]) = A + 6;
        regs.prefetch[0] = (uint16_t)op;
        regs.prefetch[1] = NOP;
        cpu.setRegisters(regs);
        mem.log.clear();
        cpu.step();
        cpu.getRegisters(regs);
        check("PC", regs.pc, CODE + 2);
        const bool data = op & 0x40, code = op & 0x80, pushes = op & 0x20;
        same("CPUSH of the data cache pushes", calls(), data && pushes ? push(A, dirty) : "");
        check("the line in the data cache", cached(A), !data);
        setCacr(EIC);
        check("the line in the instruction cache", fetchLine(A).empty(), !code);
    }
}

// The instruction at CODE, as run(); a second step if the first did not end in the access error handler (an error
// that comes after the instruction may be taken at the next boundary). True if the handler of vector 2 was reached
bool runToError(std::initializer_list<uint16_t> words, uint32_t a0, uint32_t a1 = 0, uint32_t d1 = 0) {
    run(words, a0, a1, d1);
    if (regs.pc != handler(2)) {
        cpu.step();
        cpu.getRegisters(regs);
    }
    return regs.pc == handler(2);
}
// RTE of the handler at handler(2); with `again`, then the instruction that it returns to
void rte(bool again = false) {
    mem.log.clear();
    cpu.step();
    if (again) cpu.step();
    cpu.getRegisters(regs);
}
uint32_t writesTo(uint32_t lo, uint32_t hi) {
    uint32_t n = 0;
    for (const Call& c : mem.log)
        if (c.kind == 'w' && c.addr < hi && c.addr + (uint32_t)c.size > lo) n++;
    return n;
}

void testBufferedWrites() {
    struct Case {
        const char* name;
        Mode mode;
        uint32_t cacr;
    };
    const Case cs[] = {
        {"SBE: writethrough", WRITETHROUGH, EDC | ESB},
        {"SBE: cache-inhibited imprecise", IMPRECISE, EDC | ESB},
        {"SBE: copyback, NAD, a miss (choice)", COPYBACK, EDC | NAD | ESB},
        {"SBE: copyback, EDC = 0 (choice)", COPYBACK, ESB},
        {"SBE: writethrough, EDC = 0", WRITETHROUGH, ESB},
    };
    for (const Case& t : cs) {
        fresh(t.name);
        setMode(A, t.mode);
        setCacr(t.cacr);
        mem.fails.push_back({'w', A});
        if (!expect("the access error", runToError({0x2081}, A, 0, 0x11223344))) continue; // MOVE.L D1,(A0)
        const Frame f = frame();
        check("format $4, vector 2", f.format, 0x4008);
        check("stacked PC: the next instruction", f.pc, CODE + 2);
        check("SBE and WE", f.fslw & KINDS, SBE | WE);
        check("the write is lost", mem.get(A, 4), pattern(A));
        rte();
        check("RTE: on after the instruction", regs.pc, CODE + 2);
        check("RTE: the write is not made again", writesTo(A, A + 4), 0);
    }
    // A misaligned long word: the other bus cycles are made
    fresh("SBE: misaligned, the first cycle fails");
    setCacr(ESB);
    mem.fails.push_back({'w', A + 1});
    if (expect("the access error", runToError({0x2081}, A + 1, 0, 0x11223344))) {
        check("SBE and WE", frame().fslw & KINDS, SBE | WE);
        check("the first byte is lost", mem.get(A + 1, 1), pattern(A) >> 16 & 0xff);
        check("the other three are written", mem.get(A + 2, 3), 0x223344);
    }
    // ESB = 0: the same write is precise
    fresh("ESB = 0: a precise write");
    setCacr(EDC);
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0x2081}, A, 0, 0x11223344))) {
        const Frame f = frame();
        check("stacked PC: the instruction", f.pc, CODE);
        check("WE only", f.fslw & KINDS, WE);
        check("RW: write", rwOf(f.fslw), 1);
        check("SIZE: long", sizeOf(f.fslw), 2);
        check("TM: supervisor data", tmOf(f.fslw), 5);
        check("the fault address", f.addr, A);
        rte(true);
        check("RTE: the instruction again", regs.pc, CODE + 2);
        check("RTE: the write is made", mem.get(A, 4), 0x11223344);
    }
}

// Buffered writes in a fast page: no call of the Bus, so none can fail. MOVES calls the Bus there too
void testBufferedFastPage() {
    for (Mode m : {WRITETHROUGH, IMPRECISE})
        for (uint32_t offset : {0u, 1u}) {
            fresh(m == IMPRECISE ? "fast page: cache-inhibited imprecise" : "fast page: writethrough");
            cpu.setFastPage(true, 0, mem.m[0], mem.m[0]);
            setDefault(m);
            setCacr(EDC | ESB);
            const uint32_t a = 0x9040 + offset;
            writeL(a, 0x11223344);
            same("no call", calls(), "");
            check("the write", mem.get(a, 4), 0x11223344);
            check("PC", regs.pc, CODE + 2);

            m68k::ControlRegisters c;
            cpu.getControlRegisters(c);
            c.dfc = 5;
            expect("setControlRegisters() refused", cpu.setControlRegisters(c));
            run({0x0e90, 0x1800}, a, 0, 0x55667788); // MOVES.L D1,(A0)
            check("MOVES: calls", (unsigned)mem.log.size(), offset ? 3 : 1);
            check("MOVES: the write", mem.get(a, 4), 0x55667788);
            mem.fails.push_back({'w', a});
            if (expect("the access error", runToError({0x0e90, 0x1800}, a, 0, 0x99aabbcc))) {
                const Frame f = frame();
                check("stacked PC: the next instruction", f.pc, CODE + 4);
                check("SBE and WE", f.fslw & KINDS, SBE | WE);
                check("the first byte is lost", mem.get(a, 1), 0x55);
            }
            cpu.setFastPage(true, 0, nullptr, nullptr);
        }
}

void testPrecise() {
    // Cache-inhibited precise (CM = 10): never buffered, ESB or not
    fresh("precise page with ESB");
    setMode(A, PRECISE);
    setCacr(EDC | ESB);
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0x2081}, A, 0, 0x11223344))) {
        const Frame f = frame();
        check("stacked PC: the instruction", f.pc, CODE);
        check("WE only", f.fslw & KINDS, WE);
        rte(true);
        check("RTE: the write is made", mem.get(A, 4), 0x11223344);
    }
    // TAS: locked, precise (UM60 5-5)
    fresh("TAS with ESB");
    setCacr(EDC | ESB);
    mem.fails.push_back({'w', A + 2});
    if (expect("the access error", runToError({0x4ad0}, A + 2))) { // TAS (A0)
        const Frame f = frame();
        check("stacked PC: TAS", f.pc, CODE);
        check("WE", f.fslw & KINDS, WE);
        check("LK", f.fslw & LK, LK);
        check("RW: read and write", rwOf(f.fslw), 3);
        check("SIZE: byte", sizeOf(f.fslw), 0);
    }
    // The non-recoverable case of 8-25 and 8-28: ADD.L D1,(A0) across two long words, precise, the second part of the
    // write fails. The first part is written; RW = 11, MA = 1
    fresh("ADD.L D1,(A0) misaligned, the second part of the write fails");
    setCacr(0);
    const uint32_t old = mem.get(A + 2, 4), sum = old + 0x01010101;
    mem.fails.push_back({'w', A + 4});
    if (expect("the access error", runToError({0xd390}, A + 2, 0, 0x01010101))) { // ADD.L D1,(A0)
        const Frame f = frame();
        check("stacked PC: ADD", f.pc, CODE);
        check("WE", f.fslw & KINDS, WE);
        check("RW: read and write", rwOf(f.fslw), 3);
        check("MA", f.fslw & MA, MA);
        check("the first part is written", mem.get(A + 2, 2), sum >> 16);
        check("the second is not", mem.get(A + 4, 2), old & 0xffff);
        check("the fault address: the operand's (8-22)", f.addr, A + 2);
    }
}

void testPushErrors() {
    // CPUSHL of a dirty line, the first long word fails: after the instruction, PBE; the push ends there
    fresh("PBE: CPUSHL");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 4, 0x600df00d);
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0xf468}, A))) { // CPUSHL DC,(A0)
        const Frame f = frame();
        check("stacked PC: the next instruction", f.pc, CODE + 2);
        check("PBE and WE", f.fslw & KINDS, PBE | WE);
        check("SIZE: line (choice)", sizeOf(f.fslw), 3);
        check("TT and TM: 0 (choice)", f.fslw >> 16 & 0x1f, 0);
        check("the fault address: the line (choice)", f.addr, A);
        check("the push ends at once (8-27)", writesTo(A, A + 16), 1);
        check("memory keeps the old data", mem.get(A + 4, 4), pattern(A + 4));
        check("the line is invalid, as after a good push (choice)", cached(A), false);
    }
    // CPUSHA: the other dirty lines are pushed
    fresh("PBE: CPUSHA goes on");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A, 0x11111111);
    writeL(A + 0x100, 0x22222222);
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0xf478}, 0))) { // CPUSHA DC
        check("PBE", frame().fslw & KINDS, PBE | WE);
        check("the other line is pushed", mem.get(A + 0x100, 4), 0x22222222);
    }
    // A push of a replaced line fails: the read has its value, then the access error
    fresh("PBE: a replaced line");
    setMode(A, COPYBACK);
    setCacr(EDC);
    for (int w = 0; w < 4; w++) writeL(way(A, w), 0xd0000000u + (uint32_t)w);
    for (int w = 0; w < 4; w++) mem.fails.push_back({'w', way(A, w)});
    if (expect("the access error", runToError({0x2010}, way(A, 4)))) { // MOVE.L (A0),D0
        check("the value read", regs.d[0], pattern(way(A, 4)));
        check("stacked PC: the next instruction", frame().pc, CODE + 2);
        check("PBE", frame().fslw & KINDS, PBE | WE);
    }
    mem.fails.clear();
    // MOVE16: its write is a push (8-27), whatever ESB is, in every mode but cache-inhibited precise, where it is
    // precise and starts again. MA is never set (choice)
    for (Mode m : {WRITETHROUGH, COPYBACK, IMPRECISE, PRECISE})
        for (uint32_t esb : {0u, ESB}) {
            static const char* const names[] = {"MOVE16 to a writethrough page", "MOVE16 to a copyback page",
                                                "MOVE16 to a precise page", "MOVE16 to an imprecise page"};
            fresh(names[m]);
            setModes(COPYBACK, m);
            setCacr(EDC | esb);
            const uint32_t dst = BANK2 + 0x80;
            mem.fails.push_back({'w', dst});
            if (!expect("the access error", runToError({0xf620, 0x9000}, A, dst))) continue; // MOVE16 (A0)+,(A1)+
            const Frame f = frame();
            check("MA clear (choice)", f.fslw & MA, 0);
            if (m == PRECISE) {
                check("stacked PC: MOVE16", f.pc, CODE);
                check("WE only", f.fslw & KINDS, WE);
                rte(true);
                check("RTE: MOVE16 again", regs.pc, CODE + 4);
                check("RTE: the line is written", mem.get(dst + 12, 4), pattern(A + 12));
            } else {
                check("stacked PC: the next instruction", f.pc, CODE + 4);
                check("PBE", f.fslw & KINDS, PBE | WE);
                check("SIZE: line", sizeOf(f.fslw), 3);
                check("TT: MOVE16 (choice)", ttOf(f.fslw), 1);
                check("the push ends at once (8-27)", writesTo(dst, dst + 16), 1);
                check("the line is lost", mem.get(dst + 12, 4), pattern(dst + 12));
                rte();
                check("RTE: on after MOVE16", regs.pc, CODE + 4);
            }
        }
    // MOVE16 to a dirty line: the push of the old line fails in its second long word and ends there; PBE after the
    // instruction, whose own write is made
    for (Mode m : {WRITETHROUGH, PRECISE, IMPRECISE}) {
        fresh("PBE: the push of the line at the destination of MOVE16");
        const uint32_t dst = BANK2 + 0x80;
        setModes(COPYBACK, COPYBACK);
        setCacr(EDC);
        for (uint32_t i = 0; i < 4; i++) writeL(dst + 4 * i, 0x71000000 + i);
        setModes(COPYBACK, m);
        mem.fails.push_back({'w', dst + 4});
        const bool reached = runToError({0xf620, 0x9000}, A, dst);
        uint32_t old[4], now[4];
        for (uint32_t i = 0; i < 4; i++) old[i] = 0x71000000 + i, now[i] = pattern(A + 4 * i);
        const std::string pushed = push(dst, old);
        const std::string two = pushed.substr(0, pushed.find(" w4 2000088"));
        const std::string all = join(join(lineRead(A), two), push(dst, now));
        same("read, two writes of the push, write", calls().substr(0, all.size()), all);
        check("six writes", writesTo(dst, dst + 16), 6);
        if (expect("the access error", reached)) {
            const Frame f = frame();
            check("stacked PC: the next instruction", f.pc, CODE + 4);
            check("PBE", f.fslw & KINDS, PBE | WE);
            check("A0", regs.a[0], A + 16);
            check("A1", regs.a[1], dst + 16);
            rte();
            check("RTE: on after MOVE16", regs.pc, CODE + 4);
        }
        mem.fails.clear();
        for (uint32_t i = 0; i < 4; i++) check("the new line in memory", mem.get(dst + 4 * i, 4), now[i]);
        check("nothing dirty", cpu.hasDirtyCacheLines(), false);
        check("the line is invalid", cached(dst), false);
    }
    // A writethrough write that hits a dirty line pushes it first: the push fails, PBE after the instruction; the write
    // itself is made
    fresh("PBE: a writethrough hit on a dirty line");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 4, 0x44444444);
    setMode(A, WRITETHROUGH);
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0x2081}, A + 8, 0, 0x88888888))) {
        const Frame f = frame();
        check("stacked PC: the next instruction", f.pc, CODE + 2);
        check("PBE", f.fslw & PBE, PBE);
        check("the push ends at once", mem.get(A + 4, 4), pattern(A + 4));
        check("the write is made", mem.get(A + 8, 4), 0x88888888);
    }
    // The frame of TRAP hits a dirty line of a writethrough stack: its push fails. PBE, and TRAP comes again after
    // RTE (choice)
    fresh("PBE: a push while TRAP's frame is written");
    setCacr(EDC);
    setDefault(COPYBACK);
    writeL(SSP - 8, 0x12345678); // the line of the frame, dirty
    setDefault(WRITETHROUGH);
    mem.fails.push_back({'w', SSP - 16});
    if (expect("the access error", runToError({0x4e40}, 0))) { // TRAP #0
        const Frame f = frame();
        check("PBE", f.fslw & PBE, PBE);
        check("stacked PC: TRAP", f.pc, CODE);
        rte(true);
        check("RTE: TRAP again", regs.pc, handler(32));
    }
    // The frame of an access error hits a dirty line of a writethrough stack, and its push fails: a double fault (UM60
    // 8-7, 8-21)
    fresh("a push while the frame of an access error is written");
    setCacr(EDC);
    setDefault(COPYBACK);
    writeL(SSP - 8, 0x12345678);
    setDefault(WRITETHROUGH);
    mem.fails.push_back({'r', A});
    mem.fails.push_back({'w', SSP - 16});
    run({0x2010}, A); // MOVE.L (A0),D0
    if (!cpu.halted()) cpu.step();
    check("halted", cpu.halted(), true);
    check("the push ends at once, and nothing else is written", writesTo(0, 0xffffffff), 1);
    check("the vector is not read", mem.log.empty() ? 0 : mem.log.back().kind, 'w');
    // The frame's first long word goes to the same address: the value tells that it was the push
    check("the push has the cached long word", mem.log.empty() ? 0 : mem.log.back().value, pattern(SSP - 16));
    cpu.reset();
    check("not halted after a reset", cpu.halted(), false);
}

void testReadErrors() {
    for (Mode m : {COPYBACK, WRITETHROUGH}) {
        // The long word that the operand needs: a precise read error; the line is not kept
        fresh(m == COPYBACK ? "RE: the operand's long word, copyback" : "RE: the operand's long word, writethrough");
        setMode(A, m);
        setCacr(EDC);
        mem.fails.push_back({'r', A + 8});
        if (expect("the access error", runToError({0x2010}, A + 8))) {
            const Frame f = frame();
            check("stacked PC: the instruction", f.pc, CODE);
            check("RE only", f.fslw & KINDS, RE);
            check("RW: read", rwOf(f.fslw), 2);
            check("SIZE: long, the operand's (8-23)", sizeOf(f.fslw), 2);
            check("the fault address", f.addr, A + 8);
            check("the line is not kept", cached(A + 12), false);
        }
        // Each other long word of the line (wrap order from $8: $C, $0, $4): no exception, the line is not kept
        for (uint32_t k : {0xcu, 0x0u, 0x4u}) {
            fresh(m == COPYBACK ? "a line read fails later, copyback" : "a line read fails later, writethrough");
            setMode(A, m);
            setCacr(EDC);
            mem.fails.push_back({'r', A + k});
            check("the value", readL(A + 8), pattern(A + 8));
            if (regs.pc != CODE + 2) cpu.step(), cpu.getRegisters(regs);
            check("no exception", regs.pc, CODE + 2);
            check("the line is not kept", cached(A + 8), false);
        }
    }
    // A copyback write miss whose line read fails: RE, RW = 01 (choice), restart
    fresh("RE: a copyback write miss");
    setMode(A, COPYBACK);
    setCacr(EDC);
    mem.fails.push_back({'r', A + 4});
    if (expect("the access error", runToError({0x2081}, A + 4, 0, 0x12345678))) {
        const Frame f = frame();
        check("stacked PC: the instruction", f.pc, CODE);
        check("RE only", f.fslw & KINDS, RE);
        check("RW: write (choice)", rwOf(f.fslw), 1);
        rte(true);
        check("RTE: done", regs.pc, CODE + 2);
        uint32_t v[4];
        expect("the line is in the cache", lineData(A, v));
        check("with the write", v[1], 0x12345678);
    }
    fresh("RE: ADD.L D1,(A0), a copyback miss");
    setMode(A, COPYBACK);
    setCacr(EDC);
    mem.fails.push_back({'r', A + 4});
    if (expect("the access error", runToError({0xd390}, A + 4, 0, 1))) {
        check("RW: read and write", rwOf(frame().fslw), 3);
        check("RE", frame().fslw & KINDS, RE);
    }
}

void testOneInstruction() {
    // A push and a buffered write of the same instruction both fail: both bits, the first described (choice)
    fresh("PBE and SBE in one instruction");
    setModes(WRITETHROUGH, COPYBACK);
    setCacr(EDC | ESB);
    const uint32_t B = BANK2 + 0x40;
    for (int w = 0; w < 4; w++) writeL(way(B, w), 0xd0000000u + (uint32_t)w);
    for (int w = 0; w < 4; w++) mem.fails.push_back({'w', way(B, w)});
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0x2091}, A, way(B, 4)))) { // MOVE.L (A1),(A0)
        const Frame f = frame();
        check("PBE and SBE", f.fslw & (PBE | SBE), PBE | SBE);
        check("the push described: a line of bank 2", f.addr & ~0x7ff0u, BANK2);
        check("stacked PC: the next instruction", f.pc, CODE + 2);
    }
    mem.fails.clear();
    // A buffered write fails, and the same instruction then has an odd target: the frame of the write, stacked PC
    // the instruction (choice)
    fresh("SBE, then an odd target");
    setCacr(EDC | ESB);
    mem.fails.push_back({'w', SSP - 4});
    if (expect("the access error", runToError({0x6100, 0x0011}, 0))) { // BSR.W to CODE + $13
        const Frame f = frame();
        check("SBE and WE", f.fslw & KINDS, SBE | WE);
        check("stacked PC: BSR", f.pc, CODE);
    }
    // Exception processing does not buffer: a bus error on the frame of TRAP is precise, and TRAP comes again after
    // RTE (choice)
    fresh("a write of exception processing");
    setCacr(EDC | ESB);
    mem.fails.push_back({'w', SSP - 4});
    if (expect("the access error", runToError({0x4e40}, 0))) { // TRAP #0
        const Frame f = frame();
        check("WE only", f.fslw & KINDS, WE);
        check("stacked PC: TRAP", f.pc, CODE);
        rte(true);
        check("RTE: TRAP again", regs.pc, handler(32));
    }
}

// A push of a replaced line fails, and the same instruction then takes an exception. The access error takes its place
// (UM60 8-28); the stacked PC is that of the instruction, so that the exception comes after RTE (choice)
void testPushErrorAndException() {
    const struct {
        const char* name;
        std::initializer_list<uint16_t> words;
        int vector;
    } kCases[] = {
        {"PBE and a reserved addressing mode", {0x2390, 0x0100}, 4}, // MOVE.L (A0),<full format, BD size 00>
        {"PBE and CHK", {0x4390}, 6},                                // CHK.W (A0),D1
        {"PBE and a division by zero", {0x82d0}, 5},                 // DIVU.W (A0),D1
    };
    for (const auto& k : kCases) {
        fresh(k.name);
        setModes(WRITETHROUGH, COPYBACK);
        setCacr(EDC);
        const uint32_t B = BANK2 + 0x40;
        for (int w = 0; w < 4; w++) writeL(way(B, w), 0xd0000000u + (uint32_t)w);
        for (int w = 0; w < 4; w++) mem.fails.push_back({'w', way(B, w)});
        mem.put(way(B, 4), 4, 0);
        if (!expect("the access error", runToError(k.words, way(B, 4), 0, 0xffff))) continue;
        check("PBE and WE", frame().fslw & KINDS, PBE | WE);
        check("stacked PC: the instruction", frame().pc, CODE);
        check("one frame", regs.ssp, SSP - 16);
        mem.fails.clear();
        rte(true);
        check("RTE: the exception", regs.pc, handler(k.vector));
    }
}

// Rule 3 (8-28): an instruction whose push fails and that also takes an exception: that exception is discarded, the
// access error taken. CHK.W (A0),D1 with D1 negative, its read replaces a dirty line
void testLateErrors() {
    fresh("PBE and CHK in one instruction");
    setMode(A, COPYBACK);
    setCacr(EDC);
    for (int w = 0; w < 4; w++) writeL(way(A, w), 0xd0000000u + (uint32_t)w);
    for (int w = 0; w < 4; w++) mem.fails.push_back({'w', way(A, w)});
    run({0x4390}, way(A, 4), 0, 0xffff); // CHK.W (A0),D1
    check("the access error, not CHK", regs.pc, handler(2));
    check("PBE", frame().fslw & PBE, PBE);
    check("one frame", regs.ssp, SSP - 16);
    mem.fails.clear();
    // reset() after an instruction whose buffered write failed: no access error after it
    fresh("reset() after a late error");
    setCacr(EDC | ESB);
    mem.fails.push_back({'w', A});
    run({0x2081}, A, 0, 1); // MOVE.L D1,(A0): one step
    cpu.reset();
    cpu.getRegisters(regs);
    check("reset: the PC of vector 1", regs.pc, CODE);
    mem.fails.clear();
    cpu.step();
    cpu.getRegisters(regs);
    check("no access error after reset", regs.pc, CODE + 2);
}

// BUSCR.L (UM60 7-4, 5-5): operands are locked: they go past the data cache, a hit is pushed and invalidated, and
// writes are not buffered
void testBuscrLock() {
    fresh("BUSCR.L");
    setMode(A, COPYBACK);
    setCacr(EDC | ESB);
    writeL(A + 4, 0x13572468);
    uint32_t v[4];
    lineData(A, v);
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    c.buscr = 0x80000000;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
    check("the value", readL(A + 8), pattern(A + 8));
    same("push, then the read", calls(), join(push(A, v), "r4 1000048"));
    // LOCK from the next operand access on (UM60 7-5), after the push (choice, as TAS: C-7)
    if (!mem.log.empty()) check("the read is locked", mem.log.back().locked, true);
    if (!mem.log.empty()) check("the push is not", mem.log.front().locked, false);
    c.buscr = 0;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
    check("LOCK negated", mem.locked, false);
    check("invalid", cached(A), false);

    fresh("BUSCR.L: MOVE16 to a dirty line");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 4, 0x13572468);
    cpu.getControl060Registers(c);
    c.buscr = 0x80000000;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
    run({0xf620, 0x9000}, BANK2, A); // MOVE16 (A0)+,(A1)+
    uint32_t moved[4];
    for (uint32_t i = 0; i < 4; i++) moved[i] = pattern(BANK2 + 4 * i);
    same("read, push, write", calls(), join(join(lineRead(BANK2), push(A, v)), push(A, moved)));

    fresh("BUSCR.L: MOVE16 from a dirty line");
    setMode(A, COPYBACK);
    setCacr(EDC);
    writeL(A + 4, 0x13572468);
    lineData(A, v);
    cpu.getControl060Registers(c);
    c.buscr = 0x80000000;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
    run({0xf620, 0x9000}, A, BANK2);
    same("push, read, write", calls(), join(join(push(A, v), lineRead(A)), push(BANK2, v)));

    fresh("BUSCR.L: a write is precise");
    setCacr(EDC | ESB);
    cpu.getControl060Registers(c);
    c.buscr = 0x80000000;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
    mem.fails.push_back({'w', A});
    if (expect("the access error", runToError({0x2081}, A, 0, 1))) {
        const Frame f = frame();
        check("stacked PC: the instruction", f.pc, CODE);
        check("WE", f.fslw & KINDS, WE);
        check("LK", f.fslw & LK, LK);
    }
}

void setLock(bool on) {
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    c.buscr = on ? 0x80000000 : 0;
    expect("setControl060Registers()", cpu.setControl060Registers(c));
}

// LK of a push that fails: set in a sequence locked by BUSCR.L (UM60 7-5, 8-22), once an operand access has begun it.
// TAS and CAS push a dirty line of their operand before they lock the bus: LK clear (choice)
void testLockedPush() {
    const struct {
        const char* name;
        std::initializer_list<uint16_t> words;
        bool lock;
    } kCases[] = {
        {"LK: BUSCR.L, a read that hits a dirty line", {0x2010}, true}, // MOVE.L (A0),D0
        {"LK: BUSCR.L, CPUSHL", {0xf468}, true},                        // CPUSHL DC,(A0)
        {"LK: CPUSHL without BUSCR.L", {0xf468}, false},
        {"LK: the push before TAS", {0x4ad0}, false},                   // TAS (A0)
        {"LK: the push before CAS", {0x0ed0, 0x0040}, false},           // CAS.L D0,D1,(A0)
    };
    for (const auto& k : kCases) {
        fresh(k.name);
        setMode(A, COPYBACK);
        setCacr(EDC);
        writeL(A + 4, 0x13572468);
        setLock(k.lock);
        if (k.lock) check("the operand before it", readL(BANK2), pattern(BANK2));
        mem.fails.push_back({'w', A});
        if (expect("the access error", runToError(k.words, A))) {
            const Frame f = frame();
            check("PBE and WE", f.fslw & KINDS, PBE | WE);
            check("LK", f.fslw & LK, k.lock ? LK : 0);
        }
        setLock(false);
        mem.fails.clear();
    }
}

// A bit field of 5 bytes on two pages with different cache modes: each part is written as its own page says (UM60 5-14),
// copyback into the cache alone, writethrough and cache-inhibited to memory
void testFieldOnTwoPages() {
    const uint32_t at = 0x01fffffe, one = at & ~3u, two = BANK2; // banks 1 and 2 meet here
    for (Mode m1 : {WRITETHROUGH, COPYBACK, PRECISE, IMPRECISE})
        for (Mode m2 : {WRITETHROUGH, COPYBACK, PRECISE, IMPRECISE}) {
            fresh("BFINS D1,(A0){4:32} on two pages");
            const uint32_t old1 = mem.get(one, 4), old2 = mem.get(two, 4);
            const uint32_t new1 = (old1 & 0xfffff000) | 0x123, new2 = 0x45678000 | (old2 & 0xfff);
            setModes(m1, m2);
            setCacr(EDC);
            run({0xefd0, 0x1100}, at, 0, 0x12345678);
            check("PC", regs.pc, CODE + 4);
            check("memory, first page", mem.get(one, 4), m1 == COPYBACK ? old1 : new1);
            check("memory, second page", mem.get(two, 4), m2 == COPYBACK ? old2 : new2);
            uint32_t v = 0;
            check("first page cached", cached(one, &v), m1 <= COPYBACK);
            check("first page, value", v, new1);
            check("second page cached", cached(two, &v), m2 <= COPYBACK);
            check("second page, value", v, new2);
        }
}

// Exceptions of FP instructions: the vector is read as for any other one (UM60 5-9, 5.4.3), without a new line, so no
// dirty line has to go. All four lines of its set are dirty, in bank 2
void testFpVectors() {
    const struct {
        const char* name;
        std::initializer_list<uint16_t> words;
        int vector;
        uint32_t pcr, fpcr;
    } kCases[] = {
        {"the vector of the disabled FPU", {0xf200, 0x0000}, 11, 2, 0},              // FMOVE FP0,FP0, PCR.DFP
        {"the vector of FSIN", {0xf200, 0x000e}, 11, 0, 0},                          // FSIN FP0
        {"the vector of a store with an overflow", {0xf210, 0x7400}, 53, 0, 0x1000}, // FMOVE.D FP0,(A0)
    };
    for (Mode m : {WRITETHROUGH, COPYBACK})
        for (const auto& k : kCases) {
            if (k.vector != 11 && model != m68k::Model::M68060) continue; // without an FPU it is always vector 11
            fresh(k.name);
            const uint32_t at = 4 * (uint32_t)k.vector, B = BANK2 + (at & ~15u);
            setDefault(m);
            setModes(PRECISE, COPYBACK);
            setCacr(EDC);
            for (int w = 0; w < 4; w++) writeL(way(B, w), 0xd0000000u + (uint32_t)w);
            m68k::Control060Registers c;
            cpu.getControl060Registers(c);
            c.pcr |= k.pcr;
            expect("setControl060Registers()", cpu.setControl060Registers(c));
            m68k::M68060FpuRegisters f;
            memset(&f, 0, sizeof f);
            f.fpcr = k.fpcr;
            f.fp[0].signExp = 0x7000;
            f.fp[0].mant = 0x8000000000000000ull;
            expect("setRegisters() of the FPU", fpu.setRegisters(f));
            run(k.words, A);
            check("the handler", regs.pc, handler(k.vector));
            uint32_t reads = 0, wrong = 0;
            for (const Call& call : mem.log)
                if (call.kind == 'r') (call.addr == at && call.size == 4 ? reads : wrong)++;
            check("one read of the vector", reads, 1);
            check("other reads", wrong, 0);
            check("no push", writesTo(BANK2, BANK2 + 0x10000), 0);
            c.pcr &= ~2u;
            expect("setControl060Registers()", cpu.setControl060Registers(c));
            check("the vector is not in the cache", cached(at), false);
            for (int w = 0; w < 4; w++) check("the dirty line is still there", cached(way(B, w)), true);
        }
    m68k::M68060FpuRegisters f;
    memset(&f, 0, sizeof f);
    expect("setRegisters() of the FPU", fpu.setRegisters(f));
    // A vector that is in the cache comes from there ("handled in the normal manner")
    fresh("the vector of FSIN, in the cache");
    setCacr(EDC);
    readL(44);
    run({0xf200, 0x000e}, 0);
    check("the handler", regs.pc, handler(11));
    for (const Call& call : mem.log) check("no read", call.kind == 'r', false);
}

// FIC: half the instruction cache, as FOC for data (choice: index bits 9-4)
void testHalfInstructionCache() {
    for (int half = 0; half < 2; half++) {
        fresh(half ? "FIC = 1" : "FIC = 0");
        setCacr(EIC | (half ? FIC : 0));
        const uint32_t L = 0x6000;
        for (uint32_t k = 0; k < 5; k++)
            for (uint32_t a = 0; a < 32; a += 2) mem.put(L + 0x400 * k + a, 2, NOP);
        for (uint32_t k = 0; k < 5; k++) fetchLine(L + 0x400 * k, 2);
        setCacr(EIC | NAI | (half ? FIC : 0)); // the probes do not allocate
        int kept = 0;
        for (uint32_t k = 0; k < 5; k++) kept += fetchLine(L + 0x400 * k, 2).empty();
        check("lines kept of five", (unsigned)kept, half ? 4 : 5);
    }
}

// hasDirtyCacheLines(), and loadState(): the caches empty, dirty data dropped
void testState() {
    fresh("hasDirtyCacheLines()");
    setMode(A, COPYBACK);
    setCacr(EDC);
    check("fresh", cpu.hasDirtyCacheLines(), false);
    readL(A);
    check("a clean line", cpu.hasDirtyCacheLines(), false);
    writeL(A, 5);
    check("a dirty line", cpu.hasDirtyCacheLines(), true);
    cpush(1, 3, 0);
    check("after CPUSHA", cpu.hasDirtyCacheLines(), false);
    // Without a TTR and with the default mode writethrough: the caches alone decide which way an access takes
    fresh("a cache switched on under CDIS");
    m68k::Mmu060Registers none;
    memset(&none, 0, sizeof none);
    expect("setMmu060Registers()", cpu.setMmu060Registers(none));
    expect("setCacheDisabled(true)", cpu.setCacheDisabled(true));
    setCacr(EDC);
    run({0x2010, 0x2010, 0x2010}, A); // MOVE.L (A0),D0, three times; nothing but setCacheDisabled() between them
    same("CDIS: a bus read", calls(), "r4 1000040");
    expect("setCacheDisabled(false)", cpu.setCacheDisabled(false));
    mem.log.clear();
    cpu.step();
    same("a line read", calls(), lineRead(A));
    mem.log.clear();
    cpu.step();
    same("a hit", calls(), "");
    fresh("loadState()");
    setMode(A, COPYBACK);
    setCacr(EDC);
    m68k::CpuState st;
    cpu.saveState(st);
    writeL(A, 0x99999999);
    expect("loadState()", cpu.loadState(st));
    check("no dirty line", cpu.hasDirtyCacheLines(), false);
    check("the line is gone", cached(A), false);
    check("memory is old", mem.get(A, 4), pattern(A));
}

// ---- 8. Snooping ----

// The 68060 has 128 sets, twice those of the 68040: lines in both halves, and in the first and last way
void testSnoop() {
    for (uint32_t set : {4u, 63u, 64u, 68u, 127u}) {
        const uint32_t a = BANK1 + 16 * set;
        uint32_t v[4][4];
        auto fill = [&](const char* name) { // four dirty lines in the set
            fresh(name);
            setMode(a, COPYBACK);
            setCacr(EDC);
            for (int w = 0; w < 4; w++)
                for (uint32_t i = 0; i < 4; i++) writeL(way(a, w) + 4 * i, v[w][i] = 0x12345600 + 16 * (uint32_t)w + i);
            mem.log.clear();
        };
        for (int w = 0; w < 4; w++) {
            const uint32_t line = way(a, w);
            fill("cacheSnoopRead() of a dirty line");
            expect("the result", cpu.cacheSnoopRead(line + 8, 4));
            same("a push", calls(), push(line, v[w]));
            check("the line is kept", cached(line), true);
            mem.log.clear();
            cpush(1, 1, line);
            same("not dirty any more", calls(), "");

            fill("cacheSnoopWrite() to a part of a dirty line");
            expect("the result", cpu.cacheSnoopWrite(line + 8, 4));
            same("a push", calls(), push(line, v[w]));
            check("the line is invalid", cached(line), false);
            check("the next line of the set is kept", cached(way(a, (w + 1) & 3)), true);

            fill("cacheSnoopWrite() to a whole dirty line");
            expect("the result", cpu.cacheSnoopWrite(line, 16));
            same("no push", calls(), "");
            check("the line is invalid", cached(line), false);
        }
    }
    for (uint32_t l : {CODE + 0x80, CODE + 0x480}) { // sets 8 and 72
        fresh("snooping and the instruction cache");
        setCacr(EIC);
        fetchLine(l);
        same("a hit", fetchLine(l), "");
        expect("the result", cpu.cacheSnoopRead(l, 16));
        same("cacheSnoopRead() keeps the line", fetchLine(l), "");
        expect("the result", cpu.cacheSnoopWrite(l + 16, 16));
        same("cacheSnoopWrite() to the next line keeps it", fetchLine(l), "");
        expect("the result", cpu.cacheSnoopWrite(l + 4, 1));
        expect("cacheSnoopWrite() invalidates it", !fetchLine(l).empty());
    }
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68060)) {
        printf("m68060 cache_test: no 68060 in this build\n");
        return 0;
    }
    mem.inhibitLine = 1;
    mem.cpu = &cpu;
    expect("set68060() refused", cpu.set68060(&unit, &fpu));
    for (m68k::Model m : {m68k::Model::M68060, m68k::Model::M68LC060, m68k::Model::M68EC060}) {
        const int before = failures;
        model = m;
        testReadMiss();
        testReadHit();
        testWriteMiss();
        testWriteHit();
        testCinvCpush();
        testCacheOpcodes();
        testInstructionCache();
        testCacr();
        testSpecial();
        testMove16Dirty();
        testRandom();
        testBufferedWrites();
        testBufferedFastPage();
        testPrecise();
        testPushErrors();
        testReadErrors();
        testOneInstruction();
        testPushErrorAndException();
        testLateErrors();
        testBuscrLock();
        testLockedPush();
        testFpVectors();
        testFieldOnTwoPages();
        testHalfInstructionCache();
        testState();
        testSnoop();
        if (failures != before) printf("  %d failures on model %d\n", failures - before, (int)m);
    }
    printf("m68060 cache_test: %s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures != 0;
}
