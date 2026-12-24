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
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        ((fc & 3) == 2 ? fetched : log).push_back(Call{kind, size, a, v, fc, locked});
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
void setMode(uint32_t a, Mode m) { setModes((a >> 24 & 3) == 1 ? m : bankMode[1], (a >> 24 & 3) == 2 ? m : bankMode[2]); }

void emptyCaches() { // (choice)
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
}

uint32_t pattern(uint32_t a) { return (a & 0xffff) * 0x01010101u ^ (a >> 24) * 0x11111111u; }

// Empty caches, both off; memory with a pattern; the vectors and handlers in bank 0
void fresh(const char* name) {
    title = name;
    mem.inhibitLine = 1;
    mem.locked = false;
    emptyCaches();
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

    // Exception stacking and the vector fetch do not allocate on a miss (UM60 5-9)
    fresh("exception");
    setCacr(EDC);
    run({0x4e40}, 0); // TRAP #0
    check("the handler", regs.pc, handler(32));
    check("the stack is not allocated", cached(SSP - 8), false);
    check("the vector is not allocated", cached(32 * 4), false);
    // ... but a hit is used: the stack line in the cache gets the frame
    readL(SSP - 16);
    run({0x4e40}, 0);
    uint32_t v;
    cached(SSP - 8, &v);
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

// ---- 5. Random accesses against a model of the data cache ----

// A model of the data cache from Table 5-3: lines with tag, valid, dirty and data; a set of four
struct ModelCache {
    struct Line {
        uint32_t tag = 0; // the address of the line
        bool valid = false, dirty = false;
        uint32_t d[4];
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

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68060)) {
        printf("m68060 cache_test: no 68060 in this build\n");
        return 0;
    }
    mem.inhibitLine = 1;
    expect("set68060() refused", cpu.set68060(&unit, &fpu));
    testReadMiss();
    testReadHit();
    testWriteMiss();
    testWriteHit();
    testCinvCpush();
    testInstructionCache();
    testCacr();
    testSpecial();
    testRandom();
    printf("m68060 cache_test: %s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures != 0;
}
