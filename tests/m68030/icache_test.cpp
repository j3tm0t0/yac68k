// Tests of the MC68030's instruction cache (M12.7).
//
// Sources: the MC68030 User's Manual (UM30), section 6: 6-1 to 6-6 (organization, logical tags with FC2, hits that do
// not use the MMU, CIOUT, single entry fills), 6-20 to 6-23 (reset, CACR: EI, FI, CEI, CI, IBE; CAAR) and 5-10 (CDIS);
// the M12 design on yac68k issue #16 (section 5, and the choice for "an invalid translation" of UM30 6-3) and the
// public interface in yac68k/m68k.h. Written from these, apart from src/m68030_cache.inc.
//
// How far ahead the CPU prefetches is not in the manual, so it is not compared: a pass of a loop is checked by which
// long words of its code it reads from the Bus.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 300) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}

// The loop at CODE (line 0: long words $1000, $1004, $1008), a second line at OTHER with the same index and another
// tag, other code at CODE2 (another page, line 4)
const uint32_t CODE = 0x1000, OTHER = 0x1100, CODE2 = 0x2040, STACK = 0x20000, USTACK = 0x30000;
const uint16_t NOP = 0x4e71;
uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// CACR (UM30 6-21)
const uint32_t EI = 1, FI = 2, CEI = 4, CI = 8, IBE = 0x10;

// ---- The bus: 1 MB, mirrored, 32-bit ports. Logs reads, writes and busLock(); can fail one read ----

struct Call {
    bool write;
    int size; // 0: busLock()
    uint32_t addr;
    int fc;
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x100000];
    Call log[4096];
    int count = 0;
    uint32_t failAddr = 0xffffffff; // the next read that includes this byte fails, once

    uint8_t& at(uint32_t a) { return m[a & 0xfffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) at(a + (uint32_t)i) = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void note(bool write, int size, uint32_t a, int fc) {
        if (count < 4096) log[count++] = Call{write, size, a, fc};
    }
    uint32_t in(uint32_t a, int size, int fc) {
        note(false, size, a, fc);
        if (failAddr - a < (uint32_t)size) {
            failAddr = 0xffffffff;
            cpu->busError(a, false, fc);
        }
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note(true, size, a, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool locked) override { note(locked, 0, 0, 0); }
};

Mem mem;

// L: NOP; ADDQ.L #1,D1; NOP; DBF D0,L. A pass from L is four instructions
const uint16_t LOOP[] = {NOP, 0x5281, NOP, 0x51c8, 0xfff8};
const int PASS = 4;

// Memory: vectors (VBR = 0), a handler of NOPs for each vector, the loop at CODE, NOPs elsewhere
void fill() {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.put(a, 2, NOP);
    mem.put(0, 4, STACK);
    mem.put(4, 4, CODE);
    for (int v = 2; v < 256; v++) mem.put((uint32_t)v * 4, 4, handler(v));
    for (int i = 0; i < 5; i++) mem.put(CODE + 2 * (uint32_t)i, 2, LOOP[i]);
    mem.failAddr = 0xffffffff;
}

// Registers: PC, SR, D0 = 1000 (passes), D1 = 0, A2 = CODE; the prefetch from memory
void start(m68k::Cpu& cpu, uint32_t pc, uint16_t sr = 0x2700) {
    mem.cpu = &cpu;
    m68k::Registers r;
    cpu.getRegisters(r);
    r.pc = pc;
    r.sr = sr;
    r.ssp = STACK;
    r.usp = USTACK;
    r.d[0] = 1000;
    r.d[1] = 0;
    r.a[2] = CODE;
    r.prefetch[0] = (uint16_t)mem.get(pc, 2);
    r.prefetch[1] = (uint16_t)mem.get(pc + 2, 2);
    cpu.setRegisters(r);
    mem.count = 0;
}
m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}
void setReg(m68k::Cpu& cpu, bool address, int n, uint32_t v) {
    m68k::Registers r = regs(cpu);
    (address ? r.a : r.d)[n] = v;
    cpu.setRegisters(r);
}
void steps(m68k::Cpu& cpu, int n) {
    mem.cpu = &cpu;
    for (int i = 0; i < n; i++) cpu.step();
}
// Steps until the PC is pc (at most n steps); whether it got there
bool stepTo(m68k::Cpu& cpu, uint32_t pc, int n = 50) {
    for (int i = 0; i < n; i++) {
        if (regs(cpu).pc == pc) return true;
        steps(cpu, 1);
    }
    return regs(cpu).pc == pc;
}

void setCacr(m68k::Cpu& cpu, uint32_t cacr, uint32_t caar = 0) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = cacr;
    c.caar = caar;
    check("setControlRegisters()", "accepted", cpu.setControlRegisters(c), true);
}
uint32_t cacr(const m68k::Cpu& cpu) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    return c.cacr;
}

// Program reads (FC 2 or 6) since mem.count was cleared, of the long words in [lo, hi)
int codeReads(uint32_t lo = 0, uint32_t hi = 0xffffffff) {
    int n = 0;
    for (int i = 0; i < mem.count; i++) {
        const Call& c = mem.log[i];
        if (!c.write && c.size && (c.fc & 3) == 2 && c.addr >= lo && c.addr < hi) n++;
    }
    return n;
}
bool readLong(uint32_t a) { return codeReads(a, a + 4) > 0; }
// Table search accesses (FC 5) and busLock() calls since mem.count was cleared
int walkCalls() {
    int n = 0;
    for (int i = 0; i < mem.count; i++) n += mem.log[i].size == 0 || mem.log[i].fc == 5;
    return n;
}

// One pass of the loop from L; the reads of its three long words
int pass(m68k::Cpu& cpu) {
    mem.count = 0;
    steps(cpu, PASS);
    return codeReads(CODE, CODE + 12);
}

struct Machine {
    m68k::Cpu cpu;
    bool ok;
    Machine() : cpu(&mem), ok(cpu.setModel(m68k::Model::M68030)) {
        fill();
        mem.cpu = &cpu;
        cpu.reset();
        start(cpu, CODE);
    }
};

// ---- Fills and hits ----

void testFill() {
    const char* name = "fill";
    Machine m;
    setCacr(m.cpu, EI);
    check(name, "first pass: the three long words", (unsigned long)pass(m.cpu), 3);
    check(name, "second pass: hits", (unsigned long)pass(m.cpu), 0);
    check(name, "D1 after two passes", regs(m.cpu).d[1], 2);
    // Without EI every pass reads its code (the holding register only)
    setCacr(m.cpu, 0);
    check(name, "EI = 0", (unsigned long)pass(m.cpu), 3);
    // Disabling keeps the entries (UM30 6-23)
    setCacr(m.cpu, EI);
    check(name, "EI again: the entries are still there", (unsigned long)pass(m.cpu), 0);
    check(name, "CACR reads EI", cacr(m.cpu), EI);
}

// A line holds four long words under one tag. A miss with another tag replaces the line: the long words that the other
// code did not use become invalid too. A tag match fills only the missing long word (UM30 6-5, 6-6)
void testLines() {
    const char* name = "lines";
    Machine m;
    mem.put(OTHER, 2, 0x4ed2); // JMP (A2): only the long word at OTHER
    setCacr(m.cpu, EI);
    pass(m.cpu);
    check(name, "cached", (unsigned long)pass(m.cpu), 0);
    m68k::Registers r = regs(m.cpu);
    mem.put(CODE2, 2, 0x4ed4); // JMP (A4)
    start(m.cpu, CODE2);
    setReg(m.cpu, true, 4, OTHER);
    setReg(m.cpu, false, 0, r.d[0]);
    mem.count = 0;
    if (!check(name, "at CODE through OTHER", stepTo(m.cpu, CODE), true)) return;
    check(name, "OTHER's long word read", readLong(OTHER), true);
    check(name, "nothing else of OTHER's line read", (unsigned long)codeReads(OTHER + 4, OTHER + 16), 0);
    steps(m.cpu, PASS);
    check(name, "all three long words again (the line was replaced)", (unsigned long)codeReads(CODE, CODE + 12), 3);
    check(name, "and cached again", (unsigned long)pass(m.cpu), 0);
    // CEI clears one long word; then only that one is read again (the tag still matches)
    setCacr(m.cpu, EI | CEI, CODE + 4);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "CEI: one long word", (unsigned long)codeReads(CODE, CODE + 12), 1);
    check(name, "CEI: the one at CAAR", readLong(CODE + 4), true);
}

// FC2 is part of the tag: user code does not hit supervisor entries (UM30 6-5). After start() the first long word is
// in the prefetch; a first pass reads the other two if they miss
void testFc2() {
    const char* name = "FC2";
    Machine m;
    setCacr(m.cpu, EI);
    pass(m.cpu);
    check(name, "supervisor: cached", (unsigned long)pass(m.cpu), 0);
    start(m.cpu, CODE, 0x0000);
    steps(m.cpu, PASS);
    check(name, "user: misses", (unsigned long)codeReads(CODE + 4, CODE + 12), 2);
    for (int i = 0; i < mem.count; i++)
        if (mem.log[i].size && (mem.log[i].fc & 3) == 2) check(name, "user FC", (unsigned long)mem.log[i].fc, 2);
    check(name, "user: cached", (unsigned long)pass(m.cpu), 0);
    start(m.cpu, CODE, 0x2700);
    steps(m.cpu, PASS);
    check(name, "supervisor again: the user entries replaced it", (unsigned long)codeReads(CODE + 4, CODE + 12), 2);
}

// FI: hits are used, misses are not stored (UM30 6-22)
void testFreeze() {
    const char* name = "freeze";
    Machine m;
    mem.put(OTHER, 2, 0x4ed2); // JMP (A2)
    setCacr(m.cpu, EI);
    pass(m.cpu);
    setCacr(m.cpu, EI | FI);
    check(name, "frozen: hits", (unsigned long)pass(m.cpu), 0);
    const uint32_t d0 = regs(m.cpu).d[0];
    mem.put(CODE2, 2, 0x4ed4); // JMP (A4)
    start(m.cpu, CODE2);
    setReg(m.cpu, true, 4, OTHER);
    setReg(m.cpu, false, 0, d0);
    if (!check(name, "at CODE through OTHER", stepTo(m.cpu, CODE), true)) return;
    check(name, "OTHER did not replace the line", (unsigned long)pass(m.cpu), 0);
    setCacr(m.cpu, EI | FI | CI);
    check(name, "frozen and cleared: a miss", (unsigned long)pass(m.cpu), 3);
    check(name, "not stored", (unsigned long)pass(m.cpu), 3);
    check(name, "CACR: FI and EI; CI reads 0", cacr(m.cpu), EI | FI);
}

// CEI without a tag compare, and CEI and CI whatever EI and FI are (UM30 6-22). IBE is kept; the clear bits read 0
void testClear() {
    const char* name = "clear";
    Machine m;
    setCacr(m.cpu, EI | IBE);
    pass(m.cpu);
    check(name, "cached", (unsigned long)pass(m.cpu), 0);
    check(name, "CACR keeps IBE", cacr(m.cpu), EI | IBE);
    setCacr(m.cpu, FI | CEI, 0xabcde008); // EI = 0, frozen; CAAR bits 7-2 select the long word at CODE + 8
    check(name, "CEI reads 0", cacr(m.cpu), FI);
    setCacr(m.cpu, EI);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "CEI of another tag: one long word", (unsigned long)codeReads(CODE, CODE + 12), 1);
    check(name, "CEI: the long word at CODE + 8", readLong(CODE + 8), true);
    pass(m.cpu);
    setCacr(m.cpu, FI | CI);
    setCacr(m.cpu, EI);
    check(name, "CI while disabled and frozen", (unsigned long)pass(m.cpu), 3);
}

// CEI selects any of the 64 long words: the loop in line 15 (UM30 6-23, figure 6-15: CAAR bits 7-2)
void testCeiIndex() {
    const char* name = "CEI index";
    Machine m;
    const uint32_t base = CODE + 0xf0;
    for (int i = 0; i < 5; i++) mem.put(base + 2 * (uint32_t)i, 2, LOOP[i]);
    start(m.cpu, base);
    setCacr(m.cpu, EI);
    steps(m.cpu, 2 * PASS);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "cached", (unsigned long)codeReads(base, base + 12), 0);
    setCacr(m.cpu, EI | CEI, base + 4);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "one long word", (unsigned long)codeReads(base, base + 12), 1);
    check(name, "the one at CAAR", readLong(base + 4), true);
    // CI clears the high lines too, not only the first of the 64 long words
    setCacr(m.cpu, EI | CI);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "CI: line 15 read again", (unsigned long)codeReads(base, base + 12), 3);
}

// CDIS: no hits and no fills, the entries stay (UM30 5-10, 6-3)
void testCdis() {
    const char* name = "CDIS";
    Machine m;
    setCacr(m.cpu, EI);
    pass(m.cpu);
    check(name, "setCacheDisabled(true)", m.cpu.setCacheDisabled(true), true);
    check(name, "disabled: reads", (unsigned long)pass(m.cpu), 3);
    check(name, "setCacheDisabled(false)", m.cpu.setCacheDisabled(false), true);
    check(name, "enabled: the entries", (unsigned long)pass(m.cpu), 0);
    check(name, "setCacheDisabled(true)", m.cpu.setCacheDisabled(true), true);
    m68k::CpuState s;
    m.cpu.saveState(s);
    check(name, "CpuState::cacheDisabled", s.cacheDisabled, true);
    check(name, "setCacheDisabled(false)", m.cpu.setCacheDisabled(false), true);
    check(name, "loadState() with cacheDisabled", m.cpu.loadState(s), true);
    check(name, "CDIS restored: reads", (unsigned long)pass(m.cpu), 3);
    check(name, "setCacheDisabled(false)", m.cpu.setCacheDisabled(false), true);
    check(name, "enabled: loadState() emptied the cache", (unsigned long)pass(m.cpu), 3);
    check(name, "enabled: filled", (unsigned long)pass(m.cpu), 0);
    m68k::CacheState c;
    check(name, "saveCacheState(): not for the 68030 yet", m.cpu.saveCacheState(c), false);
}

// A short branch discards a failed prefetch. CDIS still bypasses a cached target while the fault is pending.
void testBranchPastFailedFetch() {
    const char* name = "CDIS on a branch past a failed fetch";
    Machine m;
    setCacr(m.cpu, EI);
    start(m.cpu, CODE + 12);
    steps(m.cpu, 1); // cache the NOP at CODE + 16
    start(m.cpu, CODE + 12);
    steps(m.cpu, 1);
    check(name, "target cached", readLong(CODE + 16), false);

    mem.put(CODE + 16, 2, 0x7207); // MOVEQ #7,D1
    mem.put(CODE + 2, 2, 0x600c); // BRA.S to CODE + 16
    m.cpu.setCacheDisabled(true);
    mem.failAddr = CODE + 4;
    start(m.cpu, CODE);
    steps(m.cpu, 3);
    check(name, "prefetch failed", mem.failAddr, 0xffffffff);
    check(name, "target read from the Bus", readLong(CODE + 16), true);
    check(name, "MOVEQ ran", regs(m.cpu).d[1], 7);
}

// Reset clears all entries and CACR (UM30 6-20)
void testReset() {
    const char* name = "reset";
    Machine m;
    setCacr(m.cpu, EI | FI | IBE);
    setCacr(m.cpu, EI | IBE);
    pass(m.cpu);
    check(name, "cached", (unsigned long)pass(m.cpu), 0);
    m.cpu.reset();
    check(name, "CACR", cacr(m.cpu), 0);
    start(m.cpu, CODE);
    setCacr(m.cpu, EI);
    steps(m.cpu, PASS);
    check(name, "after reset: misses", (unsigned long)codeReads(CODE + 4, CODE + 12), 2);
}

// A data write does not change the instruction cache: the loop runs the old ADDQ until CI (UM30 6-1: separate caches)
void testStale() {
    const char* name = "stale code";
    Machine m;
    setCacr(m.cpu, EI);
    pass(m.cpu);
    pass(m.cpu);
    const uint32_t d0 = regs(m.cpu).d[0];
    mem.put(CODE2, 2, 0x3683);     // MOVE.W D3,(A3)
    mem.put(CODE2 + 2, 2, 0x4ed2); // JMP (A2)
    start(m.cpu, CODE2);
    setReg(m.cpu, true, 3, CODE + 2);
    setReg(m.cpu, false, 3, 0x5481); // ADDQ.L #2,D1
    setReg(m.cpu, false, 0, d0);
    if (!check(name, "at CODE", stepTo(m.cpu, CODE), true)) return;
    check(name, "written to memory", mem.get(CODE + 2, 2), 0x5481);
    uint32_t d1 = regs(m.cpu).d[1];
    check(name, "no reads", (unsigned long)pass(m.cpu), 0);
    check(name, "the old ADDQ #1 runs", regs(m.cpu).d[1] - d1, 1);
    setCacr(m.cpu, EI | CI);
    pass(m.cpu); // the pipe may still hold the old word
    d1 = regs(m.cpu).d[1];
    pass(m.cpu);
    check(name, "after CI: ADDQ #2", regs(m.cpu).d[1] - d1, 2);
}

void mmuOn(m68k::Cpu& cpu, uint32_t tc, uint32_t tt0, uint32_t tt1);

// A bus error in a fill marks the long word it would fill invalid, whatever its tag (UM30 6-15, 7-83); the other long
// words of the line stay. Not with FI or CIOUT
void testBusError() {
    const char* name = "bus error";
    Machine m;
    setCacr(m.cpu, EI);
    pass(m.cpu);
    // Another tag: the fetch at OTHER + 4 fails; the long word it would fill becomes invalid (UM30 6-15, 7-83), the
    // rest of CODE's line stays
    mem.put(CODE2, 2, 0x4ed4); // JMP (A4)
    start(m.cpu, CODE2);
    setReg(m.cpu, true, 4, OTHER + 4);
    mem.failAddr = OTHER + 4;
    if (!check(name, "the handler", stepTo(m.cpu, handler(2)), true)) return;
    check(name, "the failed read was OTHER + 4's", mem.failAddr, 0xffffffff);
    start(m.cpu, CODE); // the prefetch holds the first long word
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "CODE + 4 invalid, CODE + 8 kept", (unsigned long)codeReads(CODE + 4, CODE + 12), 1);
    check(name, "the read is CODE + 4", readLong(CODE + 4), true);
    // The same tag: the fetch of the long word that CEI cleared fails; the others stay valid
    setCacr(m.cpu, EI | CEI, CODE + 4);
    mem.put(CODE2, 2, 0x4ed2); // JMP (A2)
    start(m.cpu, CODE2);
    mem.failAddr = CODE + 4;
    if (!check(name, "the handler (same tag)", stepTo(m.cpu, handler(2)), true)) return;
    start(m.cpu, CODE);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "only the failed long word again", (unsigned long)codeReads(CODE + 4, CODE + 12), 1);
    check(name, "it is CODE + 4", readLong(CODE + 4), true);
    // With FI, and under CIOUT (TT0 with CI), the cache is out of the fill: the bus error leaves CODE + 4 valid
    for (int ci = 0; ci < 2; ci++) {
        const char* what = ci ? "CIOUT: CODE + 4 kept" : "FI: CODE + 4 kept";
        if (ci) {
            mmuOn(m.cpu, 0, 0x00008507, 0); // TC.E = 0, TT0: all addresses and FC, RWM, CI
            setCacr(m.cpu, EI);
        } else {
            setCacr(m.cpu, EI | FI);
        }
        mem.put(CODE2, 2, 0x4ed4); // JMP (A4)
        start(m.cpu, CODE2);
        setReg(m.cpu, true, 4, OTHER + 4);
        mem.failAddr = OTHER + 4;
        if (!check(what, "the handler", stepTo(m.cpu, handler(2)), true)) return;
        if (ci) mmuOn(m.cpu, 0, 0, 0);
        setCacr(m.cpu, EI);
        start(m.cpu, CODE);
        mem.count = 0;
        steps(m.cpu, PASS);
        check(what, "no read", (unsigned long)codeReads(CODE + 4, CODE + 12), 0);
    }
}

// A change of model empties the cache, also into and out of the 68030 (README, "MC68030")
void testModels() {
    const char* name = "models";
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020)) return;
    m68k::Cpu cpu(&mem);
    fill();
    check(name, "68020", cpu.setModel(m68k::Model::M68020), true);
    start(cpu, CODE);
    setCacr(cpu, EI);
    pass(cpu);
    check(name, "68020: cached", (unsigned long)pass(cpu), 0);
    // CDIS is an input of both models: it stays
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), true);
    check(name, "to the 68030", cpu.setModel(m68k::Model::M68030), true);
    start(cpu, CODE);
    pass(cpu);
    check(name, "CDIS kept: no fills", (unsigned long)pass(cpu), 3);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), true);
    check(name, "to the 68020", cpu.setModel(m68k::Model::M68020), true);
    start(cpu, CODE);
    pass(cpu);
    pass(cpu);
    for (int k = 0; k < 3; k++) {
        const m68k::Model model = k == 1 ? m68k::Model::M68020 : m68k::Model::M68030;
        check(name, "setModel()", cpu.setModel(model), true);
        start(cpu, CODE);
        check(name, "CACR EI kept", cacr(cpu), EI);
        steps(cpu, PASS);
        check(name, k == 1 ? "back to the 68020: empty" : "to the 68030: empty",
              (unsigned long)codeReads(CODE + 4, CODE + 12), 2);
        check(name, "cached in the new model", (unsigned long)pass(cpu), 0);
    }
}

// ---- With the MMU ----

// Short tables, 4 KB pages, TIA 10, TIB 10: logical = physical for the first 1 MB (pages 0 to $ff)
const uint32_t TABLE_A = 0x80000, TABLE_B = 0x81000;
const uint32_t TC_ON = 0x80c0aa00;
uint32_t pageDescriptor(uint32_t page) { return page << 12 | 1; }
void mmuOn(m68k::Cpu& cpu, uint32_t tc = TC_ON, uint32_t tt0 = 0, uint32_t tt1 = 0);
void mmuOn(m68k::Cpu& cpu, uint32_t tc, uint32_t tt0, uint32_t tt1) {
    mem.put(TABLE_A, 4, TABLE_B | 2);
    for (uint32_t p = 0; p < 0x100; p++) mem.put(TABLE_B + 4 * p, 4, pageDescriptor(p));
    m68k::MmuRegisters r;
    cpu.getMmuRegisters(r);
    r.tc = tc;
    r.crp = (uint64_t)0x7fff0002 << 32 | TABLE_A;
    r.tt0 = tt0;
    r.tt1 = tt1;
    check("setMmuRegisters()", "accepted", cpu.setMmuRegisters(r), true);
}
void flushAtc(m68k::Cpu& cpu) { // setMmuRegisters() flushes the ATC, as PMOVE without FD
    m68k::MmuRegisters r;
    cpu.getMmuRegisters(r);
    check("setMmuRegisters()", "accepted", cpu.setMmuRegisters(r), true);
}

// A hit uses no translation: no table search after the ATC is flushed (UM30 6-1, 6-3)
void testNoTranslation() {
    const char* name = "hit without translation";
    Machine m;
    mmuOn(m.cpu);
    setCacr(m.cpu, EI);
    mem.count = 0;
    steps(m.cpu, PASS);
    check(name, "the first pass searches the tables", walkCalls() > 0, true);
    pass(m.cpu);
    flushAtc(m.cpu);
    check(name, "cached", (unsigned long)pass(m.cpu), 0);
    check(name, "no table search", (unsigned long)walkCalls(), 0);
}

// CIOUT: the CI bit of the page descriptor or of the matching TTx keeps fetches out of the cache (UM30 6-3)
void testCiout() {
    const char* name = "CIOUT";
    {
        Machine m;
        mmuOn(m.cpu);
        mem.put(TABLE_B + 4 * 1, 4, pageDescriptor(1) | 0x40); // CI for page 1 (CODE)
        flushAtc(m.cpu);
        setCacr(m.cpu, EI);
        pass(m.cpu);
        check(name, "page with CI: not cached", (unsigned long)pass(m.cpu), 3);
        mem.put(TABLE_B + 4 * 1, 4, pageDescriptor(1));
        flushAtc(m.cpu);
        pass(m.cpu);
        check(name, "page without CI: cached", (unsigned long)pass(m.cpu), 0);
    }
    // TT0 and TT1: all addresses, all FC, RWM; with or without CI. When both match, their CI bits are ORed (UM30 9-16)
    const uint32_t TT = 0x00008107, TT_CI = 0x00008507, TT_CI_HIGH = 0xff008507; // the last for A31-A24 = $FF only
    const struct {
        uint32_t tt0, tt1;
        bool ci;
        const char* what;
    } cases[] = {{TT, 0, false, "TT0 without CI"}, {TT_CI, 0, true, "TT0 with CI"},
                 {0, TT, false, "TT1 without CI"}, {0, TT_CI, true, "TT1 with CI"},
                 {TT, TT_CI, true, "both, CI in TT1"}, {TT_CI, TT, true, "both, CI in TT0"},
                 {TT, TT, false, "both without CI"}, {TT, TT_CI_HIGH, false, "TT1 with CI does not match"},
                 {TT_CI_HIGH, TT, false, "TT0 with CI does not match"}};
    for (const auto& k : cases) {
        Machine m;
        mmuOn(m.cpu, TC_ON, k.tt0, k.tt1);
        setCacr(m.cpu, EI);
        pass(m.cpu);
        check(k.what, k.ci ? "not cached" : "cached", (unsigned long)pass(m.cpu), k.ci ? 3 : 0);
        check(k.what, "no table search", (unsigned long)walkCalls(), 0);
        // Translation off: nothing to say CI, whatever the last translation said
        m68k::MmuRegisters r;
        m.cpu.getMmuRegisters(r);
        r.tc = r.tt0 = r.tt1 = 0;
        check(name, "setMmuRegisters()", m.cpu.setMmuRegisters(r), true);
        setCacr(m.cpu, EI | CI);
        pass(m.cpu);
        check(name, "translation off: cached", (unsigned long)pass(m.cpu), 0);
    }
}

// The choice for "unless an invalid translation resides in the MMU" (UM30 6-3): a hit is not used when an ATC entry
// with B translates the address; the fetch then takes the bus error. Not when TTx matches or TC.E = 0
void testInvalidTranslation() {
    const char* name = "invalid translation";
    for (int k = 0; k < 5; k++) {
        Machine m;
        mmuOn(m.cpu);
        setCacr(m.cpu, EI);
        pass(m.cpu);
        check(name, "cached", (unsigned long)pass(m.cpu), 0);
        mem.put(TABLE_B + 4 * 1, 4, 0); // page 1 (CODE) invalid
        flushAtc(m.cpu);
        if (k == 0) { // no entry for the page: the hit is used, as the manual says that the MMU is ignored
            check(name, "no ATC entry: the hit", (unsigned long)pass(m.cpu), 0);
            check(name, "no ATC entry: no search", (unsigned long)walkCalls(), 0);
            continue;
        }
        // PLOADR #6,(A0) loads the entry with B; PMOVEFD (A1),TT0, TC or TT1 (k = 2: TT0 for all; k = 3:
        // TC.E = 0; k = 4: TT1 for all; k = 1: TT0 = 0); JMP (A2)
        const uint32_t d0 = regs(m.cpu).d[0];
        mem.put(CODE2, 2, 0xf010);
        mem.put(CODE2 + 2, 2, 0x2216);
        mem.put(CODE2 + 4, 2, 0xf011);
        mem.put(CODE2 + 6, 2, k == 3 ? 0x4100 : k == 4 ? 0x0d00 : 0x0900);
        mem.put(CODE2 + 8, 2, 0x4ed2);
        mem.put(0x9000, 4, k == 2 || k == 4 ? 0x00008107u : k == 3 ? TC_ON & 0x7fffffff : 0u);
        start(m.cpu, CODE2);
        setReg(m.cpu, true, 0, CODE);
        setReg(m.cpu, true, 1, 0x9000);
        setReg(m.cpu, false, 0, d0);
        steps(m.cpu, 3);
        m68k::MmuRegisters r;
        m.cpu.getMmuRegisters(r);
        if (k == 1) {
            check(name, "entry with B: the bus error", stepTo(m.cpu, handler(2), 4), true);
            // A fault of the translation is not a bus cycle: the entries stay valid
            r.tc = 0;
            check(name, "setMmuRegisters()", m.cpu.setMmuRegisters(r), true);
            mem.count = 0;
            start(m.cpu, CODE);
            steps(m.cpu, PASS);
            check(name, "after the fault: the line still cached", (unsigned long)codeReads(CODE, CODE + 16), 0);
            continue;
        }
        const char* const what[] = {"TT0 matches: the hit", "TC.E = 0: the hit", "TT1 matches: the hit"};
        check(name, "the register", k == 2 ? r.tt0 : k == 3 ? r.tc : r.tt1, mem.get(0x9000, 4));
        check(name, "at CODE", stepTo(m.cpu, CODE, 2), true);
        check(name, what[k - 2], (unsigned long)pass(m.cpu), 0);
    }
}

// An ATC entry with B for another page does not matter: the hit is used, with and without an entry for its own page
void testOtherInvalid() {
    for (int own = 0; own < 2; own++) {
        const char* name = own ? "another page invalid, own entry" : "another page invalid, no own entry";
        Machine m;
        mmuOn(m.cpu);
        setCacr(m.cpu, EI);
        pass(m.cpu);
        check(name, "cached", (unsigned long)pass(m.cpu), 0);
        const uint32_t d0 = regs(m.cpu).d[0], other = 0x3000;
        mem.put(TABLE_B + 4 * 3, 4, 0); // page 3 invalid
        flushAtc(m.cpu);
        // PLOADR #6,(A0) loads the entry with B; PLOADR #6,(A2) that of the loop, or two NOPs; JMP (A2)
        mem.put(CODE2, 4, 0xf0102216);
        if (own) mem.put(CODE2 + 4, 4, 0xf0122216);
        mem.put(CODE2 + 8, 2, 0x4ed2);
        start(m.cpu, CODE2);
        setReg(m.cpu, true, 0, other);
        setReg(m.cpu, false, 0, d0);
        steps(m.cpu, 1);
        check(name, "PLOADR searched the tables", walkCalls() > 0, true);
        mem.count = 0;
        if (!check(name, "at CODE", stepTo(m.cpu, CODE, 4), true)) continue;
        check(name, "JMP: the hit", (unsigned long)codeReads(CODE, CODE + 12), 0);
        check(name, "the hit", (unsigned long)pass(m.cpu), 0);
        check(name, "no table search", (unsigned long)walkCalls(), 0);
        // The entry with B is there: a read of page 3 takes the bus error without a search
        mem.put(CODE2, 2, 0x4ed0); // JMP (A0)
        setCacr(m.cpu, EI | CI);
        start(m.cpu, CODE2);
        mem.count = 0;
        check(name, "page 3: the bus error", stepTo(m.cpu, handler(2), 4), true);
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].addr == TABLE_B + 4 * 3) check(name, "page 3: no search", mem.log[i].addr, 0);
    }
}

// ---- Time ----
// A fill counts as a prefetch (its share of NCC - CC, UM30 11-3), not as a data cycle of the instruction; a PMMU
// instruction that runs from the cache takes its row's CC (PFLUSHA: 12, UM30 11-60)
void testTime() {
    const char* name = "time";
    unsigned long clocks[2] = {0, 0};
    {
        Machine m;
        start(m.cpu, CODE);
        setCacr(m.cpu, EI);
        for (int i = 0; i < 2; i++) {
            const unsigned long before = (unsigned long)m.cpu.cycles();
            steps(m.cpu, PASS);
            clocks[i] = (unsigned long)m.cpu.cycles() - before;
        }
    }
    check(name, "the pass with hits is faster", clocks[1] < clocks[0], true);
    // A data cycle after a fill in the same instruction counts as a data cycle, not as a prefetch: MOVE.L (d16,A4),D0
    // and MOVE.L D0,(d16,A4) take the same clocks with EI = 1 (fills) as with EI = 0
    static const uint16_t ops[] = {0x202c, 0x2940};
    for (uint16_t op : ops) {
        unsigned long t[2] = {0, 0};
        for (int ei = 0; ei < 2; ei++) {
            Machine m;
            mem.put(CODE2, 2, op);
            mem.put(CODE2 + 2, 2, 0x0010);
            start(m.cpu, CODE2);
            setReg(m.cpu, true, 4, STACK - 0x100);
            setCacr(m.cpu, ei ? EI : 0);
            t[ei] = (unsigned long)m.cpu.step();
        }
        check(name, op == 0x202c ? "a read after a fill" : "a write after a fill", t[1], t[0]);
    }
    Machine m;
    static const uint16_t loop[] = {0xf000, 0x2400, 0x60fa}; // PFLUSHA; BRA to it
    for (int i = 0; i < 3; i++) mem.put(CODE + 2 * (uint32_t)i, 2, loop[i]);
    start(m.cpu, CODE);
    setCacr(m.cpu, EI);
    steps(m.cpu, 4);
    mem.count = 0;
    check(name, "PFLUSHA from the cache", (unsigned long)m.cpu.step(), 12);
    check(name, "PFLUSHA from the cache: bus calls", (unsigned long)mem.count, 0);
}

} // namespace

int main() {
    {
        Machine m;
        if (!m.ok) {
            printf("SKIP: no MC68030 in this build\n");
            return 0;
        }
    }
    testFill();
    testLines();
    testFc2();
    testFreeze();
    testClear();
    testCeiIndex();
    testCdis();
    testBranchPastFailedFetch();
    testReset();
    testStale();
    testBusError();
    testModels();
    testNoTranslation();
    testCiout();
    testInvalidTranslation();
    testOtherInvalid();
    testTime();
    if (failures) {
        printf("icache_test: %d FAILED\n", failures);
        return 1;
    }
    printf("icache_test: all passed\n");
    return 0;
}
