// Tests of the MC68030's data cache, of cache inhibit (M12.8) and of burst fills of both caches (M12.9).
//
// Sources: the MC68030 User's Manual (UM30), section 6: 6-1 to 6-3 (CIOUT, CIIN, CDIS, a hit ignores the MMU), 6-6
// to 6-10 (the data cache: tags with FC2-FC0, write-through, write allocation and figure 6-4, read-modify-write),
// 6-10 to 6-15 (single entry fills and figures 6-5 to 6-10, bus errors in a fill), 6-15 to 6-19 and 7-59 to 7-62
// (bursts, figures 6-12 and 6-13), 6-20 to 6-23 (CACR: IBE, ED, FD, CED, CD, DBE, WA; CAAR), and 7-83 and 7-88 (bus
// errors); the M12 design on yac68k issue #16 (section 5) and the public interface in yac68k/m68k.h
// (Bus::cacheInhibit(), BusClass::cacheInhibit and termination). Written from these, apart
// from src/m68030_cache.inc.
//
// Each case runs one instruction and compares the Bus calls of its operand (not the instruction fetches) with the
// calls that the manual gives.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 300) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}

const uint32_t CODE = 0x1000, STACK = 0x20000, USTACK = 0x30000;
const uint16_t NOP = 0x4e71;
uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// Data areas by port width; the Bus says that INH is not cachable
const uint32_t D32 = 0x10000, D16 = 0x50000, D8 = 0x40000, INH = 0x60000;

// CACR (UM30 6-21)
const uint32_t EI = 1, IBE = 0x10, ED = 0x100, FD = 0x200, CED = 0x400, CD = 0x800, DBE = 0x1000, WA = 0x2000;

// ---- The bus: 1 MB, mirrored. Ports by area; logs reads, writes, busLock() and cacheInhibit(); can fail one read ----

struct Call {
    char kind; // 'r', 'w', 'l' (busLock), 'i' (cacheInhibit)
    int size;
    uint32_t addr;
    int fc;
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x100000];
    Call log[4096];
    int count = 0;
    uint32_t failAddr = 0xffffffff;  // the next read that includes this byte fails, once
    uint32_t failWrite = 0xffffffff; // the next write that includes this byte fails, once (memory unchanged)
    uint32_t inhibitLong = 0xffffffff; // cacheInhibit() is true for the long word at this address too

    uint8_t& at(uint32_t a) { return m[a & 0xfffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) at(a + (uint32_t)i) = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void note(char kind, int size, uint32_t a, int fc) {
        if (count < 4096) log[count++] = Call{kind, size, a, fc};
    }
    uint32_t in(uint32_t a, int size, int fc) {
        note('r', size, a, fc);
        if (failAddr - a < (uint32_t)size) {
            failAddr = 0xffffffff;
            cpu->busError(a, false, fc);
        }
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, fc);
        if (failWrite - a < (uint32_t)size) {
            failWrite = 0xffffffff;
            cpu->busError(a, true, fc);
        }
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void busLock(bool locked) override { note('l', locked, 0, 0); }
    int portWidth(uint32_t a, int fc) override {
        (void)fc;
        a &= 0xfffff;
        return a >= D8 && a < D8 + 0x10000 ? 8 : a >= D16 && a < D16 + 0x10000 ? 16 : 32;
    }
    bool cacheInhibit(uint32_t a, int fc) override {
        note('i', 0, a, fc);
        if ((a & ~3u) == inhibitLong) return true;
        a &= 0xfffff;
        return a >= INH && a < INH + 0x10000;
    }
};

Mem mem;

// The operand's calls since mem.count was cleared, as text: "r4 10004" (read32 at $10004), "w1 ...", "i 10003"
// (cacheInhibit), "l1" / "l0" (busLock); not the instruction fetches (FC 2 and 6). FC is checked apart
const char* calls(bool withInhibit = true) {
    static char s[2048];
    s[0] = 0;
    size_t len = 0;
    for (int i = 0; i < mem.count && len < sizeof s - 32; i++) {
        const Call& c = mem.log[i];
        if (c.kind != 'l' && (c.fc & 3) == 2) continue;
        if (c.kind == 'i' && !withInhibit) continue;
        if (len) s[len++] = ' ';
        if (c.kind == 'l') len += (size_t)snprintf(s + len, sizeof s - len, "l%d", c.size);
        else if (c.kind == 'i') len += (size_t)snprintf(s + len, sizeof s - len, "i %x", c.addr);
        else len += (size_t)snprintf(s + len, sizeof s - len, "%c%d %x", c.kind, c.size, c.addr);
    }
    return s;
}
bool same(const char* name, const char* got, const char* want) {
    if (strcmp(got, want) == 0) return true;
    if (++failures <= 300) printf("  %s:\n    got  %s\n    want %s\n", name, got, want);
    return false;
}
// The operand's reads (not fetches, not cacheInhibit, not the table searches in TABLES) since mem.count was cleared
const uint32_t TABLES = 0x80000;
int dataReads() {
    int n = 0;
    for (int i = 0; i < mem.count; i++)
        n += mem.log[i].kind == 'r' && (mem.log[i].fc & 3) != 2 && (mem.log[i].addr & ~0xffffu) != TABLES;
    return n;
}

// Memory: vectors, a handler of NOPs for each vector, NOPs, and a pattern in the data areas (byte = low address byte
// + $40)
void fill() {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.put(a, 2, NOP);
    for (uint32_t a : {D32, D16, D8, INH, 0x20000u + 0x100u})
        for (uint32_t i = 0; i < 0x200; i++) mem.put(a + i, 1, (i + 0x40) & 0xff);
    mem.put(0, 4, STACK);
    mem.put(4, 4, CODE);
    for (int v = 2; v < 256; v++) mem.put((uint32_t)v * 4, 4, handler(v));
    mem.failAddr = mem.failWrite = 0xffffffff;
}

m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Runs one instruction at CODE in supervisor mode (data FC 5) with A0 = a0, D1 = d1, D2 = d2, D3 = d3; the log holds
// its calls
void run(m68k::Cpu& cpu, std::initializer_list<uint16_t> words, uint32_t a0, uint32_t d1 = 0, uint32_t d2 = 0,
         uint32_t d3 = 0, uint16_t sr = 0x2700) {
    uint32_t a = CODE;
    for (uint16_t w : words) mem.put(a, 2, w), a += 2;
    mem.put(a, 2, NOP);
    mem.cpu = &cpu;
    m68k::Registers r;
    cpu.getRegisters(r);
    r.pc = CODE;
    r.sr = sr;
    r.ssp = STACK;
    r.usp = USTACK;
    r.a[0] = a0;
    r.d[1] = d1;
    r.d[2] = d2;
    r.d[3] = d3;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    mem.count = 0;
    cpu.step();
}
// MOVE.B / MOVE.W / MOVE.L (A0),D0; the value read
uint32_t rd(m68k::Cpu& cpu, int size, uint32_t a) {
    run(cpu, {(uint16_t)(size == 1 ? 0x1010 : size == 2 ? 0x3010 : 0x2010)}, a);
    const uint32_t d0 = regs(cpu).d[0];
    return size == 1 ? d0 & 0xff : size == 2 ? d0 & 0xffff : d0;
}
// MOVE.B / MOVE.W / MOVE.L D1,(A0)
void wr(m68k::Cpu& cpu, int size, uint32_t a, uint32_t v) {
    run(cpu, {(uint16_t)(size == 1 ? 0x1081 : size == 2 ? 0x3081 : 0x2081)}, a, v);
}

void setCacr(m68k::Cpu& cpu, uint32_t cacr, uint32_t caar = 0) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = cacr;
    c.caar = caar;
    check("setControlRegisters()", "accepted", cpu.setControlRegisters(c), true);
}

struct Machine {
    m68k::Cpu cpu;
    bool ok;
    explicit Machine(uint32_t cacr = ED) : cpu(&mem), ok(cpu.setModel(m68k::Model::M68030)) {
        fill();
        mem.cpu = &cpu;
        cpu.reset();
        if (ok) setCacr(cpu, cacr);
    }
};

// ---- Fills: the bus cycles of figures 6-5 to 6-10 ----

void testFills() {
    struct Case {
        const char* name;
        int size;
        uint32_t addr;
        const char* calls;
    } cases[] = {
        // A byte at $03 (figures 6-5, 6-6, 6-7)
        {"byte at 3, 32-bit port", 1, D32 + 3, "i 10003 r4 10000"},
        {"byte at 3, 16-bit port", 1, D16 + 3, "i 50003 r2 50002 r2 50000"},
        {"byte at 3, 8-bit port", 1, D8 + 3, "i 40003 r1 40003 r1 40000 r1 40001 r1 40002"},
        // A long word at $06 (figures 6-8, 6-9, 6-10): the operand's bytes of the first entry, then the rest of it,
        // then the second entry
        {"long at 6, 32-bit port", 4, D32 + 6, "i 10006 r4 10004 i 10008 r4 10008"},
        {"long at 6, 16-bit port", 4, D16 + 6, "i 50006 r2 50006 r2 50004 i 50008 r2 50008 r2 5000a"},
        {"long at 6, 8-bit port", 4, D8 + 6,
         "i 40006 r1 40006 r1 40007 r1 40004 r1 40005 i 40008 r1 40008 r1 40009 r1 4000a r1 4000b"},
        // A word at $01: its two bytes, then the rest from the first byte of the long word
        {"word at 1, 8-bit port", 2, D8 + 1, "i 40001 r1 40001 r1 40002 r1 40000 r1 40003"},
        {"word at 1, 16-bit port", 2, D16 + 1, "i 50001 r2 50000 r2 50002"},
        {"word at 2, 32-bit port", 2, D32 + 2, "i 10002 r4 10000"},
        {"long at 0, 8-bit port", 4, D8, "i 40000 r1 40000 r1 40001 r1 40002 r1 40003"},
    };
    for (const Case& c : cases) {
        Machine m;
        if (!m.ok) return;
        const uint32_t want = mem.get(c.addr, c.size);
        check(c.name, "the value", rd(m.cpu, c.size, c.addr), want);
        same(c.name, calls(), c.calls);
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].kind != 'l' && (mem.log[i].fc & 3) != 2)
                check(c.name, "FC", (unsigned long)mem.log[i].fc, 5);
        // The same operand again: a hit, no call
        check(c.name, "again: the value", rd(m.cpu, c.size, c.addr), want);
        same(c.name, calls(), "");
        // Each long word of the entries is there: a long word read of each entry is a hit
        rd(m.cpu, 4, c.addr & ~3u);
        same(c.name, calls(), "");
    }
    // Without ED, or with CDIS: the cycles of the 68020, nothing kept
    for (int k = 0; k < 2; k++) {
        Machine m(k ? ED : 0);
        if (k) check("CDIS", "setCacheDisabled()", m.cpu.setCacheDisabled(true), true);
        const char* name = k ? "CDIS" : "ED = 0";
        rd(m.cpu, 1, D32 + 3);
        same(name, calls(), "r1 10003");
        rd(m.cpu, 1, D32 + 3);
        same(name, calls(), "r1 10003");
        rd(m.cpu, 4, D8 + 6);
        same(name, calls(), "r1 40006 r1 40007 r1 40008 r1 40009");
        if (k) {
            // CDIS keeps the contents (UM30 5-10): what was filled before is there after
            check(name, "setCacheDisabled(false)", m.cpu.setCacheDisabled(false), true);
            rd(m.cpu, 4, D32);
            m.cpu.setCacheDisabled(true);
            m.cpu.setCacheDisabled(false);
            rd(m.cpu, 4, D32);
            same("CDIS keeps the entries", calls(), "");
        }
    }
}

// A misaligned operand is one access per entry; a hit in one and a miss in the other are independent (UM30 6-6)
void testParts() {
    const char* name = "parts";
    Machine m;
    if (!m.ok) return;
    rd(m.cpu, 1, D32 + 4); // the entry at $04
    check(name, "long at 6: value", rd(m.cpu, 4, D32 + 6), mem.get(D32 + 6, 4));
    same(name, calls(), "i 10008 r4 10008");
    rd(m.cpu, 1, D32 + 0x1c); // the entry at $1c
    check(name, "long at $1e: value", rd(m.cpu, 4, D32 + 0x1e), mem.get(D32 + 0x1e, 4));
    same("parts, second line", calls(), "i 10020 r4 10020");
}

// FC2-FC0 are in the tag: the same address in another space is another entry (UM30 6-6). MOVES reads with SFC
void testSpaces() {
    const char* name = "spaces";
    Machine m;
    if (!m.ok) return;
    rd(m.cpu, 4, D32);
    // MOVES.L (A0),D0 with SFC = 1: user data, a miss
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.sfc = 1;
    check(name, "setControlRegisters()", m.cpu.setControlRegisters(c), true);
    run(m.cpu, {0x0e90, 0x0000}, D32);
    same(name, calls(), "i 10000 r4 10000");
    check(name, "MOVES: FC 1", (unsigned long)mem.log[mem.count - 1].fc, 1);
    run(m.cpu, {0x0e90, 0x0000}, D32);
    same("spaces, MOVES again", calls(), "");
    // User mode (FC 1): the same entry; supervisor data (FC 5) again: a miss, the line has FC 1's tag now
    run(m.cpu, {0x2010}, D32, 0, 0, 0, 0x0000);
    same("spaces, user mode", calls(), "");
    rd(m.cpu, 4, D32);
    same("spaces, FC 5", calls(), "i 10000 r4 10000");
    // PC-relative operands are data too, in program space: MOVE.L (d16,PC),D0 with the operand at $1100
    // (calls() leaves out FC 6, so these count the calls at $1100)
    for (int k = 0; k < 2; k++) {
        run(m.cpu, {0x203a, 0x00fe}, 0);
        int reads = 0, asks = 0;
        for (int i = 0; i < mem.count; i++) {
            const Call& c = mem.log[i];
            if (c.addr != 0x1100) continue;
            reads += c.kind == 'r' && c.size == 4 && c.fc == 6;
            asks += c.kind == 'i' && c.fc == 6;
        }
        check(name, k ? "PC-relative again: a hit" : "PC-relative: a fill", (unsigned long)(reads + asks), k ? 0 : 2);
    }
}

// ---- Writes: write-through, figure 6-4 ----

// The line of index 5 at $10050 with the tag of $10000: long words 0, 2 and 3 valid, 1 invalid (figure 6-4's
// starting point). Memory then changes behind the cache, so that a read shows whether it came from the cache
void line5(m68k::Cpu& cpu) {
    rd(cpu, 4, D32 + 0x50);
    rd(cpu, 4, D32 + 0x58);
    rd(cpu, 4, D32 + 0x5c);
    for (uint32_t i = 0x50; i < 0x60; i++) mem.put(D32 + i, 1, 0xee);
}
// Whether the long word at a comes from the cache (no read)
bool cached(m68k::Cpu& cpu, uint32_t a) {
    rd(cpu, 4, a);
    return dataReads() == 0;
}

void testWrites() {
    for (int wa = 0; wa < 2; wa++) {
        const char* mode = wa ? "WA = 1" : "WA = 0";
        // Example 1: a word write that hits: cache and memory
        {
            Machine m(ED | (wa ? WA : 0));
            if (!m.ok) return;
            line5(m.cpu);
            wr(m.cpu, 2, D32 + 0x52, 0xb2b3);
            same(mode, calls(), "w2 10052");
            check(mode, "example 1: memory", mem.get(D32 + 0x52, 2), 0xb2b3);
            mem.put(D32 + 0x52, 2, 0);
            check(mode, "example 1: the cache has the new word", rd(m.cpu, 4, D32 + 0x50), 0x9091b2b3);
            check(mode, "example 1: no read", (unsigned long)dataReads(), 0);
        }
        // Example 2: a misaligned long write, b6-b7 miss (long word 1 invalid), b8-b9 hit
        {
            Machine m(ED | (wa ? WA : 0));
            line5(m.cpu);
            wr(m.cpu, 4, D32 + 0x56, 0xb6b7b8b9);
            check(mode, "example 2: b8-b9 updated", rd(m.cpu, 4, D32 + 0x58), 0xb8b99a9b);
            check(mode, "example 2: no read", (unsigned long)dataReads(), 0);
            check(mode, "example 2: long word 1 still invalid", cached(m.cpu, D32 + 0x54), false);
        }
        // Example 3: an aligned long write, tag match, long word 1 invalid: allocated with WA only
        {
            Machine m(ED | (wa ? WA : 0));
            line5(m.cpu);
            wr(m.cpu, 4, D32 + 0x54, 0xb4b5b6b7);
            mem.put(D32 + 0x54, 4, 0);
            check(mode, "example 3: allocated", cached(m.cpu, D32 + 0x54), wa == 1);
            if (wa) check(mode, "example 3: the value", regs(m.cpu).d[0], 0xb4b5b6b7);
            check(mode, "example 3: long word 0 kept", cached(m.cpu, D32 + 0x50), true);
        }
        // Example 4: an aligned long write, another tag: WA replaces the tag, long word 1 valid, 0, 2 and 3 invalid
        {
            Machine m(ED | (wa ? WA : 0));
            line5(m.cpu);
            wr(m.cpu, 4, D32 + 0x10054, 0xc4c5c6c7);
            mem.put(D32 + 0x10054, 4, 0);
            // (a read that misses fills the line, so only one of the two is read)
            if (wa) check(mode, "example 4: the new tag", cached(m.cpu, D32 + 0x10054), true);
            else check(mode, "example 4: the old tag", cached(m.cpu, D32 + 0x50), true);
        }
        // Example 5: a misaligned long write, another tag: WA invalidates the two long words it touches (the
        // figure is partly unreadable: the design's choice), the tag stays
        {
            Machine m(ED | (wa ? WA : 0));
            line5(m.cpu);
            wr(m.cpu, 4, D32 + 0x10056, 0xd6d7d8d9);
            check(mode, "example 5: long word 2 (old tag)", cached(m.cpu, D32 + 0x58), wa == 0);
            check(mode, "example 5: long word 0 kept", cached(m.cpu, D32 + 0x50), true);
            check(mode, "example 5: long word 3 kept", cached(m.cpu, D32 + 0x5c), true);
            check(mode, "example 5: nothing for the new tag", cached(m.cpu, D32 + 0x10054), false);
        }
        // A byte write, another tag: WA invalidates the long word; a byte write, tag match, invalid long word: nothing
        {
            Machine m(ED | (wa ? WA : 0));
            line5(m.cpu);
            wr(m.cpu, 1, D32 + 0x1005d, 0x11);
            check(mode, "byte, another tag: long word 3", cached(m.cpu, D32 + 0x5c), wa == 0);
            wr(m.cpu, 1, D32 + 0x55, 0x22);
            check(mode, "byte, invalid long word: stays invalid", cached(m.cpu, D32 + 0x54), false);
        }
    }
    // Frozen: a hit is updated, WA is ignored (UM30 6-21)
    {
        const char* name = "frozen write";
        Machine m(ED | WA);
        line5(m.cpu);
        setCacr(m.cpu, ED | WA | FD);
        wr(m.cpu, 4, D32 + 0x50, 0x12345678);
        mem.put(D32 + 0x50, 4, 0);
        check(name, "hit updated", rd(m.cpu, 4, D32 + 0x50), 0x12345678);
        check(name, "from the cache", (unsigned long)dataReads(), 0);
        wr(m.cpu, 4, D32 + 0x10054, 0xc4c5c6c7);
        check(name, "aligned long, another tag: not allocated", cached(m.cpu, D32 + 0x10054), false);
        check(name, "the old tag stays", cached(m.cpu, D32 + 0x58), true);
        wr(m.cpu, 4, D32 + 0x54, 0xb4b5b6b7);
        check(name, "aligned long, invalid long word: not allocated", cached(m.cpu, D32 + 0x54), false);
    }
}

// Frozen: a read miss fills nothing (UM30 6-21); the hits stay
void testFreeze() {
    const char* name = "frozen read";
    Machine m;
    if (!m.ok) return;
    rd(m.cpu, 4, D32);
    setCacr(m.cpu, ED | FD);
    rd(m.cpu, 4, D32);
    same(name, calls(), "");
    rd(m.cpu, 1, D32 + 0x13);
    same(name, calls(), "r1 10013");
    rd(m.cpu, 1, D32 + 0x13);
    same("frozen read again", calls(), "r1 10013");
}

// CD clears all entries, CED the long word of CAAR bits 7-2 without a tag compare, whatever ED and FD are; both read
// 0 (UM30 6-21)
void testClear() {
    for (int k = 0; k < 2; k++) {
        const char* name = k ? "CED" : "CD";
        Machine m;
        if (!m.ok) return;
        for (uint32_t a = 0; a < 0x10; a += 4) rd(m.cpu, 4, D32 + 0x40 + a);
        setCacr(m.cpu, k ? CED | FD : CD, k ? 0x12345644 : 0); // CAAR: index 4, long word 1 (another tag's bits)
        m68k::ControlRegisters c;
        m.cpu.getControlRegisters(c);
        check(name, "reads 0", c.cacr, k ? FD : 0);
        setCacr(m.cpu, ED);
        check(name, "long word 1", cached(m.cpu, D32 + 0x44), false);
        check(name, "long word 2", cached(m.cpu, D32 + 0x48), k == 1);
    }
}

// Reset clears all entries and CACR; a change of model clears all entries
void testResetAndModel() {
    const char* name = "reset";
    Machine m;
    if (!m.ok) return;
    rd(m.cpu, 4, D32);
    m.cpu.reset();
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    check(name, "CACR", c.cacr, 0);
    setCacr(m.cpu, ED);
    check(name, "empty", cached(m.cpu, D32), false);
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020)) return;
    check("model", "to the 68020", m.cpu.setModel(m68k::Model::M68020), true);
    check("model", "back", m.cpu.setModel(m68k::Model::M68030), true);
    setCacr(m.cpu, ED);
    check("model", "empty", cached(m.cpu, D32), false);
}

// Memory that changes behind the CPU (another master) is stale in the cache: no snooping (design #16)
void testStale() {
    const char* name = "stale";
    Machine m;
    if (!m.ok) return;
    rd(m.cpu, 4, D32);
    mem.put(D32, 4, 0x01020304);
    check(name, "the old value", rd(m.cpu, 4, D32), 0x40414243);
    setCacr(m.cpu, ED | CD);
    check(name, "after CD", rd(m.cpu, 4, D32), 0x01020304);
}

// The caches are not in CpuState: loadState() empties both, so that nothing from after the state was saved is read.
// Without it, both are stale
void testLoadState() {
    for (int load = 0; load < 2; load++) {
        const char* name = load ? "loadState()" : "no loadState()";
        Machine m(EI | ED);
        if (!m.ok) return;
        m68k::CpuState s;
        m.cpu.saveState(s);
        // MOVE.L #$11112222,D0: run() sets the first two words as the prefetch, the third is fetched with the cache.
        // The instruction first: rd() runs at CODE too and would cache the word before it is written
        run(m.cpu, {0x203c, 0x1111, 0x2222}, 0);
        check(name, "first instruction", regs(m.cpu).d[0], 0x11112222);
        rd(m.cpu, 4, D32);
        mem.put(D32, 4, 0x01020304);
        if (load) check(name, "accepted", m.cpu.loadState(s), true);
        run(m.cpu, {0x203c, 0x1111, 0x3333}, 0);
        check(name, "instruction", regs(m.cpu).d[0], load ? 0x11113333 : 0x11112222);
        check(name, "data", rd(m.cpu, 4, D32), load ? 0x01020304 : 0x40414243);
    }
}

// A fill for another tag takes the line: the other three long words of the old tag become invalid (UM30 6-6)
void testReplace() {
    const char* name = "replace";
    Machine m;
    if (!m.ok) return;
    line5(m.cpu);
    rd(m.cpu, 4, D32 + 0x10050);
    check(name, "long word 2 of the new tag", cached(m.cpu, D32 + 0x10058), false);
    check(name, "the value", regs(m.cpu).d[0], mem.get(D32 + 0x10058, 4));
}

// ---- Bus errors (UM30 6-15, 7-83) ----

void testBusErrors() {
    // In the operand's bytes: the exception; the entry is invalid, also the old one of another tag
    {
        const char* name = "bus error in the operand";
        Machine m;
        if (!m.ok) return;
        // (line 3: the vector read of the exception fills line 0, its stacking line 15)
        rd(m.cpu, 4, D32 + 0x134); // the entry in line 3, long word 1, tag $10100
        mem.failAddr = D8 + 0x35;
        run(m.cpu, {0x1010}, D8 + 0x35);
        check(name, "the handler", regs(m.cpu).pc, handler(2));
        check(name, "the old entry is invalid", cached(m.cpu, D32 + 0x134), false);
    }
    // In the bytes that only complete the entry: no exception, the operand is there, the entry invalid
    {
        const char* name = "bus error in the rest";
        Machine m;
        mem.failAddr = D8 + 1;
        check(name, "the value", rd(m.cpu, 1, D8 + 3), 0x43);
        check(name, "no exception", regs(m.cpu).pc, CODE + 2);
        same(name, calls(), "i 40003 r1 40003 r1 40000 r1 40001");
        check(name, "the entry is invalid", (unsigned long)(rd(m.cpu, 1, D8 + 3), dataReads()), 4);
        check(name, "and then filled", (unsigned long)(rd(m.cpu, 1, D8 + 3), dataReads()), 0);
    }
    // A misaligned long word: the rest of the first entry fails, the second entry is filled
    {
        const char* name = "bus error in the rest of entry 1";
        Machine m;
        mem.failAddr = D16 + 4;
        check(name, "the value", rd(m.cpu, 4, D16 + 6), mem.get(D16 + 6, 4));
        check(name, "no exception", regs(m.cpu).pc, CODE + 2);
        same(name, calls(), "i 50006 r2 50006 r2 50004 i 50008 r2 50008 r2 5000a");
        rd(m.cpu, 4, D16 + 8);
        same("bus error: entry 2 filled", calls(), "");
        rd(m.cpu, 4, D16 + 4);
        same("bus error: entry 1 invalid", calls(), "i 50004 r2 50004 r2 50006");
    }
    // A write: a bus error after the cache was updated leaves the new value there (UM30 6-7, 7-83)
    {
        const char* name = "bus error in a write";
        Machine m;
        rd(m.cpu, 4, D32 + 0x30);
        mem.failWrite = D32 + 0x30;
        wr(m.cpu, 4, D32 + 0x30, 0x77777777);
        check(name, "the handler", regs(m.cpu).pc, handler(2));
        check(name, "memory unchanged", mem.get(D32 + 0x30, 4), 0x70717273);
        check(name, "the cache has the new value", rd(m.cpu, 4, D32 + 0x30), 0x77777777);
        check(name, "no read", (unsigned long)dataReads(), 0);
    }
}

// ---- Read-modify-write (UM30 6-10) ----

void testRmw() {
    // CAS: the read always misses and fills; the write is a write (hit)
    {
        const char* name = "CAS";
        Machine m;
        if (!m.ok) return;
        rd(m.cpu, 4, D32 + 0x70);
        // CAS.L D2,D3,(A0): D2 = the value, so it writes D3
        run(m.cpu, {0x0ed0, 0x00c2}, D32 + 0x70, 0, mem.get(D32 + 0x70, 4), 0x11223344);
        same(name, calls(false), "l1 r4 10070 w4 10070 l0");
        mem.put(D32 + 0x70, 4, 0);
        check(name, "the write updated the entry", rd(m.cpu, 4, D32 + 0x70), 0x11223344);
        check(name, "from the cache", (unsigned long)dataReads(), 0);
        // CAS.B on a 16-bit port, not in the cache: the read fills the long word inside the lock
        run(m.cpu, {0x0ad0, 0x00c2}, D16 + 0x71, 0, 0, 0);
        same("CAS.B fill", calls(false), "l1 r2 50070 r2 50072 l0");
        rd(m.cpu, 4, D16 + 0x70);
        same("CAS.B: filled", calls(), "");
    }
    // TAS: its read always misses; its byte from tasRead(), the rest of the long word by a fill inside the lock, so
    // an entry is created or renewed; its write is a byte write (UM30 6-10)
    {
        const char* name = "TAS";
        Machine m(ED | WA);
        rd(m.cpu, 4, D32 + 0x80);
        mem.put(D32 + 0x80, 4, 0x01050203); // behind the cache
        run(m.cpu, {0x4ad0}, D32 + 0x81);
        same(name, calls(false), "l1 r1 10081 r4 10080 w1 10081 l0");
        mem.put(D32 + 0x80, 4, 0);
        check(name, "the entry: the long word read, and the written byte", rd(m.cpu, 4, D32 + 0x80), 0x01850203);
        check(name, "from the cache", (unsigned long)dataReads(), 0);
        run(m.cpu, {0x4ad0}, D32 + 0x91);
        same("TAS: a miss", calls(false), "l1 r1 10091 r4 10090 w1 10091 l0");
        check(name, "an entry created", cached(m.cpu, D32 + 0x90), true);
        check(name, "its value", regs(m.cpu).d[0], 0xd0d1d2d3);
        // On a 16-bit port: tasRead for the byte, then the other word, then the operand's word for the other byte
        run(m.cpu, {0x4ad0}, D16 + 0xa3);
        same("TAS: 16-bit port", calls(false), "l1 r1 500a3 r2 500a0 r2 500a2 w1 500a3 l0");
        check(name, "16-bit port: cached", cached(m.cpu, D16 + 0xa0), true);
        // A bus error in the rest, on a 16-bit port with a valid entry before: no exception, the write and the unlock
        // follow, the entry is invalid
        rd(m.cpu, 4, D16 + 0xb0);
        mem.put(D16 + 0xb1, 1, 0x05);
        mem.failAddr = D16 + 0xb2;
        run(m.cpu, {0x4ad0}, D16 + 0xb1);
        same("TAS: bus error in the rest", calls(false), "l1 r1 500b1 r2 500b0 r2 500b2 w1 500b1 l0");
        check(name, "bus error in the rest: no exception", regs(m.cpu).pc, CODE + 2);
        check(name, "bus error in the rest: written", mem.get(D16 + 0xb1, 1), 0x85);
        check(name, "bus error in the rest: the entry invalid", cached(m.cpu, D16 + 0xb0), false);
        // On a 32-bit port the fill's only cycle reads the operand's port again (README): a bus error there is a fill's
        mem.failAddr = D32 + 0xb0;
        run(m.cpu, {0x4ad0}, D32 + 0xb1);
        check(name, "32-bit: no exception", regs(m.cpu).pc, CODE + 2);
        check(name, "32-bit: no entry", cached(m.cpu, D32 + 0xb0), false);
        // Not cachable (CIIN): no fill; with WA its byte write invalidates the long word of another tag
        rd(m.cpu, 4, D32 + 0xe0);
        run(m.cpu, {0x4ad0}, INH + 0xe1);
        same("TAS: CIIN", calls(false), "l1 r1 600e1 w1 600e1 l0");
        check(name, "CIIN, WA: another tag invalid", cached(m.cpu, D32 + 0xe0), false);
        // A fill for another tag takes the line: the other long words of the old tag become invalid
        line5(m.cpu);
        run(m.cpu, {0x4ad0}, D32 + 0x10051);
        check(name, "another tag: long word 2 of the new tag", cached(m.cpu, D32 + 0x10058), false);
        // Frozen: no fill
        setCacr(m.cpu, ED | FD);
        run(m.cpu, {0x4ad0}, D32 + 0xc1);
        same("TAS: frozen", calls(false), "l1 r1 100c1 w1 100c1 l0");
    }
}

// ---- Cache inhibit ----

// Short tables, 4 KB pages: logical = physical for the first 1 MB, except logical page $12 -> physical page $13
const uint32_t TABLE_A = TABLES, TABLE_B = TABLES + 0x1000;
const uint32_t TC_ON = 0x80c0aa00;
void mmuOn(m68k::Cpu& cpu, uint32_t tt0 = 0, uint32_t ci12 = 0) {
    mem.put(TABLE_A, 4, TABLE_B | 2);
    for (uint32_t p = 0; p < 0x100; p++) mem.put(TABLE_B + 4 * p, 4, p << 12 | 1);
    mem.put(TABLE_B + 4 * 0x12, 4, 0x13 << 12 | 1 | ci12);
    m68k::MmuRegisters r;
    cpu.getMmuRegisters(r);
    r.tc = TC_ON;
    r.crp = (uint64_t)0x7fff0002 << 32 | TABLE_A;
    r.tt0 = tt0;
    r.tt1 = 0;
    check("setMmuRegisters()", "accepted", cpu.setMmuRegisters(r), true);
}

// CIOUT: the CI bit of the page or of the matching TTx keeps both caches out of the access (UM30 6-3, 6-9)
void testCiout() {
    for (int k = 0; k < 2; k++) {
        const char* name = k ? "CIOUT of TT0" : "CIOUT of a page";
        Machine m;
        if (!m.ok) return;
        mmuOn(m.cpu, k ? 0x00008507u : 0u, k ? 0u : 0x40u); // TT0: all addresses, FC, RWM, CI
        const uint32_t la = k ? D32 + 0x20 : 0x12020;
        rd(m.cpu, 4, la);
        rd(m.cpu, 4, la);
        check(name, "not cached", (unsigned long)dataReads(), 1);
        check(name, "no cacheInhibit() call", (unsigned long)strstr(calls(), "i ") != 0, 0);
    }
    // A write hit while CIOUT is asserted leaves the entry as it was: stale (UM30 6-9)
    {
        const char* name = "CIOUT write";
        Machine m;
        rd(m.cpu, 4, D32 + 0x40);
        mmuOn(m.cpu, 0x00008507u);
        wr(m.cpu, 4, D32 + 0x40, 0x99999999);
        check(name, "memory written", mem.get(D32 + 0x40, 4), 0x99999999);
        // A hit ignores the MMU and its CI (UM30 6-3): the old value
        check(name, "hit under CI: the old value", rd(m.cpu, 4, D32 + 0x40), 0x80818283);
        check(name, "no read", (unsigned long)dataReads(), 0);
    }
    // The CI of an earlier translation does not stay: with TT0 (CI) and the MMU off, the next read fills
    {
        const char* name = "CIOUT ends";
        Machine m;
        mmuOn(m.cpu, 0x00008507u);
        rd(m.cpu, 4, D32 + 0x60);
        m68k::MmuRegisters r;
        m.cpu.getMmuRegisters(r);
        r.tc = r.tt0 = 0;
        check(name, "MMU off", m.cpu.setMmuRegisters(r), true);
        rd(m.cpu, 4, D32 + 0x60);
        check(name, "then cached", cached(m.cpu, D32 + 0x60), true);
    }
    // TAS under CIOUT leaves the entry as it was, as a write does
    {
        const char* name = "CIOUT TAS";
        Machine m;
        rd(m.cpu, 4, D32 + 0x80);
        mem.put(D32 + 0x81, 1, 0x05);
        mmuOn(m.cpu, 0x00008507u);
        run(m.cpu, {0x4ad0}, D32 + 0x81);
        check(name, "memory written", mem.get(D32 + 0x81, 1), 0x85);
        check(name, "the entry: the old byte", rd(m.cpu, 4, D32 + 0x80), 0xc0c1c2c3);
        check(name, "no read", (unsigned long)dataReads(), 0);
    }
    // A fault of the translation on a write invalidates the entry that holds the address (UM30 6-7)
    {
        const char* name = "write fault";
        Machine m;
        mmuOn(m.cpu);
        rd(m.cpu, 4, 0x12040);
        mem.put(TABLE_B + 4 * 0x12, 4, 0x13 << 12 | 1 | 4); // WP
        m68k::MmuRegisters r;
        m.cpu.getMmuRegisters(r);
        check(name, "flush", m.cpu.setMmuRegisters(r), true);
        wr(m.cpu, 4, 0x12040, 0x5555aaaa);
        check(name, "the bus error", regs(m.cpu).pc, handler(2));
        check(name, "the entry is invalid", cached(m.cpu, 0x12040), false);
    }
}

// A table search is never cached (UM30 6-6): after a flush of the ATC the descriptors are read again
void testTableSearch() {
    const char* name = "table search";
    Machine m;
    if (!m.ok) return;
    mmuOn(m.cpu);
    for (int k = 0; k < 2; k++) {
        m68k::MmuRegisters r;
        m.cpu.getMmuRegisters(r);
        check(name, "flush", m.cpu.setMmuRegisters(r), true);
        rd(m.cpu, 4, D32 + 0x200 + 4 * (uint32_t)k);
        int table = 0;
        for (int i = 0; i < mem.count; i++) table += mem.log[i].kind == 'r' && mem.log[i].addr == TABLE_B + 4 * 0x10;
        check(name, k ? "the descriptor read again" : "the descriptor read", (unsigned long)table, 1);
    }
}

// CIIN: the bus class, a fast page, or Bus::cacheInhibit() with the physical address (UM30 6-3, 6-10)
void testCiin() {
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(0)];
    // The Bus: INH is not cachable; asked once per entry, with the physical address of the first byte needed
    {
        const char* name = "Bus::cacheInhibit()";
        Machine m;
        if (!m.ok) return;
        rd(m.cpu, 1, INH + 3);
        same(name, calls(), "i 60003 r1 60003");
        rd(m.cpu, 1, INH + 3);
        same(name, calls(), "i 60003 r1 60003");
        // Not asked for writes, nor for a hit
        rd(m.cpu, 4, D32);
        wr(m.cpu, 4, D32, 1);
        same(name, calls(), "w4 10000");
        rd(m.cpu, 4, D32);
        same(name, calls(), "");
        // Through the MMU: the physical address, the access's FC
        mmuOn(m.cpu);
        rd(m.cpu, 1, 0x12200); // the table searches of the code and of the page
        rd(m.cpu, 2, 0x12102);
        same("cacheInhibit() with the MMU", calls(), "i 13102 r4 13100");
        for (int i = 0; i < mem.count; i++)
            if (mem.log[i].kind == 'i') check(name, "FC", (unsigned long)mem.log[i].fc, 5);
    }
    // The bus class: 2 never, 1 always (the Bus is not asked), 0 the Bus
    {
        const char* name = "BusClass::cacheInhibit";
        Machine m;
        check(name, "setExtension()", m.cpu.setExtension(ext, sizeof ext), true);
        m68k::BusClass c;
        c.cacheInhibit = 2;
        check(name, "class 1", m.cpu.setBusClass(1, c), true);
        c.cacheInhibit = 1;
        check(name, "class 2", m.cpu.setBusClass(2, c), true);
        c.cacheInhibit = 3;
        check(name, "3 refused", m.cpu.setBusClass(3, c), false);
        check(name, "page 1", m.cpu.setPageClass(1, 1, 1), true);   // D32 ($10000): not cachable
        check(name, "page 6", m.cpu.setPageClass(6, 1, 2), true);   // INH: cachable
        rd(m.cpu, 4, D32);
        rd(m.cpu, 4, D32);
        same("class 2: not cached", calls(), "r4 10000");
        rd(m.cpu, 4, INH);
        same("class 1: no question", calls(), "r4 60000");
        rd(m.cpu, 4, INH);
        same("class 1: cached", calls(), "");
    }
    // A fast page is cachable without a question, unless its class says 2
    {
        const char* name = "fast page";
        Machine m;
        static uint8_t page[0x10000];
        for (int i = 0; i < 0x10000; i++) page[i] = (uint8_t)i;
        m.cpu.setFastPage(true, 2, page, page); // $20000
        rd(m.cpu, 4, 0x20100);
        check(name, "the value", regs(m.cpu).d[0], 0x00010203);
        same(name, calls(), "");
        page[0x100] = 0xff;
        check(name, "cached", rd(m.cpu, 4, 0x20100), 0x00010203);
        check(name, "setExtension()", m.cpu.setExtension(ext, sizeof ext), true);
        m68k::BusClass c;
        c.cacheInhibit = 2;
        m.cpu.setBusClass(1, c);
        m.cpu.setPageClass(2, 1, 1);
        rd(m.cpu, 4, 0x20104);
        page[0x107] = 0xee;
        check(name, "class 2: not cached", rd(m.cpu, 4, 0x20104) & 0xff, 0xee);
    }
    // The instruction cache asks too: code in INH is fetched every time
    {
        const char* name = "CIIN for instructions";
        Machine m(EI);
        // BRA.S to itself at INH + $100... a loop of NOPs and BRA back: NOP; BRA.S -4
        mem.put(INH + 0x100, 2, NOP);
        mem.put(INH + 0x102, 2, 0x60fc);
        m68k::Registers r = regs(m.cpu);
        r.pc = INH + 0x100;
        r.prefetch[0] = NOP;
        r.prefetch[1] = 0x60fc;
        m.cpu.setRegisters(r);
        for (int i = 0; i < 4; i++) m.cpu.step();
        mem.count = 0;
        for (int i = 0; i < 4; i++) m.cpu.step();
        int reads = 0, asks = 0;
        for (int i = 0; i < mem.count; i++) {
            reads += mem.log[i].kind == 'r' && (mem.log[i].fc & 3) == 2;
            asks += mem.log[i].kind == 'i';
        }
        check(name, "fetched again", (unsigned long)(reads > 0), 1);
        check(name, "asked", (unsigned long)(asks > 0), 1);
    }
}

// The bus cycles without a fill, of every size, with and without fast pages: MOVES makes its cycles without them
void testPlain() {
    const char* name = "plain cycles";
    Machine m;
    if (!m.ok) return;
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.sfc = c.dfc = 5;
    check(name, "setControlRegisters()", m.cpu.setControlRegisters(c), true);
    // Not cachable (INH): a word, and a long word at +1 (3 bytes, then 1)
    check(name, "word", rd(m.cpu, 2, INH + 2), 0x4243);
    same("plain: word", calls(false), "r2 60002");
    check(name, "long at +1", rd(m.cpu, 4, INH + 5), 0x45464748);
    same("plain: long at +1", calls(false), "r1 60005 r2 60006 r1 60008");
    // A misaligned long write: 3 bytes, then 1
    wr(m.cpu, 4, D32 + 0x101, 0x11223344);
    check(name, "long write at +1", mem.get(D32 + 0x101, 4), 0x11223344);
    // MOVES: byte, word, long and a long at +1, read from INH and written to D32
    static const struct {
        uint16_t read, write; // MOVES.s (A0),D0 / MOVES.s D1,(A0)
        int size;
        uint32_t offset;
    } moves[] = {{0x0e10, 0x0e10, 1, 0x11}, {0x0e50, 0x0e50, 2, 0x12}, {0x0e90, 0x0e90, 4, 0x14}, {0x0e90, 0x0e90, 4, 0x19}};
    for (const auto& x : moves) {
        run(m.cpu, {x.read, 0x0000}, INH + x.offset);
        const uint32_t mask = x.size == 1 ? 0xff : x.size == 2 ? 0xffff : 0xffffffff;
        check(name, "MOVES read", regs(m.cpu).d[0] & mask, mem.get(INH + x.offset, x.size));
        run(m.cpu, {x.write, 0x1800}, D32 + 0x120 + x.offset, 0xa1b2c3d4);
        check(name, "MOVES write", mem.get(D32 + 0x120 + x.offset, x.size), 0xa1b2c3d4 & mask);
    }
    // MOVES on a fast page makes its cycles through the Bus, which is asked for CIIN then
    static uint8_t page[0x10000];
    m.cpu.setFastPage(true, 2, page, page); // $20000
    run(m.cpu, {0x0e90, 0x0000}, 0x20200);
    same("MOVES on a fast page", calls(), "i 20200 r4 20200");
}

// The port width of a bus class decides the fill cycles
void testClassWidth() {
    const char* name = "class width";
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(0)];
    Machine m;
    if (!m.ok) return;
    check(name, "setExtension()", m.cpu.setExtension(ext, sizeof ext), true);
    m68k::BusClass c;
    c.portWidth = 16;
    c.cacheInhibit = 1;
    check(name, "class 1", m.cpu.setBusClass(1, c), true);
    check(name, "page 1", m.cpu.setPageClass(1, 1, 1), true); // D32
    check(name, "the byte", rd(m.cpu, 1, D32 + 3), 0x43);
    same(name, calls(), "r2 10002 r2 10000");
}

// An ATC entry with B: a hit for its page is not used (the bus error of the translation); for another page it is
void testInvalidEntry() {
    const char* name = "ATC entry with B";
    Machine m;
    if (!m.ok) return;
    mmuOn(m.cpu);
    rd(m.cpu, 4, D32 + 0x20);
    rd(m.cpu, 4, D32 + 0x1040); // page $11
    mem.put(TABLE_B + 4 * 0x30, 4, 0); // page $30 invalid
    mem.put(TABLE_B + 4 * 0x11, 4, 0); // page $11 invalid
    m68k::MmuRegisters r;
    m.cpu.getMmuRegisters(r);
    check(name, "flush", m.cpu.setMmuRegisters(r), true);
    run(m.cpu, {0xf010, 0x2215}, 0x30000); // PLOADR #5,(A0): an entry with B for page $30
    check(name, "the hit of another page", cached(m.cpu, D32 + 0x20), true);
    run(m.cpu, {0xf010, 0x2215}, D32 + 0x1000); // and for page $11
    rd(m.cpu, 4, D32 + 0x1040);
    check(name, "the hit of its page: the bus error", regs(m.cpu).pc, handler(2));
}

} // namespace

// ---- Bursts (UM30 6-15 to 6-19, 7-59 to 7-62, 7-88): BusClass::termination 2 on the page of D32 ----

// A Machine whose page 1 (D32) has a 32-bit class with the given termination
struct BurstMachine : Machine {
    alignas(void*) unsigned char ext[m68k::Cpu::extensionSize(0)];
    explicit BurstMachine(uint32_t cacr, int termination = 2) : Machine(cacr) {
        if (!ok) return;
        check("burst", "setExtension()", cpu.setExtension(ext, sizeof ext), true);
        m68k::BusClass c;
        c.portWidth = 32;
        c.termination = (uint8_t)termination;
        check("burst", "setBusClass()", cpu.setBusClass(1, c), true);
        check("burst", "setPageClass()", cpu.setPageClass(1, 1, 1), true);
        cpu.setPageClass(0, 1, 1); // the code too (CODE is on page 0)
        mem.count = 0;
    }
};

void testBurstClass() {
    const char* name = "setBusClass() with termination";
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(0)];
    m68k::Cpu cpu(&mem);
    check(name, "setExtension()", cpu.setExtension(ext, sizeof ext), true);
    m68k::BusClass c;
    for (int width : {0, 8, 16, 32})
        for (int t = 0; t < 4; t++) {
            c.portWidth = (uint8_t)width;
            c.termination = (uint8_t)t;
            check(name, "accepted", cpu.setBusClass(1, c), t == 0 || (t < 3 && width == 32));
        }
    // termination and cacheInhibit side by side
    c.portWidth = 32;
    c.termination = 2;
    c.cacheInhibit = 2;
    check(name, "both", cpu.setBusClass(2, c), true);
    // and both apply: not cached, so no burst
    BurstMachine m(ED | DBE);
    if (!m.ok) return;
    check(name, "inhibited class", m.cpu.setBusClass(1, c), true);
    rd(m.cpu, 4, D32 + 0x48);
    same("termination 2 and cacheInhibit 2", calls(), "r4 10048");
    rd(m.cpu, 4, D32 + 0x48);
    same("termination 2 and cacheInhibit 2: again", calls(), "r4 10048");
    c.cacheInhibit = 1;
    check(name, "cachable class", m.cpu.setBusClass(1, c), true);
    rd(m.cpu, 4, D32 + 0x58);
    same("termination 2 and cacheInhibit 1", calls(), "r4 10058 r4 1005c r4 10050 r4 10054");
}

void testBurst() {
    // A long word in line 4: the long word itself, then the rest of the line in wrap order, all four cached
    {
        const char* name = "burst";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x48), mem.get(D32 + 0x48, 4));
        same(name, calls(), "i 10048 r4 10048 i 1004c r4 1004c i 10040 r4 10040 i 10044 r4 10044");
        for (uint32_t a : {0x40u, 0x44u, 0x4cu}) check(name, "cached", cached(m.cpu, D32 + a), true);
        // A byte: the long word of its first byte first
        rd(m.cpu, 1, D32 + 0x5b);
        same("burst: a byte", calls(), "i 1005b r4 10058 i 1005c r4 1005c i 10050 r4 10050 i 10054 r4 10054");
        // A tag that matches with a valid long word: that long word alone
        setCacr(m.cpu, ED | DBE | CED, 0x60);
        rd(m.cpu, 4, D32 + 0x60);
        same("burst: the tag matches", calls(), "i 10060 r4 10060 i 10064 r4 10064 i 10068 r4 10068 i 1006c r4 1006c");
        setCacr(m.cpu, ED | DBE | CED, 0x64);
        rd(m.cpu, 4, D32 + 0x64);
        same("burst: the tag matches, another valid", calls(), "i 10064 r4 10064");
        // The same tag, all four invalid: a burst
        setCacr(m.cpu, ED | DBE | CD);
        rd(m.cpu, 4, D32 + 0x64);
        same("burst: all four invalid", calls(), "i 10064 r4 10064 i 10068 r4 10068 i 1006c r4 1006c i 10060 r4 10060");
        // Another tag in the line: a burst, and the old tag's long words are gone
        rd(m.cpu, 4, D32 + 0x168);
        same("burst: another tag", calls(), "i 10168 r4 10168 i 1016c r4 1016c i 10160 r4 10160 i 10164 r4 10164");
        rd(m.cpu, 4, D32 + 0x60);
        same("burst: the old tag", calls(), "i 10060 r4 10060 i 10064 r4 10064 i 10068 r4 10068 i 1006c r4 1006c");
    }
    // No CBREQ: DBE = 0; or no CBACK: termination 0 or 1, no class, another port width
    for (int k = 0; k < 4; k++) {
        static const char* const names[] = {"DBE = 0", "termination 0", "termination 1", "no extension block"};
        BurstMachine m(k == 0 ? ED : ED | DBE, k == 0 ? 2 : k == 1 ? 0 : 1);
        if (!m.ok) return;
        if (k == 3) m.cpu.setExtension(nullptr, 0);
        rd(m.cpu, 4, D32 + 0x48);
        same(names[k], calls(), "i 10048 r4 10048");
        rd(m.cpu, 4, D16 + 0x48);
        same(names[k], calls(), "i 50048 r2 50048 r2 5004a");
    }
    // Frozen: no fill; a read-modify-write: the read fills its long word only (no CBREQ)
    {
        BurstMachine m(ED | DBE | FD);
        if (!m.ok) return;
        rd(m.cpu, 4, D32 + 0x48);
        same("burst: frozen", calls(), "r4 10048");
        setCacr(m.cpu, ED | DBE);
        // CAS.L D2,D3,(A0)
        run(m.cpu, {0x0ed0, 0x00c2}, D32 + 0x70, 0, 0, 0);
        same("burst: CAS", calls(), "l1 i 10070 r4 10070 l0");
        rd(m.cpu, 4, D32 + 0x74);
        same("burst: CAS filled one", calls(), "i 10074 r4 10074");
    }
    // A misaligned operand inside the line: the burst brings its second part, no other cycle
    {
        const char* name = "burst: misaligned";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x46), mem.get(D32 + 0x46, 4));
        same(name, calls(), "i 10046 r4 10044 i 10048 r4 10048 i 1004c r4 1004c i 10040 r4 10040");
    }
    // An operand that goes on in the next line: no CBREQ for its first part; the second part bursts
    {
        const char* name = "burst: across lines";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x4e), mem.get(D32 + 0x4e, 4));
        same(name, calls(), "i 1004e r4 1004c i 10050 r4 10050 i 10054 r4 10054 i 10058 r4 10058 i 1005c r4 1005c");
        rd(m.cpu, 4, D32 + 0x48);
        same("burst: across lines, the first line", calls(),
             "i 10048 r4 10048"); // a long word of the first line was valid: no CBREQ
    }
    // A fast page: the burst reads the page, no call
    {
        const char* name = "burst: fast page";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        static uint8_t page[0x10000];
        for (int i = 0; i < 0x10000; i++) page[i] = (uint8_t)i;
        m.cpu.setFastPage(true, 1, page, page); // D32
        check(name, "the value", rd(m.cpu, 4, D32 + 0x48), 0x48494a4b);
        same(name, calls(), "");
        page[0x40] = page[0x44] = page[0x4c] = 0xff;
        check(name, "cached 0", rd(m.cpu, 4, D32 + 0x40), 0x40414243);
        check(name, "cached 1", rd(m.cpu, 4, D32 + 0x44), 0x44454647);
        check(name, "cached 3", rd(m.cpu, 4, D32 + 0x4c), 0x4c4d4e4f);
    }
    // MOVES never uses a fast page: neither do the beats of its burst, which go to the Bus, asked for CIIN each
    {
        const char* name = "burst: MOVES on a fast page";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        m68k::ControlRegisters c;
        m.cpu.getControlRegisters(c);
        c.sfc = c.dfc = 5;
        check(name, "setControlRegisters()", m.cpu.setControlRegisters(c), true);
        static uint8_t page[0x10000];
        m.cpu.setFastPage(true, 1, page, page); // D32
        run(m.cpu, {0x0e90, 0x0000}, D32 + 0x48); // MOVES.L (A0),D0
        check(name, "the value", regs(m.cpu).d[0], mem.get(D32 + 0x48, 4));
        same(name, calls(), "i 10048 r4 10048 i 1004c r4 1004c i 10040 r4 10040 i 10044 r4 10044");
    }
    // With the MMU: the beats are at the physical line (logical page $12 is physical page $13), the entries under the
    // logical address
    {
        const char* name = "burst: translated";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mmuOn(m.cpu);
        check(name, "the value", rd(m.cpu, 4, 0x12048), mem.get(0x13048, 4));
        // (the table searches, locked, come before and after)
        const char* got = calls();
        check(name, "the beats at $13040", strstr(got, "i 13048 r4 13048 i 1304c r4 1304c i 13040 r4 13040 i 13044 r4 13044") != nullptr, true);
        check(name, "nothing at $12040", strstr(got, " 1204") != nullptr, false);
        check(name, "cached under the logical address", rd(m.cpu, 4, 0x12040), mem.get(0x13040, 4));
        same("burst: translated, a hit", calls(), "");
    }
    // The time: each beat is a bus cycle with the wait states of read32, or burstRead. Five of them per cycle: a burst has
    // three cycles more than the read without CBREQ, so 15 clocks more of them
    for (int more : {-1, 0, 2}) {
        const char* name = "burst: the time of the beats";
        uint64_t extra[2];
        for (int dbe = 0; dbe < 2; dbe++) {
            uint64_t t[2];
            for (int w = 0; w < 2; w++) {
                BurstMachine m(dbe ? ED | DBE : ED);
                if (!m.ok) return;
                m68k::BusClass c;
                c.portWidth = 32;
                c.termination = 2;
                c.waits.read32 = (uint8_t)(w ? 5 : 0);
                if (w && more >= 0) c.burstRead = (uint8_t)more;
                check(name, "setBusClass()", m.cpu.setBusClass(1, c), true);
                const uint64_t before = m.cpu.cycles();
                rd(m.cpu, 4, D32 + 0x48);
                t[w] = m.cpu.cycles() - before;
            }
            extra[dbe] = t[1] - t[0];
        }
        check(name, "the wait states of three more cycles", (unsigned long)(extra[1] - extra[0]), more < 0 ? 15 : 3 * (unsigned long)more);
    }
}

void testBurstErrors() {
    // A bus error in the first cycle: the exception, and the whole line is invalid, the old tag's long words too
    for (int dbe = 0; dbe < 2; dbe++) {
        const char* name = dbe ? "burst: bus error in the first cycle" : "no CBREQ: bus error in the first cycle";
        BurstMachine m(ED);
        if (!m.ok) return;
        rd(m.cpu, 4, D32 + 0x140);
        rd(m.cpu, 4, D32 + 0x144);
        setCacr(m.cpu, dbe ? ED | DBE : ED);
        mem.failAddr = D32 + 0x48;
        run(m.cpu, {0x2010}, D32 + 0x48);
        check(name, "the handler", regs(m.cpu).pc, handler(2));
        setCacr(m.cpu, ED);
        check(name, "the old tag's other long word", cached(m.cpu, D32 + 0x144), dbe == 0);
    }
    // A 16-bit port: a bus error in the cycle that only completes the entry (the operand's cycle was good) leaves the
    // other long words of the line as they were, with or without CBREQ (UM30 6-15: "the corresponding entry")
    for (int dbe = 0; dbe < 2; dbe++) {
        const char* name = dbe ? "CBREQ, 16-bit port: bus error in the rest" : "16-bit port: bus error in the rest";
        BurstMachine m(ED);
        if (!m.ok) return;
        rd(m.cpu, 4, D16 + 0x40);
        rd(m.cpu, 4, D16 + 0x44);
        setCacr(m.cpu, dbe ? ED | DBE : ED);
        mem.failAddr = D16 + 0x14a;
        check(name, "the value", rd(m.cpu, 1, D16 + 0x149), mem.get(D16 + 0x149, 1));
        check(name, "no exception", regs(m.cpu).pc, CODE + 2);
        same(name, calls(), "i 50149 r2 50148 r2 5014a");
        setCacr(m.cpu, ED);
        check(name, "the old tag's long word at $40", cached(m.cpu, D16 + 0x40), true);
        check(name, "and at $44", cached(m.cpu, D16 + 0x44), true);
        check(name, "the new entry is invalid", cached(m.cpu, D16 + 0x148), false);
    }
    // A bus error in a later cycle: no exception, that long word invalid, the burst ends
    for (uint32_t fail : {0x4cu, 0x40u, 0x44u}) {
        const char* name = "burst: bus error in a later cycle";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.failAddr = D32 + fail;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x48), mem.get(D32 + 0x48, 4));
        check(name, "no exception", regs(m.cpu).pc, CODE + 2);
        const int reads = dataReads();
        check(name, "the burst ends", (unsigned long)reads, fail == 0x4c ? 2 : fail == 0x40 ? 3 : 4);
        setCacr(m.cpu, ED); // no more bursts: each check reads one long word
        check(name, "the first", cached(m.cpu, D32 + 0x48), true);
        for (uint32_t a : {0x4cu, 0x40u, 0x44u}) {
            const bool before = (a - 0x48) % 16 < (fail - 0x48) % 16;
            check(name, "a later long word", cached(m.cpu, D32 + a), before);
        }
    }
    // A misaligned operand whose second part fails in the burst: it is read again, without CBREQ
    {
        const char* name = "burst: bus error in the second part";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.failAddr = D32 + 0x48;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x46), mem.get(D32 + 0x46, 4));
        check(name, "no exception", regs(m.cpu).pc, CODE + 2);
        same(name, calls(), "i 10046 r4 10044 i 10048 r4 10048 i 10048 r4 10048");
    }
}

// No bus cycle for the cache, so nothing is invalidated: frozen, CIIN, CIOUT, a fault of the translation. The line 4
// of another tag keeps its long words
void testBurstNoCycle() {
    for (int k = 0; k < 4; k++) {
        static const char* const names[] = {"no burst: frozen", "no burst: CIIN", "no burst: CIOUT",
                                            "no burst: a fault of the translation"};
        BurstMachine m(ED);
        if (!m.ok) return;
        for (uint32_t a : {0x140u, 0x144u, 0x148u}) rd(m.cpu, 4, D32 + a);
        setCacr(m.cpu, k == 0 ? ED | DBE | FD : ED | DBE);
        uint32_t la = k == 0 ? D32 + 0x48 : INH + 0x48;
        if (k >= 2) {
            mmuOn(m.cpu, 0, k == 2 ? 0x40u : 0u); // page $12: CI
            la = 0x12048;
            if (k == 3) mem.put(TABLE_B + 4 * 0x12, 4, 0); // page $12: invalid
        }
        run(m.cpu, {0x2010}, la);
        check(names[k], "exception", regs(m.cpu).pc, k == 3 ? handler(2) : CODE + 2);
        setCacr(m.cpu, ED);
        for (uint32_t a : {0x140u, 0x144u, 0x148u})
            check(names[k], "the other tag's long word", cached(m.cpu, D32 + a), true);
    }
}

void testBurstCiin() {
    // CIIN in a later cycle: its data is not cached, and the burst ends
    {
        const char* name = "burst: CIIN in a later cycle";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.inhibitLong = D32 + 0x40;
        rd(m.cpu, 4, D32 + 0x48);
        same(name, calls(), "i 10048 r4 10048 i 1004c r4 1004c i 10040 r4 10040");
        mem.inhibitLong = 0xffffffff;
        setCacr(m.cpu, ED);
        check(name, "the one before", cached(m.cpu, D32 + 0x4c), true);
        check(name, "not cached", cached(m.cpu, D32 + 0x40), false);
        check(name, "not read", cached(m.cpu, D32 + 0x44), false);
    }
    // ... and if that cycle has the second part of the operand, the CPU takes it from there
    {
        const char* name = "burst: CIIN in the second part";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.inhibitLong = D32 + 0x48;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x46), mem.get(D32 + 0x46, 4));
        same(name, calls(), "i 10046 r4 10044 i 10048 r4 10048");
        mem.inhibitLong = 0xffffffff;
        setCacr(m.cpu, ED);
        check(name, "not cached", cached(m.cpu, D32 + 0x48), false);
        check(name, "the first part cached", cached(m.cpu, D32 + 0x44), true);
    }
    // CIIN on the first part of a misaligned operand: no burst, and the rest is read without CBREQ (UM30 6-19)
    {
        const char* name = "burst: CIIN on the first part";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.inhibitLong = D32 + 0x44;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x46), mem.get(D32 + 0x46, 4));
        same(name, calls(), "i 10046 r2 10046 i 10048 r4 10048");
        mem.inhibitLong = 0xffffffff;
        // Across lines a CIIN on the first part (which has no CBREQ) leaves the burst of the next line
        mem.inhibitLong = D32 + 0x8c;
        check(name, "across lines", rd(m.cpu, 4, D32 + 0x8e), mem.get(D32 + 0x8e, 4));
        same("burst: CIIN on the first part, across lines", calls(),
             "i 1008e r2 1008e i 10090 r4 10090 i 10094 r4 10094 i 10098 r4 10098 i 1009c r4 1009c");
        mem.inhibitLong = 0xffffffff;
    }
    // CIIN in a cycle after the second part: the second part is in the cache
    {
        const char* name = "burst: CIIN after the second part";
        BurstMachine m(ED | DBE);
        if (!m.ok) return;
        mem.inhibitLong = D32 + 0x40;
        check(name, "the value", rd(m.cpu, 4, D32 + 0x46), mem.get(D32 + 0x46, 4));
        same(name, calls(), "i 10046 r4 10044 i 10048 r4 10048 i 1004c r4 1004c i 10040 r4 10040");
        mem.inhibitLong = 0xffffffff;
    }
}

// The instruction cache bursts too (IBE); the fetches as text, as calls() for the operand
const char* fetches() {
    static char s[1024];
    s[0] = 0;
    size_t len = 0;
    for (int i = 0; i < mem.count && len < sizeof s - 32; i++) {
        const Call& c = mem.log[i];
        if (c.kind == 'l' || (c.fc & 3) != 2) continue;
        if (len) s[len++] = ' ';
        if (c.kind == 'i') len += (size_t)snprintf(s + len, sizeof s - len, "i %x", c.addr);
        else len += (size_t)snprintf(s + len, sizeof s - len, "%c%d %x", c.kind, c.size, c.addr);
    }
    return s;
}
// Runs NOPs from pc on (its two words in the prefetch) for n instructions
void nops(m68k::Cpu& cpu, uint32_t pc, int n) {
    m68k::Registers r = regs(cpu);
    r.pc = pc;
    r.sr = 0x2700;
    r.prefetch[0] = r.prefetch[1] = NOP;
    cpu.setRegisters(r);
    mem.count = 0;
    for (int i = 0; i < n; i++) cpu.step();
}

void testBurstInstructions() {
    {
        const char* name = "instruction burst";
        BurstMachine m(EI | IBE);
        if (!m.ok) return;
        nops(m.cpu, CODE + 0x48, 1);
        same(name, fetches(), "i 104c r4 104c i 1040 r4 1040 i 1044 r4 1044 i 1048 r4 1048");
        nops(m.cpu, CODE + 0x40, 7);
        same("instruction burst: cached", fetches(), "i 1050 r4 1050 i 1054 r4 1054 i 1058 r4 1058 i 105c r4 105c");
    }
    // From a fast page: the beats read the page too, no call and no question for CIIN
    {
        const char* name = "instruction burst: fast page";
        BurstMachine m(EI | IBE);
        if (!m.ok) return;
        m.cpu.setFastPage(true, 0, mem.m, mem.m); // CODE
        nops(m.cpu, CODE + 0x48, 1);
        same(name, fetches(), "");
        m.cpu.clearFastPages();
        nops(m.cpu, CODE + 0x40, 3);
        same("instruction burst: fast page, cached", fetches(), "");
    }
    {
        const char* name = "instruction burst: IBE = 0";
        BurstMachine m(EI);
        if (!m.ok) return;
        nops(m.cpu, CODE + 0x48, 1);
        same(name, fetches(), "i 104c r4 104c");
    }
    // A bus error in a later cycle: no exception, that long word is fetched again
    {
        const char* name = "instruction burst: bus error in a later cycle";
        BurstMachine m(EI | IBE);
        if (!m.ok) return;
        mem.failAddr = CODE + 0x44;
        nops(m.cpu, CODE + 0x48, 1);
        same(name, fetches(), "i 104c r4 104c i 1040 r4 1040 i 1044 r4 1044");
        check(name, "no exception", regs(m.cpu).pc, CODE + 0x4a);
        nops(m.cpu, CODE + 0x40, 3);
        same("instruction burst: after the bus error", fetches(), "i 1044 r4 1044 i 1048 r4 1048");
    }
    // A bus error in the first cycle: the whole line is invalid, the old tag's long words too
    for (int ibe = 0; ibe < 2; ibe++) {
        const char* name =
            ibe ? "instruction burst: bus error in the first cycle" : "no CBREQ: bus error in the first fetch";
        BurstMachine m(EI);
        if (!m.ok) return;
        nops(m.cpu, CODE + 0x140, 3); // fetches $1144 and $1148 with IBE = 0
        setCacr(m.cpu, ibe ? EI | IBE : EI);
        mem.failAddr = CODE + 0x4c;
        nops(m.cpu, CODE + 0x48, 1);
        setCacr(m.cpu, EI);
        nops(m.cpu, CODE + 0x140, 3);
        same(name, fetches(), ibe ? "i 1144 r4 1144 i 1148 r4 1148" : "");
    }
}

int main() {
    {
        Machine m;
        if (!m.ok) {
            printf("SKIP: no MC68030 in this build\n");
            return 0;
        }
    }
    testFills();
    testParts();
    testSpaces();
    testWrites();
    testFreeze();
    testClear();
    testResetAndModel();
    testStale();
    testLoadState();
    testReplace();
    testBusErrors();
    testRmw();
    testCiout();
    testTableSearch();
    testCiin();
    testPlain();
    testClassWidth();
    testInvalidEntry();
    testBurstClass();
    testBurst();
    testBurstErrors();
    testBurstNoCycle();
    testBurstCiin();
    testBurstInstructions();
    if (failures) {
        printf("dcache_test: %d failures\n", failures);
        return 1;
    }
    printf("dcache_test: all passed\n");
    return 0;
}
