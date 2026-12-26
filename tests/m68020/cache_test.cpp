// Tests of the MC68020's instruction cache and cache holding register (M10.9).
//
// Sources: the MC68020/MC68EC020 User's Manual (UM): 1.6 and 1.7 (1-12, 1-13: the pipe and the cache holding register),
// section 4 (4-1 to 4-4: organization, reset, CACR, CAAR, CDIS), 3-7 (CDIS keeps the entries) and 5-21 (instruction
// fetches are aligned long words); the design on yac68k issue #41 and the public interface in yac68k/m68k.h
// (setCacheDisabled(), CacheState, the CpuState fields of the holding register).
//
// How far ahead the CPU prefetches is not in the manual, so it is not compared: a "pass" of a loop is checked by
// whether it reads its code from the Bus at all, or which long words it reads.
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
bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 300) printf("  %s: %s\n", name, what);
    return false;
}

// CODE2 is at entries 32 and up, apart from the loop's entries 0-2. OTHER is a second copy of the loop on the same
// entries 0-2 as CODE, with another tag (A8 differs)
const uint32_t CODE = 0x1000, CODE2 = 0x2080, OTHER = 0x1100, STACK = 0x20000, USTACK = 0x30000;
const uint16_t NOP = 0x4e71;
uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// ---- The bus: 1 MB, mirrored, 32-bit ports. Logs reads and writes; can fail one read with a bus error ----

struct Call {
    bool write;
    int size;
    uint32_t addr;
    int fc;
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr; // the Cpu that runs, for busError()
    uint8_t m[0x100000];
    Call log[2048];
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
    uint32_t in(uint32_t a, int size, int fc) {
        if (count < 2048) log[count++] = Call{false, size, a, fc};
        if (failAddr - a < (uint32_t)size) {
            failAddr = 0xffffffff;
            cpu->busError(a, false, fc);
        }
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        if (count < 2048) log[count++] = Call{true, size, a, fc};
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

Mem mem;

// ---- The program ----

// At CODE: L: NOP; ADDQ.L #1,D1; NOP; DBF D0,L; then NOPs. Ten bytes, the long words CODE, CODE + 4 and CODE + 8. A
// pass is four instructions; with D0 = n the loop makes n + 1 passes
const uint16_t LOOP[] = {NOP, 0x5281, NOP, 0x51c8, 0xfff8};
const int PASS = 4;

// Memory: vectors at 0 (VBR = 0), a handler of NOPs for each vector, the loop at base, NOPs around it
void fill(uint32_t base = CODE) {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.put(a, 2, NOP);
    mem.put(0, 4, STACK);
    mem.put(4, 4, CODE);
    for (int v = 2; v < 256; v++) mem.put((uint32_t)v * 4, 4, handler(v));
    for (int i = 0; i < 5; i++) mem.put(base + 2 * (uint32_t)i, 2, LOOP[i]);
    mem.failAddr = 0xffffffff;
}

// Registers: PC, SR, D0 (passes - 1), D1 = 0; the prefetch words from memory
void start(m68k::Cpu& cpu, uint32_t pc, uint16_t sr, uint32_t d0) {
    mem.cpu = &cpu;
    m68k::Registers r;
    cpu.getRegisters(r);
    r.pc = pc;
    r.sr = sr;
    r.ssp = STACK;
    r.usp = USTACK;
    r.d[0] = d0;
    r.d[1] = 0;
    r.prefetch[0] = (uint16_t)mem.get(pc, 2);
    r.prefetch[1] = (uint16_t)mem.get(pc + 2, 2);
    cpu.setRegisters(r);
    mem.count = 0;
}

void steps(m68k::Cpu& cpu, int n) {
    mem.cpu = &cpu;
    for (int i = 0; i < n; i++) cpu.step();
}

// CACR and CAAR through setControlRegisters() (read, change, write; m68k.h)
void setCacr(m68k::Cpu& cpu, uint32_t cacr, uint32_t caar = 0) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = cacr;
    c.caar = caar;
    if (!cpu.setControlRegisters(c)) expect("setCacr", "setControlRegisters() refused", false);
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
        if (!c.write && (c.fc & 3) == 2 && c.addr >= lo && c.addr < hi) n++;
    }
    return n;
}
bool readLong(uint32_t a) { return codeReads(a, a + 4) > 0; }

// Runs one pass of the loop (from the branch back to L) and returns the program reads it made of the loop's three long
// words (the last pass falls through and may read on, which is not counted)
int pass(m68k::Cpu& cpu, uint32_t base = CODE) {
    mem.count = 0;
    steps(cpu, PASS);
    return codeReads(base, base + 12);
}
void putLoop(uint32_t base) {
    for (int i = 0; i < 5; i++) mem.put(base + 2 * (uint32_t)i, 2, LOOP[i]);
}
// The loop at OTHER, with ADDQ.L #1,D2 for the second NOP: its long word at + 4 differs from CODE's
void putOther() {
    putLoop(OTHER);
    mem.put(OTHER + 4, 2, 0x5282);
}
// Steps up to n instructions until one reads the long word at failAddr (mem.failAddr set: that read fails). The bus
// error is taken when a word of that long word is used (MC68020 User's Manual 6.1.2; README, "Bus and address
// errors"): here the next instruction runs, and its end needs the opcode at failAddr, so the step after the one with
// the failed fetch ends at the handler, with a $A frame. Returns whether it happened
bool stepsToBusError(m68k::Cpu& cpu, int n, uint32_t failAddr, const char* name) {
    for (int i = 0; i < n; i++) {
        mem.count = 0;
        steps(cpu, 1);
        if (codeReads(failAddr, failAddr + 4) == 0) continue;
        m68k::Registers r;
        cpu.getRegisters(r);
        if (r.pc != handler(2)) {
            steps(cpu, 1);
            cpu.getRegisters(r);
        }
        check(name, "PC after the step that needs the failed long word", r.pc, handler(2));
        check(name, "frame format", (unsigned long)(mem.get(r.ssp + 6, 2) >> 12), 0xa);
        // Taken when the word is used, not before (UM 5-55): the instructions before failAddr all ran (the callers
        // start the loop from CODE with D1 = 0 and fail CODE + 4: ADDQ.L #1,D1 at CODE + 2 is done), the stacked PC is
        // the one at failAddr (decision 1 on #40); the SSW has FC, RC and RB (README, "Bus and address errors")
        check(name, "D1 (ADDQ.L #1,D1 before the failed long word ran)", r.d[1], 1);
        check(name, "stacked PC (the instruction at the failed long word)", mem.get(r.ssp + 2, 4), failAddr);
        check(name, "SSW: FC, RC and RB", mem.get(r.ssp + 0x0a, 2) & 0xb000, 0xb000);
        return true;
    }
    expect(name, "the long word to fail was not read", false);
    return false;
}
// Two saved states field by field (memcmp would compare the padding too)
bool sameState(const m68k::CpuState& x, const m68k::CpuState& y) {
    bool same = x.version == y.version && x.model == y.model && x.inactiveSp == y.inactiveSp && x.pc == y.pc &&
                x.ird == y.ird && x.irc == y.irc && x.flagX == y.flagX && x.flagN == y.flagN && x.flagZ == y.flagZ &&
                x.flagV == y.flagV && x.flagC == y.flagC && x.sflag == y.sflag && x.tflag == y.tflag &&
                x.imask == y.imask && x.cycles == y.cycles && x.ipl == y.ipl && x.lastIpl == y.lastIpl &&
                x.nmiPending == y.nmiPending && x.halted == y.halted && x.stopped == y.stopped &&
                x.inGroup0 == y.inGroup0 && x.faultPc == y.faultPc && x.faultNotInstr == y.faultNotInstr &&
                x.noTrace == y.noTrace && x.inIack == y.inIack && x.curOp == y.curOp && x.vbr == y.vbr &&
                x.sfc == y.sfc && x.dfc == y.dfc && x.t0flag == y.t0flag && x.mflag == y.mflag &&
                x.otherSsp == y.otherSsp && x.cacr == y.cacr && x.caar == y.caar && x.holdAddr == y.holdAddr &&
                x.holdData == y.holdData && x.holdValid == y.holdValid && x.cacheDisabled == y.cacheDisabled &&
                x.overlap == y.overlap;
    for (int i = 0; i < 8; i++) same = same && x.d[i] == y.d[i] && x.a[i] == y.a[i];
    return same;
}

m68k::CacheState cacheState(const m68k::Cpu& cpu) {
    m68k::CacheState s;
    memset(&s, 0, sizeof s);
    if (!cpu.saveCacheState(s)) expect("saveCacheState()", "refused", false);
    return s;
}
uint32_t d1(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r.d[1];
}

const uint32_t E = 1, F = 2, CE = 4, C = 8;

// ---- Hits and misses (UM 4-1, 4-2) ----

void testHitsAndMisses() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    // Enabled: the first pass fills the entries, the following passes read nothing from the Bus
    {
        const char* name = "cache enabled";
        fill();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        expect(name, "the first pass did not read its code", readLong(CODE) && readLong(CODE + 4));
        for (int p = 2; p <= 4; p++) check(name, "program reads in a later pass", (unsigned long)pass(cpu), 0);
        m68k::Registers r;
        cpu.getRegisters(r);
        check(name, "D1 (ADDQ ran each pass)", r.d[1], 4);
        check(name, "D0", r.d[0], 0xffff);
        check(name, "PC", r.pc, CODE + 10);
    }
    // Disabled (E = 0, as after reset): every pass reads its code; the holding register holds one long word only
    {
        const char* name = "cache disabled";
        fill();
        cpu.reset();
        check(name, "CACR after reset", cacr(cpu), 0);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        // Passes 2 and 3 end with a taken branch, which reads CODE again at least (how much was prefetched before is
        // open)
        for (int p = 2; p <= 3; p++) expect(name, "a later pass read nothing of its code", pass(cpu) >= 1);
    }
    // Data reads are never cached (UM 4-2): reading the code with MOVE.L does not fill the entry
    {
        const char* name = "data reads of the code";
        fill();
        mem.put(CODE2, 2, 0x2410);     // MOVE.L (A0),D2
        mem.put(CODE2 + 2, 2, 0x2428); // MOVE.L 4(A0),D2
        mem.put(CODE2 + 4, 2, 0x0004);
        mem.put(CODE2 + 6, 2, 0x4ef8); // JMP CODE.W
        mem.put(CODE2 + 8, 2, (uint16_t)CODE);
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE2, 0x2700, 0);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.a[0] = CODE;
        cpu.setRegisters(r);
        steps(cpu, 2);
        mem.count = 0;
        steps(cpu, 1 + PASS); // JMP, then the loop once
        expect(name, "the code was not read as instructions after the data reads",
               readLong(CODE) && readLong(CODE + 4));
    }
    // Nor are data reads served from the cache: with the loop cached, MOVE.L reads the long word at CODE + 4 from
    // the Bus in data space (FC 5), with the value that memory has now
    {
        const char* name = "data read of cached code";
        fill();
        mem.put(CODE2, 2, 0x2428); // MOVE.L 4(A0),D2
        mem.put(CODE2 + 2, 2, 0x0004);
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 1);
        steps(cpu, 2 * PASS);
        mem.put(CODE + 4, 4, 0x13572468);
        start(cpu, CODE2, 0x2700, 0);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.a[0] = CODE;
        cpu.setRegisters(r);
        mem.count = 0;
        steps(cpu, 1);
        cpu.getRegisters(r);
        check(name, "D2", r.d[2], 0x13572468);
        bool dataRead = false;
        for (int i = 0; i < mem.count; i++) {
            const Call& c = mem.log[i];
            if (!c.write && c.fc == 5 && c.addr - (CODE + 4) < 4) dataRead = true;
        }
        expect(name, "no data read (FC 5) of CODE + 4", dataRead);
    }
    // Address tags: OTHER uses the entries of CODE with another tag. Each change of loop misses, then hits
    {
        const char* name = "address tags";
        fill();
        putOther();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 2);
        steps(cpu, PASS);
        check(name, "a second pass at CODE", (unsigned long)pass(cpu), 0);
        start(cpu, OTHER, 0x2700, 2);
        mem.count = 0;
        steps(cpu, PASS);
        expect(name, "OTHER found the entries of CODE", readLong(OTHER + 4) && readLong(OTHER + 8));
        check(name, "a second pass at OTHER", (unsigned long)pass(cpu, OTHER), 0);
        start(cpu, CODE, 0x2700, 2);
        mem.count = 0;
        steps(cpu, PASS);
        expect(name, "CODE found the entries of OTHER", readLong(CODE + 4) && readLong(CODE + 8));
        check(name, "a second pass at CODE again", (unsigned long)pass(cpu), 0);
    }
}

// ---- Fetches are long words, and the holding register (UM 5-21, 1-12, 1-13) ----

void testLongFetches() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    for (uint32_t cacrValue : {0u, E}) {
        const char* name = cacrValue ? "fetches, cache enabled" : "fetches, cache disabled";
        fill();
        for (uint32_t a = CODE; a < CODE + 0x40; a += 2) mem.put(a, 2, NOP);
        cpu.reset();
        setCacr(cpu, cacrValue);
        start(cpu, CODE, 0x2700, 0);
        steps(cpu, 16); // 16 NOPs: 8 long words
        int longs = 0;
        uint32_t seen[64];
        for (int i = 0; i < mem.count; i++) {
            const Call& c = mem.log[i];
            if (c.write || (c.fc & 3) != 2) continue;
            check(name, "size of a program read (32-bit port)", (unsigned long)c.size, 4);
            check(name, "address of a program read: bits 1-0", c.addr & 3, 0);
            check(name, "FC of a program read", (unsigned long)c.fc, 6);
            for (int k = 0; k < longs; k++) expect(name, "a long word read twice in straight code", seen[k] != c.addr);
            if (longs < 64) seen[longs++] = c.addr;
        }
        // start() gives the words at CODE in Registers::prefetch; the long words after it are read
        for (uint32_t a = CODE + 4; a < CODE + 32; a += 4)
            expect(name, "a long word of the code not read", readLong(a));
    }
    // A jump to a word at 4n+2: the whole aligned long word at 4n is read (UM 5-21)
    {
        const char* name = "a jump to 4n+2";
        fill();
        mem.put(CODE2, 2, 0x4ef8); // JMP (CODE + 2).W
        mem.put(CODE2 + 2, 2, (uint16_t)(CODE + 2));
        cpu.reset();
        start(cpu, CODE2, 0x2700, 0);
        mem.count = 0;
        steps(cpu, 2); // JMP, then the ADDQ at CODE + 2
        bool longAt4n = false;
        for (int i = 0; i < mem.count; i++) {
            const Call& c = mem.log[i];
            if (c.write || (c.fc & 3) != 2) continue;
            check(name, "bits 1-0", c.addr & 3, 0);
            check(name, "size", (unsigned long)c.size, 4);
            check(name, "FC", (unsigned long)c.fc, 6);
            if (c.addr == CODE) longAt4n = true;
        }
        expect(name, "the long word at 4n was not read", longAt4n);
        check(name, "D1 (the ADDQ at 4n+2 ran)", d1(cpu), 1);
    }
}

// ---- CACR: F, C, CE, read back; CAAR (UM 4-3, 4-4) ----

void testCacr() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;

    // F: a miss is not stored; entries filled before still hit
    {
        const char* name = "F set from the start";
        fill();
        cpu.reset();
        setCacr(cpu, E | F);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        for (int p = 2; p <= 3; p++) expect(name, "a later pass hit an entry that F kept out", pass(cpu) >= 1);
        check(name, "entries stored while F was set", cacheState(cpu).instValid != 0, 0);
    }
    {
        const char* name = "F set after a fill";
        fill();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        setCacr(cpu, E | F);
        check(name, "CACR", cacr(cpu), E | F);
        for (int p = 2; p <= 3; p++) check(name, "program reads in a later pass", (unsigned long)pass(cpu), 0);
    }
    {
        // A miss on entries that hold other code leaves them: CODE still hits after OTHER ran with F set
        const char* name = "F with a miss on filled entries";
        fill();
        putOther();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 1);
        steps(cpu, PASS);
        setCacr(cpu, E | F);
        start(cpu, OTHER, 0x2700, 2);
        steps(cpu, PASS);
        expect(name, "OTHER hit with F set", pass(cpu, OTHER) >= 1);
        start(cpu, CODE, 0x2700, 1);
        steps(cpu, PASS);
        const m68k::CacheState st = cacheState(cpu);
        check(name, "entry 1 valid", (unsigned long)(st.instValid >> 1 & 1), 1);
        check(name, "entry 1 tag", st.instTag[1], (CODE & 0xffffff00) | 1);
        check(name, "entry 1 data (CODE's, not OTHER's)", st.instData[1], mem.get(CODE + 4, 4));
        check(name, "a second pass at CODE", (unsigned long)pass(cpu), 0);
    }

    // C: all entries invalid; reads as 0
    {
        const char* name = "C";
        fill();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        check(name, "entries 0-2 valid before", (unsigned long)(cacheState(cpu).instValid & 7), 7);
        setCacr(cpu, E | C);
        check(name, "CACR (C reads as 0)", cacr(cpu), E);
        check(name, "valid entries after C", (unsigned long)(cacheState(cpu).instValid != 0), 0);
        // The passes after it fill the entries again (the first may run words prefetched before C)
        pass(cpu);
        pass(cpu);
        check(name, "the third pass after C", (unsigned long)pass(cpu), 0);
    }

    // CE: only the entry that CAAR bits 7-2 select, whatever E and F are; reads as 0
    for (uint32_t other : {E, F, 0u}) {
        char name[64];
        snprintf(name, sizeof name, "CE with CACR %lx", (unsigned long)other);
        fill();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        // CAAR = CODE + 4 with the other bits set as well: only bits 7-2 select the entry
        check(name, "entries 0-2 valid before", (unsigned long)(cacheState(cpu).instValid & 7), 7);
        setCacr(cpu, other | CE, (CODE + 4) | 0xffffff03);
        check(name, "CACR (CE reads as 0)", cacr(cpu), other);
        check(name, "entries 0-2 valid after CE (1 cleared)", (unsigned long)(cacheState(cpu).instValid & 7), 5);
        setCacr(cpu, E);
        pass(cpu);
        pass(cpu);
        check(name, "the third pass after CE", (unsigned long)pass(cpu), 0);
    }

    // MOVEC: CACR keeps E and F only (bits 31-4 read as zero; C and CE read as zero)
    {
        const char* name = "MOVEC to and from CACR";
        fill();
        mem.put(CODE2, 2, 0x4e7b); // MOVEC D1,CACR
        mem.put(CODE2 + 2, 2, 0x1002);
        mem.put(CODE2 + 4, 2, 0x4e7a); // MOVEC CACR,D2
        mem.put(CODE2 + 6, 2, 0x2002);
        cpu.reset();
        start(cpu, CODE2, 0x2700, 0);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.d[1] = 0xfffffff3; // all but C and CE
        r.d[2] = 0x12345678;
        cpu.setRegisters(r);
        steps(cpu, 2);
        cpu.getRegisters(r);
        check(name, "D2", r.d[2], E | F);
        check(name, "CACR", cacr(cpu), E | F);
    }
    // MOVEC: C and CE as instructions, as setControlRegisters() does
    {
        const char* name = "MOVEC with C";
        fill();
        mem.put(CODE2, 2, 0x4e7b); // MOVEC D1,CACR
        mem.put(CODE2 + 2, 2, 0x1002);
        mem.put(CODE2 + 4, 2, 0x4ef8); // JMP CODE.W
        mem.put(CODE2 + 6, 2, (uint16_t)CODE);
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        start(cpu, CODE2, 0x2700, 3);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.d[1] = E | C;
        cpu.setRegisters(r);
        steps(cpu, 1); // MOVEC
        mem.count = 0;
        steps(cpu, 1 + PASS); // JMP (it fetches its target), a pass
        expect(name, "the pass after MOVEC with C did not read its code", readLong(CODE) && readLong(CODE + 4));
    }
    {
        const char* name = "MOVEC with CE";
        fill();
        mem.put(CODE2, 2, 0x4e7b); // MOVEC D2,CAAR
        mem.put(CODE2 + 2, 2, 0x2802);
        mem.put(CODE2 + 4, 2, 0x4e7b); // MOVEC D1,CACR
        mem.put(CODE2 + 6, 2, 0x1002);
        mem.put(CODE2 + 8, 2, 0x4ef8); // JMP CODE.W
        mem.put(CODE2 + 10, 2, (uint16_t)CODE);
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        start(cpu, CODE2, 0x2700, 3);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.d[1] = E | CE;
        r.d[2] = CODE + 8;
        cpu.setRegisters(r);
        steps(cpu, 2); // MOVEC, MOVEC
        mem.count = 0;
        steps(cpu, 1 + PASS); // JMP, a pass
        expect(name, "the cleared entry (CODE + 8) was not read again", readLong(CODE + 8));
        expect(name, "the entry of CODE was read again", !readLong(CODE));
        expect(name, "the entry of CODE + 4 was read again", !readLong(CODE + 4));
    }

    // Reset clears E, F and all entries (UM 4-3)
    {
        const char* name = "reset";
        fill();
        cpu.reset();
        setCacr(cpu, E | F);
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        steps(cpu, PASS);
        setCacr(cpu, E | F);
        cpu.reset();
        check(name, "CACR", cacr(cpu), 0);
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 3);
        mem.count = 0;
        steps(cpu, PASS);
        expect(name, "a pass after reset did not read its code", readLong(CODE) && readLong(CODE + 4));
    }
    // Clearing E keeps the entries (UM 4-4)
    {
        const char* name = "E cleared and set again";
        fill();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, CODE, 0x2700, 7);
        steps(cpu, PASS);
        setCacr(cpu, 0);
        // Memory changes while E = 0: the ADDQ becomes a NOP. The second pass with E = 0 runs memory's NOP; the second
        // with E = 1 again, the cached ADDQ (the first pass after a change may run words prefetched before it)
        mem.put(CODE + 2, 2, NOP);
        pass(cpu);
        uint32_t before = d1(cpu);
        expect(name, "a pass with E = 0 did not read its code", pass(cpu) >= 1);
        check(name, "D1 after a second pass with E = 0 (memory's NOP)", d1(cpu), before);
        setCacr(cpu, E);
        pass(cpu);
        before = d1(cpu);
        check(name, "program reads with E = 1 again", (unsigned long)pass(cpu), 0);
        check(name, "D1 after a second pass with E = 1 (the cached ADDQ)", d1(cpu), before + 1);
    }
}

// ---- CDIS (UM 3-7, 4-3) ----

void testCdis() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const char* name = "CDIS";
    fill();
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE, 0x2700, 9);
    steps(cpu, PASS);
    // Asserted: the cache is not used, whatever E says; the entries stay
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    // Memory changes while CDIS is asserted (the ADDQ becomes a NOP): the CDIS pass runs memory's NOP, the pass after
    // it the cached ADDQ
    // (second passes, as with E above)
    mem.put(CODE + 2, 2, NOP);
    pass(cpu);
    uint32_t before = d1(cpu);
    expect(name, "a pass with CDIS did not read its code", pass(cpu) >= 1);
    check(name, "D1 after a second CDIS pass (memory's NOP)", d1(cpu), before);
    check(name, "CACR", cacr(cpu), E);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);
    pass(cpu);
    before = d1(cpu);
    check(name, "program reads after CDIS is negated", (unsigned long)pass(cpu), 0);
    check(name, "D1 after CDIS is negated (the cached ADDQ)", d1(cpu), before + 1);
    mem.put(CODE + 2, 2, LOOP[1]);
    // While asserted, a miss fills nothing
    setCacr(cpu, E | C);
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    pass(cpu);
    pass(cpu);
    check(name, "valid entries after passes with CDIS", (unsigned long)(cacheState(cpu).instValid != 0), 0);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);
    // CDIS is an input: reset does not change it
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE, 0x2700, 3);
    steps(cpu, PASS);
    expect(name, "a pass after reset with CDIS asserted used the cache", pass(cpu) >= 1);
    check(name, "setCacheDisabled(false)", cpu.setCacheDisabled(false), 1);
    // Models without the cache
    static m68k::Cpu old(&mem);
    check("CDIS on the 68000", "setCacheDisabled(true)", old.setCacheDisabled(true), 0);
}

// ---- FC2 in the tag (UM 4-1, 4-2) ----

void testFc2() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const char* name = "FC2 in the tag";
    fill();
    cpu.reset();
    setCacr(cpu, E);
    // Supervisor fills the entries
    start(cpu, CODE, 0x2700, 1);
    steps(cpu, 2 * PASS);
    // The same code in user mode misses, and reads with FC 2; then it hits in user mode
    start(cpu, CODE, 0x0000, 1);
    mem.count = 0;
    steps(cpu, PASS);
    expect(name, "user mode found the supervisor's entries", readLong(CODE) && readLong(CODE + 4));
    for (int i = 0; i < mem.count; i++)
        if (!mem.log[i].write && (mem.log[i].fc & 3) == 2) check(name, "FC in user mode", mem.log[i].fc, 2);
    check(name, "a second user pass", (unsigned long)pass(cpu), 0);
    // Supervisor again: the user entries replaced its own (direct mapped, same index)
    start(cpu, CODE, 0x2700, 1);
    mem.count = 0;
    steps(cpu, PASS);
    expect(name, "supervisor mode found the user's entries", readLong(CODE) && readLong(CODE + 4));
}

// ---- The 68EC020: A31-A24 are in the tag, not on the bus (UM 4-1, 4-2) ----

void testEc020Tags() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68EC020 refused", cpu.setModel(m68k::Model::M68EC020))) return;
    const char* name = "68EC020 tags";
    fill();
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE, 0x2700, 1);
    steps(cpu, 2 * PASS);
    // $01001000 is $001000 on the bus, but another tag: a miss, read at the 24-bit address
    start(cpu, 0x01000000 | CODE, 0x2700, 1);
    mem.count = 0;
    steps(cpu, PASS);
    expect(name, "$01001000 hit the entries of $00001000", readLong(CODE) && readLong(CODE + 4));
    for (int i = 0; i < mem.count; i++) check(name, "bus address above 24 bits", mem.log[i].addr >> 24, 0);
    check(name, "a second pass at $01001000", (unsigned long)pass(cpu), 0);
    m68k::Registers r;
    cpu.getRegisters(r);
    check(name, "PC keeps A31-A24", r.pc >> 24, 1);
    // Back at $00001000: replaced, a miss again
    start(cpu, CODE, 0x2700, 1);
    mem.count = 0;
    steps(cpu, PASS);
    expect(name, "$00001000 hit the entries of $01001000", readLong(CODE) && readLong(CODE + 4));
    // setCacheDisabled() is there for it too (m68k.h), so CpuState takes CDIS
    static m68k::Cpu other(&mem);
    m68k::CpuState st;
    check(name, "setCacheDisabled(true)", cpu.setCacheDisabled(true), 1);
    cpu.saveState(st);
    check(name, "loadState() with CDIS", other.loadState(st), 1);
    other.saveState(st);
    check(name, "CDIS after loadState()", st.cacheDisabled, 1);
}

// ---- Stale code: data writes do not change the cache (UM 4-2: data accesses are not cached) ----

void testStaleCode() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    // At CODE2: MOVE.W #$4E71,(A1) with A1 = CODE + 2 (the ADDQ becomes a NOP), then JMP CODE
    const uint16_t patch[] = {0x32bc, NOP, 0x4ef8, (uint16_t)CODE};
    for (int mode = 0; mode < 4; mode++) { // cache off; cache on; cache on, then C; cache on, then CE
        static const char* const names[] = {"patched code, cache off", "patched code, cache on",
                                            "patched code, then C", "patched code, then CE"};
        const char* name = names[mode];
        fill();
        for (int i = 0; i < 4; i++) mem.put(CODE2 + 2 * (uint32_t)i, 2, patch[i]);
        cpu.reset();
        setCacr(cpu, mode ? E : 0);
        start(cpu, CODE, 0x2700, 1);
        steps(cpu, 2 * PASS); // two passes: the branch back fetches CODE
        if (mode) {
            const m68k::CacheState st = cacheState(cpu);
            check(name, "entry 0 valid before the patch", (unsigned long)(st.instValid & 1), 1);
            check(name, "entry 0 tag before the patch", st.instTag[0], (CODE & 0xffffff00) | 1);
            check(name, "entry 0 data before the patch (NOP, ADDQ)", st.instData[0], mem.get(CODE, 4));
        }
        start(cpu, CODE2, 0x2700, 1);
        m68k::Registers r;
        cpu.getRegisters(r);
        r.a[1] = CODE + 2;
        cpu.setRegisters(r);
        steps(cpu, 1); // the patch
        check(name, "memory", mem.get(CODE + 2, 2), NOP);
        if (mode == 2) setCacr(cpu, E | C);
        if (mode == 3) setCacr(cpu, E | CE, CODE);
        steps(cpu, 1 + 2 * PASS); // the JMP, two passes
        cpu.getRegisters(r);
        // Cache on without clearing: the ADDQ still runs from the cache in both passes
        check(name, "D1", r.d[1], mode == 1 ? 2 : 0);
    }
}

// A short branch discards a failed prefetch. Even with that fault pending, CDIS must bypass the cached target.
void testBranchPastFailedFetch() {
    static m68k::Cpu cpu(&mem);
    const char* name = "CDIS on a branch past a failed fetch";
    if (!expect(name, "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    fill();
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE + 12, 0x2700, 0);
    steps(cpu, 1); // cache the NOP at CODE + 16
    check(name, "target cached", (unsigned long)(cacheState(cpu).instValid >> 4 & 1), 1);
    mem.put(CODE + 16, 2, 0x7207); // MOVEQ #7,D1
    mem.put(CODE + 2, 2, 0x600c); // BRA.S to CODE + 16
    cpu.setCacheDisabled(true);
    mem.failAddr = CODE + 4;
    start(cpu, CODE, 0x2700, 0);
    steps(cpu, 3);
    check(name, "prefetch failed", mem.failAddr, 0xffffffff);
    expect(name, "target read from the Bus", readLong(CODE + 16));
    m68k::Registers r;
    cpu.getRegisters(r);
    check(name, "MOVEQ ran", r.d[1], 7);
}

// ---- A bus error while a long word is fetched for the cache marks the entry invalid (UM 5-56, 5.5.1) ----
// With F = 1 or E = 0 the cache would not store the long word, and the entry stays as it was (README: a choice)

void testBusErrorInFill() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const char* name = "bus error in a fill";
    fill();
    cpu.reset();
    setCacr(cpu, E);
    mem.failAddr = CODE + 4;
    start(cpu, CODE, 0x2700, 1);
    stepsToBusError(cpu, PASS, CODE + 4, name);
    m68k::Registers r;
    // Again from CODE: the long word at CODE + 4 is read again, and then cached with the right data
    start(cpu, CODE, 0x2700, 1);
    steps(cpu, PASS);
    expect(name, "the failed long word was not read again", readLong(CODE + 4));
    check(name, "a second pass", (unsigned long)pass(cpu), 0);
    cpu.getRegisters(r);
    check(name, "D1", r.d[1], 2);

    // The entry held other code (OTHER + 4). After the failed fetch of CODE + 4 it is invalid, so OTHER + 4 is read
    // from the Bus again. With F = 1 the cache stores nothing and the entry keeps OTHER's long word; with E = 0 the
    // cache is not used at all, nor with CDIS asserted (then it is enabled again to look at it)
    static const struct {
        const char* name;
        uint32_t cacr;
        bool cdis;
        int valid;
    } cases[] = {
        {"bus error in a fill over a filled entry", E, false, 0},
        {"bus error in a fill over a filled entry, F = 1", E | F, false, 1},
        {"bus error in a fill over a filled entry, E = 0", 0, false, 1},
        {"bus error in a fill over a filled entry, CDIS", E, true, 1},
    };
    for (const auto& k : cases) {
        fill();
        putOther();
        cpu.reset();
        setCacr(cpu, E);
        start(cpu, OTHER, 0x2700, 1);
        steps(cpu, 2 * PASS);
        const m68k::CacheState before = cacheState(cpu);
        check(k.name, "entry 1 valid before", (unsigned long)(before.instValid >> 1 & 1), 1);
        setCacr(cpu, k.cacr);
        cpu.setCacheDisabled(k.cdis);
        mem.failAddr = CODE + 4;
        start(cpu, CODE, 0x2700, 1);
        stepsToBusError(cpu, PASS, CODE + 4, k.name);
        setCacr(cpu, E);
        cpu.setCacheDisabled(false);
        const m68k::CacheState after = cacheState(cpu);
        check(k.name, "entry 1 valid", (unsigned long)(after.instValid >> 1 & 1), (unsigned long)k.valid);
        if (k.valid) {
            check(k.name, "entry 1 tag", after.instTag[1], before.instTag[1]);
            check(k.name, "entry 1 data is OTHER's", after.instData[1], mem.get(OTHER + 4, 4));
        }
        // OTHER again: its long word at OTHER + 4 comes from the cache only if the entry stayed valid
        start(cpu, OTHER, 0x2700, 1);
        steps(cpu, PASS);
        check(k.name, "OTHER + 4 read from the Bus", (unsigned long)readLong(OTHER + 4), (unsigned long)!k.valid);
    }

    // A data bus error after a good fill leaves the entry valid: at CODE2 four NOPs (CODE2 + 4 is entry 33), then
    // MOVE.L (A0),D2, whose read fails
    const char* name3 = "a data bus error after a good fill";
    const uint32_t data = 0x9000;
    fill();
    mem.put(CODE2 + 8, 2, 0x2410); // MOVE.L (A0),D2
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE2, 0x2700, 1);
    m68k::Registers r3;
    cpu.getRegisters(r3);
    r3.a[0] = data;
    cpu.setRegisters(r3);
    mem.failAddr = data;
    int n = 0;
    for (; n < 10; n++) {
        steps(cpu, 1);
        cpu.getRegisters(r3);
        if (r3.pc == handler(2)) break;
    }
    expect(name3, "the bus error was not taken", n < 10);
    check(name3, "the data read failed", mem.failAddr, 0xffffffff);
    const m68k::CacheState c3 = cacheState(cpu);
    check(name3, "entry 33 valid", (unsigned long)(c3.instValid >> 33 & 1), 1);
    check(name3, "entry 33 data", c3.instData[33], mem.get(CODE2 + 4, 4));
}

// ---- Save and restore (m68k.h: CpuState, CacheState) ----

void testState() {
    static m68k::Cpu a(&mem), b(&mem);
    if (!expect("setModel()", "the 68020 refused", a.setModel(m68k::Model::M68020) && b.setModel(m68k::Model::M68020)))
        return;
    fill();
    a.reset();
    setCacr(a, E);
    start(a, CODE, 0x2700, 5);
    steps(a, PASS);
    m68k::CacheState cs;
    memset(&cs, 0x55, sizeof cs);
    {
        const char* name = "saveCacheState()";
        check(name, "result", a.saveCacheState(cs), 1);
        check(name, "version", cs.version, m68k::CacheState::VERSION);
        check(name, "model", (unsigned long)cs.model, (unsigned long)m68k::Model::M68020);
        // Entries 0, 1, 2: CODE, CODE + 4, CODE + 8; tag A31-A8 with FC2 = 1 (supervisor) in bit 0; the data with the
        // word at the lower address in bits 31-16
        for (uint32_t n = 0; n < 3; n++) {
            check(name, "valid", (unsigned long)(cs.instValid >> n & 1), 1);
            check(name, "tag", cs.instTag[n], (CODE & 0xffffff00) | 1);
            check(name, "data", cs.instData[n], mem.get(CODE + 4 * n, 4));
        }
    }
    // A second Cpu takes CpuState and CacheState and goes on as the first: the same Bus calls
    m68k::CpuState st;
    a.saveState(st);
    {
        const char* name = "loadState() and loadCacheState()";
        check(name, "loadState()", b.loadState(st), 1);
        check(name, "loadCacheState()", b.loadCacheState(cs), 1);
        static Call first[2048];
        mem.count = 0;
        steps(a, 2 * PASS);
        const int n = mem.count;
        memcpy(first, mem.log, sizeof(Call) * (size_t)n);
        mem.count = 0;
        steps(b, 2 * PASS);
        check(name, "Bus calls", (unsigned long)mem.count, (unsigned long)n);
        for (int i = 0; i < n && i < mem.count; i++) {
            const Call& x = first[i];
            const Call& y = mem.log[i];
            if (x.write != y.write || x.size != y.size || x.addr != y.addr || x.fc != y.fc) {
                expect(name, "another Bus call than the first Cpu's", false);
                break;
            }
        }
        check(name, "program reads (all from the cache)", (unsigned long)codeReads(), 0);
    }
    // The holding register and CDIS go with CpuState
    {
        const char* name = "CpuState: CDIS";
        check(name, "setCacheDisabled(true)", a.setCacheDisabled(true), 1);
        a.saveState(st);
        check(name, "CpuState::cacheDisabled", st.cacheDisabled, 1);
        check(name, "loadState()", b.loadState(st), 1);
        check(name, "loadCacheState()", b.loadCacheState(cs), 1);
        pass(b);
        expect(name, "the restored Cpu used the cache with CDIS", pass(b) >= 1);
        check(name, "setCacheDisabled(false)", a.setCacheDisabled(false), 1);
        check(name, "setCacheDisabled(false)", b.setCacheDisabled(false), 1);
    }
    // With the cache off, the holding register goes with CpuState: stopped after a word at 4n, both Cpus take the word
    // at 4n+2 from it and make the same Bus calls
    {
        const char* name = "CpuState: holding register";
        fill();
        // Long word n: ADDQ.L #(n % 7 + 1),D1 and ADDQ.L #1,D2. Each long word differs from the next, and a wrong
        // word from the holding register shows in D1 and D2
        for (uint32_t x = CODE; x < CODE + 0x40; x += 4) {
            const uint32_t n = (x - CODE) / 4;
            mem.put(x, 2, (uint16_t)(0x5081 | (n % 7 + 1) << 9));
            mem.put(x + 2, 2, 0x5282);
        }
        a.reset();
        start(a, CODE, 0x2700, 0);
        {
            m68k::Registers r;
            a.getRegisters(r);
            r.d[2] = 0;
            a.setRegisters(r);
        }
        mem.count = 0;
        steps(a, 5);
        a.saveState(st);
        // The holding register is the last long word fetched (m68k.h): its address with FC2 (supervisor) in bit 0
        uint32_t lastFetch = 0;
        bool fetched = false;
        for (int i = 0; i < mem.count; i++)
            if (!mem.log[i].write && (mem.log[i].fc & 3) == 2) {
                lastFetch = mem.log[i].addr;
                fetched = true;
            }
        expect(name, "no long word fetched in five instructions", fetched);
        check(name, "holdValid", st.holdValid, 1);
        check(name, "holdAddr", st.holdAddr, lastFetch | 1);
        check(name, "holdData", st.holdData, mem.get(lastFetch, 4));
        check(name, "loadState()", b.loadState(st), 1);
        m68k::CpuState back;
        b.saveState(back);
        check(name, "holdAddr after loadState()", back.holdAddr, st.holdAddr);
        check(name, "holdData after loadState()", back.holdData, st.holdData);
        check(name, "holdValid after loadState()", back.holdValid, st.holdValid);
        check(name, "cacheDisabled after loadState()", back.cacheDisabled, st.cacheDisabled);
        static Call first[2048];
        mem.count = 0;
        steps(a, 8);
        const int n = mem.count;
        memcpy(first, mem.log, sizeof(Call) * (size_t)n);
        mem.count = 0;
        steps(b, 8);
        check(name, "Bus calls", (unsigned long)mem.count, (unsigned long)n);
        m68k::Registers ra, rb;
        a.getRegisters(ra);
        b.getRegisters(rb);
        check(name, "D1", rb.d[1], ra.d[1]);
        check(name, "D2", rb.d[2], ra.d[2]);
        // 13 instructions: 7 ADDQ to D1 (1 + 2 + ... + 7) and 6 to D2
        check(name, "D1 of the first Cpu", ra.d[1], 28);
        check(name, "D2 of the first Cpu", ra.d[2], 6);
        for (int i = 0; i < n && i < mem.count; i++)
            if (first[i].write != mem.log[i].write || first[i].addr != mem.log[i].addr ||
                first[i].size != mem.log[i].size || first[i].fc != mem.log[i].fc) {
                expect(name, "another Bus call than the first Cpu's", false);
                break;
            }
        // The restored state is the first Cpu's: refill a's cache state for the checks below
        fill();
        a.reset();
        setCacr(a, E);
        start(a, CODE, 0x2700, 5);
        steps(a, PASS);
        a.saveState(st);
        check(name, "loadState()", b.loadState(st), 1);
        check(name, "loadCacheState()", b.loadCacheState(cs), 1);
    }
    // Refused, and nothing changed: another version, another model, a tag with a bit of 7-1 set
    {
        const char* name = "loadCacheState() refused";
        // Each bad state also has other entries, data and valid bits than cs: a load that copied any of them before
        // refusing shows in the state saved after it
        const m68k::CacheState good = cacheState(b);
        auto unchanged = [&](const char* what) {
            const m68k::CacheState now = cacheState(b);
            bool same = now.instValid == good.instValid;
            for (int n = 0; n < 64; n++)
                same = same && now.instTag[n] == good.instTag[n] && now.instData[n] == good.instData[n];
            if (!same) expect(name, what, false);
        };
        auto spoil = [](m68k::CacheState& x) {
            for (int n = 0; n < 64; n++) {
                x.instTag[n] = 0x00abcd00 | (x.instTag[n] & 1);
                x.instData[n] ^= 0x5a5a5a5a;
            }
            x.instValid = ~x.instValid;
        };
        m68k::CacheState bad = cs;
        spoil(bad);
        bad.version = m68k::CacheState::VERSION + 1;
        check(name, "another version", b.loadCacheState(bad), 0);
        unchanged("another version: the cache changed");
        bad = cs;
        spoil(bad);
        bad.model = m68k::Model::M68EC020;
        check(name, "another model", b.loadCacheState(bad), 0);
        unchanged("another model: the cache changed");
        for (uint32_t bit = 1; bit < 8; bit++) {
            bad = cs;
            spoil(bad);
            bad.instTag[5] |= 1u << bit;
            check(name, "a tag with a bit of 7-1 set", b.loadCacheState(bad), 0);
            unchanged("a tag with a bit of 7-1 set: the cache changed");
        }
        // An empty cache, refused: b still has the entries of cs
        bad = cs;
        bad.instValid = 0;
        bad.instTag[0] |= 2;
        check(name, "refused", b.loadCacheState(bad), 0);
        unchanged("an empty cache with a bad tag: the cache changed");
        start(b, CODE, 0x2700, 3);
        check(name, "program reads after the refused loads", (unsigned long)pass(b), 0);
        static m68k::Cpu old(&mem);
        m68k::CacheState any;
        check(name, "saveCacheState() on the 68000", old.saveCacheState(any), 0);
        check(name, "loadCacheState() on the 68000", old.loadCacheState(cs), 0);
    }
    // A cache state with chosen contents: an entry with other code than memory is used as it is
    {
        const char* name = "loadCacheState() with chosen data";
        m68k::CacheState mine = cs;
        mine.instData[1] = 0x528151c8; // ADDQ.L #1,D1; DBF at CODE + 4 (memory has NOP; DBF)
        check(name, "loadCacheState()", b.loadCacheState(mine), 1);
        start(b, CODE, 0x2700, 0);
        steps(b, PASS);
        m68k::Registers r;
        b.getRegisters(r);
        check(name, "D1 (two ADDQ from the cache)", r.d[1], 2);
        check(name, "program reads", (unsigned long)codeReads(CODE, CODE + 12), 0);
    }
    // loadState() rejects a holding register address with bit 1 set (README, "Saving and restoring")
    {
        const char* name = "CpuState: holding register address";
        a.saveState(st);
        st.holdAddr |= 2;
        m68k::CpuState before, after;
        memset(&before, 0, sizeof before);
        memset(&after, 0, sizeof after);
        // The overlap (CpuState::overlap) differs, and is not 0 in either: neither cleared nor copied
        b.saveState(before);
        before.overlap = 3;
        check(name, "loadState() with an overlap", b.loadState(before), 1);
        b.saveState(before);
        check(name, "overlap", before.overlap, 3);
        st.overlap = 7;
        const m68k::CacheState cacheBefore = cacheState(b);
        check(name, "loadState() with bit 1 set", b.loadState(st), 0);
        b.saveState(after);
        expect(name, "a refused loadState() changed the Cpu", sameState(before, after));
        const m68k::CacheState cacheAfter = cacheState(b);
        bool sameCache = cacheAfter.instValid == cacheBefore.instValid;
        for (int n = 0; n < 64; n++)
            sameCache = sameCache && cacheAfter.instTag[n] == cacheBefore.instTag[n] &&
                        cacheAfter.instData[n] == cacheBefore.instData[n];
        expect(name, "a refused loadState() changed the cache", sameCache);
    }
}

// ---- A change of model clears the entries (design on #41) ----

void testModelChange() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const char* name = "setModel()";
    fill();
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE, 0x2700, 1);
    steps(cpu, PASS);
    if (!expect(name, "setModel() refused", cpu.setModel(m68k::Model::M68EC020) && cpu.setModel(m68k::Model::M68020)))
        return;
    const m68k::CacheState cs = cacheState(cpu);
    check(name, "valid entries after a change of model", (unsigned long)(cs.instValid != 0), 0);
}

// ---- CpuState after a change of model (m68k.h: saveState() / loadState(); a regression of #153) ----

// A state saved after setModel() from any model to any other loads again, into the same Cpu and into another one
void testStateAfterModelChange() {
    const m68k::Model models[] = {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020,
                                  m68k::Model::M68EC020};
    static const char* const names[] = {"68000", "68010", "68020", "68EC020"};
    static m68k::Cpu cpu(&mem), other(&mem);
    for (int i = 0; i < 4; i++) {
        if (!m68k::Cpu::modelAvailable(models[i])) continue;
        for (int j = 0; j < 4; j++) {
            if (!m68k::Cpu::modelAvailable(models[j])) continue;
            char name[64];
            snprintf(name, sizeof name, "state after setModel() from the %s to the %s", names[i], names[j]);
            fill();
            if (!expect(name, "setModel() refused", cpu.setModel(models[i]))) continue;
            cpu.reset();
            if (i >= 2) setCacr(cpu, E);
            start(cpu, CODE, 0x2700, 3);
            steps(cpu, 2 * PASS); // the 68020 has a holding register and cache entries now
            if (!expect(name, "setModel() refused", cpu.setModel(models[j]))) continue;
            m68k::CpuState st;
            cpu.saveState(st);
            check(name, "model", (unsigned long)st.model, (unsigned long)models[j]);
            check(name, "loadState() into the same Cpu", cpu.loadState(st), 1);
            check(name, "loadState() into another Cpu", other.loadState(st), 1);
        }
    }
}

// ---- CpuState of a 68000 or 68010 with the 68020's fields set (README, "Saving and restoring": a register that the
// model does not have, other than 0, is refused) ----

void testOldModelStateFields() {
    const m68k::Model models[] = {m68k::Model::M68000, m68k::Model::M68010};
    static m68k::Cpu cpu(&mem), target(&mem);
    for (m68k::Model model : models) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        const char* name =
            model == m68k::Model::M68000 ? "68000 state with 68020 fields" : "68010 state with 68020 fields";
        if (!expect(name, "setModel() refused", cpu.setModel(model))) continue;
        fill();
        cpu.reset();
        steps(cpu, 2);
        m68k::CpuState good;
        cpu.saveState(good);
        check(name, "the state as saved", target.loadState(good), 1);
        // The target's registers differ from those in the states to refuse: a load that copied some of them before
        // refusing shows
        {
            m68k::Registers r;
            target.getRegisters(r);
            for (int i = 0; i < 8; i++) r.d[i] = 0xdead0000u + (uint32_t)i;
            for (int i = 0; i < 7; i++) r.a[i] = 0x00be0000u + 2 * (uint32_t)i;
            r.sr = (uint16_t)(r.sr ^ 0x001f);
            target.setRegisters(r);
        }
        for (int field = 0; field < 4; field++) {
            static const char* const what[] = {"holdValid set", "cacheDisabled set", "holdAddr not 0",
                                               "holdData not 0"};
            m68k::CpuState bad = good;
            if (field == 0) bad.holdValid = true;
            if (field == 1) bad.cacheDisabled = true;
            if (field == 2) bad.holdAddr = 0x1000 | 1;
            if (field == 3) bad.holdData = 0x4e714e71;
            m68k::CpuState before, after;
            memset(&before, 0, sizeof before);
            memset(&after, 0, sizeof after);
            target.saveState(before);
            if (target.loadState(bad)) expect(name, what[field], false);
            target.saveState(after);
            // Refused: nothing changed (m68k.h, loadState())
            expect(name, "a refused loadState() changed the Cpu", sameState(before, after));
        }
    }
}

// ---- ANDI, ORI and EORI to CCR on the 68020 (PRM 4-20, 4-155, 4-104): the CCR, and the code after them runs ----

void testCcrImmediates() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const struct {
        const char* name;
        uint16_t op, imm, ccr, want;
    } cases[] = {
        {"ANDI #$15,CCR", 0x023c, 0x0015, 0x1f, 0x15},
        {"ANDI #$0E,CCR", 0x023c, 0x000e, 0x1a, 0x0a}, // overlapping: X cleared, only V and N stay
        {"ORI #$0A,CCR", 0x003c, 0x000a, 0x11, 0x1b},
        {"ORI #$06,CCR", 0x003c, 0x0006, 0x05, 0x07}, // overlapping (Z in both), X stays clear
        {"EORI #$1F,CCR", 0x0a3c, 0x001f, 0x05, 0x1a},
        {"EORI #$13,CCR", 0x0a3c, 0x0013, 0x15, 0x06}, // a partial mask: X and C toggled off, V on, Z kept
    };
    for (uint32_t cacrValue : {0u, E}) {
        for (const auto& c : cases) {
            char name[64];
            snprintf(name, sizeof name, "%s, cache %s", c.name, cacrValue ? "on" : "off");
            fill();
            // The instruction, then MOVEQ #3,D1 and ADDQ.L #2,D1 (the code after it is fetched right)
            mem.put(CODE, 2, c.op);
            mem.put(CODE + 2, 2, c.imm);
            mem.put(CODE + 4, 2, 0x7203);
            mem.put(CODE + 6, 2, 0x5481);
            cpu.reset();
            setCacr(cpu, cacrValue);
            start(cpu, CODE, (uint16_t)(0x2700 | c.ccr), 0);
            steps(cpu, 1);
            m68k::Registers r;
            cpu.getRegisters(r);
            check(name, "CCR", r.sr & 0x1f, c.want);
            check(name, "SR above the CCR", r.sr & 0xff00, 0x2700);
            check(name, "PC", r.pc, CODE + 4);
            steps(cpu, 2);
            cpu.getRegisters(r);
            check(name, "D1 after the next two instructions", r.d[1], 5);
            check(name, "PC after them", r.pc, CODE + 8);
        }
    }
}

// ---- The holding register is emptied by a change of flow (choice of yac68k, README "MC68020") ----

// The manual promises the holding register only to the next sequential fetch (UM 1-12); emptying it at a change of
// flow is yac68k's choice, written in the README. Each instruction at CODE changes the PC to CODE + 4. Before it runs,
// the holding register is made to hold the long word at CODE + 4 (through CpuState), with the cache off: a CPU that
// keeps it would take the target from it without a bus cycle; one that empties it reads CODE + 4 from the Bus.
void testHoldingRegisterAndFlow() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const uint32_t TARGET = CODE + 4, SP = STACK - 0x100;
    struct Case {
        const char* name;
        uint16_t code[2];
        int words;
    } cases[] = {
        {"JMP (A0)", {0x4ed0}, 1},
        {"JSR (A0)", {0x4e90}, 1},
        {"BSR.S", {0x6102}, 1},
        {"BRA.S", {0x6002}, 1},
        {"BEQ.S, taken", {0x6702}, 1},
        {"DBF, taken", {0x51c8, 0x0002}, 2},
        {"RTS", {0x4e75}, 1},
        {"RTD #0", {0x4e74, 0x0000}, 2},
        {"RTR", {0x4e77}, 1},
        {"RTE", {0x4e73}, 1},
        {"TRAP #0", {0x4e40}, 1},
    };
    for (const Case& c : cases) {
        fill();
        for (int i = 0; i < c.words; i++) mem.put(CODE + 2 * (uint32_t)i, 2, c.code[i]);
        mem.put(TARGET, 4, 0x4e714e71);
        mem.put(32 * 4, 4, TARGET); // TRAP #0
        // The stack for the returns: RTS / RTD: the PC; RTR: CCR, PC; RTE: SR, PC, format $0 vector word
        mem.put(SP, 4, TARGET);
        if (c.code[0] == 0x4e77) {
            mem.put(SP, 2, 0x0004);
            mem.put(SP + 2, 4, TARGET);
        }
        if (c.code[0] == 0x4e73) {
            mem.put(SP, 2, 0x2704);
            mem.put(SP + 2, 4, TARGET);
            mem.put(SP + 6, 2, 0x0000);
        }
        cpu.reset();
        start(cpu, CODE, 0x2704, 1); // Z set: BEQ taken; D0 = 1: DBF taken
        m68k::Registers r;
        cpu.getRegisters(r);
        r.a[0] = TARGET;
        r.ssp = SP;
        cpu.setRegisters(r);
        m68k::CpuState st;
        cpu.saveState(st);
        st.holdAddr = TARGET | 1; // supervisor program space: FC2 = 1
        st.holdData = mem.get(TARGET, 4);
        st.holdValid = true;
        if (!check(c.name, "loadState() with the holding register set", cpu.loadState(st), 1)) continue;
        mem.count = 0;
        steps(cpu, 2); // the instruction, and the NOP at the target
        cpu.getRegisters(r);
        check(c.name, "PC after the NOP at the target", r.pc, TARGET + 2);
        // The first program read is that of the target. Another long word read before it would have replaced the
        // holding register (a deeper prefetch than the README's fetch, which takes the next long word from the
        // holding register), and the case could not show that the change of flow empties it
        int first = -1;
        for (int i = 0; i < mem.count && first < 0; i++)
            if (!mem.log[i].write && (mem.log[i].fc & 3) == 2) first = i;
        expect(c.name, "the target was not read from the Bus after the change of flow (README)",
               first >= 0 && mem.log[first].addr == TARGET);
    }
}

// ---- run() returns for a loop that runs from the cache only (m68k.h; a regression of #153) ----

void testRunFromCache() {
    static m68k::Cpu cpu(&mem);
    if (!expect("setModel()", "the 68020 refused", cpu.setModel(m68k::Model::M68020))) return;
    const char* name = "run() with BRA.S * in the cache";
    fill();
    mem.put(CODE, 2, 0x60fe); // BRA.S *
    cpu.reset();
    setCacr(cpu, E);
    start(cpu, CODE, 0x2700, 0);
    steps(cpu, 4); // the long word at CODE is in the cache now
    mem.count = 0;
    // No clock count is compared: only that run() comes back, having run, without a bus cycle for the code
    const int64_t done = cpu.run(10000);
    expect(name, "run() did not run", done > 0);
    check(name, "program reads", (unsigned long)codeReads(), 0);
    m68k::Registers r;
    cpu.getRegisters(r);
    check(name, "PC", r.pc, CODE);
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020)) {
        printf("FAIL: the library was built without the MC68020\n");
        return 1;
    }
    testHitsAndMisses();
    testLongFetches();
    testCacr();
    testCdis();
    testFc2();
    testEc020Tags();
    testStaleCode();
    testBranchPastFailedFetch();
    testBusErrorInFill();
    testState();
    testModelChange();
    testStateAfterModelChange();
    testHoldingRegisterAndFlow();
    testRunFromCache();
    testOldModelStateFields();
    testCcrImmediates();
    if (failures) {
        printf("FAIL: m68020 cache (%d failures)\n", failures);
        return 1;
    }
    printf("PASS: m68020 cache\n");
    return 0;
}
