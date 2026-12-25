// LOCK of the MC68060 that BUSCR controls (M14.10), from the M68060 User's Manual (UM60) 7-4, 7-5, 5-4, 8-22 and C-7
// and section 7 of the M14 design (issue #18):
//
// 1. The order of Bus::busLock() and the data accesses: LOCK from the next operand read or write after L is set, up
//    to the end of the next operand write after LE is set; a MOVEC that clears L ends it too.
// 2. TAS and CAS inside such a sequence, and a table search with a locked update of U: the calls of busLock() stay
//    balanced and are never doubled.
// 3. Locked accesses and the data cache: a hit leaves the cache before LOCK, a miss does not allocate (UM60 5-4).
//    MOVE16, and operands in a fast page.
// 4. Every exception under L or LE: SL and SLE get copies of L and LE, L and LE are cleared and LOCK is negated
//    before the first write of the frame (UM60 7-5); an access error has LK in its FSLW (8-22).
// 5. Reset and setControl060Registers().
//
// Choices of the design or of this test (a check of one says "(choice)"):
// - busLock(true) comes before the bus cycles of the operand, after the push of a line that it hits and after a
//   table search (as TAS and CAS: UM60 C-7).
// - After the write with LE has ended the sequence, the next accesses are not locked while L stays set; a MOVEC that
//   writes L = 1 again arms LOCK again.
// - SLE is a copy of LE (Figure 7-5 gives it the opposite sense).
// - The operands of the sequence call the Bus, also in a fast page, as those of CAS. Instruction fetches inside the
//   sequence are not checked.
// - A change of model ends the lock.
// - loadState() and setRegisters() leave BUSCR and the lock alone; the reads of RTE's frame are operands.
// - The update of U in a table search before the first locked access has a lock of its own.
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <initializer_list>
#include <string>
#include <vector>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;
const char* title = "";

bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    failures++;
    printf("  %s: %s: got %llx, want %llx\n", title, what, got, want);
    return false;
}
bool same(const char* what, const std::string& got, const std::string& want) {
    if (got == want) return true;
    failures++;
    printf("  %s: %s:\n    got  %s\n    want %s\n", title, what, got.c_str(), want.c_str());
    return false;
}
void expect(const char* what, bool ok) {
    if (ok) return;
    failures++;
    printf("  %s: %s\n", title, what);
}

const uint32_t CODE = 0x2000, SSP = 0x8000, A = 0x3000, B = 0x3100;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }
const uint32_t L = 0x80000000, SL = 0x40000000, LE = 0x20000000, SLE = 0x10000000;
const uint32_t EDC = 1u << 31, ESB = 1u << 29; // CACR
const uint32_t LK = 1u << 25;                   // FSLW

// The data accesses and the calls of busLock(), as text: "L+ r4 3000* w4 3100=5* L-" (* while locked). Instruction
// fetches are left out
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    std::vector<std::string> log;
    bool locked = false;
    int doubled = 0;            // busLock() with the state that it already has
    uint32_t failRead = 1;      // a read of this address fails once
    m68k::Cpu* cpu = nullptr;

    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) m[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) == 2) return;
        char b[64];
        if (kind == 'w') snprintf(b, sizeof b, "w%d %x=%x%s", size, a, v, locked ? "*" : "");
        else snprintf(b, sizeof b, "r%d %x%s", size, a, locked ? "*" : "");
        log.push_back(b);
        if (kind == 'r' && a == failRead) {
            failRead = 1;
            cpu->busError(a, false, fc);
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
    void busLock(bool on) override {
        if (on == locked) doubled++;
        locked = on;
        log.push_back(on ? "L+" : "L-");
    }
    int interruptAck(int) override {
        log.push_back("iack");
        return -1;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);
m68k::M68060Unit unit;
m68k::M68060Fpu fpu;

std::string text() {
    std::string s;
    for (const std::string& e : mem.log) s += (s.empty() ? "" : " ") + e;
    return s;
}

uint32_t buscr() {
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    return c.buscr;
}
void setBuscr(uint32_t v) {
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    c.buscr = v;
    expect("setControl060Registers() refused", cpu.setControl060Registers(c));
}
void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
// Bank 0 in copyback mode by DTT0 (UM60 4-6), or the default mode, writethrough
void copyback(bool on) {
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.dtt0 = on ? 0x0000c000 | 1u << 5 : 0;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}

// A program at CODE, run for n instructions in supervisor mode with interrupts masked; D6 and D7 are the values that
// MOVEC D6,BUSCR and MOVEC D7,BUSCR write. The log has the calls of the last step only if last is set
m68k::Registers regs;
void start(const char* name, std::initializer_list<uint16_t> words, uint32_t d6, uint32_t d7 = 0) {
    title = name;
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
    cpu.clearFastPages();
    mem.locked = false;
    mem.doubled = 0;
    mem.failRead = 1;
    for (uint32_t a = 0; a < 0x10000; a += 2) mem.put(a, 2, a);
    for (int v = 0; v < 256; v++) {
        mem.put(4 * (uint32_t)v, 4, handler(v));
        mem.put(handler(v), 2, RTE);
        mem.put(handler(v) + 2, 2, NOP);
    }
    uint32_t a = CODE;
    for (uint16_t w : words) mem.put(a, 2, w), a += 2;
    for (int i = 0; i < 8; i++) mem.put(a + 2 * (uint32_t)i, 2, NOP);
    cpu.getRegisters(regs);
    regs.pc = CODE;
    regs.sr = 0x2700;
    regs.ssp = SSP;
    regs.a[0] = A;
    regs.a[1] = B;
    regs.d[0] = 0;
    regs.d[1] = 5;
    regs.d[2] = 0;
    regs.d[6] = d6;
    regs.d[7] = d7;
    regs.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    regs.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(regs);
    setCacr(0);
    copyback(false);
    mem.log.clear();
}
void steps(int n) {
    for (int i = 0; i < n; i++) cpu.step();
    cpu.getRegisters(regs);
}

// Opcodes
const uint16_t MOVEC_TO = 0x4e7b, BY_D6 = 0x6008, BY_D7 = 0x7008, MOVEC_FROM = 0x4e7a, TO_D5 = 0x5008;
const uint16_t READ = 0x2010, WRITE = 0x2281; // MOVE.L (A0),D0; MOVE.L D1,(A1)

// ---- 1. The sequence ----

void testSequence() {
    // The emulation of CAS2 (UM60 C-7): L, the reads, L and LE, the writes, 0
    start("L, read, L+LE, write, 0", {MOVEC_TO, BY_D6, READ, MOVEC_TO, BY_D7, WRITE, MOVEC_TO, 0x2008}, L, L | LE);
    steps(1);
    same("MOVEC itself does not lock", text(), "");
    steps(1);
    same("the read", text(), "L+ r4 3000*");
    steps(2);
    same("the write ends it", text(), "L+ r4 3000* w4 3100=5* L-");
    check("L and LE stay set", buscr(), L | LE);
    steps(1);
    same("the last MOVEC calls nothing", text(), "L+ r4 3000* w4 3100=5* L-");
    check("BUSCR", buscr(), 0);

    start("L+LE, then a write", {MOVEC_TO, BY_D6, WRITE, READ}, L | LE);
    steps(3);
    same("one locked write (choice: then no lock while L stays set)", text(), "L+ w4 3100=5* L- r4 3000");

    start("L set again after the end", {MOVEC_TO, BY_D6, WRITE, MOVEC_TO, BY_D7, READ, MOVEC_TO, 0x2008}, L | LE, L);
    steps(5);
    same("a new sequence (choice)", text(), "L+ w4 3100=5* L- L+ r4 3000* L-");

    start("L cleared while LOCK is asserted", {MOVEC_TO, BY_D6, READ, READ, MOVEC_TO, 0x2008, READ}, L);
    steps(5);
    same("MOVEC negates it", text(), "L+ r4 3000* r4 3000* L- r4 3000");

    start("LE without L", {MOVEC_TO, BY_D6, WRITE, READ}, LE);
    steps(3);
    same("nothing is locked", text(), "w4 3100=5 r4 3000");

    start("a write before LE", {MOVEC_TO, BY_D6, WRITE, WRITE, MOVEC_TO, BY_D7, WRITE, MOVEC_TO, 0x2008}, L, L | LE);
    steps(5);
    same("only the write after LE ends it", text(), "L+ w4 3100=5* w4 3100=5* w4 3100=5* L-");

    // MOVES with SFC and DFC = user data (C-7, step 6)
    start("MOVES", {MOVEC_TO, BY_D6, 0x0e90, 0x0000, MOVEC_TO, BY_D7, 0x0e91, 0x1800, MOVEC_TO, 0x2008}, L, L | LE);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.sfc = c.dfc = 1;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
    steps(5);
    same("MOVES.L (A0),D0; MOVES.L D1,(A1)", text(), "L+ r4 3000* w4 3100=5* L-");
    check("BUSCR", buscr(), 0);

    // BUSCR and the lock are not part of CpuState, nor of Registers: loadState() and setRegisters() in the middle of
    // the sequence change nothing
    for (int how = 0; how < 2; how++) {
        start(how ? "setRegisters() inside" : "loadState() inside", {MOVEC_TO, BY_D6, READ, MOVEC_TO, BY_D7, WRITE},
              L, L | LE);
        steps(2);
        if (how) {
            cpu.setRegisters(regs);
        } else {
            static m68k::CpuState st;
            cpu.saveState(st);
            expect("loadState() refused", cpu.loadState(st));
        }
        steps(2);
        same("one sequence", text(), "L+ r4 3000* w4 3100=5* L-");
        check("busLock() doubled", (unsigned)mem.doubled, 0);
    }

    // RTE as the first operand access: its reads of the frame are locked (choice: they are operands, UM60 4-2)
    start("RTE first", {MOVEC_TO, BY_D6, RTE}, L);
    mem.put(SSP, 2, 0x2700);
    mem.put(SSP + 2, 4, CODE + 0x40);
    mem.put(SSP + 6, 2, 0x0000);
    mem.put(CODE + 0x40, 2, READ);
    steps(3);
    same("the frame and the read after it", text(), "L+ r4 8004* r4 8000* r4 3000*");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    start("MOVEC BUSCR,D5", {MOVEC_TO, BY_D6, READ, MOVEC_FROM, TO_D5}, L | LE);
    steps(3);
    check("D5", regs.d[5], L | LE);
    same("no call", text(), "L+ r4 3000*");
    check("busLock() doubled", (unsigned)mem.doubled, 0);
}

// ---- 2. TAS, CAS and a table search inside a sequence ----

void testNested() {
    start("TAS without BUSCR", {0x4ad0}, 0);
    steps(1);
    same("its own lock", text(), "L+ r1 3000* w1 3000=b0* L-");

    start("TAS under L", {MOVEC_TO, BY_D6, 0x4ad0, READ, MOVEC_TO, 0x2008}, L);
    steps(4);
    same("one lock", text(), "L+ r1 3000* w1 3000=b0* r4 3000* L-");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    start("TAS as the last write", {MOVEC_TO, BY_D6, READ, 0x4ad0, READ}, L | LE);
    steps(4);
    same("ends after its write", text(), "L+ r4 3000* r1 3000* w1 3000=b0* L- r4 3000");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    // CAS.L D0,D1,(A0) with D0 = the value at A
    start("CAS as the last write", {MOVEC_TO, BY_D6, 0x0ed0, 0x0040, READ}, L | LE);
    regs.d[0] = mem.get(A, 4);
    cpu.setRegisters(regs);
    steps(3);
    same("ends after its write", text(), "L+ r4 3000* w4 3000=5* L- r4 3000");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    start("CAS under L", {MOVEC_TO, BY_D6, 0x0ed0, 0x0040, READ, MOVEC_TO, 0x2008}, L);
    regs.d[0] = mem.get(A, 4);
    cpu.setRegisters(regs);
    steps(4);
    same("one lock", text(), "L+ r4 3000* w4 3000=5* r4 3000* L-");
    check("busLock() doubled", (unsigned)mem.doubled, 0);
}

// Page tables with 4 KB pages (UM60 4-9 to 4-16): root at $9000, pointer table at $9200, page table at $9400; every
// page of the first 64 KB maps to itself with U set, but page 4 ($4000) has U = 0
void tables() {
    mem.put(0x9000, 4, 0x9200 | 8 | 2);
    mem.put(0x9200, 4, 0x9400 | 8 | 2);
    for (uint32_t p = 0; p < 16; p++) mem.put(0x9400 + 4 * p, 4, p << 12 | (p == 4 ? 0 : 8) | 1);
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.urp = r.srp = 0x9000;
    r.tc = 0x8000; // E, 4 KB pages
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}

void testTableSearch() {
    // The write goes to $4100, whose page has U = 0
    start("a table search before the first access", {MOVEC_TO, BY_D6, WRITE, MOVEC_TO, 0x2008}, L | LE);
    regs.a[1] = 0x4100;
    cpu.setRegisters(regs);
    tables();
    mem.log.clear();
    steps(2);
    // The search reads the three descriptors and sets U and M (a write: no locked update); then LOCK
    std::string t = text();
    const size_t first = t.find("L+");
    expect("the search before LOCK (choice)", first != std::string::npos && t.find("r4 9") < first);
    same("the end", t.substr(first == std::string::npos ? 0 : first), "L+ w4 4100=5* L-");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    // The read goes to $4100: its table search updates U while the lock is only armed. That update locks the bus for
    // itself, then the read takes the lock of BUSCR (choice, as TAS and CAS: C-7)
    start("a locked update of U before the first access", {MOVEC_TO, BY_D6, 0x2211, MOVEC_TO, 0x2008}, L);
    regs.a[1] = 0x4100; // MOVE.L (A1),D1
    cpu.setRegisters(regs);
    tables();
    mem.log.clear();
    steps(3);
    t = text();
    check("busLock() doubled", (unsigned)mem.doubled, 0);
    {
        const size_t update = t.find("L+ r4 9410* w4 9410=4009* L-");
        expect("the update with its own lock", update != std::string::npos);
        expect("then the read under BUSCR's lock",
               update != std::string::npos && t.substr(update + 28) == " L+ r4 4100* L-");
    }
    expect("U is set", (mem.get(0x9410, 4) & 8) != 0);

    start("a locked update of U inside the sequence", {MOVEC_TO, BY_D6, READ, 0x2211, MOVEC_TO, 0x2008}, L);
    regs.a[1] = 0x4100; // MOVE.L (A1),D1
    cpu.setRegisters(regs);
    tables();
    mem.log.clear();
    steps(4);
    t = text();
    check("busLock() doubled", (unsigned)mem.doubled, 0);
    const size_t on = t.find("L+");
    expect("one L+ and one L-", on != std::string::npos && t.find("L+", on + 1) == std::string::npos &&
                                    t.find("L-") == t.size() - 2);
    expect("the update of U inside, then the read", t.find("r4 3000*") == on + 3 &&
                                                        t.find("w4 9410=4009* r4 4100* L-") != std::string::npos);
    expect("U is set", (mem.get(0x9410, 4) & 8) != 0);
}

// ---- 3. The data cache ----

void testCache() {
    // A dirty line that the locked read hits is pushed before LOCK (choice, as TAS: C-7); the read goes to memory
    start("a hit in copyback mode", {WRITE, MOVEC_TO, BY_D6, READ, MOVEC_TO, 0x2008, READ}, L);
    regs.a[1] = A + 4;
    cpu.setRegisters(regs);
    copyback(true);
    setCacr(EDC);
    mem.log.clear();
    steps(1); // the write miss reads the line, which is then dirty
    mem.log.clear();
    steps(3);
    std::string t = text();
    same("push, then the locked read", t.substr(std::min(t.find("L+"), t.size())), "L+ r4 3000* L-");
    expect("the push first", t.find("w4 3000=") < t.find("L+") && t.find("L+") != std::string::npos);
    steps(1);
    same("the line is gone: no allocation under L either", text().substr(t.size()), " r4 3000 r4 3004 r4 3008 r4 300c");

    start("a hit in writethrough mode", {READ, MOVEC_TO, BY_D6, READ, MOVEC_TO, 0x2008, READ}, L);
    setCacr(EDC);
    steps(1);
    mem.log.clear();
    steps(4);
    same("the read locked, then the line is read again", text(),
         "L+ r4 3000* L- r4 3000 r4 3004 r4 3008 r4 300c");

    start("a miss does not allocate", {MOVEC_TO, BY_D6, READ, MOVEC_TO, 0x2008, READ}, L);
    copyback(true);
    setCacr(EDC);
    steps(4);
    same("then a line read", text(), "L+ r4 3000* L- r4 3000 r4 3004 r4 3008 r4 300c");

    // (that the write is precise, not buffered, is checked in cache_test)
    start("a write with ESB", {MOVEC_TO, BY_D6, WRITE}, L | LE);
    setCacr(EDC | ESB);
    steps(2);
    same("locked", text(), "L+ w4 3100=5* L-");
}

// MOVE16 (A0)+,(A1)+ (UM60 5-4: its line goes past the cache too) and a fast page
void testOther() {
    start("MOVE16 as the last write", {MOVEC_TO, BY_D6, 0xf620, 0x9000}, L | LE);
    steps(2);
    same("one sequence", text(),
         "L+ r4 3000* r4 3004* r4 3008* r4 300c* w4 3100=30003002* w4 3104=30043006* w4 3108=3008300a* "
         "w4 310c=300c300e* L-");

    start("a fast page", {READ, MOVEC_TO, BY_D6, READ, WRITE, MOVEC_TO, 0x2008, READ, WRITE}, L);
    cpu.setFastPage(true, 0, mem.m, mem.m);
    cpu.setFastPage(false, 0, mem.m, mem.m);
    steps(7);
    same("only the locked operands call the Bus (choice)", text(), "L+ r4 3000* w4 3100=5* L-");

    start("MOVE16 in a fast page", {MOVEC_TO, BY_D6, 0xf620, 0x9000, 0xf620, 0x9000}, L | LE);
    cpu.setFastPage(true, 0, mem.m, mem.m);
    cpu.setFastPage(false, 0, mem.m, mem.m);
    steps(3);
    same("only the locked one calls the Bus (choice)", text(),
         "L+ r4 3000* r4 3004* r4 3008* r4 300c* w4 3100=30003002* w4 3104=30043006* w4 3108=3008300a* "
         "w4 310c=300c300e* L-");

    start("a fast page after the end", {MOVEC_TO, BY_D6, READ, WRITE, READ, WRITE}, L | LE);
    cpu.setFastPage(true, 0, mem.m, mem.m);
    cpu.setFastPage(false, 0, mem.m, mem.m);
    steps(5);
    same("L is still set (choice)", text(), "L+ r4 3000* w4 3100=5* L-");
}

// ---- 4. Exceptions ----

struct Case {
    const char* name;
    std::initializer_list<uint16_t> words; // after MOVEC D6,BUSCR and a locked read
    int vector;
};

// After the exception: BUSCR has the copies, LOCK was negated before the first write (of the frame)
void afterException(uint32_t before, int vector, bool asserted) {
    check("PC: the handler", regs.pc, handler(vector));
    check("BUSCR: SL and SLE", buscr(), (before & (L | LE)) >> 1);
    const std::string t = text();
    const size_t off = t.find("L-"), write = t.find(" w");
    if (asserted)
        expect("LOCK negated before the frame", off != std::string::npos && write != std::string::npos && off < write);
    else expect("no LOCK", t.find('L') == std::string::npos);
    if (asserted && vector == 25)
        expect("LOCK negated before the acknowledge", off != std::string::npos && off < t.find("iack"));
    expect("nothing locked after", t.find('*', off == std::string::npos ? 0 : off) == std::string::npos);
    check("busLock() doubled", (unsigned)mem.doubled, 0);
}

void testExceptions() {
    const Case cases[] = {
        {"TRAP #0", {0x4e40}, 32},
        {"ILLEGAL", {0x4afc}, 4},
        {"DIVU.W D2,D0 by 0", {0x80c2}, 5},
        {"CHK.W D2,D1 with D1 > D2", {0x4382}, 6},
        {"line A", {0xa000}, 10},
        {"line F", {0xf000}, 11},
        {"FSIN, frame $2", {0xf200, 0x000e}, 11},
        {"JMP to an odd address", {0x41e8, 0x0001, 0x4ed0}, 3}, // LEA 1(A0),A0
        {"interrupt", {NOP}, 25},
        {"trace", {NOP}, 9},
    };
    const uint32_t values[] = {L, L | LE, LE, L | SL | SLE, SL | SLE};
    for (const Case& c : cases)
        for (uint32_t v : values)
            for (int armed = 0; armed < 2; armed++) {
                char name[96];
                snprintf(name, sizeof name, "%s, BUSCR %x%s", c.name, (unsigned)v, armed ? ", no access yet" : "");
                start(name, {MOVEC_TO, BY_D6}, v);
                uint32_t a = CODE + 4;
                if (!armed) mem.put(a, 2, READ), a += 2;
                for (uint16_t x : c.words) mem.put(a, 2, x), a += 2;
                steps(armed ? 1 : 2);
                if (!armed && (v & L)) same("the locked read", text(), "L+ r4 3000*");
                if (c.vector == 25) {
                    cpu.setIPL(1);
                    regs.sr = 0x2000;
                    cpu.setRegisters(regs);
                }
                if (c.vector == 9) {
                    regs.sr = 0xa700;
                    cpu.setRegisters(regs);
                }
                mem.log.clear();
                for (int k = 0; k < 4 && regs.pc != handler(c.vector); k++) steps(1);
                if (c.vector == 25) {
                    expect("the acknowledge", text().find("iack") != std::string::npos);
                    cpu.setIPL(0);
                }
                afterException(v, c.vector, !armed && (v & L));
                // The handler's RTE leaves BUSCR alone: the program writes it again (UM60 7-5)
                steps(1);
                check("after RTE", buscr(), (v & (L | LE)) >> 1);
            }
}

// An access error under L: LK in the FSLW (UM60 8-22), LOCK negated before the frame
void testAccessError() {
    const uint32_t values[] = {L, L | LE};
    for (uint32_t v : values) {
        start(v & LE ? "access error, L and LE" : "access error, L", {MOVEC_TO, BY_D6, READ, READ}, v);
        steps(2);
        mem.failRead = A;
        mem.log.clear();
        steps(1);
        same("the read, then LOCK negated, then the frame", text().substr(0, 14), "r4 3000* L- w4");
        check("FSLW: LK", mem.get(SSP - 4, 4) & LK, LK);
        afterException(v, 2, true);
    }
    // After the write with LE has ended the sequence, L is still set (choice: LK, inside the bounds of MOVEC)
    start("access error after the end", {MOVEC_TO, BY_D6, WRITE, READ}, L | LE);
    steps(2);
    mem.failRead = A;
    mem.log.clear();
    steps(1);
    check("FSLW: LK", mem.get(SSP - 4, 4) & LK, LK);
    check("BUSCR", buscr(), SL | SLE);
    // Without BUSCR: no LK
    start("access error without a lock", {READ}, 0);
    mem.failRead = A;
    steps(1);
    check("FSLW: LK", mem.get(SSP - 4, 4) & LK, 0);
}

// ---- 5. Reset and setControl060Registers() ----

void testOutside() {
    start("reset", {MOVEC_TO, BY_D6, READ}, L);
    steps(2);
    mem.put(0, 4, SSP);
    mem.put(4, 4, CODE);
    mem.log.clear();
    cpu.reset();
    expect("LOCK negated", mem.log.size() > 0 && mem.log[0] == "L-");
    check("BUSCR", buscr(), 0);
    expect("not locked", !mem.locked);

    start("setControl060Registers()", {READ, READ}, 0);
    setBuscr(L);
    steps(1);
    same("L arms LOCK", text(), "L+ r4 3000*");
    setBuscr(L | SL);
    same("L again: no call", text(), "L+ r4 3000*");
    setBuscr(0);
    steps(1);
    same("0 negates it", text(), "L+ r4 3000* L- r4 3000");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    start("a change of model", {MOVEC_TO, BY_D6, READ}, L);
    steps(2);
    expect("setModel() refused", cpu.setModel(m68k::Model::M68040) || cpu.setModel(m68k::Model::M68000));
    same("ends the lock", text(), "L+ r4 3000* L-");
    expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
    check("BUSCR", buscr(), 0);
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68060)) {
        printf("m68060 lock test: skipped (built without YAC68K_WITH_68060)\n");
        return 0;
    }
    mem.cpu = &cpu;
    if (!cpu.set68060(&unit, &fpu)) {
        printf("set68060() refused\n");
        return 1;
    }
    testSequence();
    testNested();
    testTableSearch();
    testCache();
    testOther();
    testExceptions();
    testAccessError();
    testOutside();
    if (failures) {
        printf("m68060 lock test: %d failures\n", failures);
        return 1;
    }
    printf("m68060 lock test: ok\n");
    return 0;
}
