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
// - Everything runs on the MC68060, MC68LC060 and MC68EC060 (FP instructions take vector 11 on the last two).
// - setRegisters() leaves BUSCR and the lock alone. loadState() keeps BUSCR and negates LOCK: with L, the next operand
//   asserts it again, and a lock that LE has ended stays ended. loadMmu060State() restores the state of LOCK, with a
//   call of busLock() if that changes it. The reads of RTE's frame are operands.
// - The update of U in a table search before the first locked access has a lock of its own.
// - The write with LE ends the lock after the whole operand, also over a line or a page (one FP operand too).
// - reset(), loadState() and a change of model end a lock that a callback left by leaving step() with longjmp.
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <initializer_list>
#include <string>
#include <vector>

#include "yac68k/m68040.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;
const char* title = "";
m68k::Model chip = m68k::Model::M68060; // and the MC68LC060 and MC68EC060
const char* chipName = "68060";

bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    failures++;
    printf("  %s: %s: %s: got %llx, want %llx\n", chipName, title, what, got, want);
    return false;
}
bool same(const char* what, const std::string& got, const std::string& want) {
    if (got == want) return true;
    failures++;
    printf("  %s: %s: %s:\n    got  %s\n    want %s\n", chipName, title, what, got.c_str(), want.c_str());
    return false;
}
void expect(const char* what, bool ok) {
    if (ok) return;
    failures++;
    printf("  %s: %s: %s\n", chipName, title, what);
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
    int failSkip = 0;           // after so many reads of it
    uint32_t failWrite = 1;     // a write of this address fails once
    bool failFrame = false;     // so do all writes below SSP (the frame), for a double fault
    uint32_t leaveWrite = 1;    // a write of this address leaves step() once, with longjmp to leave
    jmp_buf leave;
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
        if (kind == 'r' && a == failRead && failSkip-- == 0) {
            failRead = 1;
            cpu->busError(a, false, fc);
        }
        if (kind == 'w' && (a == failWrite || (failFrame && a < 0x8000 && a >= 0x7f00))) {
            failWrite = 1;
            cpu->busError(a, true, fc);
        }
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        if (a == leaveWrite) {
            leaveWrite = 1;
            longjmp(leave, 1);
        }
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
m68k::M68040Unit unit040; // a 68LC040, in builds with it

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
    expect("setModel() refused", cpu.setModel(chip));
    cpu.clearFastPages();
    mem.locked = false;
    mem.doubled = 0;
    mem.failRead = mem.leaveWrite = mem.failWrite = 1;
    mem.failSkip = 0;
    mem.failFrame = false;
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

    // BUSCR and the lock are not part of CpuState, nor of Registers: setRegisters() in the middle of the sequence
    // changes nothing; loadState() negates LOCK, which L asserts again with the next operand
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
        // loadState() ends the lock; with L set, the next operand asserts it again
        same(how ? "one sequence" : "the lock ends, and comes again", text(),
             how ? "L+ r4 3000* w4 3100=5* L-" : "L+ r4 3000* L- L+ w4 3100=5* L-");
        check("busLock() doubled", (unsigned)mem.doubled, 0);
        check("BUSCR", buscr(), L | LE);
    }

    // The same without another MOVEC to BUSCR: L alone asserts it again
    start("loadState() inside, then a write", {MOVEC_TO, BY_D6, READ, WRITE}, L);
    steps(2);
    static m68k::CpuState inside;
    cpu.saveState(inside);
    expect("loadState() refused", cpu.loadState(inside));
    steps(1);
    same("L asserts LOCK again", text(), "L+ r4 3000* L- L+ w4 3100=5*");
    setBuscr(0);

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
    if (cpu.model() == m68k::Model::M68LC040) { // the same tables (UM40 3-12)
        m68k::Mmu040Registers r;
        cpu.getMmu040Registers(r);
        r.urp = r.srp = 0x9000;
        r.tc = 0x8000;
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(r));
        return;
    }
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

    // With L and LE: the write of U does not end the sequence, the write of the program does
    start("a locked update of U with L and LE", {MOVEC_TO, BY_D6, READ, 0x2211, WRITE}, L | LE);
    regs.a[1] = 0x4100;
    cpu.setRegisters(regs);
    tables();
    mem.log.clear();
    steps(4);
    t = text();
    // (the write sets M with another search, inside the sequence too)
    expect("the update inside, then the read and the write",
           t.find("w4 9410=4009* r4 4100*") != std::string::npos && t.find("w4 4100=4e734e71* L-") == t.size() - 20);
    expect("one L+ and one L-", t.find("L+", t.find("L+") + 1) == std::string::npos &&
                                    t.find("L-") == t.size() - 2);
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    // A bus error at the locked read of the descriptor again, and at its write: the access error negates LOCK once,
    // before the frame, and copies L
    for (int write = 0; write < 2; write++) {
        start(write ? "a bus error at the write of U" : "a bus error at the locked read of U",
              {MOVEC_TO, BY_D6, READ, 0x2211}, L);
        regs.a[1] = 0x4100;
        cpu.setRegisters(regs);
        tables();
        steps(2);
        if (write) mem.failWrite = 0x9410;
        else mem.failRead = 0x9410, mem.failSkip = 1; // the search reads it once, then the update
        mem.log.clear();
        steps(1);
        t = text();
        check("PC: the handler", regs.pc, handler(2));
        check("BUSCR: SL", buscr(), SL);
        const size_t off = t.find("L-");
        same("the failed access, then LOCK negated", t.substr(0, off == std::string::npos ? 0 : off + 2),
             write ? "r4 9000* r4 9200* r4 9410* r4 9410* w4 9410=4009* L-" : "r4 9000* r4 9200* r4 9410* r4 9410* L-");
        const size_t frame = t.find("w4 7ffc");
        expect("the frame after, not locked", off != std::string::npos && frame != std::string::npos && off < frame &&
                                                  t.find('*', off) > frame);
        check("FSLW: LK", mem.get(SSP - 4, 4) & LK, LK);
        check("busLock() doubled", (unsigned)mem.doubled, 0);
    }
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

    // BFSET (A0){1:32}: an operand of 5 bytes in two bus cycles, both to the Bus, LE ends the lock after the second
    for (int le = 0; le < 2; le++) {
        start(le ? "BFSET in a fast page, L and LE" : "BFSET in a fast page, L",
              {MOVEC_TO, BY_D6, 0xeed0, 0x0040, READ}, le ? L | LE : L);
        cpu.setFastPage(true, 0, mem.m, mem.m);
        cpu.setFastPage(false, 0, mem.m, mem.m);
        steps(3);
        same("both writes locked", text(),
             le ? "L+ r4 3000* r1 3004* w4 3000=7fffffff* w1 3004=b0* L-"
                : "L+ r4 3000* r1 3004* w4 3000=7fffffff* w1 3004=b0* r4 3000*");
        check("busLock() doubled", (unsigned)mem.doubled, 0);
    }

    start("a fast page after the end", {MOVEC_TO, BY_D6, READ, WRITE, READ, WRITE}, L | LE);
    cpu.setFastPage(true, 0, mem.m, mem.m);
    cpu.setFastPage(false, 0, mem.m, mem.m);
    steps(5);
    same("L is still set (choice)", text(), "L+ r4 3000* w4 3100=5* L-");
}

// The MMU on, the data cache off and a fast page: the fast path of known pages would take the second access to a page
// past the Bus (hostOperand040()); under the lock it does not
void testFastPath() {
    if (chip == m68k::Model::M68EC060) return; // no paged translation
    start("the fast path of known pages", {MOVEC_TO, BY_D6, READ, READ, WRITE, WRITE, MOVEC_TO, BY_D7, WRITE, READ},
          L, L | LE);
    tables();
    cpu.setFastPage(true, 0, mem.m, mem.m);
    cpu.setFastPage(false, 0, mem.m, mem.m);
    steps(1);
    mem.log.clear();
    steps(7);
    const std::string t = text();
    same("every operand under the lock calls the Bus", t.substr(std::min(t.find("L+"), t.size())),
         "L+ r4 3000* r4 3000* w4 3100=5* w4 3100=5* w4 3100=5* L-");
    check("busLock() doubled", (unsigned)mem.doubled, 0);
}

// The write with LE ends the lock after the whole operand: a word or a long word over the boundary of a line ($3010)
// or not, with the data cache on (its parts by line) and off, give the same calls; also FMOVE.D FP0,(A1) (two long
// words) on the 68060
void testOperandEnd() {
    const uint32_t addrs[] = {0x300c, 0x300d, 0x300e, 0x300f, 0x3ffe, 0x3fff};
    for (uint32_t addr : addrs)
        for (int size = 2; size <= 4; size += 2) {
            std::string off;
            for (int cache = 0; cache < 2; cache++) {
                char name[96];
                snprintf(name, sizeof name, "LE, MOVE.%c D1,($%x), data cache %s", size == 2 ? 'W' : 'L',
                         (unsigned)addr, cache ? "on" : "off");
                start(name, {MOVEC_TO, BY_D6, size == 2 ? (uint16_t)0x3281 : WRITE, READ}, L | LE);
                regs.a[1] = addr;
                cpu.setRegisters(regs);
                if (cache) setCacr(EDC);
                steps(2);
                const std::string t = text();
                const size_t end = t.find("L-");
                const bool last = end != std::string::npos && t.rfind(" w", end) != std::string::npos &&
                                  t.find(" w", end) == std::string::npos;
                expect("ends after its last write", last && t.rfind('*') < end && t.find("L+") == 0);
                if (cache) same("the same as with the cache off", t, off);
                else off = t;
                check("busLock() doubled", (unsigned)mem.doubled, 0);
            }
        }
    if (chip != m68k::Model::M68060) return;
    start("LE, FMOVE.D FP0,(A1)", {MOVEC_TO, BY_D6, 0xf211, 0x7400, READ}, L | LE);
    m68k::M68060FpuRegisters f;
    fpu.getRegisters(f);
    f.fp[0].signExp = 0x3fff; // 1.5
    f.fp[0].mant = 0xc000000000000000ull;
    f.fpcr = f.fpsr = 0;
    expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
    steps(3);
    same("both long words, then the end", text(), "L+ w4 3100=3ff80000* w4 3104=0* L- r4 3000");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    // FMOVEM.X FP0-FP1,(A1): each register one operand; FSAVE (A1): its frame one operand; MOVEM.L D0-D1,(A1): each
    // register one operand (choice)
    start("LE, FMOVEM.X FP0-FP1,(A1)", {MOVEC_TO, BY_D6, 0xf211, 0xf0c0, READ}, L | LE);
    f.fp[1].signExp = 0x4000; // 2
    f.fp[1].mant = 0x8000000000000000ull;
    expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
    steps(3);
    std::string t = text();
    same("the first register locked, then the second", t.substr(0, t.find(" r4")),
         "L+ w4 3100=3fff0000* w4 3104=c0000000* w4 3108=0* L- w4 310c=40000000 w4 3110=80000000 w4 3114=0");
    start("LE, FMOVEM.L FPCR/FPSR,(A1)", {MOVEC_TO, BY_D6, 0xf211, 0xb800, READ}, L | LE);
    f.fpcr = 0x0010;
    f.fpsr = 0x0080;
    expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
    steps(3);
    same("one register (choice)", text(), "L+ w4 3100=10* L- w4 3104=80 r4 3000");
    start("LE, FSAVE (A1)", {MOVEC_TO, BY_D6, 0xf311, READ}, L | LE);
    steps(3);
    t = text();
    const size_t end = t.find("L-");
    expect("three writes, then the end", end != std::string::npos && t.find("L+ w4 3100=") == 0 &&
                                             t.find("w4 3104=") < end && t.find("w4 3108=") < end &&
                                             t.find('*', end) == std::string::npos);
    check("busLock() doubled", (unsigned)mem.doubled, 0);
    // UNPK -(A0),-(A1),#0: its two bytes one operand
    start("LE, UNPK -(A0),-(A1)", {MOVEC_TO, BY_D6, 0x8388, 0x0000, READ}, L | LE);
    steps(3);
    same("both bytes, then the end", text(), "L+ r1 2fff* w1 30ff=e* w1 30fe=f* L- r1 2fff r2 3000 r1 3002");
    check("busLock() doubled", (unsigned)mem.doubled, 0);

    start("LE, MOVEM.L D0-D1,(A1)", {MOVEC_TO, BY_D6, 0x48d1, 0x0003, READ}, L | LE);
    steps(3);
    same("one register (choice)", text(), "L+ w4 3100=0* L- w4 3104=5 r4 3000");
}

// A round trip of the state in the middle of the sequence: saveState() and saveMmu060State() after each step, loaded
// into a second Cpu, which runs the rest: the same calls as without it (LOCK 1, 2 and 3 in Mmu060State)
m68k::M68060Unit unit2;
m68k::M68060Fpu fpu2;
void testRoundTrip() {
    static m68k::Cpu cpu2(&mem);
    static bool set = false;
    if (!set) expect("set68060() refused", set = cpu2.set68060(&unit2, &fpu2));
    const std::initializer_list<uint16_t> words = {MOVEC_TO, BY_D6, READ, MOVEC_TO, BY_D7, WRITE, READ, WRITE};
    const int n = 6;
    start("the sequence without a load", words, L, L | LE);
    steps(n);
    const std::string whole = text();
    same("the sequence", whole, "L+ r4 3000* w4 3100=5* L- r4 3000 w4 3100=5");
    for (int k = 0; k <= n; k++) {
        char name[64];
        snprintf(name, sizeof name, "the state saved after %d steps", k);
        start(name, words, L, L | LE);
        steps(k);
        static m68k::CpuState st;
        static m68k::Mmu060State ms;
        cpu.saveState(st);
        expect("saveMmu060State() refused", cpu.saveMmu060State(ms));
        if (k == 1) check("LOCK waits", ms.lock, 1);
        if (k == 2) check("LOCK asserted", ms.lock, 2);
        if (k == 4) check("LOCK ended", ms.lock, 3);
        // The first Cpu lets go of the lock, as a machine that is switched off would
        expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
        const std::string before = text();
        mem.log.clear();
        expect("setModel() refused", cpu2.setModel(m68k::Model::M68000));
        expect("setModel() refused", cpu2.setModel(chip));
        mem.log.clear();
        mem.locked = false;
        expect("loadState() refused", cpu2.loadState(st));
        expect("loadMmu060State() refused", cpu2.loadMmu060State(ms));
        std::string load = text(); // L+ if LOCK was asserted
        mem.log.clear();
        for (int i = k; i < n; i++) cpu2.step();
        std::string rest = text();
        std::string got = before;
        if (k == 2 || k == 3) { // the first Cpu's L- and the load's L+ in between
            same("L- of the first Cpu", got.substr(got.size() - 3), " L-");
            same("L+ of the load", load, "L+");
            got = got.substr(0, got.size() - 3);
        } else {
            same("no call of the load", load, "");
        }
        got += (got.empty() || rest.empty() ? "" : " ") + rest;
        same("the same calls", got, whole);
        check("busLock() doubled", (unsigned)mem.doubled, 0);
        expect("setModel() refused", cpu2.setModel(m68k::Model::M68000));
    }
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

// FMOVE.B FP0,(A1) with FP0 = 1.5 and INEX2 enabled (68060 only): the store, then the exception with frame $3
// (vector 49, UM60 6-36): LOCK is negated after the store and before the frame. Then FSAVE (A0), which takes the
// exception away, and RTE
void testFpStore() {
    if (chip != m68k::Model::M68060) return;
    const uint32_t values[] = {L, L | LE, LE};
    for (uint32_t v : values) {
        char name[64];
        snprintf(name, sizeof name, "FMOVE.B FP0,(A1) inexact, frame $3, BUSCR %x", (unsigned)v);
        start(name, {MOVEC_TO, BY_D6, READ, 0xf211, 0x7800}, v);
        mem.put(handler(49), 2, 0xf310); // FSAVE (A0)
        mem.put(handler(49) + 2, 2, RTE);
        m68k::M68060FpuRegisters f;
        fpu.getRegisters(f);
        f.fp[0].signExp = 0x3fff; // 1.5
        f.fp[0].mant = 0xc000000000000000ull;
        f.fpcr = 0x0200; // INEX2
        f.fpsr = 0;
        expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
        steps(2);
        mem.log.clear();
        steps(1);
        check("PC: the handler", regs.pc, handler(49));
        check("BUSCR: SL and SLE", buscr(), (v & (L | LE)) >> 1);
        const std::string t = text();
        if (v & L) {
            const size_t frame = t.find(" w", t.find("w1 3100"));
            same("the store locked, LOCK negated before the frame", t.substr(0, 14), "w1 3100=2* L- ");
            expect("the frame after", frame != std::string::npos && t.find("L-") < frame);
        } else {
            expect("no LOCK", t.find('L') == std::string::npos);
        }
        expect("nothing locked after the store", t.find('*', 10) == std::string::npos);
        check("busLock() doubled", (unsigned)mem.doubled, 0);
        steps(2);
        check("after FSAVE and RTE", buscr(), (v & (L | LE)) >> 1);
        check("back in the program", regs.pc, CODE + 10);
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
    // Bus errors of writes: that of TAS, of CAS, the last write of the sequence (LE); then the same with a bus error
    // on the frame too, a double fault that halts. LOCK is negated once, before the frame, and not asserted after
    struct Write {
        const char* name;
        std::initializer_list<uint16_t> words;
        uint32_t buscr, addr;
        const char* until; // the events up to L-
    };
    const Write writes[] = {
        {"TAS", {0x4ad0}, 0, A, "L+ r1 3000* w1 3000=b0* L-"},
        {"TAS under L", {MOVEC_TO, BY_D6, 0x4ad0}, L, A, "L+ r1 3000* w1 3000=b0* L-"},
        {"CAS.L D0,D1,(A0)", {0x0ed0, 0x0040}, 0, A, "L+ r4 3000* w4 3000=5* L-"},
        {"the last write, L and LE", {MOVEC_TO, BY_D6, READ, WRITE}, L | LE, B, "L+ r4 3000* w4 3100=5* L-"},
    };
    for (const Write& w : writes)
        for (int halt = 0; halt < 2; halt++) {
            char name[96];
            snprintf(name, sizeof name, "a bus error at the write of %s%s", w.name, halt ? ", then at the frame" : "");
            start(name, w.words, w.buscr);
            regs.d[0] = mem.get(A, 4); // CAS: equal
            cpu.setRegisters(regs);
            mem.failWrite = w.addr;
            mem.failFrame = halt != 0;
            steps((int)(w.words.size() <= 2 ? 1 : w.words.size() - 1));
            const std::string t = text();
            same("up to LOCK negated", t.substr(0, strlen(w.until)), w.until);
            expect("one L+ and one L-", t.find("L+", 1) == std::string::npos && t.find("L-", strlen(w.until)) ==
                                                                                    std::string::npos);
            expect("the frame after", t.find(" w", strlen(w.until)) != std::string::npos);
            expect("nothing locked after", t.find('*', strlen(w.until)) == std::string::npos);
            expect("not locked", !mem.locked);
            check("busLock() doubled", (unsigned)mem.doubled, 0);
            m68k::CpuState st;
            cpu.saveState(st);
            check(halt ? "halted" : "not halted", st.halted, halt != 0);
            if (!halt) check("PC: the handler", regs.pc, handler(2));
            check("BUSCR", buscr(), (w.buscr & (L | LE)) >> 1);
        }

    // A bus error in the second part of a misaligned locked write, over a line ($3010) or a page ($4000), data cache
    // on and off: the first part locked, then the failed one, then LOCK negated once before the frame, LK
    const uint32_t seconds[] = {0x3010, 0x4000};
    for (uint32_t second : seconds)
        for (int cache = 0; cache < 2; cache++) {
            char name[96];
            snprintf(name, sizeof name, "a bus error at $%x, the second part of a locked write, cache %s",
                     (unsigned)second, cache ? "on" : "off");
            start(name, {MOVEC_TO, BY_D6, WRITE}, L | LE);
            regs.a[1] = second - 2;
            cpu.setRegisters(regs);
            if (cache) setCacr(EDC);
            mem.failWrite = second;
            steps(2);
            const std::string t = text();
            char want[64];
            snprintf(want, sizeof want, "L+ w2 %x=0* w2 %x=5* L-", (unsigned)(second - 2), (unsigned)second);
            same("both parts, then LOCK negated", t.substr(0, strlen(want)), want);
            expect("the frame after, not locked", t.find(" w", strlen(want)) != std::string::npos &&
                                                      t.find('*', strlen(want)) == std::string::npos);
            check("PC: the handler", regs.pc, handler(2));
            check("BUSCR", buscr(), SL | SLE);
            check("FSLW: LK", mem.get(SSP - 4, 4) & LK, LK);
            check("busLock() doubled", (unsigned)mem.doubled, 0);
        }

    // Without BUSCR: no LK
    start("access error without a lock", {READ}, 0);
    mem.failRead = A;
    steps(1);
    check("FSLW: LK", mem.get(SSP - 4, 4) & LK, 0);
}

// ---- 5. Reset and setControl060Registers() ----

// One step that a callback leaves with longjmp (an embedding that aborts an instruction from outside)
bool leftStep() {
    if (setjmp(mem.leave)) return true;
    cpu.step();
    return false;
}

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

    // A callback that leaves step() in the write of TAS, or in the write of U of a table search (its own lock):
    // reset(), loadState() and a change of model end the lock with one busLock(false), and the next one locks again.
    // On this chip, the 68020 (TAS) and the 68LC040 (the search), in builds that have them
    const bool has020 = m68k::Cpu::modelAvailable(m68k::Model::M68020);
    const bool has040 = m68k::Cpu::modelAvailable(m68k::Model::M68LC040);
    const m68k::Model other = has020 ? m68k::Model::M68020 : m68k::Model::M68000;
    for (int kind = 0; kind < 4; kind++) {
        const bool search = kind >= 2;
        if ((kind == 1 && !has020) || (kind == 2 && chip == m68k::Model::M68EC060) || (kind == 3 && !has040)) continue;
        const m68k::Model model = kind == 1 ? m68k::Model::M68020 : kind == 3 ? m68k::Model::M68LC040 : chip;
        for (int how = 0; how < 3; how++) {
            char name[96];
            snprintf(name, sizeof name, "%s left on model %d, then %s", search ? "a table search" : "TAS", (int)model,
                     how == 0 ? "reset()" : how == 1 ? "loadState()" : "setModel()");
            start(name, {search ? (uint16_t)0x2211 : (uint16_t)0x4ad0, search ? (uint16_t)0x2211 : (uint16_t)0x4ad0},
                  0);
            regs.a[1] = 0x4100; // MOVE.L (A1),D1: page 4 has U = 0
            if (model != chip) expect("setModel() refused", cpu.setModel(model));
            cpu.setRegisters(regs);
            if (search) tables();
            static m68k::CpuState st;
            cpu.saveState(st);
            mem.log.clear();
            mem.leaveWrite = search ? 0x9410 : A;
            expect("the callback left step()", leftStep());
            expect("it was locked", mem.locked);
            mem.log.clear();
            if (how == 0) {
                mem.put(0, 4, SSP);
                mem.put(4, 4, CODE);
                cpu.reset();
            } else if (how == 1) {
                expect("loadState() refused", cpu.loadState(st));
            } else {
                expect("setModel() refused", cpu.setModel(model == chip ? other : m68k::Model::M68000));
            }
            same("one L-", text().substr(0, 2), "L-");
            expect("only one", text().find('L', 1) == std::string::npos);
            expect("not locked", !mem.locked);
            if (how == 2) expect("setModel() refused", cpu.setModel(model));
            cpu.getRegisters(regs);
            regs.pc = CODE;
            regs.sr = 0x2700;
            regs.a[1] = 0x4100;
            regs.prefetch[0] = (uint16_t)mem.get(CODE, 2);
            regs.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
            cpu.setRegisters(regs);
            if (search) tables();
            mem.log.clear();
            mem.doubled = 0;
            steps(1);
            if (search)
                expect("the search locks again", text().find("L+ r4 9410* w4 9410=4009* L-") != std::string::npos);
            else same("TAS again", text(), "L+ r1 3000* w1 3000=b0* L-");
            check("busLock() doubled", (unsigned)mem.doubled, 0);
        }
    }

    // A table search left by longjmp, then a change to the 68030: an ordinary bus error there is an access error, not a
    // jump into the search that is gone (inWalk_)
    if (chip != m68k::Model::M68EC060 && m68k::Cpu::modelAvailable(m68k::Model::M68030))
        for (int once = 0; once < 1; once++) {
            start("a search left, then a bus error on the 68030", {0x2211}, 0);
            regs.a[1] = 0x4100;
            cpu.setRegisters(regs);
            tables();
            mem.leaveWrite = 0x9410;
            expect("the callback left step()", leftStep());
            expect("setModel() refused", cpu.setModel(m68k::Model::M68030));
            cpu.getRegisters(regs);
            regs.pc = CODE;
            regs.sr = 0x2700;
            regs.ssp = SSP;
            regs.a[0] = A;
            mem.put(CODE, 2, READ);
            regs.prefetch[0] = READ;
            regs.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
            cpu.setRegisters(regs);
            mem.failRead = A;
            steps(1);
            check("PC: the handler of the bus error", regs.pc, handler(2));
        }

    // The same with the 68030's own search (its lock for the whole search, UM30 9-...): left by longjmp in the write of
    // U, then reset() alone, then an ordinary bus error
    if (m68k::Cpu::modelAvailable(m68k::Model::M68030) && chip == m68k::Model::M68060) {
        start("a 68030 search left, reset(), then a bus error", {0x2211}, 0);
        expect("setModel() refused", cpu.setModel(m68k::Model::M68030));
        regs.a[1] = 0x4100;
        cpu.setRegisters(regs);
        // 4 KB pages, two levels of 10 bits (UM30 9-30): table A at $9800, table B at $9c00; page 4 has U = 0
        mem.put(0x9800, 4, 0x9c00 | 2);
        for (uint32_t p = 0; p < 16; p++) mem.put(0x9c00 + 4 * p, 4, p << 12 | (p == 4 ? 0 : 8) | 1);
        m68k::MmuRegisters r;
        cpu.getMmuRegisters(r);
        r.crp = r.srp = (uint64_t)0x7fff0002 << 32 | 0x9800;
        r.tc = 0x80c0aa00;
        expect("setMmuRegisters() refused", cpu.setMmuRegisters(r));
        mem.leaveWrite = 0x9c10;
        expect("the callback left step()", leftStep());
        mem.log.clear();
        mem.put(0, 4, SSP);
        mem.put(4, 4, CODE);
        cpu.reset(); // TC is cleared: no search after it
        same("one L-", text().substr(0, 2), "L-");
        cpu.getRegisters(regs);
        regs.pc = CODE;
        regs.sr = 0x2700;
        regs.ssp = SSP;
        regs.a[0] = A;
        mem.put(CODE, 2, READ);
        regs.prefetch[0] = READ;
        regs.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
        cpu.setRegisters(regs);
        mem.failRead = A;
        steps(1);
        check("PC: the handler of the bus error", regs.pc, handler(2));
    }

    // With L set, a callback that leaves step() under LOCK: reset() negates it once
    start("BUSCR lock left by a callback, then loadState()", {MOVEC_TO, BY_D6, READ, WRITE, READ}, L);
    {
        static m68k::CpuState st;
        cpu.saveState(st);
        steps(2);
        mem.leaveWrite = B;
        expect("the callback left step()", leftStep());
        mem.log.clear();
        expect("loadState() refused", cpu.loadState(st));
        same("one L-", text(), "L-");
        check("BUSCR keeps L", buscr(), L);
        check("busLock() doubled", (unsigned)mem.doubled, 0);
    }

    start("a change of model", {MOVEC_TO, BY_D6, READ}, L);
    steps(2);
    expect("setModel() refused", cpu.setModel(m68k::Model::M68040) || cpu.setModel(m68k::Model::M68000));
    same("ends the lock", text(), "L+ r4 3000* L-");
    expect("setModel() refused", cpu.setModel(chip));
    check("BUSCR", buscr(), 0);
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68060)) {
        printf("m68060 lock test: skipped (built without YAC68K_WITH_68060)\n");
        return 0;
    }
    mem.cpu = &cpu;
    if (m68k::Cpu::modelAvailable(m68k::Model::M68LC040) && !cpu.set68040(&unit040, nullptr)) {
        printf("set68040() refused\n");
        return 1;
    }
    if (!cpu.set68060(&unit, &fpu)) {
        printf("set68060() refused\n");
        return 1;
    }
    const m68k::Model chips[] = {m68k::Model::M68060, m68k::Model::M68LC060, m68k::Model::M68EC060};
    const char* const names[] = {"68060", "68LC060", "68EC060"};
    for (int i = 0; i < 3; i++) {
        chip = chips[i];
        chipName = names[i];
        testSequence();
        testNested();
        if (chip != m68k::Model::M68EC060) testTableSearch(); // the MC68EC060 makes no table search (UM60 B-1)
        testCache();
        testOther();
        testFastPath();
        testOperandEnd();
        testRoundTrip();
        testExceptions();
        testFpStore();
        testAccessError();
        testOutside();
    }
    if (failures) {
        printf("m68060 lock test: %d failures\n", failures);
        return 1;
    }
    printf("m68060 lock test: ok\n");
    return 0;
}
