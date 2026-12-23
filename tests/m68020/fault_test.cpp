// Bus and address errors of the MC68020 (M10.8): the frames $A and $B, the special status word, the repair of a fault
// by RTE (the rerun bits left set) and by the handler (cleared), deferred prefetch faults, odd targets, RTE of a bad
// frame and double faults. Single cases; tests/m68020/continuation_test.cpp fails every bus cycle of every
// instruction.
//
// Sources:
// - UM: MC68020/MC68EC020 User's Manual: 5.5.1 (5-55, 5-56: bus errors, deferred instruction faults), 5.5.4 (5-60:
//   double bus fault), 6.1.2 and 6.1.3 (6-4 to 6-6), 6.1.12 (6-21, 6-22: RTE of $A / $B, the version, both ends of the
//   frame), 6.2 (6-22 to 6-26: SSW, repair by software and by RTE), 6.4 (Table 6-5 on 6-28: the frames), Table 5-2
//   (SIZ1 / SIZ0).
// - yac68k issue #40 and its decisions: $B for every data fault, $A only at an instruction boundary (a prefetch fault
//   of the next instruction, an odd target); with DF cleared the rest of a split operand counts as done, SIZE and the
//   buffers being the remaining bytes, right-justified; completed reads and writes are on the bus exactly once; the
//   frame goes below operands pushed with -(A7). The value of the version (+$36 bits 15-12) is not promised: only
//   that RTE refuses a frame whose version was changed (6-22).
// - Not compared (the manual leaves them open or they are the library's own): the internal words of the frames, the
//   order and number of the reads of RTE, whether RTE runs a prefetch whose RB / RC is set without FB / FC (6-26),
//   which of FB / FC is set for an instruction fault, the order of the frame writes, clocks.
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
bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 300) printf("  %s: %s\n", name, what);
    return false;
}

const uint32_t CODE = 0x1000, DATA = 0x8000, SSP = 0x20000, USP = 0x30000;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// SSW (UM Figure 6-8)
const uint16_t S_FC = 0x8000, S_FB = 0x4000, S_RC = 0x2000, S_RB = 0x1000, S_DF = 0x0100, S_RM = 0x0080,
               S_RW = 0x0040;
// SIZE (bits 5-4) as SIZ1 / SIZ0 (UM Table 5-2): 01 byte, 10 word, 11 three bytes, 00 long
uint16_t sizeField(int bytes) { return (uint16_t)((bytes & 3) << 4); }

// ---- The bus: 1 MB, mirrored. Logs every call; fails one chosen call, or every program read of a long word ----

struct Call {
    char kind; // 'r' read, 'w' write
    int size;
    uint32_t addr;
    uint32_t value;
    int fc;
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x100000];
    Call log[4096];
    int count = 0;
    int width = 32;
    // One data call fails: the first with this kind whose bytes include failAddr (then failKind is cleared)
    char failKind = 0;
    uint32_t failAddr = 0;
    // Every program read that includes a byte of [badCode, badCode + 4) fails (while badCode != 0)
    uint32_t badCode = 0;
    // Every write that includes a byte of [badLo, badHi) fails (while badHi != 0)
    uint32_t badLo = 0, badHi = 0;

    uint8_t& at(uint32_t a) { return m[a & 0xfffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) at(a + (uint32_t)i) = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    static bool touches(uint32_t a, int size, uint32_t lo, uint32_t n) {
        return a < lo + n && lo < a + (uint32_t)size;
    }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if (count < 4096) log[count++] = Call{kind, size, a, v, fc};
        if (locked && (fc & 3) == 1) lockedCalls++; // data calls (a prefetch may come in between)
        const bool prog = (fc & 3) == 2;
        bool fail = false;
        if (failKind == kind && !prog && touches(a, size, failAddr, 1)) {
            failKind = 0;
            fail = true;
        }
        if (badCode && prog && kind == 'r' && touches(a, size, badCode, 4)) fail = true;
        if (badHi && kind == 'w' && touches(a, size, badLo, badHi - badLo)) fail = true;
        if (fail) {
            log[count - 1].kind = kind == 'r' ? 'R' : 'W'; // a failed call: 'R' / 'W'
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
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    int portWidth(uint32_t, int) override { return width; }
    // The bus lock (m68k.h, busLock()): its state, and the calls made while it was held
    bool locked = false;
    int lockedCalls = 0, lockOns = 0;
    void busLock(bool l) override {
        if (l) lockOns++; // every call: m68k.h has one busLock(true), before the first read
        locked = l;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);

// Memory: NOPs, vectors at 0 (VBR 0), each handler an RTE; the bus error handler of tests that do not want an RTE
// there is changed by them
void fill() {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.put(a, 2, NOP);
    mem.put(0, 4, SSP);
    mem.put(4, 4, CODE);
    for (int v = 2; v < 256; v++) {
        mem.put((uint32_t)v * 4, 4, handler(v));
        mem.put(handler(v), 2, RTE);
    }
    mem.failKind = 0;
    mem.badCode = 0;
    mem.badHi = 0;
    mem.width = 32;
    mem.locked = false;
}

// The code at CODE, registers: A0 = DATA, D1 = $11223344, SR as given; ISP = SSP, USP
void start(const uint16_t* code, int n, uint16_t sr) {
    for (int i = 0; i < n; i++) mem.put(CODE + 2 * (uint32_t)i, 2, code[i]);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x01010101u * (uint32_t)i;
    r.d[1] = 0x11223344;
    r.a[0] = DATA;
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.isp = SSP;
    c.msp = 0x28000;
    c.cacr = 0;
    if (!cpu.setControlRegisters(c)) expect("start", "setControlRegisters() refused", false);
    cpu.setRegisters(r);
    mem.count = 0;
}

m68k::Registers regs() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// Inside the handler of vector v: PC there, a frame of the format at SSP. Returns the frame's address, or 0
uint32_t inHandler(const char* name, int vector, int format) {
    const m68k::Registers r = regs();
    if (!expect(name, "halted instead of the exception", !cpu.halted())) return 0;
    if (!check(name, "PC (the handler)", r.pc, handler(vector))) return 0;
    if (!check(name, "S (supervisor in the handler)", r.sr >> 13 & 1, 1)) return 0;
    const uint32_t f = r.ssp;
    check(name, "format and vector offset", mem.get(f + 6, 2), (unsigned long)(format << 12 | vector * 4));
    return f;
}

// The frame of a data fault: $B (decision 1 on #40), its stacked SR and PC, the SSW's data half, the fault address,
// and the frame's size (92 bytes below the SSP of the fault)
void checkDataFrame(const char* name, uint32_t f, uint32_t sp, uint16_t sr, uint32_t pc, uint16_t ssw,
                    uint32_t faultAddr) {
    check(name, "frame address (92 bytes)", f, sp - 92);
    check(name, "stacked SR", mem.get(f, 2), sr);
    check(name, "stacked PC (the instruction)", mem.get(f + 2, 4), pc);
    check(name, "SSW: DF RM RW SIZE FC2-FC0", mem.get(f + 0x0a, 2) & 0x01f7, ssw);
    check(name, "SSW: RB (set in every frame, decision 2 on #40)", mem.get(f + 0x0a, 2) & S_RB, S_RB);
    check(name, "data cycle fault address", mem.get(f + 0x10, 4), faultAddr);
}

// The bytes of [a, a + n) that completed data calls (FC 1 or 5) of a kind moved since mem.count was last cleared,
// counted once per call (a byte moved twice counts twice). Bytes, not calls: one bus cycle of 3 bytes is two calls
int completed(char kind, uint32_t a, uint32_t n) {
    int c = 0;
    for (int i = 0; i < mem.count; i++) {
        const Call& x = mem.log[i];
        if (x.kind != kind || (x.fc & 3) != 1) continue;
        for (int b = 0; b < x.size; b++)
            if (x.addr + (uint32_t)b - a < n) c++;
    }
    return c;
}

// ---- Data faults: frame $B, rerun by RTE, repair by the handler ----

void testDataRead() {
    for (int user = 0; user < 2; user++) {
        for (int repair = 0; repair < 2; repair++) {
            char name[96];
            snprintf(name, sizeof name, "MOVE.L (A0),D1, read fault, %s, %s", user ? "user" : "supervisor",
                     repair ? "handler repair" : "rerun by RTE");
            fill();
            mem.put(DATA, 4, 0xcafef00d);
            const uint16_t code[] = {0x2210}; // MOVE.L (A0),D1
            const uint16_t sr = user ? 0x0015 : 0x2715;
            start(code, 1, sr);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            checkDataFrame(name, f, SSP, sr, CODE, (uint16_t)(S_DF | S_RW | sizeField(4) | (user ? 1 : 5)), DATA);
            check(name, "D1 in the handler (unchanged)", regs().d[1], 0x11223344);
            check(name, "A0 in the handler", regs().a[0], DATA);
            if (user) check(name, "USP in the handler", regs().usp, USP);
            if (repair) {
                mem.put(f + 0x2c, 4, 0x0badbeef); // the data input buffer
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
            }
            mem.count = 0;
            cpu.step(); // RTE
            const m68k::Registers r = regs();
            check(name, "D1 after RTE", r.d[1], repair ? 0x0badbeef : 0xcafef00d);
            check(name, "PC after RTE", r.pc, CODE + 2);
            check(name, "SR after RTE (MOVE sets N Z V C, keeps X)", r.sr,
                  (unsigned long)((sr & 0xff10) | (repair ? 0 : 8)));
            check(name, user ? "USP after RTE" : "SSP after RTE", user ? r.usp : r.ssp, user ? USP : SSP);
            if (user) check(name, "SSP after RTE", r.ssp, SSP);
            check(name, "bytes of the operand read after RTE", (unsigned long)completed('r', DATA, 4), repair ? 0 : 4);
        }
    }
}

void testDataWrite() {
    const struct {
        const char* name;
        uint16_t op;
        int size;
    } cases[] = {
        {"MOVE.L D1,(A0)", 0x2081, 4},
        {"MOVE.W D1,(A0)", 0x3081, 2},
        {"MOVE.B D1,(A0)", 0x1081, 1},
    };
    for (const auto& c : cases) {
        for (int repair = 0; repair < 2; repair++) {
            char name[96];
            snprintf(name, sizeof name, "%s, write fault, %s", c.name, repair ? "handler repair" : "rerun by RTE");
            fill();
            mem.put(DATA, 4, 0);
            start(&c.op, 1, 0x2700);
            mem.failKind = 'w';
            mem.failAddr = DATA;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            checkDataFrame(name, f, SSP, 0x2700, CODE, (uint16_t)(S_DF | sizeField(c.size) | 5), DATA);
            const uint32_t mask = c.size == 4 ? 0xffffffff : (1u << (8 * c.size)) - 1;
            check(name, "data output buffer (right-justified)", mem.get(f + 0x18, 4) & mask, 0x11223344 & mask);
            check(name, "memory before RTE", mem.get(DATA, 4), 0);
            if (repair) {
                mem.put(DATA, c.size, mem.get(f + 0x18, 4) & mask);
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
            }
            mem.count = 0;
            cpu.step(); // RTE
            const m68k::Registers r = regs();
            check(name, "memory after RTE", mem.get(DATA, c.size), 0x11223344 & mask);
            check(name, "PC after RTE", r.pc, CODE + 2);
            check(name, "SSP after RTE", r.ssp, SSP);
            check(name, "bytes of the operand written after RTE", (unsigned long)completed('w', DATA, 4),
                  repair ? 0 : (unsigned long)c.size);
        }
    }
}

// A split operand: the fault on its second bus cycle. SIZE, the fault address and the buffers are the remaining bytes
// (decision a on #40, UM 6-25); the first cycle is not run again
void testSplitOperand() {
    const struct {
        const char* name;
        int width;
        uint32_t addr;   // the operand
        uint32_t second; // the address of the faulted bus cycle (not the first)
        int rest;        // the operand's bytes from there on: all of them, not only those of the faulted cycle
    } cases[] = {
        {"long at 4n+1, 32-bit port", 32, DATA + 1, DATA + 4, 1},
        {"long at 4n+3, 32-bit port", 32, DATA + 3, DATA + 4, 3},
        {"long at 4n, 16-bit port", 16, DATA, DATA + 2, 2},
        {"long at 4n+2, 16-bit port", 16, DATA + 2, DATA + 4, 2},
        {"long at 4n+1, 16-bit port, the middle cycle", 16, DATA + 1, DATA + 2, 3},
        {"long at 4n, 8-bit port, byte 2", 8, DATA, DATA + 1, 3},
        {"long at 4n, 8-bit port, byte 3", 8, DATA, DATA + 2, 2},
        {"long at 4n, 8-bit port, byte 4", 8, DATA, DATA + 3, 1},
        {"long at 4n+3, 8-bit port, byte 2", 8, DATA + 3, DATA + 4, 3},
    };
    for (const auto& c : cases) {
        for (int write = 0; write < 2; write++) {
            for (int repair = 0; repair < 2; repair++) {
                char name[128];
                snprintf(name, sizeof name, "%s %s, fault on a later cycle, %s", write ? "MOVE.L D1,(A0)" :
                         "MOVE.L (A0),D1", c.name, repair ? "handler repair" : "rerun by RTE");
                fill();
                mem.width = c.width;
                mem.put(c.addr, 4, 0xa1b2c3d4);
                const uint16_t op = write ? 0x2081 : 0x2210;
                start(&op, 1, 0x2700);
                m68k::Registers r0 = regs();
                r0.a[0] = c.addr;
                cpu.setRegisters(r0);
                if (write) mem.put(c.addr, 4, 0);
                mem.count = 0;
                mem.failKind = write ? 'w' : 'r';
                mem.failAddr = c.second;
                cpu.step();
                const uint32_t f = inHandler(name, 2, 0xb);
                if (!f) continue;
                checkDataFrame(name, f, SSP, 0x2700, CODE,
                               (uint16_t)(S_DF | (write ? 0 : S_RW) | sizeField(c.rest) | 5), c.second);
                const uint32_t mask = c.rest == 4 ? 0xffffffff : (1u << (8 * c.rest)) - 1;
                if (write)
                    check(name, "data output buffer: the remaining bytes, right-justified",
                          mem.get(f + 0x18, 4) & mask, 0x11223344 & mask);
                if (repair) {
                    if (write) mem.put(c.second, c.rest, mem.get(f + 0x18, 4) & mask);
                    else mem.put(f + 0x2c, 4, 0x55555555 & mask); // the remaining bytes, from the handler
                    mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
                }
                mem.count = 0;
                cpu.step(); // RTE
                const m68k::Registers r = regs();
                check(name, "PC after RTE", r.pc, CODE + 2);
                const uint32_t first = c.second - c.addr; // bytes of the first cycle
                if (write) {
                    check(name, "memory after RTE", mem.get(c.addr, 4), 0x11223344);
                    check(name, "bytes of the first cycle written after RTE (done once already)",
                          (unsigned long)completed('w', c.addr, first), 0);
                    check(name, "remaining bytes written after RTE",
                          (unsigned long)completed('w', c.second, (uint32_t)c.rest),
                          repair ? 0 : (unsigned long)c.rest);
                } else {
                    const uint32_t want =
                        repair ? (0xa1b2c3d4 & ~mask) | (0x55555555 & mask) : 0xa1b2c3d4;
                    check(name, "D1 after RTE", r.d[1], want);
                    check(name, "bytes of the first cycle read after RTE (done once already)",
                          (unsigned long)completed('r', c.addr, first), 0);
                    check(name, "remaining bytes read after RTE",
                          (unsigned long)completed('r', c.second, (uint32_t)c.rest),
                          repair ? 0 : (unsigned long)c.rest);
                }
            }
        }
    }
}

// TAS (A0): a read-modify-write fault (RM, UM 6-25). The handler repair emulates the whole instruction; RTE then goes
// on at the next instruction with the frame's SR. With DF set RTE runs the whole instruction again (UM 6-26:
// "reruns the entire instruction"), so its read comes again even after a fault on the write: the one exception to
// "completed reads are on the bus once", as the locked sequence is one unit
void testReadModifyWrite() {
    for (int onWrite = 0; onWrite < 2; onWrite++) {
        for (int repair = 0; repair < 2; repair++) {
            char name[96];
            snprintf(name, sizeof name, "TAS (A0), fault on the %s, %s", onWrite ? "write" : "read",
                     repair ? "handler repair" : "rerun by RTE");
            fill();
            mem.put(DATA, 1, 0x41);
            const uint16_t code[] = {0x4ad0}; // TAS (A0)
            start(code, 1, 0x2713);
            mem.failKind = onWrite ? 'w' : 'r';
            mem.failAddr = DATA;
            mem.lockedCalls = mem.lockOns = 0;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            // The bus lock (m68k.h, busLock(); decision c on #40): held for TAS's operand, released by the bus error
            // before the frame is written
            check(name, "busLock(true) before the fault", (unsigned long)mem.lockOns, 1);
            check(name, "calls under the lock before the handler", (unsigned long)mem.lockedCalls,
                  onWrite ? 2 : 1);
            expect(name, "the lock is released in the handler", !mem.locked);
            check(name, "SSW: DF RM", mem.get(f + 0x0a, 2) & (S_DF | S_RM), S_DF | S_RM);
            check(name, "SSW: RW", mem.get(f + 0x0a, 2) & S_RW, onWrite ? 0 : S_RW);
            check(name, "SSW: SIZE FC2-FC0", mem.get(f + 0x0a, 2) & 0x37, sizeField(1) | 5);
            check(name, "stacked PC", mem.get(f + 2, 4), CODE);
            if (repair) {
                mem.put(DATA, 1, 0xc1);
                mem.put(f, 2, (mem.get(f, 2) & 0xffe0) | 0x10); // X kept, N Z V C of $41: all clear
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
            }
            mem.count = 0;
            mem.lockedCalls = mem.lockOns = 0;
            cpu.step(); // RTE
            const m68k::Registers r = regs();
            expect(name, "the lock is released after RTE", !mem.locked);
            // Run again: the lock is taken again for the read and the write, and for nothing else
            check(name, "busLock(true) at RTE", (unsigned long)mem.lockOns, repair ? 0 : 1);
            check(name, "calls under the lock at RTE", (unsigned long)mem.lockedCalls, repair ? 0 : 2);
            check(name, "memory after RTE", mem.get(DATA, 1), 0xc1);
            check(name, "CCR after RTE", r.sr & 0x1f, 0x10);
            check(name, "PC after RTE", r.pc, CODE + 2);
            if (repair) check(name, "accesses of the operand after RTE", (unsigned long)(completed('r', DATA, 1) +
                              completed('w', DATA, 1)), 0);
            else {
                check(name, "reads of the operand after RTE (the instruction again)",
                      (unsigned long)completed('r', DATA, 1), 1);
                check(name, "writes of the operand after RTE", (unsigned long)completed('w', DATA, 1), 1);
            }
        }
    }
}

// Split operands of CAS and CAS2 (RM): SIZE is all remaining bytes of the operand at the faulted cycle, as for other
// instructions (UM Table 5-2, decision a on #40). RTE with DF set runs the instruction again; the result is that of a
// run without a fault (a read fault, or a write fault before any byte was written)
void testLockedSplit() {
    const struct {
        const char* name;
        uint16_t code[3];
        int width;
        char kind;
        uint32_t failAddr;
        int rest;
    } cases[] = {
        // CAS.L D2,D1,(A0) with A0 = DATA+1 (PRM 4-66): 3 + 1 bytes at a 32-bit port, 1 + 1 + 1 + 1 at an 8-bit one
        {"CAS.L, 32-bit port, read of the second cycle", {0x0ed0, 0x0042, NOP}, 32, 'r', DATA + 4, 1},
        {"CAS.L, 8-bit port, read of the second byte", {0x0ed0, 0x0042, NOP}, 8, 'r', DATA + 2, 3},
        {"CAS.L, 32-bit port, write of the first cycle", {0x0ed0, 0x0042, NOP}, 32, 'w', DATA + 1, 4},
        // CAS2.L D2:D4,D1:D3,(A0):(A1) with A0 = DATA+2, A1 = DATA+$100 (PRM 4-66): (A0) as two words at a 16-bit port
        {"CAS2.L, 16-bit port, read of the second word", {0x0efc, 0x8042, 0x90c4}, 16, 'r', DATA + 4, 2},
    };
    for (const auto& c : cases) {
        const char* name = c.name;
        fill();
        mem.width = c.width;
        const bool cas2 = c.code[0] == 0x0efc;
        const uint32_t op1 = cas2 ? DATA + 2 : DATA + 1, op2 = DATA + 0x100;
        mem.put(op1, 4, 0xa1b2c3d4);
        mem.put(op2, 4, 0x55667788);
        start(c.code, 3, 0x2700);
        m68k::Registers r0 = regs();
        r0.a[0] = op1;
        r0.a[1] = op2;
        r0.d[2] = 0xa1b2c3d4; // Dc (1): equal, so that the operands are written
        r0.d[4] = 0x55667788; // Dc2
        r0.d[1] = 0x11223344; // Du (1)
        r0.d[3] = 0x99aabbcc; // Du2
        cpu.setRegisters(r0);
        mem.count = 0;
        mem.failKind = c.kind;
        mem.failAddr = c.failAddr;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (!f) continue;
        const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
        check(name, "SSW: DF RM RW SIZE FC2-FC0", ssw & 0x01f7,
              (unsigned long)(S_DF | S_RM | (c.kind == 'r' ? S_RW : 0) | sizeField(c.rest) | 5));
        check(name, "data cycle fault address", mem.get(f + 0x10, 4), c.failAddr);
        cpu.step(); // RTE, DF set
        const m68k::Registers r = regs();
        check(name, "PC after RTE", r.pc, CODE + (cas2 ? 6u : 4u));
        check(name, "Z after RTE (the compare succeeded)", r.sr >> 2 & 1, 1);
        check(name, "operand 1 after RTE", mem.get(op1, 4), 0x11223344);
        if (cas2) check(name, "operand 2 after RTE", mem.get(op2, 4), 0x99aabbcc);
    }
}

// Pushes with -(A7) in the supervisor mode: the frame goes below the pushed data (decision b on #40), at least below
// the bytes written before the fault and the whole faulted operand (a handler repair writes the rest of it). Where
// exactly below is not compared. RTE then completes the push (rerun or repair) and the stack is that of the run
// without a fault
void testPushFault() {
    const struct {
        const char* name;
        uint16_t code[2];
        int width;
        uint32_t failAddr; // the faulted cycle
        uint32_t lowest;   // the lowest byte that the frame must stay below
        uint32_t sp;       // A7 after the instruction
        uint32_t restAddr; // the faulted operand's remaining bytes
        int rest;
    } cases[] = {
        {"MOVE.L D1,-(A7), first cycle", {0x2f01, NOP}, 32, SSP - 4, SSP - 4, SSP - 4, SSP - 4, 4},
        {"MOVE.L D1,-(A7), 8-bit port, byte 1", {0x2f01, NOP}, 8, SSP - 4, SSP - 4, SSP - 4, SSP - 4, 4},
        {"MOVE.L D1,-(A7), 8-bit port, byte 3", {0x2f01, NOP}, 8, SSP - 2, SSP - 4, SSP - 4, SSP - 2, 2},
        {"MOVE.L D1,-(A7), 16-bit port, second word", {0x2f01, NOP}, 16, SSP - 2, SSP - 4, SSP - 4, SSP - 2, 2},
        // MOVEM.L D0-D3,-(A7) writes D3 first, at SSP-4 (PRM 4-128); the fault on the write of D1 at SSP-12
        {"MOVEM.L D0-D3,-(A7), first write", {0x48e7, 0xf000}, 32, SSP - 4, SSP - 4, SSP - 16, SSP - 4, 4},
        {"MOVEM.L D0-D3,-(A7), write of D1", {0x48e7, 0xf000}, 32, SSP - 12, SSP - 12, SSP - 16, SSP - 12, 4},
        // LINK pushes A6 and then moves A7 by the displacement (PRM 4-111): also upwards, above the pushed long word
        {"LINK.W A6,#-8", {0x4e56, 0xfff8}, 32, SSP - 4, SSP - 4, SSP - 12, SSP - 4, 4},
        {"LINK.W A6,#$100", {0x4e56, 0x0100}, 32, SSP - 4, SSP - 4, SSP + 0xfc, SSP - 4, 4},
    };
    for (const auto& c : cases) {
        for (int repair = 0; repair < 2; repair++) {
            char name[128];
            snprintf(name, sizeof name, "%s, %s", c.name, repair ? "handler repair" : "rerun by RTE");
            fill();
            mem.width = c.width;
            start(c.code, 2, 0x2700);
            mem.failKind = 'w';
            mem.failAddr = c.failAddr;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            expect(name, "the frame lies below the pushed bytes and the faulted operand (decision b on #40)",
                   f + 92 <= c.lowest);
            const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
            check(name, "SSW: DF RW SIZE FC2-FC0", ssw & 0x0177, (unsigned long)(S_DF | sizeField(c.rest) | 5));
            check(name, "data cycle fault address", mem.get(f + 0x10, 4), c.restAddr);
            if (repair) {
                const uint32_t mask = c.rest == 4 ? 0xffffffff : (1u << (8 * c.rest)) - 1;
                mem.put(c.restAddr, c.rest, mem.get(f + 0x18, 4) & mask);
                mem.put(f + 0x0a, 2, ssw & ~S_DF);
            }
            cpu.step(); // RTE
            const m68k::Registers r = regs();
            check(name, "PC after RTE", r.pc, CODE + (c.code[0] == 0x2f01 ? 2u : 4u));
            check(name, "A7 after RTE", r.ssp, c.sp);
            if (c.code[0] == 0x2f01) {
                check(name, "the pushed long word", mem.get(SSP - 4, 4), 0x11223344);
            } else if (c.code[0] == 0x4e56) {
                check(name, "the pushed A6", mem.get(SSP - 4, 4), 0);
                check(name, "A6 after RTE", r.a[6], SSP - 4);
            } else {
                check(name, "D0 pushed", mem.get(SSP - 16, 4), 0);
                check(name, "D1 pushed", mem.get(SSP - 12, 4), 0x11223344);
                check(name, "D2 pushed", mem.get(SSP - 8, 4), 0x02020202);
                check(name, "D3 pushed", mem.get(SSP - 4, 4), 0x03030303);
            }
        }
    }
}

// ---- Instruction faults (UM 5-55, 6-4, 6-22) ----

// A prefetch fault in a word that is never used: no exception
void testSkippedPrefetchFault() {
    const char* name = "prefetch fault skipped by BRA";
    fill();
    // NOP x 3, BRA.S at CODE + 6 to CODE + $10: the long word at CODE + 8 is prefetched while the NOPs and BRA run,
    // and never used
    const uint16_t code[] = {NOP, NOP, NOP, 0x6008};
    start(code, 4, 0x2700);
    mem.badCode = CODE + 8;
    for (int i = 0; i < 5; i++) cpu.step();
    const m68k::Registers r = regs();
    // The poisoned long word was fetched (and failed): otherwise the case shows nothing
    bool failedFetch = false;
    for (int i = 0; i < mem.count; i++)
        if (mem.log[i].kind == 'R' && (mem.log[i].fc & 3) == 2) failedFetch = true;
    expect(name, "the long word at CODE + 8 was not fetched (no fault to skip)", failedFetch);
    check(name, "PC (a NOP at the target run)", r.pc, CODE + 0x12);
    check(name, "SSP (no frame)", r.ssp, SSP);
    expect(name, "halted", !cpu.halted());
}

// The next instruction's word cannot be fetched: $A at the boundary, stacked PC = that instruction (decision 1)
void testBoundaryFault() {
    for (int repair = 0; repair < 2; repair++) {
        const char* name = repair ? "fault on the next opcode ($A), cause removed, RTE" :
                                    "fault on the next opcode ($A), RTE with the fault still there";
        fill();
        const uint16_t code[] = {0x7203, 0x5481}; // MOVEQ #3,D1; ADDQ.L #2,D1; then the long at CODE + 4
        start(code, 2, 0x2700);
        mem.put(CODE + 4, 2, 0x5281); // ADDQ.L #1,D1
        mem.badCode = CODE + 4;
        int n = 0;
        while (n < 4 && regs().pc < handler(0)) {
            cpu.step();
            n++;
        }
        const uint32_t f = inHandler(name, 2, 0xa);
        if (!f) continue;
        check(name, "frame address (32 bytes)", f, SSP - 32);
        check(name, "D1 (the two instructions before ran)", regs().d[1], 5);
        check(name, "stacked PC (the next instruction)", mem.get(f + 2, 4), CODE + 4);
        const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
        expect(name, "SSW: neither FC nor FB", (ssw & (S_FC | S_FB)) != 0);
        if (ssw & S_FC) expect(name, "SSW: FC without RC", (ssw & S_RC) != 0);
        if (ssw & S_FB) expect(name, "SSW: FB without RB", (ssw & S_RB) != 0);
        check(name, "SSW: DF", ssw & S_DF, 0);
        check(name, "SSW: RB (set in every frame, decision 2 on #40)", ssw & S_RB, S_RB);
        if (!repair) {
            // RTE runs the prefetch again (FC / FB with RC / RB set, 6-25): the fault again, a new frame
            cpu.step();
            const uint32_t f2 = inHandler(name, 2, 0xa);
            if (f2) check(name, "the second frame replaces the first (6-26)", f2, f);
            continue;
        }
        mem.badCode = 0;
        cpu.step(); // RTE
        check(name, "PC after RTE", regs().pc, CODE + 4);
        check(name, "SSP after RTE", regs().ssp, SSP);
        cpu.step();
        check(name, "D1 after the instruction at CODE + 4", regs().d[1], 6);
    }
}

// An extension word that cannot be fetched: $B, stacked PC = the instruction (decision 1; UM 6-22). Repair by RTE
// (cause removed), and by the handler (it fills the stage images that RB / RC name and clears those bits)
void testExtensionWordFault() {
    for (int repair = 0; repair < 2; repair++) {
        const char* name = repair ? "fault on an extension word, handler fills the stages" :
                                    "fault on an extension word, cause removed, RTE";
        fill();
        const uint16_t code[] = {NOP, 0x223c, 0x1234, 0x5678}; // NOP; MOVE.L #$12345678,D1 (immediate at CODE + 4)
        start(code, 4, 0x2700);
        mem.badCode = CODE + 4;
        int n = 0;
        while (n < 3 && regs().pc < handler(0)) {
            cpu.step();
            n++;
        }
        const uint32_t f = inHandler(name, 2, 0xb);
        if (!f) continue;
        check(name, "frame address (92 bytes)", f, SSP - 92);
        check(name, "stacked PC (the MOVE)", mem.get(f + 2, 4), CODE + 2);
        uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
        expect(name, "SSW: neither FC nor FB", (ssw & (S_FC | S_FB)) != 0);
        if (ssw & S_FC) expect(name, "SSW: FC without RC", (ssw & S_RC) != 0);
        if (ssw & S_FB) expect(name, "SSW: FB without RB", (ssw & S_RB) != 0);
        check(name, "SSW: DF", ssw & S_DF, 0);
        check(name, "SSW: RB (set in every frame, decision 2 on #40)", ssw & S_RB, S_RB);
        check(name, "D1 in the handler", regs().d[1], 0x11223344);
        if (repair) {
            // Stage B at +$24, stage C two bytes below (6-22); images at +$0E and +$0C (6-24)
            const uint32_t b = mem.get(f + 0x24, 4);
            if (ssw & S_RC) mem.put(f + 0x0c, 2, mem.get(b - 2, 2));
            if (ssw & S_RB) mem.put(f + 0x0e, 2, mem.get(b, 2));
            ssw = (uint16_t)(ssw & ~(S_RC | S_RB));
            mem.put(f + 0x0a, 2, ssw);
            // The long word stays unreadable: only the images can give the words
        } else {
            mem.badCode = 0;
        }
        cpu.step(); // RTE
        const m68k::Registers r = regs();
        expect(name, "halted", !cpu.halted());
        check(name, "PC after RTE", r.pc, CODE + 8);
        check(name, "D1 after RTE", r.d[1], 0x12345678);
        check(name, "SSP after RTE", r.ssp, SSP);
    }
}

// A second fault while RTE continues an instruction (#181, round 3 of its review): the first fault on a data cycle
// of MOVE.L (xxx).L,(xxx).L, DF left set (RTE runs the cycle again) or the cycle completed by the handler (DF cleared,
// UM 6-25: the read's input buffer, or the write done by the handler); then a long word of the program that the RTE
// may fetch again cannot be read: if that fault comes before the instruction is done, the operand that the first
// handler gave or the CPU had read is not yet used. Each handler from there is an RTE that leaves its frame as it is,
// the program readable again. The instruction has to end as without the faults: the destination written with the
// operand (the handler's for a repaired read), the write made once (not at all by the CPU after a repaired write), the
// source read once (not at all after a repaired read or in the write cases), no other data written apart from the
// frames, D0-D7 / A0-A7 / SR as without a fault
void testSecondFault() {
    const uint32_t src = DATA, dst = DATA + 0x100;
    const uint16_t code[] = {0x23f9, 0x0000, (uint16_t)src, 0x0000, (uint16_t)dst, NOP}; // MOVE.L (src).L,(dst).L
    const char* kinds[] = {"read fault, rerun by RTE", "read fault, handler repair", "write fault, rerun by RTE",
                           "write fault, handler repair"};
    for (int kind = 0; kind < 4; kind++) {
        const bool write = kind >= 2, repair = (kind & 1) != 0;
        bool second = false; // a second fault seen for some long word
        for (uint32_t bad = CODE; bad <= CODE + 0x0c; bad += 4) {
            char name[128];
            snprintf(name, sizeof name, "MOVE.L (xxx).L,(xxx).L, %s, then the long word at CODE + %u unreadable",
                     kinds[kind], (unsigned)(bad - CODE));
            fill();
            mem.put(src, 4, 0xcafef00d);
            mem.put(dst, 4, 0);
            start(code, 6, 0x2700);
            const m68k::Registers r0 = regs();
            mem.failKind = write ? 'w' : 'r';
            mem.failAddr = write ? dst : src;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            const uint32_t want = repair && !write ? 0x0badbeef : 0xcafef00d;
            if (repair) {
                if (write) mem.put(dst, 4, mem.get(f + 0x18, 4));
                else mem.put(f + 0x2c, 4, 0x0badbeef);
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
            }
            mem.count = 0;
            mem.badCode = bad;
            cpu.step(); // RTE
            int n = 0;
            while (n < 6 && !cpu.halted() && regs().pc != CODE + 10) {
                if (regs().pc == handler(2) && mem.badCode) {
                    second = true;
                    mem.badCode = 0;
                }
                cpu.step();
                n++;
            }
            mem.badCode = 0;
            const m68k::Registers r = regs();
            if (!expect(name, "halted", !cpu.halted())) {
                cpu.reset();
                continue;
            }
            if (!check(name, "PC (the instruction done)", r.pc, CODE + 10)) continue;
            check(name, "the destination", mem.get(dst, 4), want);
            check(name, "bytes of the destination written by the CPU after the first handler",
                  (unsigned long)completed('w', dst, 4), write && repair ? 0 : 4);
            // A read is made once (decision c on #40): again only if it was the one that failed and was not repaired
            check(name, "bytes of the source read by the CPU after the first handler",
                  (unsigned long)completed('r', src, 4), !write && !repair ? 4 : 0);
            bool other = false;
            for (int i = 0; i < mem.count; i++) {
                const Call& c = mem.log[i];
                if (c.kind == 'w' && (c.fc & 3) == 1 && c.addr - dst >= 4 && c.addr - (SSP - 92) >= 92) other = true;
            }
            expect(name, "data written other than the destination and the frames", !other);
            for (int k = 0; k < 8; k++) {
                check(name, "D0-D7", r.d[k], r0.d[k]);
                if (k < 7) check(name, "A0-A6", r.a[k], r0.a[k]);
            }
            check(name, "SSP", r.ssp, SSP);
            check(name, "SR (N Z V C of the operand moved)", r.sr, (unsigned long)(0x2700 | (want >> 28 & 8)));
        }
        expect(kinds[kind], "no second fault for any of the long words (the case shows nothing)", second);
    }
}

// An odd target: address error (vector 3), $A, no bus cycle at the target; the instruction completes (JSR has pushed
// its return address); stacked PC = the target; RC set, FC FB clear (UM 6.1.3, 6-22; decision 1)
void testOddTarget() {
    const struct {
        const char* name;
        uint16_t op;
        bool pushes;
    } cases[] = {
        {"JMP (A0) to an odd address", 0x4ed0, false},
        {"JSR (A0) to an odd address", 0x4e90, true},
    };
    for (const auto& c : cases) {
        const char* name = c.name;
        fill();
        start(&c.op, 1, 0x2700);
        m68k::Registers r = regs();
        r.a[0] = DATA + 0x101;
        cpu.setRegisters(r);
        mem.count = 0;
        cpu.step();
        const uint32_t f = inHandler(name, 3, 0xa);
        if (!f) continue;
        const uint32_t sp = c.pushes ? SSP - 4 : SSP;
        check(name, "frame address (32 bytes, below a pushed return address)", f, sp - 32);
        if (c.pushes) check(name, "the return address", mem.get(SSP - 4, 4), CODE + 2);
        check(name, "stacked PC (the target)", mem.get(f + 2, 4), DATA + 0x101);
        const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
        check(name, "SSW: RC", ssw & S_RC, S_RC);
        check(name, "SSW: RB (set in every frame, decision 2 on #40)", ssw & S_RB, S_RB);
        check(name, "SSW: FC FB DF", ssw & (S_FC | S_FB | S_DF), 0);
        for (int i = 0; i < mem.count; i++)
            if ((mem.log[i].fc & 3) == 2 && Mem::touches(mem.log[i].addr, mem.log[i].size, DATA + 0x100, 4))
                expect(name, "a bus cycle at the target", false);
    }
}

// ---- RTE of a bad frame (UM 6-21, 6-22) ----

void testBadFrame() {
    // A real $B frame with another version: format error, its frame below the intact bad frame
    {
        const char* name = "RTE of $B with another version";
        fill();
        mem.put(DATA, 4, 0xcafef00d);
        const uint16_t code[] = {0x2210};
        start(code, 1, 0x2700);
        mem.failKind = 'r';
        mem.failAddr = DATA;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (f) {
            mem.put(f + 0x36, 2, mem.get(f + 0x36, 2) ^ 0x3000);
            uint8_t copy[92];
            for (int i = 0; i < 92; i++) copy[i] = mem.at(f + (uint32_t)i);
            mem.put(handler(14), 2, NOP);
            cpu.step(); // RTE
            const uint32_t g = inHandler(name, 14, 0);
            if (g) {
                check(name, "format error frame below the bad frame", g, f - 8);
                check(name, "its stacked PC (the RTE)", mem.get(g + 2, 4), handler(2));
                bool intact = true;
                for (int i = 0; i < 92; i++) intact = intact && mem.at(f + (uint32_t)i) == copy[i];
                expect(name, "the bad frame was changed", intact);
            }
        }
    }
    // A bus error on the far end of the frame while RTE checks it: a new bus error frame below the old one (6-21)
    {
        const char* name = "RTE of $B, the far end of the frame unreadable";
        fill();
        mem.put(DATA, 4, 0xcafef00d);
        const uint16_t code[] = {0x2210};
        start(code, 1, 0x2700);
        mem.failKind = 'r';
        mem.failAddr = DATA;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (f) {
            // The RTE at handler(2) fails on the frame's last byte: a new frame; the same handler, not run yet
            mem.failKind = 'r';
            mem.failAddr = f + 91;
            cpu.step();
            const m68k::Registers r = regs();
            expect(name, "halted (a bus error in the check is an ordinary one)", !cpu.halted());
            check(name, "PC (the bus error handler again)", r.pc, handler(2));
            expect(name, "the new frame is not below the old one", r.ssp < f);
        }
    }
}

// ---- Double fault: a bus error while the frame of a bus error is written halts the CPU (UM 5-60, 6-6) ----

void testDoubleFault() {
    const char* name = "bus error while the bus error frame is written";
    fill();
    mem.put(DATA, 4, 0xcafef00d);
    const uint16_t code[] = {0x2210};
    start(code, 1, 0x2700);
    mem.failKind = 'r';
    mem.failAddr = DATA;
    mem.badLo = SSP - 0x100;
    mem.badHi = SSP;
    cpu.step();
    expect(name, "not halted", cpu.halted());
    mem.badHi = 0;
    cpu.step();
    expect(name, "running again without a reset", cpu.halted());
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020) || !cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: the library was built without the MC68020\n");
        return 1;
    }
    mem.cpu = &cpu;
    testDataRead();
    testDataWrite();
    testSplitOperand();
    testReadModifyWrite();
    testPushFault();
    testLockedSplit();
    testSkippedPrefetchFault();
    testBoundaryFault();
    testExtensionWordFault();
    testSecondFault();
    testOddTarget();
    testBadFrame();
    testDoubleFault();
    if (failures) {
        printf("FAIL: m68020 faults (%d failures)\n", failures);
        return 1;
    }
    printf("PASS: m68020 faults\n");
    return 0;
}
