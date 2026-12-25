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
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yac68k/m68040.h"
#include "yac68k/m68060.h"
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
    // The same for up to three more long words of the program (0: none)
    uint32_t badCodes[3] = {0, 0, 0};
    // A program read that includes this byte leaves step() with longjmp (while it is not 0)
    uint32_t leaveCode = 0;
    jmp_buf out_;
    // After this many calls nothing fails any more (< 0: no limit), so that a step() that makes no progress ends
    int guard = -1;
    // The calls since it was set to 0; more than maxCalls (if not 0) leave step() with longjmp
    int calls = 0, maxCalls = 0;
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
        if (leaveCode && prog && touches(a, size, leaveCode, 1)) longjmp(out_, 1);
        bool fail = false;
        if (failKind == kind && !prog && touches(a, size, failAddr, 1)) {
            failKind = 0;
            fail = true;
        }
        if (badCode && prog && kind == 'r' && touches(a, size, badCode, 4)) fail = true;
        for (uint32_t b : badCodes)
            if (b && prog && kind == 'r' && touches(a, size, b, 4)) fail = true;
        if (badHi && kind == 'w' && touches(a, size, badLo, badHi - badLo)) fail = true;
        if (maxCalls && ++calls > maxCalls) longjmp(out_, 1);
        if (guard > 0) guard--;
        if (guard == 0) fail = false;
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
    // CPU space: the next cpuFails calls end with a bus error (return false), the others give or take cpuValue
    int cpuFails = 0, cpuCalls = 0;
    uint32_t cpuValue = 0;
    bool cpuSpaceRead(uint32_t, int, uint32_t& v) override {
        cpuCalls++;
        if (cpuFails > 0) {
            cpuFails--;
            return false;
        }
        v = cpuValue;
        return true;
    }
    bool cpuSpaceWrite(uint32_t, int, uint32_t v) override {
        cpuCalls++;
        if (cpuFails > 0) {
            cpuFails--;
            return false;
        }
        cpuValue = v;
        return true;
    }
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
    for (uint32_t& b : mem.badCodes) b = 0;
    mem.badHi = 0;
    mem.leaveCode = 0;
    mem.cpuFails = 0;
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
void skippedPrefetchFault(const char* name, uint32_t target) {
    fill();
    // NOP x 3, BRA.S at CODE + 6 to the target: the long word at CODE + 8 is prefetched while the NOPs and BRA run,
    // and never used
    const uint16_t code[] = {NOP, NOP, NOP, (uint16_t)(0x6000 | (target - (CODE + 8)))};
    start(code, 4, 0x2700);
    mem.badCode = CODE + 8;
    for (int i = 0; i < 4; i++) cpu.step();
    m68k::CpuState st;
    cpu.saveState(st);
    check(name, "the mark is gone after BRA", st.failedFetch, 0);
    cpu.step();
    const m68k::Registers r = regs();
    // The poisoned long word was fetched (and failed): otherwise the case shows nothing
    bool failedFetch = false;
    for (int i = 0; i < mem.count; i++)
        if (mem.log[i].kind == 'R' && (mem.log[i].fc & 3) == 2) failedFetch = true;
    expect(name, "the long word at CODE + 8 was not fetched (no fault to skip)", failedFetch);
    check(name, "PC (a NOP at the target run)", r.pc, target + 2);
    check(name, "SSP (no frame)", r.ssp, SSP);
    expect(name, "halted", !cpu.halted());
}
void testSkippedPrefetchFault() {
    skippedPrefetchFault("prefetch fault skipped by BRA", CODE + 0x10);
    // The word after the target is in the next long word, and that is in the holding register: it is not the marked one
    skippedPrefetchFault("prefetch fault skipped by BRA to 4n + 2", CODE + 0x12);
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

// ---- Paths named by the coverage of the fault code (#176): each case with what the manual or README promises ----

bool inHandlers(uint32_t pc) { return pc >= handler(0) && pc < handler(256); }

// Steps until the PC is in a handler (at most n steps); returns whether it is
bool stepToHandler(int n) {
    for (int i = 0; i < n && !cpu.halted(); i++) {
        cpu.step();
        if (inHandlers(regs().pc)) return true;
    }
    return false;
}

// The handler's repair of a read with DF set (UM 6-25): the bytes still to do (SIZE, from the fault address) into the
// data input buffer, right-justified, and DF cleared
void repairRead(uint32_t f) {
    const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
    const int size = (ssw >> 4 & 3) ? (ssw >> 4 & 3) : 4;
    mem.put(f + 0x2c, 4, mem.get(mem.get(f + 0x10, 4), size));
    mem.put(f + 0x0a, 2, ssw & ~S_DF);
}

// RTE of throwaway frames ($1, MC68030 UM 8-25: RTE loads its SR, which selects the master stack, and goes on with the
// frame there) onto a $A frame: 8 or 16 + 32 bytes read by one RTE, more than the 9 long words that the frame of a
// fault in it can
// log with two of them (README: such an RTE runs again from its start). A read fails; DF left set, or the handler does
// the read
void testRteThroughThrowaway() {
    const uint32_t isp = 0x18000;
    for (int v = 0; v < 6; v++) {
        const int k = 1 + v / 3, where = v % 3; // k throwaway frames; the read that fails
        for (int repair = 0; repair < 2; repair++) {
            char name[128];
            const char* wh[] = {"the last read of the $A frame", "the first read of the $A frame",
                                "the read of the first $1 frame"};
            snprintf(name, sizeof name, "RTE of %s onto $A, fault on %s, %s", k == 2 ? "$1, $1" : "$1", wh[where],
                     repair ? "handler repair" : "rerun by RTE");
            fill();
            // A $A frame on the master stack: the next opcode at CODE + 4 cannot be fetched (M set)
            const uint16_t code[] = {0x7203, 0x5481}; // MOVEQ #3,D1; ADDQ.L #2,D1
            start(code, 2, 0x3700);
            mem.put(CODE + 4, 2, 0x5281); // ADDQ.L #1,D1
            mem.badCode = CODE + 4;
            if (!expect(name, "no fault on the next opcode", stepToHandler(4))) continue;
            const uint32_t f = inHandler(name, 2, 0xa);
            if (!f) continue;
            mem.badCode = 0;
            // The interrupt stack gets k $1 frames, the last one's SR with M set (UM 8-25: the second frame may be
            // another throwaway frame); the CPU goes on in the handler with M clear
            const uint32_t t = isp - 8 * (uint32_t)k;
            for (int j = 0; j < k; j++) {
                mem.put(t + 8 * (uint32_t)j, 2, j == k - 1 ? 0x3700 : 0x2700);
                mem.put(t + 8 * (uint32_t)j + 2, 4, 0xdeadbee0);
                mem.put(t + 8 * (uint32_t)j + 6, 2, 0x1000 | 25 * 4);
            }
            m68k::Registers r = regs();
            r.sr = 0x2700;
            r.ssp = t;
            cpu.setRegisters(r);
            m68k::ControlRegisters c;
            cpu.getControlRegisters(c);
            if (!check(name, "MSP after the M change (the $A frame)", c.msp, f)) continue;
            const uint32_t failAddr = where == 0 ? f + 31 : where == 1 ? f : t + 7;
            mem.failKind = 'r';
            mem.failAddr = failAddr;
            mem.count = 0;
            cpu.step(); // RTE: the fault
            if (getenv("TRACE"))
                for (int i = 0; i < mem.count; i++)
                    printf("TRACE %c%d %lx fc%d\n", mem.log[i].kind, mem.log[i].size, (unsigned long)mem.log[i].addr,
                           mem.log[i].fc);
            const uint32_t g = inHandler(name, 2, 0xb);
            if (!g) continue;
            check(name, "stacked PC (the RTE)", mem.get(g + 2, 4), handler(2));
            if (repair) repairRead(g);
            int n = 0;
            while (n < 4 && regs().pc != CODE + 4 && !cpu.halted()) {
                cpu.step(); // the RTE of the $B, the RTE run again
                n++;
            }
            r = regs();
            cpu.getControlRegisters(c);
            expect(name, "halted", !cpu.halted());
            check(name, "PC after the RTEs (the opcode of the $A frame)", r.pc, CODE + 4);
            check(name, "SR after the RTEs (the $A frame's)", r.sr, 0x3700);
            check(name, "MSP after the RTEs", c.msp, SSP);
            check(name, "ISP after the RTEs (the $1 frame popped)", c.isp, isp);
            cpu.step();
            check(name, "D1 after the instruction at CODE + 4", regs().d[1], 6);
        }
    }
}

// RTE of frames with their internal words changed (README: those of a $B frame are the library's own; RTE of one
// "with values that do not fit" is a format error). Values at random, on frames of several kinds of fault: RTE either
// takes the format error (vector 14, its $0 frame below the bad frame, the bad frame left as it was), or goes on. It
// never halts (a double fault needs a fault in exception processing). Both outcomes have to happen
void testChangedInternalWords() {
    const char* name = "RTE of $B frames with changed internal words";
    struct Source {
        const char* name;
        uint16_t code[4];
        int n;
        char kind;      // the data call that fails: 'r' / 'w', or 'p' a program long word, 'v' the vector read
        uint32_t addr;  // its address
    } sources[] = {
        {"MOVE.L (A0),D1", {0x2210}, 1, 'r', DATA},
        {"MOVE.L D1,4(A0)", {0x2141, 0x0004}, 2, 'w', DATA + 4},
        {"MOVEM.L (A0),D0-D7, 6. long", {0x4cd0, 0x00ff}, 2, 'r', DATA + 20},
        {"MOVEM.L D0-D7,(A0), 6. long", {0x48d0, 0x00ff}, 2, 'w', DATA + 20},
        {"MOVE.L D1,-(A7)", {0x2f01}, 1, 'w', SSP - 4},
        {"CAS.L D0,D1,(A0)", {0x0ed0, 0x0040}, 2, 'w', DATA},
        {"CAS2.W D0:D2,D1:D3,(A0):(A1)", {0x0cfc, 0x8040, 0x90c2}, 3, 'r', DATA + 0x40},
        {"TAS (A0)", {0x4ad0}, 1, 'w', DATA},
        {"MOVE.L #imm,D1, immediate unreadable", {NOP, 0x223c, 0x1234, 0x5678}, 4, 'p', CODE + 4},
        {"TRAP #0, vector unreadable", {0x4e40}, 1, 'v', 32 * 4},
        {"MOVE.W (A0),D1, 8-bit port would split", {0x3210}, 1, 'r', DATA},
    };
    const uint8_t offsets[] = {0x08, 0x09, 0x14, 0x15, 0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x28, 0x29,
                               0x2a, 0x2b, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x37};
    uint32_t seed = 12345;
    auto rnd = [&seed]() {
        seed = seed * 1103515245u + 12345u;
        return seed >> 16;
    };
    long formatErrors = 0, accepted = 0;
    for (int trial = 0; trial < 6000; trial++) {
        const Source& src = sources[trial % (sizeof sources / sizeof sources[0])];
        fill();
        for (uint32_t a = 0; a < 0x80; a += 4) mem.put(DATA + a, 4, 0x01020304u * (a / 4 + 1));
        start(src.code, src.n, 0x2700);
        m68k::Registers r0 = regs();
        r0.a[1] = DATA + 0x60;
        r0.d[0] = mem.get(DATA, 4); // CAS: Dc equal to the operand, so it writes
        cpu.setRegisters(r0);
        if (src.kind == 'p') {
            mem.badCode = src.addr;
        } else {
            mem.failKind = src.kind == 'v' ? 'r' : src.kind;
            mem.failAddr = src.addr;
        }
        if (!stepToHandler(3)) continue;
        mem.badCode = 0;
        mem.failKind = 0;
        const uint32_t f = regs().ssp;
        if ((mem.get(f + 6, 2) >> 12) != 0xb) continue;
        // 1 to 4 changes: a random byte, or a word of the internal area set to 0, $FFFF or a small number
        const int changes = 1 + (int)(rnd() % 4);
        for (int k = 0; k < changes; k++) {
            const uint32_t o = offsets[rnd() % sizeof offsets];
            switch (rnd() % 4) {
            case 0: mem.at(f + o) = (uint8_t)rnd(); break;
            case 1: mem.put(f + (o & ~1u), 2, 0); break;
            case 2: mem.put(f + (o & ~1u), 2, 0xffff); break;
            default: mem.put(f + (o & ~1u), 2, rnd() % 40); break;
            }
        }
        if (rnd() % 3 == 0) mem.at(f + 0x38 + rnd() % 36) = (uint8_t)rnd(); // the log
        // Edits that the library's layout (#176) lets pass the checks: +$28 bits 7-0 the completed operands, +$2A
        // bits 2-0 the bytes of the faulted operand done and bits 6-4 its size
        switch (rnd() % 6) {
        case 0: mem.at(f + 0x29) = (uint8_t)(mem.at(f + 0x29) + 1 + rnd() % 3); break; // more than were logged
        case 1: mem.at(f + 0x2b) = (uint8_t)(0x70 | (4 + rnd() % 3)); break;          // done >= the rerun's size
        case 2: mem.at(f + 0x29) = 1; break;                                          // (TAS: count 1)
        default: break;
        }
        uint8_t copy[92];
        for (int i = 0; i < 92; i++) copy[i] = mem.at(f + (uint32_t)i);
        mem.put(handler(14), 2, 0x60fe); // BRA.S * (stays there)
        cpu.step(); // RTE
        if (!expect(name, "halted", !cpu.halted())) {
            printf("    (%s, trial %d)\n", src.name, trial);
            cpu.reset();
            continue;
        }
        const m68k::Registers r = regs();
        if (r.pc == handler(14)) {
            formatErrors++;
            check(name, "format error frame below the bad frame", r.ssp, f - 8);
            check(name, "its stacked PC (the RTE)", mem.get(f - 6, 4), handler(2));
            bool intact = true;
            for (int i = 0; i < 92; i++) intact = intact && mem.at(f + (uint32_t)i) == copy[i];
            if (!expect(name, "the bad frame was changed", intact)) printf("    (%s, trial %d)\n", src.name, trial);
        } else {
            accepted++;
            // Going on: a few more steps must not halt either
            for (int i = 0; i < 4 && !cpu.halted(); i++) cpu.step();
        }
    }
    printf("RTE of changed $B frames: %ld format errors, %ld accepted\n", formatErrors, accepted);
    expect(name, "no format error", formatErrors > 100);
    expect(name, "no frame accepted", accepted > 100);
}

// Faults in a chain of RTEs: the first fault on a data read; each handler is the RTE at handler(2), and its read of
// the last byte of the frame fails, d times. Then the RTEs go through. The frame of each fault goes below the frame
// that RTE was reading (6-21), so the chain unwinds to the instruction, which completes (README: an RTE whose log does
// not fit runs again from its start). The library may refuse a deep chain with a format error (vector 14); not one
// of 7 or fewer
void testRteChain() {
    for (int d = 1; d <= 12; d++) {
        for (int repair = 0; repair < 2; repair++) {
            char name[96];
            snprintf(name, sizeof name, "chain of %d faults in RTE, %s", d, repair ? "handler repair" : "rerun");
            fill();
            mem.put(DATA, 4, 0xcafef00d);
            const uint16_t code[] = {0x2210}; // MOVE.L (A0),D1
            start(code, 1, 0x2700);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            cpu.step();
            uint32_t f = inHandler(name, 2, 0xb);
            bool ok = f != 0;
            for (int k = 0; k < d && ok; k++) {
                mem.failKind = 'r';
                mem.failAddr = f + 91;
                cpu.step();
                const uint32_t g = inHandler(name, 2, 0xb);
                ok = g != 0 && expect(name, "the new frame is not below the frame read", g + 92 <= f);
                if (ok && repair) repairRead(g);
                f = g;
            }
            if (!ok) continue;
            mem.failKind = 0;
            mem.put(handler(14), 2, 0x60fe);
            int n = 0;
            while (n < d + 3 && regs().pc != CODE + 2 && regs().pc != handler(14) && !cpu.halted()) {
                cpu.step();
                n++;
            }
            const m68k::Registers r = regs();
            expect(name, "halted", !cpu.halted());
            if (r.pc == handler(14) && d >= 8) continue;
            check(name, "PC after the chain", r.pc, CODE + 2);
            check(name, "D1 after the chain", r.d[1], 0xcafef00d);
            check(name, "SSP after the chain", r.ssp, SSP);
        }
    }
}

// The handler clears RC and / or RB of a $B frame and puts other words in the stage C / B images (+$0C, +$0E): RTE
// uses the images in place of the words at stage C and B (UM 6-24, 6-26; README). Stage C is the word after the
// instruction here, so it is the next opcode; the images straddle a long word boundary or lie in one long word
void testStageImages() {
    for (int at = 0; at < 2; at++) {
        for (int which = 1; which < 4; which++) {
            char name[128];
            snprintf(name, sizeof name, "$B, the handler clears%s%s, MOVE at CODE + %d", which & 1 ? " RC" : "",
                     which & 2 ? " RB" : "", at ? 4 : 2);
            fill();
            mem.put(DATA, 4, 0xcafef00d);
            const uint32_t p = CODE + (at ? 4u : 2u);
            mem.put(CODE, 2, NOP);
            mem.put(CODE + 2, 2, NOP);
            mem.put(p, 2, 0x2210);     // MOVE.L (A0),D1
            mem.put(p + 2, 2, 0x7401); // MOVEQ #1,D2   (image: MOVEQ #5,D2)
            mem.put(p + 4, 2, 0x7602); // MOVEQ #2,D3   (image: MOVEQ #6,D3)
            start(nullptr, 0, 0x2700);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            if (!stepToHandler(3)) {
                expect(name, "no fault", false);
                continue;
            }
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            if (!check(name, "stacked PC", mem.get(f + 2, 4), p)) continue;
            if (!check(name, "stage B address (+$24)", mem.get(f + 0x24, 4), p + 4)) continue;
            uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
            if (which & 1) {
                mem.put(f + 0x0c, 2, 0x7405);
                ssw = (uint16_t)(ssw & ~S_RC);
            }
            if (which & 2) {
                mem.put(f + 0x0e, 2, 0x7606);
                ssw = (uint16_t)(ssw & ~S_RB);
            }
            mem.put(f + 0x0a, 2, ssw);
            cpu.step(); // RTE
            for (int i = 0; i < 3 && regs().pc < p + 6; i++) cpu.step();
            const m68k::Registers r = regs();
            expect(name, "halted", !cpu.halted());
            check(name, "PC", r.pc, p + 6);
            check(name, "D1", r.d[1], 0xcafef00d);
            check(name, "D2 (stage C)", r.d[2], which & 1 ? 5 : 1);
            check(name, "D3 (stage B)", r.d[3], which & 2 ? 6 : 2);
        }
    }
}

// The 68030 with its data cache on: the word of a long word that a $B frame gives no image for is a prefetch, read on
// the bus past the data cache. The handler (MOVES with SFC 6) puts that long word of program space into the data
// cache, and the program changes after it: RTE takes the word from memory, not from the cache
void testImageDataCache030() {
    const char* name = "68030, $B image with the data cache on";
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030)) return;
    if (!cpu.setModel(m68k::Model::M68030)) {
        expect(name, "setModel", false);
        return;
    }
    fill();
    const uint32_t data = DATA + 0x40; // not in the cache line of the program's long word (the run again reads it)
    mem.put(data, 4, 0xcafef00d);
    const uint32_t p = CODE + 2;
    mem.put(p, 2, 0x2210);     // MOVE.L (A0),D1
    mem.put(p + 2, 2, 0x7401); // MOVEQ #1,D2   (image: MOVEQ #5,D2)
    mem.put(p + 4, 2, 0x7602); // MOVEQ #2,D3   (changed to MOVEQ #9,D3 while in the cache)
    mem.put(handler(2), 4, 0x0e917000); // MOVES.L (A1),D7
    mem.put(handler(2) + 4, 2, RTE);
    start(nullptr, 0, 0x2700);
    m68k::Registers r = regs();
    r.a[0] = data;
    r.a[1] = p + 2; // the long word of stages C and B
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.sfc = 6;
    c.cacr = 0x100; // ED
    if (!cpu.setControlRegisters(c)) expect(name, "setControlRegisters", false);
    mem.failKind = 'r';
    mem.failAddr = data;
    if (!stepToHandler(3)) {
        expect(name, "no fault", false);
    } else if (const uint32_t f = inHandler(name, 2, 0xb)) {
        mem.put(f + 0x0c, 2, 0x7405);
        mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_RC);
        cpu.step(); // MOVES: the long word in the data cache
        check(name, "D7 (MOVES)", regs().d[7], 0x74017602);
        mem.put(p + 4, 2, 0x7609);
        cpu.step(); // RTE
        for (int i = 0; i < 3 && regs().pc < p + 6; i++) cpu.step();
        r = regs();
        check(name, "PC", r.pc, p + 6);
        check(name, "D2 (image)", r.d[2], 5);
        check(name, "D3 (from the bus)", r.d[3], 9);
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect(name, "setModel back", false);
}

// $A of a next opcode whose fetch failed; the handler removes the cause and clears FC and RC, with the image of stage
// C (+$0C) the same as the words of the program there (both words around the stacked PC are the same instruction, so
// whichever word stage C names, the result is the same): the program goes on as without the fault
void testAImageCleared() {
    const char* name = "$A, the handler clears FC and RC";
    fill();
    const uint16_t code[] = {0x7203, 0x5481, 0x5281, 0x5281, NOP}; // MOVEQ #3,D1; ADDQ.L #2,D1; ADDQ.L #1,D1 x 2
    start(code, 5, 0x2700);
    mem.badCode = CODE + 4;
    if (!expect(name, "no fault", stepToHandler(4))) return;
    const uint32_t f = inHandler(name, 2, 0xa);
    if (!f) return;
    mem.badCode = 0;
    mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~(S_FC | S_RC));
    mem.put(f + 0x0c, 2, 0x5281);
    cpu.step(); // RTE
    for (int i = 0; i < 3 && regs().pc < CODE + 8; i++) cpu.step();
    const m68k::Registers r = regs();
    check(name, "PC", r.pc, CODE + 8);
    check(name, "D1", r.d[1], 7);
    check(name, "SSP", r.ssp, SSP);
}

// The words of a program behind a fault whose frame has images: MOVEQ #1,D2 to D5 at w, w + 2, ... (4 of them); the
// images of the first two, if given, are MOVEQ #5. The long word at bad cannot be read (0: none). In the handler: RTE
// and the words, the CPU's state saved and loaded, or the model changed, after each step. A word with an image is good
// although its long word cannot be read, and the other word of that is not: $A when it is next ($B on the 68030, at
// 4n + 2). Then the cause is removed, and the rest runs
void runWords(const char* name, uint32_t w, bool c, bool b, uint32_t bad, bool change) {
    static m68k::CpuState s;
    int first = 4; // the first word that cannot be had
    for (int k = 3; k >= 0; k--)
        if (bad && ((w + 2 * (uint32_t)k) & ~3u) == bad && !(k == 0 && c) && !(k == 1 && b)) first = k;
    mem.badCode = bad;
    cpu.step(); // RTE
    for (int part = 0; part < 2; part++) {
        for (int n = 0; n < 8 && regs().pc != handler(2) && regs().pc != w + 8 && !cpu.halted(); n++) {
            if (change) {
                const m68k::Model next[] = {m68k::Model::M68EC020, m68k::Model::M68030, m68k::Model::M68020};
                if (m68k::Cpu::modelAvailable(next[n % 3])) expect(name, "setModel()", cpu.setModel(next[n % 3]));
            } else {
                cpu.saveState(s);
                expect(name, "loadState()", cpu.loadState(s));
            }
            cpu.step();
        }
        if (first == 4 || part) break;
        const uint32_t failed = w + 2 * (uint32_t)first;
        const uint32_t f = inHandler(name, 2, cpu.model() == m68k::Model::M68030 && (failed & 2) ? 0xb : 0xa);
        if (!f) return;
        check(name, "stacked PC of the second fault", mem.get(f + 2, 4), failed);
        mem.badCode = 0;
        cpu.step(); // RTE
    }
    const m68k::Registers r = regs();
    check(name, "PC at the end", r.pc, w + 8);
    for (int k = 0; k < 4; k++) {
        char what[32];
        snprintf(what, sizeof what, "D%d (word %d)", 2 + k, k);
        check(name, what, r.d[2 + k], k < first && ((k == 0 && c) || (k == 1 && b)) ? 5 : 1);
    }
    check(name, "SSP", r.ssp, SSP);
}

// The handler of a bus error gives images for stage C and stage B or not, clearing RC and RB for them: RTE goes by RC
// and RB, not by FC and FB (UM30 8-28, 8-29). Each long word of the next program words readable or not. Frames: $A of
// an opcode whose fetch failed (stage C is the word at PC + 2); $B of MOVE.L (A0),D1 and of TAS (A0), the access left
// to RTE or done by the handler (stage C is the next opcode); $B of an interrupt whose frame cannot be written
void testImages() {
    enum { A_FRAME, MOVE, MOVE_DONE, TAS, TAS_DONE, INTERRUPT, FRAMES };
    const char* names[] = {"$A", "$B of MOVE", "$B of MOVE, read by the handler", "$B of TAS",
                           "$B of TAS, done by the handler", "$B of an interrupt"};
    for (int i = 0; i < 2 * FRAMES * 96 * 4; i++) {
        const int frame = i / (96 * 4) % FRAMES, where = i / 4 % 3, bits = i / 12 % 32;
        const bool c = i & 1, b = i & 2, odd = bits & 1, super = bits & 2, m030 = bits & 4;
        const bool change = i >= FRAMES * 96 * 4;
        const uint16_t faults = (uint16_t)((bits & 8 ? S_FC : 0) | (bits & 16 ? S_FB : 0));
        if (!cpu.setModel(m030 ? m68k::Model::M68030 : m68k::Model::M68020)) continue; // not in this build
        // The 68030 has $B there, with the opcode as stage C: testOpcodeImages() in m68030/fault_recovery_test
        if (frame == A_FRAME && odd && m030) continue;
        const uint32_t p = CODE + (odd ? 10 : 8), w = p + 2; // the instruction, and the words behind it
        const uint32_t bad = where == 0 ? 0 : (where == 1 ? w : w + 2) & ~3u;
        if (bad == (p & ~3u) && (frame == A_FRAME || frame == INTERRUPT)) continue; // RTE fetches the word at p there
        char name[160];
        snprintf(name, sizeof name, "%s, 4n+%d, 680%d0, %s, RC %d, RB %d, FC FB %x, unreadable %x%s", names[frame],
                 odd ? 2 : 0, m030 ? 3 : 2, super ? "supervisor" : "user", !c, !b, faults >> 14, (unsigned)bad,
                 change ? ", setModel()" : "");
        fill();
        const uint16_t code[] = {(uint16_t)(0x6000 | (p - CODE - 2))}; // BRA.B p
        start(code, 1, super ? 0x2000 : 0x0000);
        const bool move = frame == MOVE || frame == MOVE_DONE, tas = frame == TAS || frame == TAS_DONE;
        const uint16_t op = move ? 0x2210 : tas ? 0x4ad0 : NOP;
        mem.put(p, 2, op);
        for (uint32_t k = 0; k < 4; k++) mem.put(w + 2 * k, 2, 0x7401 + 0x200 * k);
        mem.put(DATA, 4, 0x05112233);
        if (frame == A_FRAME) {
            mem.badCode = p & ~3u;
        } else {
            cpu.step(); // BRA
            mem.failKind = frame == INTERRUPT ? 'w' : 'r';
            mem.failAddr = frame == INTERRUPT ? SSP - 2 : DATA;
            if (frame == INTERRUPT) cpu.setIPL(3);
        }
        const bool found = stepToHandler(3);
        cpu.setIPL(0);
        if (!expect(name, "no fault", found)) continue;
        const uint32_t f = inHandler(name, 2, frame == A_FRAME ? 0xa : 0xb);
        if (!f) continue;
        uint16_t ssw = (uint16_t)(mem.get(f + 0x0a, 2) & ~(S_FC | S_FB | S_RC | S_RB));
        ssw |= (uint16_t)(faults | (c ? 0 : S_RC) | (b ? 0 : S_RB));
        if (frame == MOVE_DONE || frame == TAS_DONE) ssw &= (uint16_t)~S_DF;
        if (frame == MOVE_DONE) mem.put(f + 0x2c, 4, 0x05112233);
        if (frame == TAS_DONE) mem.put(DATA, 1, 0x85);
        mem.put(f + 0x0a, 2, ssw);
        mem.put(f + 0x0c, 4, 0x74057605);
        // (a change of model empties the holding register, where stage B is after RTE to the instruction at p: README)
        const bool lost = change && (frame == A_FRAME || frame == INTERRUPT);
        runWords(name, w, c, b && !lost, bad, change);
        check(name, "D1", regs().d[1], move ? 0x05112233 : 0x11223344);
        check(name, "memory", mem.get(DATA, 4), tas ? 0x85112233 : 0x05112233);
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect("images", "setModel back", false);
}

// setRegisters() with the registers of getRegisters(), while the next word could not be fetched: its fault comes, as
// without it. With another S bit or another PC the registers say what runs, and the mark is gone
void testRegistersWithMark() {
    for (int i = 0; i < 6; i++) {
        const bool m68030 = i & 1;
        const int change = i / 2; // 0: nothing, 1: S, 2: the PC and the words
        if (m68030 && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        const char* const names[] = {"the same registers", "S cleared", "another PC"};
        char name[96];
        snprintf(name, sizeof name, "setRegisters() with a failed fetch, 680%d0, %s", 2 + m68030, names[change]);
        fill();
        const uint16_t code[] = {NOP, NOP, 0x7401, 0x7602, NOP}; // MOVEQ #1,D2; MOVEQ #2,D3
        start(code, 5, 0x2700);
        mem.badCode = CODE + 4;
        cpu.step(); // NOP
        m68k::CpuState s;
        cpu.saveState(s);
        check(name, "the long word at CODE + 4 failed", s.failedFetch & ~3u, CODE + 4);
        const uint32_t mark = s.failedFetch;
        m68k::Registers r = regs();
        if (change == 1) r.sr = 0x0700;
        if (change == 2) {
            r.pc = CODE + 6;
            r.prefetch[0] = 0x7602;
            r.prefetch[1] = NOP;
        }
        cpu.setRegisters(r);
        cpu.saveState(s);
        check(name, "failedFetch after setRegisters()", s.failedFetch, change ? 0 : mark);
        if (change) continue;
        cpu.step(); // NOP
        if (regs().pc != handler(2)) cpu.step();
        const uint32_t f = inHandler(name, 2, 0xa);
        if (!f) continue;
        check(name, "stacked PC", mem.get(f + 2, 4), CODE + 4);
        mem.badCode = 0;
        cpu.step(); // RTE
        cpu.step();
        cpu.step();
        check(name, "D2", regs().d[2], 1);
        check(name, "D3", regs().d[3], 2);
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect("setRegisters() with a failed fetch", "setModel back", false);
}

// The values that RTE of $B takes from the frame, with bits above the size of the operand that a handler has set: only
// the operand's bytes count. The frame is that of MOVE.L (A0),D1; the handler puts another instruction in it
void testValuesCutToSize() {
    const struct {
        const char* name;
        uint16_t op, ext;
        bool log;       // the value is a completed operand in the log (+$38), else in the input buffer (+$2C), DF clear
        uint32_t value;
        uint32_t d1;    // D1 after it ($11223344 before)
        int vector;     // or this exception
        uint32_t part;  // +$30: the first byte, read before the fault, if not 0; the buffer has the second one
    } cases[] = {
        {"DIVU.W (A0),D1, input buffer", 0x82d0, NOP, false, 0x00010000, 0, 5, 0},
        {"DIVU.W (A0),D1, first byte", 0x82d0, NOP, false, 0, 0, 5, 0x0100},
        {"DIVS.W (A0),D1, input buffer", 0x83d0, NOP, false, 0x00010000, 0, 5, 0},
        {"DIVU.W (A0),D1, log", 0x82d0, NOP, true, 0x00010000, 0, 5, 0},
        {"MOVE.B (A0),D1, input buffer", 0x1210, NOP, false, 0xaabbccdd, 0x112233dd, 0, 0},
        {"MOVE.W (A0),D1, log", 0x3210, NOP, true, 0xaabbccdd, 0x1122ccdd, 0, 0},
        {"MOVE.L (A0),D1, log", 0x2210, NOP, true, 0xaabbccdd, 0xaabbccdd, 0, 0},
        {"CAS.B D1,D2,(A0), log", 0x0ad0, 0x0081, true, 0xaabbccdd, 0x112233dd, 0, 0},
        {"CAS.W D1,D2,(A0), log", 0x0cd0, 0x0081, true, 0xaabbccdd, 0x1122ccdd, 0, 0},
    };
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        for (const auto& c : cases) {
            char name[96];
            snprintf(name, sizeof name, "$B with bits above the size, 680%d0, %s", 2 + model, c.name);
            fill();
            const uint16_t code[] = {0x2210, c.ext};
            start(code, 2, 0x2700);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            mem.put(CODE, 2, c.op);
            mem.put(f + 0x1e, 2, c.op);
            if (c.log) {
                mem.put(f + 0x08, 2, mem.get(f + 0x08, 2) & ~8u); // no faulted operand
                mem.put(f + 0x28, 2, 0x0101);                     // one long word in the log, one operand completed
                mem.put(f + 0x38, 4, c.value);
            } else {
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_DF);
                mem.put(f + 0x2a, 2, (c.op == 0x1210 ? 0x10u : 0x20u) | (c.part ? 1 : 0)); // the size, the bytes done
                mem.put(f + 0x30, 4, c.part);
                mem.put(f + 0x2c, 4, c.value);
            }
            cpu.step(); // RTE, and the instruction
            if (c.vector) {
                check(name, "PC", regs().pc, handler(c.vector));
                continue;
            }
            check(name, "PC", regs().pc, c.ext == NOP ? CODE + 2 : CODE + 4);
            check(name, "D1", regs().d[1], c.d1);
        }
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect("$B with bits above the size", "setModel back", false);
}

// The handler changes the data output buffer (+$18) and leaves DF set: the write made again sends the buffer, not the
// value that the instruction has: RTE runs the faulted access again (UM30 8-29, 8-31). UM30 8-30 tells the handler not
// to change this buffer, so what a changed one does is a choice (README). Only the bytes still to do are there,
// right-justified; what is above them does not count. A register that the handler changes does not change that write.
// The write may fail again, on its next bus cycle: the new frame has the rest of the changed buffer
void testOutputBufferChanged() {
    const struct {
        const char* name;
        uint16_t op, ext;
        int width;
        uint32_t addr; // the operand's address, A0 (A0 - 4 is its place for -(A0))
        int size, done;
        int again; // the bytes done at the second fault (0: none)
        uint32_t cacr; // 68030
    } cases[] = {
        {"MOVE.B D1,(A0)", 0x1081, NOP, 32, DATA, 1, 0, 0, 0},
        {"MOVE.W D1,(A0)", 0x3081, NOP, 32, DATA, 2, 0, 0, 0},
        {"MOVE.L D1,(A0)", 0x2081, NOP, 32, DATA, 4, 0, 0, 0},
        {"MOVE.L D1,(A0), data cache", 0x2081, NOP, 32, DATA + 0x40, 4, 0, 0, 0x100},
        {"MOVE.L D1,-(A0)", 0x2101, NOP, 32, DATA, 4, 0, 0, 0},
        {"MOVE.W D1,(A0) at 4n+3", 0x3081, NOP, 32, DATA + 3, 2, 0, 1, 0},
        {"MOVE.W D1,(A0) at 4n+3, second cycle", 0x3081, NOP, 32, DATA + 3, 2, 1, 0, 0},
        {"MOVE.L D1,(A0) at 4n+1", 0x2081, NOP, 32, DATA + 1, 4, 0, 3, 0},
        {"MOVE.L D1,(A0) at 4n+1, second cycle", 0x2081, NOP, 32, DATA + 1, 4, 3, 0, 0},
        {"MOVE.L D1,(A0) at 4n+2, second cycle", 0x2081, NOP, 32, DATA + 2, 4, 2, 0, 0},
        {"MOVE.L D1,(A0) at 4n+3, second cycle", 0x2081, NOP, 32, DATA + 3, 4, 1, 0, 0},
        {"MOVE.L D1,(A0) at 4n+1, second cycle, data cache", 0x2081, NOP, 32, DATA + 0x41, 4, 3, 0, 0x100},
        {"MOVE.L D1,(A0) at 4n+3, second cycle, data cache", 0x2081, NOP, 32, DATA + 0x43, 4, 1, 0, 0x100},
        {"MOVE.L D1,(A0), 16-bit port, both cycles", 0x2081, NOP, 16, DATA, 4, 0, 2, 0},
        {"MOVE.L D1,(A0) at 4n+1, 16-bit port, cycles 2 and 3", 0x2081, NOP, 16, DATA + 1, 4, 1, 3, 0},
        {"MOVE.L D1,(A0), 8-bit port, bytes 2 and 3", 0x2081, NOP, 8, DATA, 4, 1, 2, 0},
        {"MOVE.L D1,(A0), 8-bit port, bytes 2 and 4", 0x2081, NOP, 8, DATA, 4, 1, 3, 0},
        {"MOVES.W D1,(A0)", 0x0e50, 0x1800, 32, DATA, 2, 0, 0, 0},
        {"MOVES.L D1,(A0) at 4n+1, second cycle", 0x0e90, 0x1800, 32, DATA + 1, 4, 3, 0, 0},
    };
    // (Data cache: not at DATA, whose line the vector at 8 replaces)
    const uint32_t kOld = 0x11223344, kNew = 0xa5b6c7d8; // D1, and what the handler puts into the buffer
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        for (const auto& c : cases) {
            for (int change = 0; change < 2; change++) { // 0: the handler changes only D1
                char name[128];
                snprintf(name, sizeof name, "680%d0, +$18 %s, %s", 2 + model, change ? "changed" : "kept", c.name);
                fill();
                mem.width = c.width;
                const uint32_t at = c.op == 0x2101 ? c.addr - 4 : c.addr;
                mem.put(at - 4, 4, 0x5a5a5a5a);
                mem.put(at, 4, 0x5a5a5a5a);
                mem.put(at + 4, 4, 0x5a5a5a5a);
                // The handler changes the buffer itself, as its frame can be in the data cache: MOVE.L D7,$18(A7)
                if (change) {
                    mem.put(handler(2), 4, 0x2f470018);
                    mem.put(handler(2) + 4, 2, RTE);
                }
                const bool ext = c.ext != NOP;
                const uint16_t code[] = {0x2410, c.op, c.ext, NOP}; // MOVE.L (A0),D2: into the data cache
                start(code, 4, 0x2700);
                m68k::Registers r = regs();
                r.a[0] = c.addr;
                r.d[7] = kNew;
                m68k::ControlRegisters cr;
                cpu.getControlRegisters(cr);
                cr.dfc = 5;
                cr.cacr = model ? c.cacr : 0;
                if (!cpu.setControlRegisters(cr)) expect(name, "setControlRegisters() refused", false);
                r.ssp = SSP;
                cpu.setRegisters(r);
                cpu.step();
                mem.failKind = 'w';
                mem.failAddr = at + (uint32_t)c.done;
                cpu.step();
                uint32_t f = inHandler(name, 2, 0xb);
                if (!f) continue;
                const int rest = c.size - c.done;
                const uint32_t mask = rest == 4 ? 0xffffffff : (1u << (8 * rest)) - 1;
                const uint32_t all = c.size == 4 ? 0xffffffff : (1u << (8 * c.size)) - 1;
                check(name, "+$18 in the frame", mem.get(f + 0x18, 4), kOld & mask);
                if (change) {
                    cpu.step();
                    check(name, "+$18 as changed", mem.get(f + 0x18, 4), kNew);
                    mem.put(handler(2), 2, RTE); // for a second fault
                }
                r = regs();
                r.d[1] = 0x99999999;
                cpu.setRegisters(r);
                const uint32_t want = change ? (kOld & all & ~mask) | (kNew & mask) : kOld & all;
                mem.count = 0;
                if (c.again) {
                    mem.failKind = 'w';
                    mem.failAddr = at + (uint32_t)c.again;
                    cpu.step(); // RTE: the write fails on a later bus cycle
                    f = inHandler(name, 2, 0xb);
                    if (!f) continue;
                    const int left = c.size - c.again;
                    check(name, "second frame: fault address", mem.get(f + 0x10, 4), at + (uint32_t)c.again);
                    check(name, "second frame: +$18", mem.get(f + 0x18, 4), want & ((1u << (8 * left)) - 1));
                }
                cpu.step(); // RTE
                check(name, "PC after RTE", regs().pc, CODE + (ext ? 6 : 4));
                check(name, "SSP after RTE", regs().ssp, SSP);
                check(name, "D1 after RTE", regs().d[1], 0x99999999);
                check(name, "memory after RTE", mem.get(at, c.size), want);
                check(name, "the byte before", mem.get(at - 1, 1), 0x5a);
                check(name, "the byte after", mem.get(at + (uint32_t)c.size, 1), 0x5a);
                check(name, "bytes written by RTE", (unsigned long)completed('w', at, 4), (unsigned long)rest);
                if (c.op == 0x2081) { // read again, from the data cache if it is on
                    mem.put(CODE + 4, 2, 0x2610); // MOVE.L (A0),D3
                    r = regs();
                    r.prefetch[0] = 0x2610;
                    cpu.setRegisters(r);
                    mem.count = 0;
                    cpu.step();
                    check(name, "read again", regs().d[3], want);
                    check(name, "bytes read on the bus", (unsigned long)completed('r', at, 4), model && c.cacr ? 0 : 4);
                }
            }
        }

        // MOVEM.L D0-D3,(A0), a fault on D2: its buffer changed, the other registers as they are
        {
            const char* name = model ? "68030, +$18 changed, MOVEM.L" : "68020, +$18 changed, MOVEM.L";
            fill();
            const uint16_t code[] = {0x48d0, 0x000f};
            start(code, 2, 0x2700);
            mem.failKind = 'w';
            mem.failAddr = DATA + 8;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (f) {
                check(name, "+$18 in the frame", mem.get(f + 0x18, 4), 0x02020202);
                mem.put(f + 0x18, 4, kNew);
                mem.count = 0;
                cpu.step();
                check(name, "PC", regs().pc, CODE + 4);
                check(name, "D0", mem.get(DATA, 4), 0);
                check(name, "D1", mem.get(DATA + 4, 4), kOld);
                check(name, "D2", mem.get(DATA + 8, 4), kNew);
                check(name, "D3", mem.get(DATA + 12, 4), 0x03030303);
                check(name, "bytes written by RTE", (unsigned long)completed('w', DATA, 16), 8);
            }
        }

        // The run by RTE fails on the extension word, before it comes to the write: the new frame keeps the changed
        // buffer, and the write made at last sends it
        {
            const char* name =
                model ? "68030, +$18 changed, then a fetch fault" : "68020, +$18 changed, then a fetch fault";
            fill();
            const uint16_t code[] = {NOP, 0x2141, 0x0010}; // MOVE.L D1,16(A0), the extension word at 4n
            start(code, 3, 0x2700);
            cpu.step();
            mem.failKind = 'w';
            mem.failAddr = DATA + 16;
            cpu.step();
            uint32_t f = inHandler(name, 2, 0xb);
            if (f) {
                mem.put(f + 0x18, 4, kNew);
                mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) | S_RC); // stage C from memory, not from its image
                mem.badCode = CODE + 4;
                cpu.step();
                f = inHandler(name, 2, 0xb);
                mem.badCode = 0;
            }
            if (f) {
                check(name, "+$18 in the second frame", mem.get(f + 0x18, 4), kNew);
                cpu.step();
                check(name, "PC", regs().pc, CODE + 6);
                check(name, "memory", mem.get(DATA + 16, 4), kNew);
            }
        }

        // MOVES to CPU space: one call with the whole operand
        {
            const char* name =
                model ? "68030, +$18 changed, MOVES, CPU space" : "68020, +$18 changed, MOVES, CPU space";
            fill();
            const uint16_t code[] = {0x0e90, 0x1800};
            start(code, 2, 0x2700);
            m68k::ControlRegisters cr;
            cpu.getControlRegisters(cr);
            cr.dfc = 7;
            if (!cpu.setControlRegisters(cr)) expect(name, "setControlRegisters() refused", false);
            mem.cpuFails = 1;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (f) {
                mem.put(f + 0x18, 4, kNew);
                cpu.step();
                check(name, "PC", regs().pc, CODE + 4);
                check(name, "the value", mem.cpuValue, kNew);
            }
        }

        // TAS, CAS.L and CAS2.L with DF set: the whole sequence runs again (UM 6-26), so the fault address and the
        // buffer of the frame have no effect (a choice, README)
        const struct {
            const char* name;
            uint16_t code[3];
            int words;
            uint32_t want;
        } locked[] = {
            {"TAS (A0)", {0x4ad0, NOP, NOP}, 1, 0x80000000},
            {"CAS.L D0,D1,(A0)", {0x0ed0, 0x0040, NOP}, 2, kOld},
            {"CAS2.L D0:D0,D1:D1,(A0):(A0)", {0x0efc, 0x8040, 0x8040}, 3, kOld},
        };
        for (const auto& c : locked) {
            for (int write = 0; write < 2; write++) {
                char name[128];
                snprintf(name, sizeof name, "680%d0, +$10 and +$18 changed, %s, %s", 2 + model, c.name,
                         write ? "write" : "read");
                fill();
                mem.put(DATA, 4, 0);
                mem.put(DATA + 0x100, 4, 0);
                start(c.code, c.words, 0x2700);
                mem.failKind = write ? 'w' : 'r';
                mem.failAddr = DATA;
                cpu.step();
                const uint32_t f = inHandler(name, 2, 0xb);
                if (!f) continue;
                mem.put(f + 0x10, 4, DATA + 0x100);
                mem.put(f + 0x18, 4, kNew);
                cpu.step();
                check(name, "PC", regs().pc, CODE + 2 * (uint32_t)c.words);
                check(name, "the operand", mem.get(DATA, 4), c.want);
                check(name, "memory at the changed address", mem.get(DATA + 0x100, 4), 0);
            }
        }
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect("+$18 changed", "setModel back", false);
}

// A bit field whose offset and width are in D3 and D2, and a handler that changes them, to a field of fewer or more
// bytes and at another place: RTE goes on with the field of the first run. The end is that of a run without a fault:
// memory, D1, the condition codes, and every byte on the bus once (but in the long word of the fault: a bus cycle of
// three bytes is two calls, and both are made again)
void testBitFieldRegistersChanged() {
    const struct {
        const char* name;
        uint16_t op, ext;
        bool writes;
        bool indirect; // the longest log: the pointer, the offset, the width and two reads (on an 8-bit port)
    } ops[] = {
        {"BFEXTU (A0){D3:D2},D1", 0xe9d0, 0x18e2, false, false},
        {"BFEXTS (A0){D3:D2},D1", 0xebd0, 0x18e2, false, false},
        {"BFFFO (A0){D3:D2},D1", 0xedd0, 0x18e2, false, false},
        {"BFCHG (A0){D3:D2}", 0xead0, 0x08e2, true, false},
        {"BFCLR (A0){D3:D2}", 0xecd0, 0x08e2, true, false},
        {"BFSET (A0){D3:D2}", 0xeed0, 0x08e2, true, false},
        {"BFINS D1,(A0){D3:D2}", 0xefd0, 0x18e2, true, false},
        {"BFFFO ([$20,A0],$10){D3:D2},D1", 0xedf0, 0x18e2, false, true},
        {"BFINS D1,([$20,A0],$10){D3:D2}", 0xeff0, 0x18e2, true, true},
    };
    const uint32_t widths[] = {4, 10, 18, 26, 32}, offsets[] = {1, 7, 13, (uint32_t)-3};
    const uint32_t LOW = DATA - 8;
    int faults = 0, second = 0;
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        fill();
        for (const auto& c : ops) {
            for (int k = 0; k < 5 * 5 * 4 * 4 * 2; k++) {
                const uint32_t w0 = widths[k % 5], w1 = widths[k / 5 % 5], o0 = offsets[k / 25 % 4];
                const uint32_t base = DATA + (uint32_t)(k / 100 % 4), o1 = k / 400 ? offsets[(k / 25 + 1) % 4] : o0;
                if (w0 == w1 && o0 == o1) continue;
                char name[128];
                snprintf(name, sizeof name, "680%d0, %s at %x, D2 %u to %u, D3 %d to %d", 2 + model, c.name,
                         (unsigned)base, (unsigned)w0, (unsigned)w1, (int)o0, (int)o1);
                const uint16_t code[] = {c.op, c.ext, (uint16_t)(c.indirect ? 0x0162 : NOP),
                                         (uint16_t)(c.indirect ? 0x0020 : NOP), (uint16_t)(c.indirect ? 0x0010 : NOP)};
                const uint32_t next = CODE + (c.indirect ? 10 : 4), pointer = DATA + 0x200;
                auto set = [&]() { // (not fill(): it is slow, and nothing else changes)
                    mem.failKind = 0;
                    for (uint32_t i = 0; i < 24; i++) mem.put(LOW + i, 1, 0x35 + 0x4b * i);
                    start(code, 5, 0x2700);
                    mem.width = c.indirect ? 8 : 32;
                    mem.put(pointer, 4, base - 0x10);
                    m68k::Registers r = regs();
                    r.a[0] = c.indirect ? pointer - 0x20 : base;
                    r.d[2] = w0;
                    r.d[3] = o0;
                    cpu.setRegisters(r);
                };
                set();
                cpu.step();
                const m68k::Registers want = regs();
                uint8_t memory[24];
                for (uint32_t i = 0; i < 24; i++) memory[i] = mem.at(LOW + i);
                int moved[2][24];
                for (uint32_t i = 0; i < 24; i++) {
                    moved[0][i] = completed('r', LOW + i, 1);
                    moved[1][i] = completed('w', LOW + i, 1);
                }
                uint32_t last = 0;
                for (uint32_t i = 0; i < 24; i++)
                    if (moved[0][i]) last = i;
                for (uint32_t b = 0; b < 24; b++) {
                    for (int write = 0; write <= (c.writes ? 1 : 0); write++) {
                        for (int again = 0; again < 2; again++) {
                            if (!moved[write][b] || (again && (b | 3) >= last)) continue;
                            set();
                            mem.failKind = write ? 'w' : 'r';
                            mem.failAddr = LOW + b;
                            cpu.step();
                            if (!inHandler(name, 2, 0xb)) continue;
                            faults++;
                            m68k::Registers r = regs();
                            r.d[2] = w1;
                            r.d[3] = o1;
                            cpu.setRegisters(r);
                            if (again) { // a second fault, in the last byte
                                mem.failKind = write ? 'w' : 'r';
                                mem.failAddr = LOW + last;
                                cpu.step();
                                if (!inHandler(name, 2, 0xb)) continue;
                                second++;
                            }
                            cpu.step(); // RTE
                            r = regs();
                            bool ok = check(name, "PC after RTE", r.pc, next) &&
                                      check(name, "SR after RTE", r.sr, want.sr) &&
                                      check(name, "D1 after RTE", r.d[1], want.d[1]);
                            for (uint32_t i = 0; ok && i < 24; i++) {
                                ok = check(name, "memory", mem.at(LOW + i), memory[i]);
                                for (int d = 0; ok && d < 2; d++) {
                                    int got = completed(d ? 'w' : 'r', LOW + i, 1);
                                    if (d == write && (((i ^ b) & ~3u) == 0 || (again && ((i ^ last) & ~3u) == 0)))
                                        got = got != 0; // the long word of a fault
                                    ok = check(name, d ? "times a byte is written" : "times a byte is read",
                                               (unsigned long)got, (unsigned long)moved[d][i]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    // The two registers as they are in the log (+$38 the offset, +$3C the width) changed to any value, and the log cut
    // short: the result is not defined, but step() returns after a limited number of calls, in a valid state
    const uint32_t values[] = {0, 1, 31, 32, 33, 0x7fffffff, 0x80000000, 0x80000001, 0xffffffff, 0x12345678};
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue;
        for (int k = 0; k < 10 * 10 * 5 * 2 * 3; k++) {
            const char* name = "bit field, the registers in the log changed";
            const uint16_t ops2[] = {0xe9d0, 0xebd0, 0xedd0, 0xecd0, 0xefd0};
            const uint16_t op = ops2[k / 100 % 5];
            const bool write = k / 500 % 2 && op != 0xe9d0 && op != 0xebd0 && op != 0xedd0;
            const uint16_t code[] = {op, 0x18e2, NOP, NOP};
            mem.failKind = 0;
            start(code, 4, 0x2700);
            mem.width = 32;
            m68k::Registers r = regs();
            r.d[2] = 32;
            r.d[3] = 1;
            cpu.setRegisters(r);
            mem.failKind = write ? 'w' : 'r';
            mem.failAddr = DATA + 4;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            check(name, "the offset in the log", mem.get(f + 0x38, 4), 1);
            check(name, "the width in the log", mem.get(f + 0x3c, 4), 32);
            mem.put(f + 0x38, 4, values[k % 10]);
            mem.put(f + 0x3c, 4, values[k / 10 % 10]);
            if (k / 1000) mem.put(f + 0x28, 1, (uint32_t)(k / 1000 - 1)); // no log, or only the offset
            mem.calls = 0;
            mem.maxCalls = 200;
            if (setjmp(mem.out_)) {
                expect(name, "step() makes no end", false);
                mem.maxCalls = 0;
                break;
            }
            cpu.step();
            mem.maxCalls = 0;
            r = regs();
            expect(name, "halted, or an odd PC", !cpu.halted() && !(r.pc & 1));
            check(name, "SSP", r.ssp, SSP);
            fill();
        }
    }
    printf("bit fields with changed registers: %d faults, %d of them with a second one\n", faults, second);
    expect("bit fields with changed registers", "too few faults", faults > 10000 && second > 1000);
    if (!cpu.setModel(m68k::Model::M68020)) expect("bit fields", "setModel back", false);
}

// RTE of a $B frame whose instruction address (+$14) a handler has made odd, and of frames with random changes, also at
// an odd SSP and with a frame in the log: step() returns, whatever the frame is, after a limited number of calls
void testAnyFrameReturns() {
    const char* name = "RTE of any $B frame";
    uint32_t x = 2463534242u;
    auto rnd = [&]() { x ^= x << 13, x ^= x >> 17, x ^= x << 5; return x >> 3; };
    const int RANDOM = 200000;
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        const uint16_t ops[] = {0x2210, 0x2081, 0x4ad0, 0x4cd0, 0x4e73, 0x4e40, 0x44c0, 0x48e7};
        for (int i = 0; i < 4 + RANDOM; i++) {
            if (i % 1000 == 0 || i == 4) fill();
            for (uint32_t v = 2; v < 48; v++) { // the instruction before may have written there
                mem.put(4 * v, 4, handler((int)v));
                mem.put(handler((int)v), 2, RTE);
            }
            const uint16_t op = i < 4 ? 0x2210 : ops[rnd() % 8];
            const uint16_t code[] = {0x2210, 0x00ff, NOP};
            start(code, 3, 0x2700);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            cpu.step();
            uint32_t f = inHandler(name, 2, 0xb);
            if (!f) return;
            mem.put(f + 0x1e, 2, op); // the instruction that runs again
            if (i < 4) {
                mem.put(f + 0x14, 4, 0x000b);
                mem.put(f + 0x0a, 2, (uint32_t)i << 12);
            } else {
                for (int k = 1 + (int)(rnd() % 8); k; k--) {
                    const uint32_t o = (rnd() % 46) * 2;
                    if (o == 0x06 || o == 0x36) continue; // the format, the version
                    const uint32_t v = rnd();
                    mem.put(f + o, 2, v & 0x10000 ? v : v & 0x20000 ? v & 15 : mem.get(f + o, 2) ^ 1u << (v & 15));
                }
                if (rnd() % 4 == 0) { // a nested frame in the log
                    mem.put(f + 0x28, 2, 0x0303);
                    mem.put(f + 0x38, 4, 0x27000000);
                    mem.put(f + 0x3c, 4, 0x1000b008);
                }
                if (rnd() % 4 == 0) {
                    f -= 3;
                    for (uint32_t b = 0; b < 92; b++) mem.at(f + b) = mem.at(f + 3 + b);
                }
            }
            m68k::Registers r = regs();
            r.ssp = f;
            cpu.setRegisters(r);
            mem.badCode = rnd() % 4 == 0 ? CODE + 4 * (rnd() % 3) : 0;
            mem.calls = 0;
            mem.maxCalls = 5000;
            if (setjmp(mem.out_) == 0) {
                cpu.step();
            } else {
                printf("  %s: case %d, op %04x: step() does not end\n", name, i, op);
                failures++;
                mem.maxCalls = 0;
                return;
            }
            mem.maxCalls = 0;
            mem.badCode = 0;
            if (cpu.halted()) cpu.reset();
        }
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect(name, "setModel back", false);
}

// Every opcode, with each long word of its stream unreadable for good: step() returns. A failed fetch runs the
// instruction again from its start, and each time one word more must be known as failed
void testStepReturns() {
    const char* name = "an instruction with a long word that can never be read";
    const uint16_t ext[][5] = {{0x0010, 0x0020, 0x0030, 0x0040, 0x0050}, {0x0933, 0x0000, 0x8000, 0x0000, 0x0010}};
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        fill();
        const m68k::Registers r0 = regs();
        for (uint32_t op = 0; op < 0x10000; op++) {
            for (int i = 0; i < 16; i++) {
                const uint32_t pc = CODE + (i & 1 ? 2 : 0);
                cpu.reset();
                m68k::Registers r = r0;
                for (uint32_t& d : r.d) d = 4;
                for (uint32_t& x : r.a) x = DATA;
                r.sr = i & 8 ? 0xa700 : 0x2700;
                r.usp = DATA + 0x100;
                r.ssp = SSP;
                r.pc = pc;
                r.prefetch[0] = (uint16_t)op;
                r.prefetch[1] = ext[i >> 3][0];
                for (uint32_t n = 0; n < 5; n++) mem.put(pc + 2 + 2 * n, 2, ext[i >> 3][n]);
                cpu.setRegisters(r);
                mem.badCode = CODE + 4 * (uint32_t)((i >> 1) & 3);
                mem.count = 0;
                mem.guard = 2000; // bus cycles
                cpu.step();
                if (mem.guard == 0) {
                    printf("  %s: %04x at %x, bad %x: step() does not end\n", name, op, pc, mem.badCode);
                    failures++;
                    mem.guard = -1;
                    if (failures > 20) return;
                }
            }
        }
        mem.guard = -1;
        // MOVE D0,CCR at 4n + 2 reads the words after it again: the first one is not in the pipe any more, so both
        // words of the long word are marked at once
        fill();
        const uint16_t code[] = {0x6000, 0x44c0}; // (a word before it)
        start(code, 2, 0x2700);
        m68k::Registers r = regs();
        r.pc = CODE + 2;
        r.prefetch[0] = 0x44c0;
        r.prefetch[1] = NOP;
        cpu.setRegisters(r);
        mem.badCode = CODE + 4;
        mem.count = 0;
        cpu.step();
        int reads = 0;
        for (int i = 0; i < mem.count; i++) reads += mem.log[i].addr == CODE + 4;
        check("MOVE D0,CCR, the long word after it unreadable", "reads of it", (unsigned long)reads, 1);
        if (regs().pc != handler(2)) cpu.step();
        if (const uint32_t f = inHandler("MOVE D0,CCR, the long word after it unreadable", 2, 0xa))
            check("MOVE D0,CCR, the long word after it unreadable", "stacked PC", mem.get(f + 2, 4), CODE + 4);
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect(name, "setModel back", false);
}

// A handler gives a $B frame an odd instruction address: the address error of the run again has the same long word each
// time, so it is taken and not deferred for ever (step() would not return, without any bus cycle)
void testOddInstructionAddress() {
    const char* name = "RTE of $B with an odd instruction address";
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        for (uint32_t odd = 1; odd < 8; odd += 2) {
            fill();
            const uint16_t code[] = {0x2210}; // MOVE.L (A0),D1
            start(code, 1, 0x2700);
            mem.failKind = 'r';
            mem.failAddr = DATA;
            cpu.step();
            const uint32_t f = inHandler(name, 2, 0xb);
            if (!f) continue;
            mem.put(f + 0x14, 4, CODE + odd);
            cpu.step(); // RTE
            for (int i = 0; i < 4 && regs().pc != handler(3); i++) cpu.step();
            expect(name, "no address error", regs().pc == handler(3));
        }
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect(name, "setModel back", false);
}

// Stage C filled with JMP (A1) to the word of stage B, whose long word (that of both) cannot be read: the failed word
// is not read again before its fault
void testJumpToMarked() {
    const char* name = "$A, stage C filled with a jump to stage B, their long word unreadable";
    fill();
    const uint32_t w = CODE + 12;
    const uint16_t code[] = {0x6008}; // BRA.B CODE + 10, a NOP
    start(code, 1, 0x2700);
    m68k::Registers r = regs();
    r.a[1] = w + 2;
    cpu.setRegisters(r);
    mem.badCode = CODE + 8;
    if (!expect(name, "no fault", stepToHandler(3))) return;
    const uint32_t f = inHandler(name, 2, 0xa);
    if (!f) return;
    mem.badCode = w;
    mem.put(f + 0x0c, 2, 0x4ed1);
    mem.put(f + 0x0a, 2, S_FC | S_RB);
    mem.count = 0;
    cpu.step(); // RTE
    cpu.step(); // NOP
    cpu.step(); // JMP
    if (const uint32_t g = inHandler(name, 2, 0xa)) check(name, "stacked PC", mem.get(g + 2, 4), w + 2);
    int reads = 0;
    for (int i = 0; i < mem.count; i++) reads += mem.log[i].addr == w;
    check(name, "reads of the long word", (unsigned long)reads, 1);
}

void testImagesAndTrace() {
    const char* name = "$B of a traced MOVE, its handler at the address of the image";
    fill();
    const uint32_t p = CODE + 8, w = p + 2; // the image is the second word at 4n
    const uint16_t code[] = {0x6006};       // BRA.B p
    start(code, 1, 0xa700);
    mem.put(4 * 9, 4, CODE + 0x200); // (BRA is traced as well: a handler of its own, RTE)
    mem.put(CODE + 0x200, 2, RTE);
    mem.put(p, 2, 0x2210);
    mem.put(w, 2, 0x7401); // MOVEQ #1,D2; the image: MOVEQ #5,D2
    mem.put(DATA, 4, 0xcafef00d);
    cpu.step(); // BRA
    cpu.step(); // RTE of its trace
    check(name, "PC at the instruction", regs().pc, p);
    mem.put(4 * 9, 4, w);
    mem.failKind = 'r';
    mem.failAddr = DATA;
    cpu.step();
    const uint32_t f = inHandler(name, 2, 0xb);
    if (!f) return;
    mem.put(f + 0x0c, 2, 0x7405);
    mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_RC);
    mem.badCode = w + 2; // the fetch of stage B fails, and starts the run again
    cpu.step();          // RTE, the instruction, its trace
    if (regs().pc != w) cpu.step();
    check(name, "PC (the handler)", regs().pc, w);
    check(name, "D1", regs().d[1], 0xcafef00d);
    cpu.step();
    check(name, "D2 (the handler's word in memory)", regs().d[2], 1);
}

// The images of a $B frame are for the instruction that RTE runs, not for a trace handler at their address: after
// MOVE.L (A0),D1, in a run that a failed fetch starts again. And a handler of a trap whose first fetch fails: the
// instruction runs again, still with its images
void testImagesAndHandlers() {
    testImagesAndTrace();
    // CHK.L #<data>,D1 with an image of the second word of the data, whose frame could not be written, and then a
    // handler that cannot be read: the instruction runs again, still with the image (in memory is a bound that does not
    // trap)
    const char* name = "$B of CHK.L with an image in its data, the first fetch of its handler fails";
    fill();
    const uint16_t code[] = {0x433c, 0x1122, 0x0000, NOP}; // at 4n
    start(code, 4, 0x2700);
    mem.failKind = 'w';
    mem.failAddr = SSP - 2;
    cpu.step();
    const uint32_t f = inHandler(name, 2, 0xb);
    if (!f) return;
    check(name, "stage B address", mem.get(f + 0x24, 4), CODE + 4);
    mem.put(CODE + 4, 2, 0x5000);
    mem.put(f + 0x0e, 2, 0x0000);
    mem.put(f + 0x0a, 2, mem.get(f + 0x0a, 2) & ~S_RB);
    mem.badCode = handler(6);
    cpu.step(); // RTE, CHK, its handler
    if (regs().pc != handler(2)) cpu.step();
    const uint32_t g = inHandler(name, 2, 0xa);
    if (!g) return;
    check(name, "stacked PC (the handler of CHK)", mem.get(g + 2, 4), handler(6));
    mem.badCode = 0;
    cpu.step(); // RTE
    check(name, "PC", regs().pc, handler(6));
}

// One word of a long word comes from an image, and the other cannot be read (CpuState::failedFetchLow): a branch to the
// first one fetches the long word again, without an image, so the fault is that of the first word: $A at the boundary,
// with that mark alone, or as the first or the second of two. loadState() refuses a failedFetchLow without its failed
// fetch
void testImageRefetched() {
    for (int marks = 0; marks < 3; marks++) {
        const char* names[] = {"$A, stage C filled with BRA to itself, its long word unreadable",
                               "the same, first of two marks", "the same, second of two marks"};
        const char* name = names[marks];
        fill();
        const uint32_t w = CODE + 12;
        const uint16_t code[] = {0x6008}; // BRA.B p, a NOP
        start(code, 1, 0x2700);
        mem.badCode = CODE + 8;
        if (!expect(name, "no fault", stepToHandler(3))) continue;
        const uint32_t f = inHandler(name, 2, 0xa);
        if (!f) continue;
        mem.badCode = w;
        mem.put(f + 0x0c, 2, 0x60fe);
        mem.put(f + 0x0a, 2, S_FC | S_RB);
        cpu.step(); // RTE
        cpu.step(); // NOP
        check(name, "PC", regs().pc, w);
        static m68k::CpuState s, t;
        cpu.saveState(s);
        check(name, "failedFetch", s.failedFetch, w | 3);
        check(name, "failedFetchLow", s.failedFetchLow, 1);
        t = s;
        t.failedFetchLow = 2;
        expect(name, "loadState() took bit 1 without failedFetchNext", !cpu.loadState(t));
        t.failedFetchLow = 1;
        t.failedFetch = 0;
        expect(name, "loadState() took bit 0 without failedFetch", !cpu.loadState(t));
        t = s;
        if (marks) t.failedFetchNext = (w + 4) | 3;
        if (marks == 2) {
            t.failedFetch = t.failedFetchNext;
            t.failedFetchNext = s.failedFetch;
            t.failedFetchLow = 2;
        }
        expect(name, "loadState()", cpu.loadState(t));
        cpu.step(); // BRA
        if (const uint32_t g = inHandler(name, 2, 0xa)) check(name, "stacked PC", mem.get(g + 2, 4), w);
        mem.badCode = 0;
        cpu.step(); // RTE
        check(name, "PC after the second RTE", regs().pc, w);
        cpu.step(); // the NOP in memory
        check(name, "PC at the end", regs().pc, w + 2);
        static m68k::Cpu other(&mem);
        other.saveState(s);
        s.failedFetchLow = 1;
        expect(name, "loadState() took failedFetchLow for the 68000", !other.loadState(s));
    }
}

// The prefetch of the word after an instruction of one word failed, and then the instruction's data access fails too:
// $B with DF, and RC without FC (stage C is not valid, and was not used: UM30 8-28). The handler removes both causes,
// and does the access itself or not, and fills stage C or not: the word is fetched again, or taken from the image
void testDataAndPrefetchFault() {
    const struct {
        const char* name;
        uint16_t op;
        char kind;
        int size;
    } cases[] = {
        {"MOVE.L (A0),D1", 0x2210, 'r', 4},
        {"MOVE.L D1,(A0)", 0x2081, 'w', 4},
        {"TAS (A0)", 0x4ad0, 'r', 1},
    };
    for (int model = 0; model < 2; model++) {
        if (model && !cpu.setModel(m68k::Model::M68030)) continue; // not in this build
        for (const auto& c : cases) {
            for (int i = 0; i < 8; i++) {
                const bool image = i & 1, done = i & 2, super = i & 4;
                char name[128];
                snprintf(name, sizeof name, "%s, 680%d0, and the prefetch behind it, %s%s%s", c.name, 2 + model,
                         super ? "supervisor" : "user", done ? ", the handler does the access" : "",
                         image ? ", stage C filled" : "");
                fill();
                mem.put(DATA, 4, c.size == 1 ? 0x05112233 : 0xcafef00d);
                const uint16_t code[] = {NOP, c.op, 0x7401, 0x7602, NOP}; // MOVEQ #1,D2; MOVEQ #2,D3
                start(code, 5, super ? 0x2700 : 0x0000);
                mem.badCode = CODE + 4;
                mem.failKind = c.kind;
                mem.failAddr = DATA;
                if (!expect(name, "no fault", stepToHandler(4))) continue;
                const uint32_t f = inHandler(name, 2, 0xb);
                if (!f) continue;
                uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
                check(name, "SSW: FC FB RC RB DF", ssw & (S_FC | S_FB | S_RC | S_RB | S_DF), S_RC | S_RB | S_DF);
                check(name, "stacked PC", mem.get(f + 2, 4), CODE + 2);
                check(name, "stage B address", mem.get(f + 0x24, 4), CODE + 6);
                mem.badCode = 0;
                if (done) {
                    if (c.op == 0x4ad0) mem.put(DATA, 1, 0x85); // the whole instruction
                    else if (c.kind == 'r') mem.put(f + 0x2c, 4, mem.get(DATA, 4));
                    else mem.put(DATA, 4, mem.get(f + 0x18, 4));
                    ssw &= (uint16_t)~S_DF;
                }
                if (image) {
                    mem.put(f + 0x0c, 2, 0x7405); // MOVEQ #5,D2
                    ssw &= (uint16_t)~S_RC;
                }
                mem.put(f + 0x0a, 2, ssw);
                cpu.step(); // RTE
                check(name, "PC after RTE", regs().pc, CODE + 4);
                cpu.step();
                cpu.step();
                const m68k::Registers r = regs();
                check(name, "PC", r.pc, CODE + 8);
                check(name, "D1", r.d[1], c.op == 0x2210 ? 0xcafef00d : 0x11223344);
                check(name, "D2 (the word behind)", r.d[2], image ? 5 : 1);
                check(name, "D3", r.d[3], 2);
                check(name, "memory", mem.get(DATA, 4),
                      c.kind == 'w' ? 0x11223344 : c.size == 1 ? 0x85112233 : 0xcafef00d);
            }
        }
    }
    if (!cpu.setModel(m68k::Model::M68020)) expect("data and prefetch fault", "setModel back", false);
}

// The fetch of the long word after CAS / CAS2 / TAS fails while the instruction runs: the fault comes when that word
// is used (UM 5-55), after the instruction; its locked write made once (README: completed writes are on the bus
// once), the bus not left locked
void testLockedThenFetchFault() {
    const struct {
        const char* name;
        uint16_t code[5];
        int n;
        uint32_t next; // the next opcode
        int bytes;     // the bytes written to DATA..
    } cases[] = {
        {"CAS.W D0,D1,(A0) at CODE", {0x0cd0, 0x0040}, 2, CODE + 4, 2},
        {"CAS.L D0,D1,(A0) at CODE + 4", {NOP, NOP, 0x0ed0, 0x0040}, 4, CODE + 8, 4},
        {"CAS2.W at CODE + 2", {NOP, 0x0cfc, 0x8040, 0x90c2}, 4, CODE + 8, 2},
        {"CAS2.L at CODE + 2", {NOP, 0x0efc, 0x8040, 0x90c2}, 4, CODE + 8, 4},
        {"TAS (A0) at CODE + 2", {NOP, 0x4ad0}, 2, CODE + 4, 1},
    };
    for (const auto& c : cases) {
        const char* name = c.name;
        fill();
        mem.put(DATA, 4, 0x00112233);
        mem.put(DATA + 0x40, 4, 0x44556677);
        start(c.code, c.n, 0x2700);
        mem.put(c.next, 2, 0x5282); // ADDQ.L #1,D2
        m68k::Registers r = regs();
        r.a[1] = DATA + 0x40;
        r.d[0] = c.bytes == 2 ? 0x0011 : 0x00112233; // Dc1 equal to the operand
        r.d[2] = c.bytes == 2 ? 0x4455 : 0x44556677; // Dc2
        r.d[1] = 0xa1a2a3a4;
        r.d[3] = 0xb1b2b3b4;
        cpu.setRegisters(r);
        mem.badCode = c.next;
        if (!expect(name, "no fault", stepToHandler(6))) continue;
        const uint32_t f = inHandler(name, 2, 0xa);
        if (!f) continue;
        check(name, "stacked PC (the next opcode)", mem.get(f + 2, 4), c.next);
        expect(name, "the bus left locked", !mem.locked);
        check(name, "bytes written to the operand", (unsigned long)completed('w', DATA, 4), (unsigned long)c.bytes);
        const uint32_t want = c.bytes == 1 ? 0x80112233 : c.bytes == 2 ? 0xa3a40011 >> 0 : 0xa1a2a3a4;
        if (c.bytes == 2) check(name, "operand", mem.get(DATA, 2), 0xa3a4);
        else check(name, "operand", mem.get(DATA, 4), want);
        mem.badCode = 0;
        mem.count = 0;
        cpu.step(); // RTE
        cpu.step();
        check(name, "PC", regs().pc, c.next + 2);
        check(name, "D2 (the next instruction once)", regs().d[2], (c.bytes == 2 ? 0x4455u : 0x44556677u) + 1);
        check(name, "bytes written after RTE", (unsigned long)completed('w', DATA, 4), 0);
    }
}

// Fetch faults of several long words before one is used (README: at most two are marked; a branch away takes no
// exception)
void testSeveralFetchFaults() {
    // A long word skipped by a branch, the branch target unreadable: $A at the target
    {
        const char* name = "skipped long word, then the branch target";
        fill();
        const uint16_t code[] = {NOP, 0x601c, 0x5283, 0x5283}; // NOP; BRA.S CODE + $20; ADDQ.L #1,D3 x 2
        start(code, 4, 0x2700);
        mem.put(CODE + 0x20, 2, 0x5282); // ADDQ.L #1,D2
        mem.badCode = CODE + 4;
        mem.badCodes[0] = CODE + 0x20;
        if (expect(name, "no fault", stepToHandler(4))) {
            const uint32_t f = inHandler(name, 2, 0xa);
            if (f) {
                check(name, "stacked PC (the target)", mem.get(f + 2, 4), CODE + 0x20);
                mem.badCode = 0;
                mem.badCodes[0] = 0;
                cpu.step();
                cpu.step();
                check(name, "PC", regs().pc, CODE + 0x22);
                check(name, "D2", regs().d[2], 0x02020203);
                check(name, "D3 (the skipped words not run)", regs().d[3], 0x03030303);
            }
        }
    }
    // A loop prefetching the same unreadable long word each time round; the fault when the loop ends
    {
        const char* name = "the same long word fails in each round of a loop";
        fill();
        // ADDQ.L #1,D2; DBF D3,CODE; NOP; then CODE + 8: ADDQ.L #1,D4
        const uint16_t code[] = {0x5282, 0x51cb, 0xfffc, NOP, 0x5284, NOP};
        start(code, 6, 0x2700);
        m68k::Registers r = regs();
        r.d[3] = 3;
        cpu.setRegisters(r);
        mem.badCode = CODE + 8;
        if (expect(name, "no fault", stepToHandler(12))) {
            const uint32_t f = inHandler(name, 2, 0xa);
            if (f) {
                check(name, "stacked PC", mem.get(f + 2, 4), CODE + 8);
                check(name, "D2 (four rounds)", regs().d[2], 0x02020202 + 4);
                mem.badCode = 0;
                cpu.step();
                cpu.step();
                check(name, "PC", regs().pc, CODE + 10);
                check(name, "D4", regs().d[4], 0x04040405);
            }
        }
    }
    // Three long words fail before one is used: two skipped, then the target of a second branch
    {
        const char* name = "three long words fail";
        fill();
        const uint16_t code[] = {NOP, 0x601c, 0x5283, 0x5283}; // NOP; BRA.S CODE + $20
        start(code, 4, 0x2700);
        mem.put(CODE + 0x20, 2, 0x601e);  // BRA.S CODE + $40
        mem.put(CODE + 0x22, 2, NOP);
        mem.put(CODE + 0x24, 2, 0x5283);  // ADDQ.L #1,D3 (skipped)
        mem.put(CODE + 0x40, 2, 0x5282);  // ADDQ.L #1,D2
        mem.badCode = CODE + 4;
        mem.badCodes[0] = CODE + 0x24;
        mem.badCodes[1] = CODE + 0x40;
        if (expect(name, "no fault", stepToHandler(5))) {
            const m68k::Registers r = regs();
            check(name, "PC (the bus error handler)", r.pc, handler(2));
            const uint32_t f = r.ssp;
            const int format = (int)(mem.get(f + 6, 2) >> 12);
            expect(name, "format neither $A nor $B", format == 0xa || format == 0xb);
            check(name, "stacked PC (the second target)", mem.get(f + 2, 4), format == 0xa ? CODE + 0x40 : CODE + 0x20);
            mem.badCode = 0;
            mem.badCodes[0] = 0;
            mem.badCodes[1] = 0;
            for (int i = 0; i < 4 && regs().pc != CODE + 0x42; i++) cpu.step();
            check(name, "PC", regs().pc, CODE + 0x42);
            check(name, "D2", regs().d[2], 0x02020203);
            check(name, "D3 (the skipped words not run)", regs().d[3], 0x03030303);
        }
    }
}

// MOVEM whose next long word of the program fails while it moves registers: the fault when that word is used, after
// MOVEM, each byte read or written once (README)
void testMovemThenFetchFault() {
    const struct {
        const char* name;
        uint16_t code[4];
        int n;
        uint32_t next;
        bool write;
        uint32_t lo; // the bytes moved: [lo, lo + 32)
        uint32_t a0; // A0 after
    } cases[] = {
        {"MOVEM.L (A0)+,D0-D7 at CODE", {0x4cd8, 0x00ff}, 2, CODE + 4, false, DATA, DATA + 32},
        {"MOVEM.L (A0),D0-D7 at CODE + 4", {NOP, NOP, 0x4cd0, 0x00ff}, 4, CODE + 8, false, DATA, DATA},
        {"MOVEM.L D0-D7,-(A0) at CODE", {0x48e0, 0xff00}, 2, CODE + 4, true, DATA + 0x20, DATA + 0x20},
        {"MOVEM.L D0-D7,(A0) at CODE + 4", {NOP, NOP, 0x48d0, 0x00ff}, 4, CODE + 8, true, DATA, DATA},
    };
    for (int run = 0; run < 2; run++) {
        for (const auto& c : cases) {
            char name[128];
            snprintf(name, sizeof name, "%s, the next long word fails, %s", c.name, run ? "run()" : "step()");
            fill();
            for (uint32_t a = 0; a < 0x80; a += 4) mem.put(DATA + a, 4, 0x10203040u + a);
            start(c.code, c.n, 0x2700);
            m68k::Registers r = regs();
            if (c.write && c.code[0] == 0x48e0) r.a[0] = DATA + 0x40;
            cpu.setRegisters(r);
            const m68k::Registers r0 = r;
            mem.put(c.next, 2, 0x5289); // ADDQ.L #1,A1
            mem.badCode = c.next;
            bool reached = false;
            for (int i = 0; i < 6 && !reached; i++) {
                if (run) cpu.run(1);
                else cpu.step();
                reached = inHandlers(regs().pc);
            }
            if (!expect(name, "no fault", reached)) continue;
            const uint32_t f = inHandler(name, 2, 0xa);
            if (!f) continue;
            check(name, "stacked PC", mem.get(f + 2, 4), c.next);
            r = regs();
            check(name, "A0", r.a[0], c.a0);
            check(name, "bytes moved", (unsigned long)completed(c.write ? 'w' : 'r', c.lo, 32), 32);
            for (int i = 0; i < 8; i++) {
                if (c.write) check(name, "memory", mem.get(c.lo + 4 * (uint32_t)i, 4), r0.d[i]);
                else check(name, "Dn", r.d[i], 0x10203040u + 4 * (uint32_t)i);
            }
            mem.badCode = 0;
            if (run) {
                cpu.run(1);
                cpu.run(1);
            } else {
                cpu.step();
                cpu.step();
            }
            check(name, "PC", regs().pc, c.next + 2);
            check(name, "A1", regs().a[1], r0.a[1] + 1);
        }
    }
}

// Trace and runs again (UM 6-15: the trace exception comes after the instruction, here once it has completed)
void testTraceRerun() {
    // T1, a data fault, RTE: the instruction completes, then the trace exception (format $2, the next PC)
    {
        const char* name = "T1, data fault, RTE";
        fill();
        mem.put(DATA, 4, 0xcafef00d);
        const uint16_t code[] = {0x2210};
        start(code, 1, 0xa700);
        mem.failKind = 'r';
        mem.failAddr = DATA;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (f) {
            cpu.step(); // RTE, MOVE, trace
            const uint32_t g = inHandler(name, 9, 2);
            if (g) {
                check(name, "trace frame's PC (the next instruction)", mem.get(g + 2, 4), CODE + 2);
                check(name, "D1", regs().d[1], 0xcafef00d);
            }
        }
    }
    // T0, RTS reading an unreadable return address, RTE: RTS completes, then the trace (a change of flow)
    {
        const char* name = "T0, RTS with a fault on the stack, RTE";
        fill();
        const uint16_t code[] = {0x4e75}; // RTS
        start(code, 1, 0x6700);
        mem.put(SSP, 4, CODE + 0x40);
        m68k::Registers r = regs();
        cpu.setRegisters(r);
        mem.failKind = 'r';
        mem.failAddr = SSP;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (f) {
            cpu.step();
            const uint32_t g = inHandler(name, 9, 2);
            if (g) check(name, "trace frame's PC (the return address)", mem.get(g + 2, 4), CODE + 0x40);
        }
    }
    // T1 and a fetch fault inside the instruction: the instruction once, its trace, and the fault on the next opcode
    {
        const char* name = "T1, the next long word fails";
        fill();
        const uint16_t code[] = {0x7203, 0x5481, 0x5281, NOP}; // MOVEQ #3,D1; ADDQ.L #2,D1; ADDQ.L #1,D1
        start(code, 4, 0xa700);
        mem.badCode = CODE + 4;
        bool sawA = false, sawTraceAt4 = false;
        int n = 0;
        while (n++ < 16 && !cpu.halted() && regs().pc != CODE + 6) {
            cpu.step();
            const m68k::Registers r = regs();
            if (r.pc == handler(2)) {
                const uint32_t f = r.ssp;
                if (mem.get(f + 6, 2) >> 12 == 0xa && mem.get(f + 2, 4) == CODE + 4) sawA = true;
                expect(name, "D1 at the fault", r.d[1] == 5);
                mem.badCode = 0;
            }
            if (r.pc == handler(9) && mem.get(r.ssp + 2, 4) == CODE + 4) sawTraceAt4 = true;
        }
        expect(name, "no $A at CODE + 4", sawA);
        expect(name, "no trace after the ADDQ at CODE + 2", sawTraceAt4);
        check(name, "D1 at the end", regs().d[1], 6);
    }
}

// The handler changes the stacked SR: RTE of a bus fault frame "restores the entire saved processor state from the
// stack" (MC68030 UM 4-4, the same RTE as the 68020's), so the instruction completes, or goes on, with that SR: X
// (which MOVE keeps), the interrupt mask, M
void testStackedSrChanged() {
    const struct {
        const char* name;
        uint16_t sr, edited; // the SR of the run, the handler's
    } cases[] = {
        {"user mode, M set", 0x0000, 0x1000},
        {"user mode, X set", 0x0000, 0x0010},
        {"supervisor, M set", 0x2700, 0x3700},
        {"supervisor, mask 7 -> 3", 0x2700, 0x2300},
        {"supervisor, X set", 0x2700, 0x2710},
    };
    for (int a = 0; a < 2; a++) {
        for (const auto& c : cases) {
            char name[128];
            snprintf(name, sizeof name, "%s, the handler changes the stacked SR, %s", a ? "$A" : "$B", c.name);
            fill();
            mem.put(DATA, 4, 0xcafef00d);
            const uint16_t code[] = {0x2210, NOP, NOP}; // MOVE.L (A0),D1
            start(code, 3, c.sr);
            if (a) mem.badCode = CODE + 4; // the NOP at CODE + 4: $A after the NOP at CODE + 2
            else {
                mem.failKind = 'r';
                mem.failAddr = DATA;
            }
            if (!stepToHandler(3)) {
                expect(name, "no fault", false);
                continue;
            }
            const uint32_t f = inHandler(name, 2, a ? 0xa : 0xb);
            if (!f) continue;
            mem.badCode = 0;
            mem.put(f, 2, (mem.get(f, 2) & 0x000f) | c.edited); // the condition codes left as stacked
            cpu.step(); // RTE ($B: and MOVE)
            const m68k::Registers r = regs();
            m68k::ControlRegisters cr;
            cpu.getControlRegisters(cr);
            check(name, "PC", r.pc, a ? CODE + 4 : CODE + 2);
            check(name, "D1", r.d[1], 0xcafef00d);
            check(name, "SR (apart from N Z V C)", r.sr & 0xfff0, c.edited);
            check(name, "ISP", cr.isp, SSP);
            if (c.sr & 0x2000) check(name, "SSP", r.ssp, c.edited & 0x1000 ? 0x28000 : SSP);
        }
    }
}

// MOVEM that loads A7 in supervisor mode, and a fetch fault: of its own mask (used before A7 is loaded: $B), or of the
// next opcode (used after: $A, on the new SSP)
void testMovemA7() {
    {
        const char* name = "MOVEM.L (A0),D0/A7, its mask unreadable";
        fill();
        const uint16_t code[] = {NOP, 0x4cd0, 0x8001, NOP}; // NOP; MOVEM.L (A0),D0/A7
        start(code, 4, 0x2700);
        mem.put(DATA, 4, 0x12345678);
        mem.put(DATA + 4, 4, 0x24000);
        mem.badCode = CODE + 4;
        if (expect(name, "no fault", stepToHandler(3))) {
            const uint32_t f = inHandler(name, 2, 0xb);
            if (f) {
                check(name, "frame address", f, SSP - 92);
                check(name, "stacked PC", mem.get(f + 2, 4), CODE + 2);
                mem.badCode = 0;
                cpu.step();
                const m68k::Registers r = regs();
                check(name, "PC", r.pc, CODE + 6);
                check(name, "D0", r.d[0], 0x12345678);
                check(name, "SSP", r.ssp, 0x24000);
            }
        }
    }
    {
        const char* name = "MOVEM.L (A0),D0/A7, the next opcode unreadable";
        fill();
        const uint16_t code[] = {0x4cd0, 0x8001, 0x5282, NOP}; // MOVEM.L (A0),D0/A7; ADDQ.L #1,D2
        start(code, 4, 0x2700);
        mem.put(DATA, 4, 0x12345678);
        mem.put(DATA + 4, 4, 0x24000);
        mem.badCode = CODE + 4;
        if (expect(name, "no fault", stepToHandler(3))) {
            const uint32_t f = inHandler(name, 2, 0xa);
            if (f) {
                check(name, "frame address (below the loaded SSP)", f, 0x24000 - 32);
                check(name, "stacked PC", mem.get(f + 2, 4), CODE + 4);
                check(name, "D0", regs().d[0], 0x12345678);
                mem.badCode = 0;
                cpu.step();
                cpu.step();
                const m68k::Registers r = regs();
                check(name, "PC", r.pc, CODE + 6);
                check(name, "D2", r.d[2], 0x02020203);
                check(name, "SSP", r.ssp, 0x24000);
            }
        }
    }
}

// An interrupt request while the next opcode's long word has failed: the interrupt is taken at the boundary, and the
// fault when the opcode is used (UM 5-55); the program goes on once, whichever comes first
void testInterruptAndFetchFault() {
    const char* name = "interrupt pending, the next opcode unreadable";
    fill();
    const uint16_t code[] = {0x7203, 0x5481, 0x5281, NOP}; // MOVEQ #3,D1; ADDQ.L #2,D1; ADDQ.L #1,D1
    start(code, 4, 0x2000);
    mem.badCode = CODE + 4;
    cpu.step(); // MOVEQ
    cpu.setIPL(3);
    bool sawInt = false, sawA = false;
    int n = 0;
    while (n++ < 12 && !cpu.halted() && regs().pc != CODE + 6) {
        cpu.step();
        const m68k::Registers r = regs();
        if (r.pc == handler(27)) {
            sawInt = true;
            cpu.setIPL(0);
        }
        if (r.pc == handler(2)) {
            sawA = sawA || mem.get(r.ssp + 6, 2) >> 12 == 0xa;
            mem.badCode = 0;
        }
    }
    expect(name, "no interrupt", sawInt);
    expect(name, "no $A", sawA);
    check(name, "PC", regs().pc, CODE + 6);
    check(name, "D1", regs().d[1], 6);
    check(name, "SSP", regs().ssp, SSP);
}

// MOVES in CPU space (SFC / DFC = 7) whose cpuSpaceRead / cpuSpaceWrite returns false: $B with FC 7 (README), RTE
// makes the call again
void testCpuSpaceFault() {
    for (int write = 0; write < 2; write++) {
        const char* name = write ? "MOVES.L D1,(A0) in CPU space, the call fails" :
                                   "MOVES.L (A0),D1 in CPU space, the call fails";
        fill();
        const uint16_t code[] = {0x0e90, (uint16_t)(write ? 0x1800 : 0x1000), NOP};
        start(code, 3, 0x2700);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = c.dfc = 7;
        if (!cpu.setControlRegisters(c)) expect(name, "setControlRegisters() refused SFC / DFC 7", false);
        mem.cpuValue = 0x5a5a1234;
        mem.cpuFails = 1;
        mem.cpuCalls = 0;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (!f) continue;
        check(name, "SSW: FC2-FC0", mem.get(f + 0x0a, 2) & 7, 7);
        check(name, "SSW: RW", mem.get(f + 0x0a, 2) & S_RW, write ? 0 : S_RW);
        cpu.step(); // RTE
        check(name, "PC", regs().pc, CODE + 4);
        check(name, "calls (the failed one and one more)", (unsigned long)mem.cpuCalls, 2);
        if (write) check(name, "value written", mem.cpuValue, 0x11223344);
        else check(name, "D1", regs().d[1], 0x5a5a1234);
    }
}

// MOVES never uses the fast pages, also when RTE makes its operand again: a fast page with other bytes than the Bus is
// at the address. Every size and alignment, with the first or the last byte of the operand failing
void testMovesFastPage() {
    static uint8_t page[0x10000];
    const uint32_t base = 0x50100;
    for (int i = 0; i < 2 * 3 * 4 * 2; i++) {
        const int write = i & 1, size = 1 << (i >> 1) % 3, offset = i / 6 % 4;
        const bool last = i >= 24;
        const uint32_t a = base + (uint32_t)offset, mask = size == 4 ? 0xffffffff : (1u << (8 * size)) - 1;
        char name[96];
        snprintf(name, sizeof name, "MOVES, %s of %d bytes at +%d, the %s byte fails, fast page",
                 write ? "write" : "read", size, offset, last ? "last" : "first");
        fill();
        mem.put(base, 4, 0xa1b2c3d4);
        mem.put(base + 4, 4, 0xe5f60718);
        const uint32_t want = write ? 0x11223344 & mask : mem.get(a, size);
        const uint16_t code[] = {(uint16_t)(0x0e10 | (size >> 1) << 6), (uint16_t)(write ? 0x1800 : 0x1000), NOP};
        start(code, 3, 0x2700);
        m68k::Registers r = regs();
        r.a[0] = a;
        cpu.setRegisters(r);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = c.dfc = 1;
        expect(name, "setControlRegisters() refused", cpu.setControlRegisters(c));
        memset(page, 0xee, sizeof page);
        cpu.setFastPage(false, 5, page, page);
        cpu.setFastPage(true, 5, page, page);
        mem.failKind = write ? 'w' : 'r';
        mem.failAddr = last ? a + (uint32_t)size - 1 : a;
        cpu.step();
        if (const uint32_t f = inHandler(name, 2, 0xb)) {
            const int field = mem.get(f + 0x0a, 2) >> 4 & 3, rest = field ? field : 4; // SIZE: the bytes to do
            mem.count = 0;
            cpu.step(); // RTE, DF set
            check(name, "PC", regs().pc, CODE + 4);
            check(name, "bytes on the Bus after RTE", (unsigned long)completed(write ? 'w' : 'r', a, (uint32_t)size),
                  (unsigned long)rest);
            if (write) check(name, "memory", mem.get(a, size), want);
            else check(name, "D1", regs().d[1] & mask, want);
            bool same = true;
            for (uint8_t x : page) same = same && x == 0xee;
            expect(name, "the fast page was written", same);
        }
        cpu.clearFastPages();
    }
}

// The program in [CODE, CODE + $60) with some long words unreadable, run until a PC is reached: each handler of a bus
// error removes the causes and returns (RTE). An unreadable long word that is never used gives no exception, one that
// is used gives one before its word is used (UM 5-55). The instruction at the end of the path (ADDQ.L #1,D2) runs
// once, the words off the path (MOVEQ #1,D3) not at all, and the data written to [DATA, DATA + $40) is written once
// (README: completed writes are on the bus once). Returns the number of bus errors
int runSweep(const char* name, const uint16_t* words, uint32_t stop, const uint32_t* bad, int nBad, uint16_t sr,
             int wantWritten, bool useRun) {
    fill();
    for (uint32_t i = 0; i < 0x30; i++) mem.put(CODE + 2 * i, 2, words[i]);
    for (uint32_t a = 0; a < 0x40; a += 4) mem.put(DATA + a, 4, 0x01000000u * (a / 4 + 1));
    start(nullptr, 0, sr);
    m68k::Registers r = regs();
    r.d[2] = r.d[3] = 0;
    r.a[1] = DATA + 0x20;
    r.d[0] = mem.get(DATA, 4);        // CAS, CAS2: Dc equal to the operands, so they write
    r.d[4] = mem.get(DATA + 0x20, 4);
    cpu.setRegisters(r);
    for (int i = 0; i < nBad; i++) mem.badCodes[i] = bad[i];
    int faults = 0, n = 0;
    while (n++ < 40 && !cpu.halted() && regs().pc != stop) {
        if (useRun) cpu.run(1);
        else cpu.step();
        if (regs().pc == handler(2)) {
            faults++;
            for (uint32_t& b : mem.badCodes) b = 0;
        }
    }
    r = regs();
    expect(name, "halted", !cpu.halted());
    check(name, "PC at the end", r.pc, stop);
    check(name, "D2 (the instruction at the end of the path once)", r.d[2], 1);
    check(name, "D3 (words off the path)", r.d[3], 0);
    check(name, "SSP", r.ssp, SSP);
    check(name, "bytes written to the data", (unsigned long)completed('w', DATA, 0x40), (unsigned long)wantWritten);
    return faults;
}

// Branches, MOVEM, CAS and CAS2 at each alignment, with the long words after them and at a branch target unreadable in
// every combination; with T1 also (the handlers: RTE for the trace too)
void testFetchFaultSweep() {
    long runs = 0, faults = 0;
    for (int kind = 0; kind < 7; kind++) {
        for (int align = 0; align < 4; align++) {
            for (int trace = 0; trace < 2; trace++) {
                uint16_t w[0x30];
                for (uint16_t& x : w) x = NOP;
                const int at = align; // word index of the instruction
                int len = 0;          // its words
                uint32_t target = 0;  // the next instruction's address
                const char* kname = "";
                int written = 0; // bytes written to the data
                switch (kind) {
                case 0: // BRA.S to CODE + $40
                    kname = "BRA.S";
                    w[at] = (uint16_t)(0x6000 | ((0x40 - 2 * at - 2) & 0xff));
                    len = 1;
                    target = CODE + 0x40;
                    break;
                case 1: // BRA.W to CODE + $40
                    kname = "BRA.W";
                    w[at] = 0x6000;
                    w[at + 1] = (uint16_t)(0x40 - 2 * at - 2);
                    len = 2;
                    target = CODE + 0x40;
                    break;
                case 2: // BRA.S into the words just after it (+6): into a long word prefetched already
                    kname = "BRA.S +6";
                    w[at] = 0x6004;
                    len = 1;
                    target = CODE + 2 * (uint32_t)at + 6;
                    break;
                case 3: // MOVEM.L (A0),D4-D7/A2-A5
                    kname = "MOVEM.L (A0),regs";
                    w[at] = 0x4cd0;
                    w[at + 1] = 0x3cf0;
                    len = 2;
                    break;
                case 4: // MOVEM.L D4-D7/A2-A5,(A0)
                    kname = "MOVEM.L regs,(A0)";
                    written = 32;
                    w[at] = 0x48d0;
                    w[at + 1] = 0x3cf0;
                    len = 2;
                    break;
                case 5: // CAS.L D0,D1,(A0) (D0 is the operand: it writes)
                    kname = "CAS.L";
                    written = 4;
                    w[at] = 0x0ed0;
                    w[at + 1] = 0x0040;
                    len = 2;
                    break;
                default: // CAS2.L D0:D4,D1:D5,(A0):(A1)
                    kname = "CAS2.L";
                    written = 8;
                    w[at] = 0x0efc;
                    w[at + 1] = 0x8040;
                    w[at + 2] = 0x9144;
                    len = 3;
                    break;
                }
                const uint32_t after = CODE + 2 * (uint32_t)(at + len);
                if (!target) target = after;
                // The next instruction: ADDQ.L #1,D2, then the stop; off the path (branches): MOVEQ #1,D3
                const int ti = (int)(target - CODE) / 2;
                for (int i = at + len; i < ti; i++) w[i] = 0x7601;
                w[ti] = 0x5282;
                const uint32_t stop = target + 2;
                // The candidates: the long words after the instruction and at and after the target
                uint32_t cand[4] = {(after & ~3u), (after & ~3u) + 4, target & ~3u, (target & ~3u) + 4};
                for (int set = 1; set < 16; set++) {
                    uint32_t bad[3];
                    int nBad = 0;
                    for (int i = 0; i < 4; i++) {
                        if (!(set >> i & 1)) continue;
                        bool dup = false;
                        for (int k = 0; k < nBad; k++) dup = dup || bad[k] == cand[i];
                        if (!dup && nBad < 3) bad[nBad++] = cand[i];
                    }
                    for (int useRun = 0; useRun < 2; useRun++) {
                        char name[128];
                        snprintf(name, sizeof name, "fetch fault sweep: %s at CODE + %d, bad set %d%s%s", kname,
                                 2 * at, set, trace ? ", T1" : "", useRun ? ", run()" : "");
                        const int f = runSweep(name, w, stop, bad, nBad, (uint16_t)(trace ? 0xa700 : 0x2700), written,
                                               useRun != 0);
                        runs++;
                        faults += f;
                    }
                }
            }
        }
    }
    printf("fetch fault sweep: %ld runs, %ld bus errors\n", runs, faults);
    expect("fetch fault sweep", "no bus errors", faults > 100);
}

// Cases for paths that #176 names (its hints): a prefetch at the end of MOVEM, after its transfers (MOVEM at 4n + 2,
// the long word after the next one unreadable); a taken BRA.S with T1 whose next long word fails (fetched, never
// used); the handler's RTE prefetching an unreadable long word after it (a mark left by RTE of $B); an interrupt whose
// handler's first long word fails, with a higher interrupt pending before that handler runs
void testHintedFetchFaults() {
    {
        const char* name = "MOVEM.L (A0),D0-D3 at CODE + 2, the long word at CODE + 8 unreadable";
        fill();
        const uint16_t code[] = {NOP, 0x4cd0, 0x000f, 0x5284, 0x5285, NOP}; // ...; ADDQ.L #1,D4; ADDQ.L #1,D5
        start(code, 6, 0x2700);
        for (uint32_t a = 0; a < 16; a += 4) mem.put(DATA + a, 4, 0xa0b0c0d0u + a);
        mem.badCode = CODE + 8;
        bool fault = false;
        for (int i = 0; i < 8 && regs().pc != CODE + 10; i++) {
            const int from = mem.count;
            cpu.step();
            if (getenv("TRACE"))
                for (int k = from; k < mem.count; k++)
                    printf("TRACE %d %c%d %lx fc%d\n", i, mem.log[k].kind, mem.log[k].size,
                           (unsigned long)mem.log[k].addr, mem.log[k].fc);
            if (regs().pc == handler(2)) {
                fault = true;
                check(name, "stacked PC (the opcode at CODE + 8)", mem.get(regs().ssp + 2, 4), CODE + 8);
                check(name, "D4 at the fault", regs().d[4], 0x04040405);
                mem.badCode = 0;
            }
        }
        const m68k::Registers r = regs();
        expect(name, "no bus error at CODE + 8", fault);
        check(name, "PC", r.pc, CODE + 10);
        for (int i = 0; i < 4; i++) check(name, "Dn loaded", r.d[i], 0xa0b0c0d0u + 4 * (uint32_t)i);
        check(name, "D4 (once)", r.d[4], 0x04040405);
        check(name, "D5 (once)", r.d[5], 0x05050506);
        check(name, "bytes read (once)", (unsigned long)completed('r', DATA, 16), 16);
    }
    {
        const char* name = "T1, BRA.S at CODE + 2 taken, the long word at CODE + 4 unreadable";
        fill();
        const uint16_t code[] = {NOP, 0x601c, 0x5283, 0x5283}; // NOP; BRA.S CODE + $20; ADDQ.L #1,D3 x 2
        start(code, 4, 0xa700);
        mem.put(CODE + 0x20, 2, 0x5282); // ADDQ.L #1,D2
        mem.badCode = CODE + 4;
        bool traceAtTarget = false, busError = false;
        for (int i = 0; i < 10 && regs().pc != CODE + 0x22; i++) {
            cpu.step();
            const m68k::Registers r = regs();
            if (r.pc == handler(2)) busError = true;
            if (r.pc == handler(9) && mem.get(r.ssp + 2, 4) == CODE + 0x20) traceAtTarget = true;
        }
        expect(name, "a bus error (the long word is never used)", !busError);
        expect(name, "no trace after BRA", traceAtTarget);
        check(name, "D2", regs().d[2], 0x02020203);
        check(name, "D3 (not run)", regs().d[3], 0x03030303);
    }
    {
        const char* name = "the handler's RTE prefetches an unreadable long word";
        fill();
        mem.put(DATA, 4, 0xcafef00d);
        const uint16_t code[] = {0x2210, NOP}; // MOVE.L (A0),D1
        start(code, 2, 0x2700);
        mem.failKind = 'r';
        mem.failAddr = DATA;
        cpu.step();
        const uint32_t f = inHandler(name, 2, 0xb);
        if (f) {
            mem.badCode = handler(2) + 4;
            cpu.step(); // RTE, MOVE
            const m68k::Registers r = regs();
            check(name, "PC", r.pc, CODE + 2);
            check(name, "D1", r.d[1], 0xcafef00d);
            check(name, "SSP", r.ssp, SSP);
            cpu.step();
            check(name, "PC after the NOP", regs().pc, CODE + 4);
        }
    }
    {
        const char* name = "interrupt 3 whose handler cannot be fetched, interrupt 5 pending before it runs";
        fill();
        const uint16_t code[] = {NOP, NOP, NOP, NOP};
        start(code, 4, 0x2000);
        mem.put(handler(27), 2, 0x5286);     // ADDQ.L #1,D6
        mem.put(handler(27) + 2, 2, RTE);
        mem.put(handler(29), 2, 0x5287);     // ADDQ.L #1,D7
        mem.put(handler(29) + 2, 2, RTE);
        mem.badCode = handler(27);
        cpu.setIPL(3);
        cpu.step(); // interrupt 3: its handler's first long word fails
        cpu.setIPL(5);
        bool took5 = false;
        for (int i = 0; i < 12 && !(took5 && regs().pc >= CODE && regs().pc < CODE + 8 && regs().d[6] == 0x06060607);
             i++) {
            cpu.step();
            const m68k::Registers r = regs();
            if (r.pc == handler(29) || (r.d[7] == 0x07070708 && !took5)) {
                took5 = true;
                cpu.setIPL(0);
            }
            if (r.pc == handler(2)) mem.badCode = 0;
        }
        const m68k::Registers r = regs();
        expect(name, "interrupt 5 not taken", took5);
        check(name, "D6 (handler 3 once)", r.d[6], 0x06060607);
        check(name, "D7 (handler 5 once)", r.d[7], 0x07070708);
        check(name, "SSP", r.ssp, SSP);
        expect(name, "not back in the program", r.pc >= CODE && r.pc < CODE + 8);
    }
}

// A Bus callback leaves step() with longjmp() in the instruction that RTE of $B runs again, before the operands that
// the frame completed. The program goes on elsewhere, on this model or another one: nothing of that run is left, so
// MOVEM loads every register from its own address, and MOVE reads its own operand once
void testLeftRerun() {
    static m68k::M68040Unit unit40;
    static m68k::M68060Unit unit60;
    if (!cpu.set68040(&unit40, nullptr) || !cpu.set68060(&unit60, nullptr)) expect("left rerun", "the units", false);
    using m68k::Model;
    const Model from[] = {Model::M68020, Model::M68030};
    const Model to[] = {Model::M68000, Model::M68010, Model::M68020, Model::M68030, Model::M68LC040, Model::M68LC060};
    const uint16_t movem[] = {0x4ce8, 0x000f, 0x0000}; // MOVEM.L (0,A0),D0-D3
    const uint16_t move[] = {0x2168, 0x0000, 0x0040};  // MOVE.L (0,A0),($40,A0)
    const uint32_t kNext = CODE + 0x100, kOther = DATA + 0x100;
    int cases = 0;
    for (Model a : from)
        for (Model b : to)
            for (int c = 0; c < 4; c++) {
                const bool isMovem = c & 1, load = c & 2;
                if (!m68k::Cpu::modelAvailable(a) || !m68k::Cpu::modelAvailable(b)) continue;
                char name[96];
                snprintf(name, sizeof name, "left in the run after RTE, model %d to %d, %s, %s", (int)a, (int)b,
                         isMovem ? "MOVEM" : "MOVE", load ? "loadState()" : "setRegisters()");
                // The state to go on with, on model b
                if (!cpu.setModel(b)) expect(name, "setModel", false);
                fill();
                for (uint32_t i = 0; i < 4; i++) {
                    mem.put(DATA + 4 * i, 4, 0x11110000 + i);
                    mem.put(kOther + 4 * i, 4, 0x22220000 + i);
                }
                mem.put(kNext, 4, isMovem ? 0x4cd0000f : 0x20104e71); // MOVEM.L (A0),D0-D3 or MOVE.L (A0),D0
                cpu.reset();
                m68k::Registers r = regs();
                for (uint32_t& d : r.d) d = 0;
                r.a[0] = kOther;
                r.pc = kNext;
                r.prefetch[0] = (uint16_t)mem.get(kNext, 2);
                r.prefetch[1] = (uint16_t)mem.get(kNext + 2, 2);
                cpu.setRegisters(r);
                m68k::CpuState state;
                cpu.saveState(state);
                // The fault: the third long word of MOVEM, the write of MOVE
                if (!cpu.setModel(a)) expect(name, "setModel", false);
                start(isMovem ? movem : move, 3, 0x2700);
                mem.failKind = isMovem ? 'r' : 'w';
                mem.failAddr = isMovem ? DATA + 8 : DATA + 0x40;
                cpu.step();
                inHandler(name, 2, 0xb);
                mem.leaveCode = CODE + 4;
                if (setjmp(mem.out_) == 0) {
                    cpu.step();
                    expect(name, "step() was not left", false);
                }
                mem.leaveCode = 0;
                if (load) {
                    expect(name, "loadState()", cpu.loadState(state)); // changes the model, too
                } else {
                    if (!cpu.setModel(b)) expect(name, "setModel", false);
                    cpu.setRegisters(r);
                }
                mem.count = 0;
                cpu.step();
                const m68k::Registers e = regs();
                for (uint32_t i = 0; i < 4; i++) check(name, "D0 to D3", e.d[i], !isMovem && i ? 0 : 0x22220000 + i);
                check(name, "PC", e.pc, kNext + (isMovem ? 4 : 2));
                int bytes = 0;
                for (int i = 0; i < mem.count; i++)
                    if ((mem.log[i].fc & 3) == 1) bytes += mem.log[i].size;
                // The 68000 and 68010 read one word more (MOVEM)
                check(name, "bytes read", (unsigned long)bytes,
                      (isMovem ? 16u : 4u) + (isMovem && (b == Model::M68000 || b == Model::M68010) ? 2 : 0));
                cases++;
            }
    if (!cpu.setModel(Model::M68020)) expect("left rerun", "setModel back", false);
    cpu.reset();
    expect("left rerun", "no cases", cases >= 8);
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
    testRteThroughThrowaway();
    testImageDataCache030();
    testChangedInternalWords();
    testRteChain();
    testStageImages();
    testAImageCleared();
    testImages();
    testImageRefetched();
    testRegistersWithMark();
    testStepReturns();
    testValuesCutToSize();
    testOutputBufferChanged();
    testBitFieldRegistersChanged();
    testAnyFrameReturns();
    testOddInstructionAddress();
    testJumpToMarked();
    testImagesAndHandlers();
    testDataAndPrefetchFault();
    testLockedThenFetchFault();
    testSeveralFetchFaults();
    testMovemThenFetchFault();
    testTraceRerun();
    testStackedSrChanged();
    testMovemA7();
    testInterruptAndFetchFault();
    testCpuSpaceFault();
    testMovesFastPage();
    testFetchFaultSweep();
    testHintedFetchFaults();
    testLeftRerun();
    if (failures) {
        printf("FAIL: m68020 faults (%d failures)\n", failures);
        return 1;
    }
    printf("PASS: m68020 faults\n");
    return 0;
}
