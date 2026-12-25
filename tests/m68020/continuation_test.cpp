// Continuation after RTE of the MC68020's format $B frame, for every opcode in the supervisor and the user mode: each
// data bus cycle (function code 1 or 5) of each instruction fails in turn. The handler either leaves DF set (RTE runs
// the faulted cycle again) or repairs the fault and clears DF: a write is done from the data output buffer, a read is
// put into the data input buffer, a read-modify-write (RM) instruction is completed by the handler as a whole (UM
// 6-25). After the RTE, the registers and memory have to be those of the run without a fault, and the data bus cycles
// after the RTE those of that run from the faulted cycle on (DF set) or from the first cycle after the faulted operand
// (DF cleared). Together with "the cycles before the fault are those of the run without a fault", this says that each
// completed read and write is on the bus exactly once (decisions on #40, and the lead's correction of b).
//
// Sources: UM 6-22 to 6-26 (SSW, repair, RTE), Table 6-5 (frame $B: SSW +$0A, fault address +$10, data output buffer
// +$18, data input buffer +$2C), Table 5-2 (SIZE); the decisions on yac68k issue #40: $B for every data fault; with DF
// cleared the rest of the faulted operand counts as done, SIZE and the buffers being the remaining bytes,
// right-justified; the frame goes below operands pushed with -(A7). Instruction fetches are not failed here (they are
// deferred, tests/m68020/fault_test.cpp) and not compared (a rerun fetches the instruction again).
//
// Left out, and counted: an opcode whose run without a fault halts or takes an exception (its frame would be part of
// the comparison); a run in which the instruction uses memory below the supervisor SP where the frame lies other than
// by pushing: it writes there (MOVEM to -32(A7), say), or reads there after the fault (SUBX -(A0),-(A7)); such memory
// is not kept on the chip either (an interrupt overwrites it); and a handler repair of TAS / CAS (A7)+ / -(A7) in
// supervisor mode, which would have to move the handler's own frame. A read-modify-write with DF set is run again as a
// whole (UM 6-26), so its reads come again; once one of its writes completed (CAS2's first operand, a cycle of a split
// CAS operand), the run again compares against the changed memory, and the expected result is that of a run without a
// fault on that memory. CAS and CAS2 run twice: with the extension words of all opcodes (their compare fails) and
// with compare operands equal to the memory (they write).
// Ports of 32, 16 and 8 bits, even and odd address registers (misaligned operands). DBG=1 in the environment prints
// the calls of a failing run.
// Also checked in each run: between the fault and the handler only the frame is written and the vector read; the frame
// does not overlap data pushed before the fault; the fault address, RW and FC2-FC0 are those of the faulted cycle; RM
// is set exactly for a fault in the locked sequence of TAS / CAS / CAS2 (found from the opcode and the clean calls);
// SIZE covers whole cycles of one operand (that they are all of the operand's remaining bytes: fault_test.cpp); DF and
// RB are set; the frame does not cover the faulted push either; busLock() (m68k.h, decision c on #40) holds the bus for
// the locked sequence only, is released by the fault and taken again by a run again (the lock flag of each call is
// part of the comparison). Bus cycles are found by portWidth(), which m68k.h asks once per cycle before
// its calls (a cycle of 2 or 3 bytes can be two calls), and tasRead / tasWrite, each a byte cycle of its own: only the
// first call of a cycle is failed.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MASK = 0xfffff;
const uint16_t RTE = 0x4e73, NOP = 0x4e71;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }
// The vector table, away from address 0, where a stack at a 16 MB boundary of the 68EC020 lies (A23-A0 = 0)
const uint32_t VBR = 0x80000;

// The 68EC020 pass (#181, round 5: a frame placed with A31-A24 of the SSP lost): A0-A6, USP, SSP / ISP, MSP and the
// PC get other nonzero top bytes; the bus has 24 address bits (UM20 1-1), so the memory is compared with A23-A0. ec:
// that pass is running. B(): an address register's value as the bus has it
bool ec = false;
long busAboveA23 = 0;
const uint32_t TOP_A = 0x11000000, TOP_USP = 0x8b000000, TOP_SSP = 0x9a000000, TOP_MSP = 0x7c000000,
               TOP_PC = 0x6d000000;
// Addresses are compared in the 1 MB of the memory, which every address mirrors (A19-A0): an operand or a frame may
// wrap there, at a 16 MB boundary of a 68EC020 address (the boundary passes). B(): an address as the memory has it;
// off(): the distance from b up to a; below(): a lies below b (by less than 512 KB); overlap(): two ranges share a byte
uint32_t B(uint32_t a) { return a & MASK; }
uint32_t off(uint32_t a, uint32_t b) { return (a - b) & MASK; }
bool below(uint32_t a, uint32_t b) { return off(a, b) >= (MASK + 1) / 2; }
bool overlap(uint32_t a, uint32_t n, uint32_t b, uint32_t m) { return off(a, b) < m || off(b, a) < n; }
// The architectural SSP at the start (ISP, A7 in supervisor mode), and whether the address registers lie at the 16 MB
// and 0 boundaries (the boundary passes)
uint32_t ssp0 = 0x8000;
bool nearBoundary = false;

const uint16_t S_RB = 0x1000, S_DF = 0x0100, S_RM = 0x0080, S_RW = 0x0040;

struct Access {
    char kind; // 'r' or 'w'; 'R' / 'W' for the call that failed
    int size;
    uint32_t addr;
    uint32_t value;
    int fc;
    bool first; // the first call of a bus cycle (portWidth() came before it)
    bool lock;  // made while busLock() held the bus
    bool operator==(const Access& o) const {
        return kind == o.kind && size == o.size && addr == o.addr && value == o.value && fc == o.fc &&
               first == o.first && lock == o.lock;
    }
};

class Mem : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    m68k::Cpu* cpu = nullptr;
    Access log[2048]; // the data calls (FC 1 and 5)
    int count = 0;
    int failAt = -1; // the data call that fails
    int width = 32;
    // Undo journal: every byte written since the base state
    uint32_t jAddr[16384];
    uint8_t jOld[16384];
    int jN = 0;
    bool overflow = false;

    void set8(uint32_t a, uint8_t v) {
        a &= MASK;
        if (jN < 16384) {
            jAddr[jN] = a;
            jOld[jN++] = m[a];
        } else {
            overflow = true;
        }
        m[a] = v;
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) set8(a + (uint32_t)i, (uint8_t)(v >> (8 * (size - 1 - i))));
    }
    void undo() {
        while (jN > 0) {
            jN--;
            m[jAddr[jN]] = jOld[jN];
        }
    }
    bool cycleStart = false; // portWidth() was asked: the next call starts a bus cycle
    // tas: a call of tasRead / tasWrite, a byte cycle of its own (m68k.h busLock()), for which portWidth() is not needed
    // The second fault (testSecondFault): every call counted, data and program; the call with number failAllAt fails if
    // it starts a bus cycle and is not a read of the frame [frameLo, frameLo + 92) that RTE is reading
    long allCount = 0, failAllAt = -1;
    bool secondFailed = false, trace = false;
    uint32_t frameLo = 0;
    void note(char kind, int size, uint32_t a, uint32_t v, int fc, bool tas = false) {
        const bool first = cycleStart || tas;
        if (ec && a > 0x00ffffff) busAboveA23++;
        a &= MASK; // logged as the memory has it
        cycleStart = false;                   // also after a program fetch, whose portWidth() does not reach a data call
        if (trace) printf("TRACE %ld %c%d %lx %lx fc%d first%d\n", allCount, kind, size, (unsigned long)a,
                          (unsigned long)v, fc, first);
        if (allCount++ == failAllAt) {
            failAllAt = -1;
            const bool frame = kind == 'r' && fc == 5 && off(a, frameLo) < 92;
            if (first && (fc & 3) != 3 && !frame) {
                secondFailed = true;
                cpu->busError(a, kind == 'w', fc);
            }
        }
        if ((fc & 3) != 1) return; // program and CPU space: not logged, never failed
        if (count == failAt) {
            failAt = -1;
            if (count < 2048) log[count] = Access{kind == 'r' ? 'R' : 'W', size, a, v, fc, first, locked}; // failed
            count++;
            cpu->busError(a, kind == 'w', fc);
        }
        if (count < 2048) log[count] = Access{kind, size, a, v, fc, first, locked};
        count++;
    }
    uint32_t in(uint32_t a, int size, int fc, bool tas = false) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc, tas);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc, bool tas = false) {
        note('w', size, a, v, fc, tas);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc, true); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc, true); }
    // Asked once per bus cycle, before its calls (m68k.h): the cycle boundaries
    int portWidth(uint32_t, int) override {
        cycleStart = true;
        return width;
    }
    bool locked = false; // busLock() (m68k.h)
    int lockOns = 0;     // busLock(true) calls: one per locked sequence, held without a break
    void busLock(bool l) override {
        if (l) lockOns++; // every call: m68k.h has one busLock(true), before the first read
        locked = l;
    }
    // Back to journal entry j: the bytes written since
    void undoTo(int j) {
        while (jN > j) {
            jN--;
            m[jAddr[jN]] = jOld[jN];
        }
    }
};

Mem mem;
m68k::Cpu cpu(&mem);
int failures = 0, reported = 0;
long runs, excluded, leftOut, againRuns;

long failByHigh[256]; // failures by the opcode's high byte, printed at the end
const char* kinds[64];  // and by message
long kindCount[64];
void fail(uint16_t op, int n, int df, const char* what) {
    failures++;
    failByHigh[op >> 8]++;
    for (int i = 0; i < 64; i++)
        if (!kinds[i] || kinds[i] == what) {
            kinds[i] = what;
            kindCount[i]++;
            break;
        }
    if (reported++ < 60)
        printf("  %sopcode %04x, data cycle %d, %s, %d-bit port: %s\n", ec ? "68EC020 " : "", op, n,
               df ? "DF set" : "handler repair", mem.width, what);
}

// For CAS and CAS2 that succeed: a second extension word, and their compare operands set (CAS: D5; CAS2: D0, D2)
bool useExt2 = false, setDc = false;
uint16_t ext2;
uint32_t dc0, dc2;
int dcReg0;

// An at the start
uint32_t aStart(int i, bool odd) {
    if (nearBoundary && i < 4) { // (An)+ and -(An) across $01000000 and $00000000
        const uint32_t even[4] = {0x00fffffe, 0x01000000, 0x00000000, 0x00fffffc};
        const uint32_t oddA[4] = {0x00ffffff, 0x01ffffff, 0xffffffff, 0x00fffffd};
        return odd ? oddA[i] : even[i];
    }
    return 0x3000 + 0x100 * (uint32_t)i + (odd ? 1 : 0) + (ec ? TOP_A * (i + 1u) : 0);
}

// sr: the supervisor or the user mode. ext: the extension words. odd: the address registers odd (misaligned operands)
m68k::Registers start(uint16_t op, uint16_t sr, uint16_t ext, bool odd) {
    for (int i = 0; i < 8; i++) mem.put(CODE + 2 + 2 * (uint32_t)i, 2, ext);
    if (useExt2) mem.put(CODE + 4, 2, ext2);
    mem.put(CODE, 2, op);
    mem.locked = false;
    mem.lockOns = 0;
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = aStart(i, odd);
    if (setDc) {
        r.d[dcReg0] = dc0;
        r.d[2] = dc2;
    }
    r.usp = USP | (ec ? TOP_USP : 0);
    r.ssp = ssp0;
    r.sr = sr;
    r.pc = CODE | (ec ? TOP_PC : 0);
    r.prefetch[0] = op;
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = VBR;
    c.sfc = c.dfc = 1;
    c.cacr = c.caar = 0;
    c.isp = ssp0;
    c.msp = 0x9000 | (ec ? TOP_MSP : 0);
    if (!cpu.setControlRegisters(c)) fail(op, -1, 0, "setControlRegisters() refused");
    cpu.setRegisters(r);
    mem.count = 0;
    return r;
}

bool same(const m68k::Registers& a, const m68k::Registers& b) {
    return memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 && a.usp == b.usp &&
           a.ssp == b.ssp && a.sr == b.sr && a.pc == b.pc;
}

// The run without a fault
Access clean[2048];
int cycles;
m68k::Registers want;
uint32_t cleanAddr[16384];
uint8_t cleanVal[16384];
int cleanN;

// The bytes that the run without a fault wrote, with their final values
void keepClean() {
    cleanN = 0;
    for (int i = 0; i < mem.jN && cleanN < 16384; i++) {
        cleanAddr[cleanN] = mem.jAddr[i];
        cleanVal[cleanN++] = mem.m[mem.jAddr[i]]; // the final value
    }
}

// The clean call index after the faulted operand, whose remaining SIZE bytes (decision a on #40) begin at clean call
// n: the calls from n that hold them. They have to be one operand's: the same kind and function code, at ascending
// addresses one after the other, whole bus cycles. Returns -1 if the SIZE of the frame does not fit the calls
int afterOperand(int n, int rest) {
    int k = n, bytes = 0;
    while (k < cycles && bytes < rest) {
        const Access& c = clean[k];
        if (k > n && (c.kind != clean[n].kind || c.fc != clean[n].fc || c.addr != B(clean[k - 1].addr +
                      (uint32_t)clean[k - 1].size)))
            return -1;
        bytes += c.size;
        k++;
    }
    if (bytes != rest || (k < cycles && !clean[k].first)) return -1;
    return k;
}

// The locked sequence of a read-modify-write instruction (TAS, CAS, CAS2): the first clean call of it, or -1 for
// another instruction. CAS2: all of its data calls. TAS and CAS: the calls of the operand, whose last read is the last
// read of the instruction (a memory indirect EA reads its pointer before)
int lockedStart(uint16_t op) {
    int size = 0;
    if ((op & 0xffc0) == 0x4ac0 && (op & 0x38) != 0 && op != 0x4afc) size = 1;        // TAS <ea>
    else if ((op & 0xf9ff) == 0x08fc && (op & 0x0600) >= 0x0400) return 0;              // CAS2.W / CAS2.L
    else if ((op & 0xf9c0) == 0x08c0 && (op & 0x0600) && (op & 0x38) >= 0x10) size = 1 << (((op >> 9) & 3) - 1); // CAS
    if (!size) return -1;
    int last = -1;
    for (int k = 0; k < cycles; k++)
        if (clean[k].kind == 'r') last = k;
    if (last < 0) return -1;
    const uint32_t end = clean[last].addr + (uint32_t)clean[last].size, begin = B(end - (uint32_t)size);
    for (int k = 0; k < cycles; k++)
        if (overlap(clean[k].addr, (uint32_t)clean[k].size, begin, (uint32_t)size)) return k;
    return -1;
}

// The handler's repair with DF cleared (UM 6-25)
void repair(uint32_t f, int n, int* next) {
    const uint16_t ssw = (uint16_t)mem.get(f + 0x0a, 2);
    const uint32_t addr = mem.get(f + 0x10, 4);
    int rest = (ssw >> 4) & 3;
    if (rest == 0) rest = 4;
    if (ssw & S_RM) {
        // The whole instruction: the writes of the run without a fault (from the faulted cycle on: the earlier ones
        // are done), its registers and CCR; RTE goes on at the next instruction
        for (int k = n; k < cycles; k++)
            if (clean[k].kind == 'w') mem.put(clean[k].addr, clean[k].size, clean[k].value);
        m68k::Registers r;
        cpu.getRegisters(r);
        memcpy(r.d, want.d, sizeof r.d);
        for (int i = 0; i < 7; i++) r.a[i] = want.a[i];
        r.usp = want.usp;
        cpu.setRegisters(r);
        mem.put(f, 2, (mem.get(f, 2) & 0xffe0) | (want.sr & 0x1f));
        *next = cycles;
    } else if (ssw & S_RW) {
        mem.put(f + 0x2c, 4, mem.get(addr, rest)); // right-justified: the upper bytes are not used
        *next = afterOperand(n, rest);
    } else {
        mem.put(addr, rest, mem.get(f + 0x18, 4) & (rest == 4 ? 0xffffffff : (1u << (8 * rest)) - 1));
        *next = afterOperand(n, rest);
    }

    mem.put(f + 0x0a, 2, ssw & ~S_DF);
}

// Memory after the run with the fault, against the expected bytes (those the run without a fault wrote, with their
// final values): each of them, and every other byte that the faulted run wrote, apart from the frame (which is not
// data of the program), unchanged. Returns false on a difference
uint32_t stamp[MASK + 1], stampNow;
const uint32_t* expAddr;
const uint8_t* expVal;
int expN;
bool rerunRef;
uint32_t skipLo, skipN; // one more range not compared: the frame of a second fault (testSecondFault)
bool sameMemory(uint32_t f, const uint32_t* addr, const uint8_t* val, int n, uint32_t span = 92) {
    for (int i = 0; i < n; i++)
        if (mem.m[addr[i]] != val[i]) return false;
    stampNow++;
    for (int i = 0; i < n; i++) stamp[addr[i]] = stampNow;
    // Written only by the faulted run (the first journal entry of a byte has its value before): unchanged
    for (int i = 0; i < mem.jN; i++) {
        const uint32_t a = mem.jAddr[i];
        if (stamp[a] == stampNow || off(a, f) < span || off(a, skipLo) < skipN) continue;
        stamp[a] = stampNow;
        if (mem.m[a] != mem.jOld[i]) return false;
    }
    return true;
}

// Bytes written by a push of the instruction that was complete before clean call n: a write with FC 5 below the SSP
// at the start that stays above the SSP at the end
bool pushed(uint32_t a, int size, int n) {
    for (int k = 0; k < n; k++) {
        const Access& c = clean[k];
        if (c.kind != 'w' || (c.fc & 4) == 0 || off(c.addr, want.ssp) >= off(ssp0, want.ssp)) continue;
        if (overlap(c.addr, (uint32_t)c.size, a, (uint32_t)size)) return true;
    }
    return false;
}

// Bytes that the frame must not cover (decision b on #40): pushes complete before clean call n, and the faulted
// operand from call n on (its calls: the same kind and function code at ascending addresses one after the other), if
// it is a push; a handler repair writes its rest at the fault address
bool pushedOrFaulted(uint32_t a, int size, int n) {
    if (pushed(a, size, n)) return true;
    for (int k = n; k < cycles; k++) {
        const Access& c = clean[k];
        if (k > n && (c.kind != clean[n].kind || c.fc != clean[n].fc ||
                      c.addr != B(clean[k - 1].addr + (uint32_t)clean[k - 1].size)))
            break;
        if (c.kind != 'w' || (c.fc & 4) == 0 || off(c.addr, want.ssp) >= off(ssp0, want.ssp)) break;
        if (overlap(c.addr, (uint32_t)c.size, a, (uint32_t)size)) return true;
    }
    return false;
}

// Memory below the supervisor SP where the frame f lies, which the instruction uses other than by pushing: a write
// below its SP at its end, or a read from cycle n on (not yet done at the fault) below the SP at its start, as
// SUBX -(A0),-(A7) reads. The frame overwrites such memory on the chip too
bool belowSp(uint32_t f, uint16_t sr, int n) {
    if (!(sr & 0x2000)) return false;
    for (int k = 0; k < cycles; k++) {
        const Access& c = clean[k];
        if ((c.fc & 4) == 0 || !overlap(c.addr, (uint32_t)c.size, f, 92)) continue;
        if (c.kind == 'w' && below(c.addr, want.ssp)) return true;
        if (c.kind == 'r' && k >= n && below(c.addr, ssp0) && !pushed(c.addr, c.size, n)) return true;
    }
    return false;
}


// The run again of a read-modify-write instruction with DF set after one of its writes completed (CAS2's first
// operand, or a cycle of a split CAS operand): the instruction runs again as a whole (UM 6-26), on memory that the
// completed write changed, so its result is that of a run without a fault on that memory, not of the first run
Access again[2048];
int againN;
m68k::Registers againRegs;
uint32_t expAddrBuf[2 * 16384];
uint8_t expValBuf[2 * 16384];

bool wantWrite = false; // CAS / CAS2 with Dc equal to the operands: the run without a fault has to write

void testOpcode(uint16_t op, uint16_t sr, uint16_t ext, bool odd) {
    start(op, sr, ext, odd);
    mem.failAt = -1;
    cpu.step();
    cpu.getRegisters(want);
    cycles = mem.count;
    const bool lockHeld = mem.locked;
    const int lockOns = mem.lockOns;
    keepClean();
    mem.undo();
    // An exception taken by the instruction: the PC at a handler
    const bool exception = want.pc >= handler(0) && want.pc < handler(256) && (want.pc & 15) == 0;
    if (cpu.halted() || exception || cycles > 2048 || mem.overflow) {
        leftOut++;
        mem.overflow = false;
        if (cpu.halted()) cpu.reset(); // not reached in practice: the vectors are valid
        return;
    }
    memcpy(clean, mem.log, sizeof(Access) * (size_t)cycles);
    const int locked = lockedStart(op);
    // The bus lock of the run without a fault (UM 5-39, m68k.h busLock()): held from the first call of the locked
    // sequence to its end, for nothing else, released after the instruction
    if (lockHeld) fail(op, -1, 0, "the bus lock is held after the instruction");
    if (lockOns != (locked >= 0 ? 1 : 0)) fail(op, -1, 0, "the locked sequence is not held by one busLock(true)");
    for (int k = 0; k < cycles; k++)
        if (clean[k].lock != (locked >= 0 && k >= locked)) {
            fail(op, -1, 0, "the bus lock of the run without a fault is not that of the locked sequence");
            break;
        }
    if (wantWrite) {
        bool wrote = false;
        for (int k = 0; k < cycles; k++) wrote = wrote || clean[k].kind == 'w';
        if (!wrote) fail(op, -1, 0, "CAS / CAS2 with Dc equal to the operands did not write (PRM 4-66 to 4-68)");
    }
    for (int n = 0; n < cycles; n++) {
        if (!clean[n].first) continue; // a bus error ends a cycle as a whole: only its first call fails
        for (int df = 0; df < 2; df++) {
            runs++;
            start(op, sr, ext, odd);
            mem.failAt = n;
            cpu.step();
            m68k::Registers r;
            cpu.getRegisters(r);
            if (getenv("DBG") && (cpu.halted() || r.pc != handler(2))) {
                printf("DBG halted %d pc %lx count %d sr %x ssp %lx\n", cpu.halted(), (unsigned long)r.pc, mem.count,
                       r.sr, (unsigned long)r.ssp);
                for (int i = 0; i < mem.count && i < 40 && i < 2048; i++)
                    printf("DBG call %c%d %lx %lx fc%d first%d\n", mem.log[i].kind, mem.log[i].size,
                           (unsigned long)mem.log[i].addr, (unsigned long)mem.log[i].value, mem.log[i].fc,
                           mem.log[i].first);
            }
            if (cpu.halted() || r.pc != handler(2)) {
                fail(op, n, df, cpu.halted() ? "halted" : "not in the bus error handler");
                mem.undo();
                if (cpu.halted()) cpu.reset();
                continue;
            }
            if (mem.count > 2048) {
                fail(op, n, df, "more than 2048 data calls");
                mem.undo();
                continue;
            }
            const uint32_t f = B(r.ssp);
            if ((mem.get(f + 6, 2) >> 12) != 0xb) fail(op, n, df, "not a $B frame");
            // The frame lies just below the SP of the fault: all 32 bits (#181 round 5 and 6: A31-A24, a borrow
            // from bit 24)
            const int32_t dist = (int32_t)(ssp0 - r.ssp);
            if (dist < -0x800000 || dist > 0x800000)
                fail(op, n, df, "SSP in the handler not just below the SSP (A31-A24)");
            for (int i = 0; i < n; i++)
                if (!(mem.log[i] == clean[i])) {
                    fail(op, n, df, "data cycles before the fault differ");
                    break;
                }
            if (mem.locked) fail(op, n, df, "the bus lock is held in the handler (m68k.h busLock())");
            if (mem.lockOns != (locked >= 0 && n >= locked ? 1 : 0))
                fail(op, n, df, "the locked sequence before the fault is not held by one busLock(true)");
            // Between the fault and the handler: only the frame's writes and the vector's read, not locked
            for (int i = n + 1; i < mem.count; i++) {
                const Access& a = mem.log[i];
                const bool frame = a.kind == 'w' && a.fc == 5 && off(a.addr, f) < 92;
                const bool vector = a.kind == 'r' && a.fc == 5 && off(a.addr, VBR + 8) < 4;
                if ((!frame && !vector) || a.lock) {
                    fail(op, n, df, "a data call between the fault and the handler other than the frame and vector, "
                                    "or locked");
                    break;
                }
            }
            if (pushedOrFaulted(f, 92, n))
                fail(op, n, df, "the frame overlaps data pushed before the fault or the faulted push (#40, b)");
            const uint16_t ssw0 = (uint16_t)mem.get(f + 0x0a, 2);
            if (!(ssw0 & S_DF)) fail(op, n, df, "SSW DF is clear (UM 6-24)");
            if (!(ssw0 & S_RB)) fail(op, n, df, "SSW RB is clear (decision 2 on #40)");
            if (B(mem.get(f + 0x10, 4)) != clean[n].addr) fail(op, n, df, "fault address is not the faulted cycle's");
            if (((ssw0 & S_RW) != 0) != (clean[n].kind == 'r')) fail(op, n, df, "SSW RW is not the cycle's direction");
            if ((ssw0 & 7) != clean[n].fc) fail(op, n, df, "SSW FC2-FC0 is not the cycle's function code");
            const bool inLocked = locked >= 0 && n >= locked;
            if (((ssw0 & S_RM) != 0) != inLocked) fail(op, n, df, "SSW RM does not match a locked sequence");
            if (belowSp(f, sr, n)) {
                excluded++;
                mem.undo();
                continue;
            }
            int next = inLocked ? locked : n; // RTE runs a locked sequence again as a whole (UM 6-26)
            const bool rm = inLocked;
            // A handler that completes TAS (A7)+ or -(A7) in supervisor mode would have to move its own frame: such a
            // repair is left out (counted with the runs not compared)
            if (!df && rm && (sr & 0x2000) && B(want.ssp) != B(ssp0)) {
                excluded++;
                mem.undo();
                continue;
            }
            // What the run after the RTE has to give: by default the run without a fault
            const Access* exp = clean;
            int expCycles = cycles;
            const m68k::Registers* expRegs = &want;
            expAddr = cleanAddr;
            expVal = cleanVal;
            expN = cleanN;
            bool written = false; // a write of the locked sequence completed before the fault
            for (int k = locked; inLocked && k < n; k++) written = written || clean[k].kind == 'w';
            rerunRef = df && written;
            if (rerunRef) {
                againRuns++;
                // The reference: the instruction from its start without a fault, on the memory as the fault left it
                const int j0 = mem.jN;
                static m68k::CpuState st;
                cpu.saveState(st);
                start(op, sr, ext, odd);
                mem.failAt = -1;
                cpu.step();
                againN = mem.count < 2048 ? mem.count : 2048;
                memcpy(again, mem.log, sizeof(Access) * (size_t)againN);
                cpu.getRegisters(againRegs);
                // Its bytes with their final values, then those that the faulted run wrote before (not the frame)
                stampNow++;
                expN = 0;
                for (int i = j0; i < mem.jN; i++) {
                    const uint32_t a = mem.jAddr[i];
                    if (stamp[a] == stampNow) continue;
                    stamp[a] = stampNow;
                    expAddrBuf[expN] = a;
                    expValBuf[expN++] = mem.m[a];
                }
                mem.undoTo(j0);
                for (int i = 0; i < j0; i++) {
                    const uint32_t a = mem.jAddr[i];
                    if (stamp[a] == stampNow || off(a, f) < 92) continue;
                    stamp[a] = stampNow;
                    expAddrBuf[expN] = a;
                    expValBuf[expN++] = mem.m[a];
                }
                if (!cpu.loadState(st)) fail(op, n, df, "loadState() refused the state in the handler");
                exp = again;
                expCycles = againN;
                expRegs = &againRegs;
                expAddr = expAddrBuf;
                expVal = expValBuf;
                mem.count = 0;
            }
            if (!df) repair(f, n, &next);
            if (next < 0) {
                fail(op, n, df, "SIZE of the frame does not fit the calls of the faulted operand");
                mem.undo();
                continue;
            }
            const int from = mem.count;
            mem.lockOns = 0;
            cpu.step(); // RTE
            cpu.getRegisters(r);
            if (cpu.halted()) {
                fail(op, n, df, "halted at the RTE");
                mem.undo();
                cpu.reset();
                continue;
            }
            if (mem.locked) fail(op, n, df, "the bus lock is held after the RTE");
            if (mem.lockOns != (df && inLocked ? 1 : 0))
                fail(op, n, df, "the locked sequence run again is not held by one busLock(true)");
            if (!same(r, *expRegs) && getenv("DBG")) {
                for (int i = 0; i < 8; i++)
                    printf("DBG d%d %08lx/%08lx a%d %08lx/%08lx\n", i, (unsigned long)r.d[i],
                           (unsigned long)expRegs->d[i], i, (unsigned long)r.a[i], (unsigned long)expRegs->a[i]);
                printf("DBG usp %08lx/%08lx ssp %08lx/%08lx sr %04x/%04x pc %08lx/%08lx\n", (unsigned long)r.usp,
                       (unsigned long)expRegs->usp, (unsigned long)r.ssp, (unsigned long)expRegs->ssp, r.sr,
                       expRegs->sr, (unsigned long)r.pc, (unsigned long)expRegs->pc);
            }
            if (!same(r, *expRegs))
                fail(op, n, df, rerunRef ? "registers differ from the run again" : "registers differ from the run "
                                                                                   "without a fault");
            // The data calls after the RTE, without the RTE's reads of its frame: those of the run without a fault from
            // next on: the faulted cycle (DF set), the cycle after the faulted operand (DF cleared), the start of the
            // locked sequence (a read-modify-write with DF set, UM 6-26; the calls of the run again if a write of it
            // had completed), the end (one completed by the handler). The lock flag of each call is compared too: a
            // locked sequence run again takes the lock again (decision c on #40)
            int k = next;
            bool ok = mem.count <= 2048;
            for (int i = from; i < mem.count && ok; i++) {
                const Access& a = mem.log[i];
                if (a.kind == 'r' && (a.fc & 4) && off(a.addr, f) < 92) continue;
                ok = k < expCycles && a == exp[k];
                k++;
            }
            ok = ok && k == expCycles;
            if (!ok) fail(op, n, df, "data cycles after the RTE differ from the run without a fault (or again)");
            if (getenv("DBG") && !ok) {
                printf("DBG ssw %04lx addr %lx next %d f %lx\n", (unsigned long)mem.get(f + 0x0a, 2),
                       (unsigned long)mem.get(f + 0x10, 4), next, (unsigned long)f);
                for (int i = 0; i < expCycles; i++)
                    printf("DBG expected %c%d %lx %lx fc%d lock%d\n", exp[i].kind, exp[i].size,
                           (unsigned long)exp[i].addr, (unsigned long)exp[i].value, exp[i].fc, exp[i].lock);
                for (int i = from; i < mem.count && i < 2048; i++)
                    printf("DBG after %c%d %lx %lx fc%d first%d lock%d\n", mem.log[i].kind, mem.log[i].size,
                           (unsigned long)mem.log[i].addr, (unsigned long)mem.log[i].value, mem.log[i].fc,
                           mem.log[i].first, mem.log[i].lock);
            }
            if (!sameMemory(f, expAddr, expVal, expN))
                fail(op, n, df, rerunRef ? "memory differs from the run again" : "memory differs from the run without "
                                                                                 "a fault");
            mem.undo();
        }
    }
}

// A second fault while the RTE continues the instruction (#181, round 3 of its review: a second $B before the rerun
// reached the completed operands wrote to a wrong address): after the first data fault, whose handler leaves DF set
// (or repairs the operand and clears it), each call of the RTE's step fails in turn that starts a bus cycle, data or
// program (an extension word, the next opcode); not the RTE's reads of its frame. Every handler from there is an RTE
// that leaves its frame as it is (UM 6-25, 6-26: DF set, the cycle run again). Then the steps go on until the
// instruction is done: the registers and the memory have to be those of the run without a fault (the frames below the
// SSP not compared). The bus calls are not compared here. Run for the 32-bit port, supervisor mode, even address
// registers; a run whose second frame, a $A at the end of the instruction, lies over bytes that the instruction wrote
// below its final SP is left out
long secondRuns, secondTaken, secondLeftOut;
void testSecondFault(uint16_t op, uint16_t ext) {
    const uint16_t sr = 0x2700;
    start(op, sr, ext, false);
    mem.failAt = -1;
    cpu.step();
    cpu.getRegisters(want);
    cycles = mem.count;
    keepClean();
    mem.undo();
    const bool exception = want.pc >= handler(0) && want.pc < handler(256) && (want.pc & 15) == 0;
    if (cpu.halted() || exception || cycles > 2048 || mem.overflow) {
        mem.overflow = false;
        if (cpu.halted()) cpu.reset();
        return;
    }
    memcpy(clean, mem.log, sizeof(Access) * (size_t)cycles);
    const int locked = lockedStart(op);
    for (int n = 0; n < cycles; n++) {
        if (!clean[n].first) continue;
        const bool inLocked = locked >= 0 && n >= locked;
        bool written = false; // a locked sequence run again after a completed write: another result (testOpcode)
        for (int k = locked; inLocked && k < n; k++) written = written || clean[k].kind == 'w';
        for (int df = 0; df < 2; df++) {
            if (df && written) continue;
            if (!df && inLocked && B(want.ssp) != B(ssp0)) continue; // a repair that moves its own frame (testOpcode)
            for (long j = 0; j < 400; j++) {
                start(op, sr, ext, false);
                mem.failAt = n;
                cpu.step();
                m68k::Registers r;
                cpu.getRegisters(r);
                const uint32_t f = B(r.ssp);
                if (cpu.halted() || r.pc != handler(2) || belowSp(f, sr, n)) {
                    if (cpu.halted()) cpu.reset();
                    mem.undo();
                    break; // the first fault alone: testOpcode reports it
                }
                int next = n;
                if (!df) repair(f, n, &next);
                if (next < 0) {
                    mem.undo();
                    break;
                }
                mem.frameLo = f;
                mem.secondFailed = false;
                mem.failAllAt = mem.allCount + j;
                mem.trace = getenv("TRACE") && j == atol(getenv("TRACE")); // the calls of the RTE's step
                if (mem.trace) printf("TRACE opcode %04x cycle %d df %d f %lx\n", op, n, df, (unsigned long)f);
                cpu.step(); // RTE, and the second fault in it
                const bool reached = mem.failAllAt < 0;
                mem.failAllAt = -1;
                if (!reached) { // the step made j calls or fewer: each of them has been tried
                    mem.undo();
                    break;
                }
                if (!mem.secondFailed) { // not the start of a bus cycle, or a read of the frame
                    mem.undo();
                    continue;
                }
                secondRuns++;
                uint32_t low = f;
                int steps = 0;
                skipN = 0;
                cpu.getRegisters(r);
                if (r.pc == handler(2)) {
                    secondTaken++;
                    // A second frame over bytes that the instruction wrote below its final SP: only a destination
                    // (A7)+ in supervisor mode, which A7 has passed (ORI / BCHG / MOVE ... to (A7)+; 288 runs). They
                    // are popped, below the SP when the $A frame of the next opcode's fetch is taken at the end of the
                    // instruction, as under an interrupt. A push (-(A7)) stays above the final SP and is compared.
                    // Left out, counted; LEFTOUT=1 lists them
                    const uint32_t f2 = B(r.ssp), size2 = (mem.get(f2 + 6, 2) >> 12) == 0xa ? 32 : 92;
                    skipLo = f2 & MASK; // the bytes as the journal keeps them
                    skipN = size2;
                    bool over = false;
                    for (int i = 0; i < cleanN && size2 == 32; i++)
                        over = over || (below(cleanAddr[i], want.ssp) && off(cleanAddr[i], f2) < size2);
                    if (over && getenv("LEFTOUT")) printf("LEFTOUT %04x cycle %d df %d call %ld\n", op, n, df, j);
                    if (over) {
                        secondLeftOut++;
                        mem.undo();
                        mem.trace = false;
                        continue;
                    }
                }
                while (!cpu.halted() && !(r.pc == want.pc && r.ssp == want.ssp) && steps < 12) {
                    if (below(r.ssp, low)) low = B(r.ssp);
                    cpu.step();
                    cpu.getRegisters(r);
                    steps++;
                }
                char what[96];
                const char* e = cpu.halted() ? "halted" : !same(r, want) ? "registers differ" :
                                !sameMemory(low, cleanAddr, cleanVal, cleanN, off(ssp0, low)) ? "memory differs"
                                                                                              : nullptr;
                if (e) {
                    snprintf(what, sizeof what, "second fault at call %ld of the RTE's step: %s", j, e);
                    fail(op, n, df, what);
                }
                if (cpu.halted()) cpu.reset();
                mem.undo();
                mem.trace = false;
                skipN = 0;
            }
        }
    }
}

int casKind(uint16_t op) {
    if ((op & 0xf9ff) == 0x08fc && (op & 0x0600) >= 0x0400) return 2;
    if ((op & 0xf9c0) == 0x08c0 && (op & 0x0600) && (op & 0x38) >= 0x10 && (op & 0x3f) < 0x3a) return 1;
    return 0;
}

void testCasSuccess(uint16_t op, uint16_t sr, bool odd) {
    const int kind = casKind(op);
    if (!kind) return;
    const uint16_t ext = kind == 2 ? 0xa040 : 0x0045;
    dcReg0 = kind == 2 ? 0 : 5;
    useExt2 = true;
    ext2 = kind == 2 ? 0xb0c2 : ext;
    if (kind == 2) {
        const int size = (op & 0x0600) == 0x0600 ? 4 : 2;
        dc0 = mem.get(aStart(2, odd), size); // (A2), (A3)
        dc2 = mem.get(aStart(3, odd), size);
    } else {
        // The operand's address: the first call of the locked sequence of a first run
        start(op, sr, ext, odd);
        mem.failAt = -1;
        cpu.step();
        cycles = mem.count < 2048 ? mem.count : 2048;
        memcpy(clean, mem.log, sizeof(Access) * (size_t)cycles);
        mem.undo();
        if (cpu.halted()) cpu.reset();
        const int k = lockedStart(op);
        if (k < 0) {
            useExt2 = false;
            return; // the run takes an exception: testOpcode() counts it as left out
        }
        const int size = 1 << (((op >> 9) & 3) - 1);
        dc0 = mem.get(clean[k].addr, size);
        dc2 = 0;
    }
    setDc = wantWrite = true;
    testOpcode(op, sr, ext, odd);
    useExt2 = setDc = wantWrite = false;
}

} // namespace

int main(int argc, char** argv) {
    mem.cpu = &cpu;
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68020) || !cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: the library was built without the MC68020\n");
        return 1;
    }
    for (uint32_t a = 0; a <= MASK; a += 2) {
        mem.m[a] = (uint8_t)(NOP >> 8);
        mem.m[a + 1] = (uint8_t)NOP;
    }
    for (int v = 0; v < 256; v++) {
        const uint32_t h = handler(v);
        mem.m[VBR + 4 * v] = (uint8_t)(h >> 24);
        mem.m[VBR + 4 * v + 1] = (uint8_t)(h >> 16);
        mem.m[VBR + 4 * v + 2] = (uint8_t)(h >> 8);
        mem.m[VBR + 4 * v + 3] = (uint8_t)h;
        mem.m[h] = (uint8_t)(RTE >> 8);
        mem.m[h + 1] = (uint8_t)RTE;
    }
    // What the returns (RTS, RTR, RTD, RTE) take from both stacks: SR or CCR $2700, an even PC, format 0
    const uint32_t stacks[] = {SSP, USP};
    for (uint32_t sp : stacks) {
        const uint8_t w[] = {0x27, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        memcpy(mem.m + sp, w, sizeof w);
    }
    mem.jN = 0; // the base state
    unsigned first = 0, last = 0xffff;
    if (argc >= 3) { // a range of opcodes, for a quick run
        first = (unsigned)strtoul(argv[1], nullptr, 16);
        last = (unsigned)strtoul(argv[2], nullptr, 16);
    }
    const uint16_t kModes[] = {0x2700, 0x0700};
    const int kWidths[] = {32, 16, 8};
    for (int width : kWidths) {
        mem.width = width;
        for (uint16_t sr : kModes)
            for (int odd = 0; odd < 2; odd++)
                for (unsigned o = first; o <= last; o++) {
                    testOpcode((uint16_t)o, sr, 0x3000, odd != 0);
                    testCasSuccess((uint16_t)o, sr, odd != 0);
                }
    }
    // The second fault: every opcode (32-bit port, supervisor mode)
    mem.width = 32;
    for (unsigned o = first; o <= last; o++) testSecondFault((uint16_t)o, 0x3000);
    printf("second fault: %ld runs, %ld of them taken in the RTE's step, %ld left out (a $A frame over bytes "
           "written to (A7)+)\n", secondRuns, secondTaken, secondLeftOut);
    const long kSecondLeftOutMax = 300; // 288 at the time of writing
    if (first == 0 && last == 0xffff && secondLeftOut > kSecondLeftOutMax) {
        printf("  %ld second-fault runs left out, more than the bound %ld\n", secondLeftOut, kSecondLeftOutMax);
        failures++;
    }
    // The runs left out may not grow unnoticed: a bug could hide there. The bound holds for the full run (all opcodes,
    // as ctest runs it); 1488 at the time of writing (1376, and 112 handler repairs of CAS (A7)+ / -(A7) that writes)
    const long kExcludedMax = 1500;
    if (first == 0 && last == 0xffff && excluded > kExcludedMax) {
        printf("  %ld runs not compared, more than the bound %ld\n", excluded, kExcludedMax);
        failures++;
    }
    // The 68EC020 pass: every EC_STEP-th opcode (7 by default; EC_STEP=1 for all), all port widths and modes, and
    // the second fault. Its runs are not in the bounds above
    const long ecStep = getenv("EC_STEP") ? atol(getenv("EC_STEP")) : 7;
    // Five passes: the top bytes set (SSP $9A008000); A0-A3 across $01000000 and $00000000; the SSP at a 16 MB boundary
    // ($01000000, just above and below; #181 round 6: MOVEM -(A7) borrowing from bit 24). Not both at a boundary at
    // once: the stack below $01000000 and the operands below it are the same memory on a 24-bit bus
    const uint32_t kEcSsp[] = {TOP_SSP | SSP, TOP_SSP | SSP, 0x01000000, 0x01000004, 0x00fffffc};
    if (m68k::Cpu::modelAvailable(m68k::Model::M68EC020) && cpu.setModel(m68k::Model::M68EC020) && ecStep > 0) {
        ec = true;
        for (int pass = 0; pass < 5; pass++) {
            ssp0 = kEcSsp[pass];
            nearBoundary = pass == 1;
            const long runs0 = runs, failures0 = failures, second0 = secondRuns;
            for (int width : kWidths) {
                mem.width = width;
                for (uint16_t sr : kModes)
                    for (int odd = 0; odd < 2; odd++)
                        for (unsigned o = first; o <= last; o++) {
                            if (o % (unsigned)ecStep) continue;
                            testOpcode((uint16_t)o, sr, 0x3000, odd != 0);
                            testCasSuccess((uint16_t)o, sr, odd != 0);
                        }
            }
            mem.width = 32;
            for (unsigned o = first; o <= last; o++)
                if (o % (unsigned)ecStep == 0) testSecondFault((uint16_t)o, 0x3000);
            printf("68EC020, SSP $%08x%s (every %ld. opcode): %ld runs, %ld second-fault runs, %ld failures\n",
                   (unsigned)ssp0, nearBoundary ? ", A0-A3 at the boundaries" : "", ecStep,
                   runs - runs0, secondRuns - second0, (long)(failures - failures0));
        }
        if (busAboveA23) {
            printf("  68EC020: %ld bus calls with an address above A23\n", busAboveA23);
            failures++;
        }
    } else {
        printf("68EC020 passes not run (not in the build)\n");
    }
    if (failures) {
        printf("failures by the opcode's high byte:");
        for (int h = 0; h < 256; h++)
            if (failByHigh[h]) printf(" %02x:%ld", h, failByHigh[h]);
        printf("\n");
        for (int i = 0; i < 64 && kinds[i]; i++) printf("  %7ld  %s\n", kindCount[i], kinds[i]);
    }
    printf("%ld runs, %ld not compared (memory below the supervisor SP where the frame lies, or a handler that would "
           "move its frame), %ld opcodes left out\n",
           runs, excluded, leftOut);
    printf("%ld runs again after a completed write of a locked sequence\n", againRuns);
    printf(failures ? "FAIL: m68020 continuation (%d failures)\n" : "PASS: m68020 continuation (%d failures)\n",
           failures);
    return failures ? 1 : 0;
}
