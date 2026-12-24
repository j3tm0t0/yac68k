// Continuation after RTE of the MC68010's format $8 frame, for every opcode in the supervisor and the user mode (and
// MOVEM to registers with masks that hold A7, MOVES in both directions): each bus cycle of each instruction fails in
// turn, and then each later cycle a second time after the first RTE. The handler is an RTE (RR clear: the CPU runs the
// cycle again), or does the cycle itself first and sets RR. After the RTE, the registers have to be those of the run
// without a fault, and the bus cycles those of that run from the faulted one on (UM 6.3.9.2, 6.4). Also checks that the
// log of an instruction always fits the frame's internal words (frame kind 2 is never used), which #77 asks to show.
//
// The values are chosen so that the operands are in memory, even, and away from the code, the vectors, the handlers
// and the stack. An instruction whose run without a fault halts, takes an address error, or leaves SSP odd or low is
// left out (counted).
#include <yac68k/m68k.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef YAC68K_WITH_68010
int main() {
    printf("SKIPPED: the build has no 68010\n");
    return 0;
}
#else

namespace {

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000;
const uint16_t RTE = 0x4e73, NOP = 0x4e71;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }

struct Access {
    uint32_t addr;
    bool write, rmw;
    int fc, size;
    uint16_t value;
    bool operator==(const Access& o) const {
        return addr == o.addr && write == o.write && rmw == o.rmw && fc == o.fc && size == o.size &&
               value == o.value;
    }
};

class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    m68k::Cpu* cpu = nullptr;
    Access log[1024];
    int count = 0;
    int failAt = -1;
    bool rmw = false;
    // Undo journal: every write since clear(). Large enough for a whole run (the fill of the MOVEM data alone is 4096
    // writes); a run that overflows it stops the test, so that each run starts from the same memory
    static const int JOURNAL = 65536;
    uint16_t jAddr[JOURNAL];
    uint8_t jOld[JOURNAL];
    int jN = 0;

    void set8(uint32_t a, uint8_t v) {
        a &= 0xffff;
        if (jN == JOURNAL) {
            printf("FAIL: the undo journal is full\n");
            exit(1);
        }
        jAddr[jN] = (uint16_t)a;
        jOld[jN++] = m[a];
        m[a] = v;
    }
    void w16(uint32_t a, uint16_t v) {
        set8(a, (uint8_t)(v >> 8));
        set8(a + 1, (uint8_t)v);
    }
    void base16(uint32_t a, uint16_t v) { // the base state, not journaled
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)(m[a & 0xffff] << 8 | m[(a + 1) & 0xffff]); }
    void undo() {
        while (jN > 0) {
            jN--;
            m[jAddr[jN]] = jOld[jN];
        }
    }
    void cycle(uint32_t a, bool write, int fc, int size, uint16_t value) {
        if (count == failAt) {
            failAt = -1;
            rmw = false; // busError() does not come back to tasRead() / tasWrite()
            cpu->busError(a, write, fc);
        }
        if (count < 1024) log[count] = Access{a & 0xffffff, write, rmw, fc, size, value};
        count++;
    }
    uint8_t read8(uint32_t a, int fc) override {
        cycle(a, false, fc, 1, m[a & 0xffff]);
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        cycle(a, false, fc, 2, r16(a));
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        cycle(a, true, fc, 1, v);
        set8(a, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        cycle(a, true, fc, 2, v);
        w16(a, v);
    }
    uint8_t tasRead(uint32_t a, int fc) override {
        rmw = true;
        uint8_t v = read8(a, fc);
        rmw = false;
        return v;
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        rmw = true;
        write8(a, v, fc);
        rmw = false;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);
int failures = 0, reported = 0;

void fail(uint16_t op, int n, int rr, const char* what) {
    failures++;
    if (reported++ < 40) printf("  opcode %04x, bus cycle %d%s: %s\n", op, n, rr ? ", RR set" : "", what);
}

// sr: the supervisor or the user mode. ext: the extension words (a MOVEM mask). data: if not 0, the words of the
// operands at $3000 to $3fff (even values, which MOVEM can load into A7)
m68k::Registers start(uint16_t op, uint16_t sr, uint16_t ext = 0x3000, uint16_t data = 0) {
    for (int i = 0; i < 8; i++) mem.w16(CODE + 2 + 2 * (uint32_t)i, ext);
    if (data) { // also on the stacks, for MOVEM (A7)+ (with A7 in the mask, a fault after its load uses that SSP)
        for (uint32_t a = 0x3000; a < 0x4000; a += 2) mem.w16(a, data);
        for (uint32_t a = 0; a < 0x40; a += 2) {
            mem.w16(SSP + a, data);
            mem.w16(USP + a, data);
        }
    }
    // On both stacks, what the returns (RTS, RTR, RTD, RTE) take: SR or CCR $2700, an even PC, format 0
    const uint32_t stacks[] = {SSP, USP};
    for (uint32_t sp : stacks) {
        if (data) break;
        mem.w16(sp, 0x2700);
        mem.w16(sp + 2, 0);
        mem.w16(sp + 4, 0x2000);
        mem.w16(sp + 6, 0);
    }
    mem.w16(CODE, op);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = 0x3000 + 0x100 * (uint32_t)i;
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = op;
    r.prefetch[1] = mem.r16(CODE + 2);
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    if (!cpu.setControlRegisters(c)) fail(op, -1, 0, "setControlRegisters");
    mem.count = 0;
    return r;
}

bool same(const m68k::Registers& a, const m68k::Registers& b) {
    return memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 && a.usp == b.usp &&
           a.ssp == b.ssp && a.sr == b.sr && a.pc == b.pc && a.prefetch[0] == b.prefetch[0] &&
           a.prefetch[1] == b.prefetch[1];
}

// Does the failed cycle in software (UM 6.3.9.2) and sets RR. A read-modify-write read: the write too
void complete(uint32_t frame, const Access& a) {
    const uint16_t ssw = mem.r16(frame + 8);
    const uint16_t value = (ssw & 0x0200) && (ssw & 0x0400) ? (uint16_t)(a.value << 8) : a.value;
    if (ssw & 0x0100) {
        mem.w16(frame + ((ssw & 0x2000) ? 24 : 20), value);
        if (ssw & 0x0800) mem.set8(a.addr, (uint8_t)(a.value | 0x80));
    } else {
        const uint16_t out = mem.r16(frame + 16);
        if (ssw & 0x0200) mem.set8(a.addr, (uint8_t)((ssw & 0x0400) ? out >> 8 : out));
        else mem.w16(a.addr, out);
    }
    mem.w16(frame + 8, ssw | 0x8000);
}

Access clean[1024];
int cycles;
m68k::Registers want;
long runs, skipped, maxLog;

// The bus cycle of the clean run that comes first after an RTE for a fault in cycle n
int nextCycle(int n, int rr) {
    const Access& a = clean[n];
    if (a.rmw) return rr ? (a.write ? n + 1 : n + 2) : (a.write ? n - 1 : n);
    return rr ? n + 1 : n;
}

// The bytes that the -(A7) operands of an instruction in supervisor mode take below SSP, where the frame must not go
// (docs/m68010.md): 4 for each -(A7) (also for a few opcodes whose bits only look like it), MOVEM its transfers
uint32_t pushed(uint16_t op, uint16_t ext, bool super) {
    if (!super) return 0;
    if (op == 0x48a7 || op == 0x48e7) {
        uint32_t n = 0;
        for (int b = 0; b < 16; b++) n += (ext >> b) & 1;
        return n * (op == 0x48e7 ? 4 : 2);
    }
    uint32_t bytes = (op & 0x3f) == 0x27 ? 4 : 0;
    const int top = op >> 12;
    if (top >= 1 && top <= 3 && ((op >> 6) & 0x3f) == 0x3c) bytes += 4; // MOVE to -(A7)
    const bool rm = (top == 8 || top == 9 || top == 12 || top == 13) && (op & 0x0100) && ((op >> 3) & 0x27) == 0x21 &&
                    ((op >> 6) & 3) != 3; // ADDX, SUBX, ABCD, SBCD -(Ay),-(Ax)
    if (rm && (op & 7) == 7) bytes += 4;
    if (rm && ((op >> 9) & 7) == 7) bytes += 4;
    return bytes;
}
uint32_t pushedLow; // SSP minus pushed(): set for each opcode

// An access of the run without a fault in the frame at frame, to memory that the instruction has not pushed: data below
// SP, which the frame overwrites, as an interrupt's would (docs/m68010.md). Writes before cycle next (made before the
// fault, or by the handler: the frame then overwrites them, or they overwrite the frame), and reads from cycle next on
// (after the RTE they read what the frame left). A write after the fault comes when the frame is gone
bool clobbered(int next, uint32_t frame) {
    for (int k = 0; k < cycles; k++) {
        if ((clean[k].write ? k >= next : k < next) || clean[k].addr + 1 < frame || clean[k].addr >= frame + 58)
            continue;
        if (clean[k].addr < pushedLow || clean[k].addr >= SSP) return true;
    }
    return false;
}

// In the handler of the fault in clean cycle n: checks the frame, does the cycle with rr set. Returns the frame, or 0
uint32_t inHandler(uint16_t op, int n, int rr) {
    m68k::Registers r;
    cpu.getRegisters(r);
    if (cpu.halted() || r.pc != handler(2)) {
        fail(op, n, rr, "not in the bus error handler");
        return 0;
    }
    const uint32_t frame = r.ssp;
    if ((mem.r16(frame + 26) & 7) == 2) fail(op, n, rr, "the log does not fit the frame");
    if ((mem.r16(frame + 42) & 0xff) >= 64) fail(op, n, rr, "64 bus cycles or more before the fault");
    if ((mem.r16(frame + 42) >> 8) > maxLog) maxLog = mem.r16(frame + 42) >> 8;
    // The frame goes below a pushed operand: the handler can write it (RR set) without writing into its own frame
    if (rr && clean[n].write && clean[n].addr + 1 >= frame && clean[n].addr < frame + 58 &&
        clean[n].addr >= pushedLow && clean[n].addr < SSP)
        fail(op, n, rr, "the faulted write is in the frame");
    if (rr) complete(frame, clean[n]);
    return frame;
}

// The memory that the run without a fault has written, as it has left it
uint8_t written[1024 * 2];

// After the last RTE, which started at bus cycle from and goes on at clean cycle next: the registers, the cycles, and
// the memory that the instruction writes (a frame over what it had written before the fault would show there)
void compareEnd(uint16_t op, int n, int rr, int from, int next) {
    m68k::Registers r;
    cpu.getRegisters(r);
    if (cpu.halted()) {
        fail(op, n, rr, "halted at the RTE");
        return;
    }
    if (!same(r, want)) fail(op, n, rr, "registers differ from the run without a fault");
    for (int k = 0; k < cycles; k++)
        if (clean[k].write && (mem.m[clean[k].addr & 0xffff] != written[2 * k] ||
                               (clean[k].size != 1 && mem.m[(clean[k].addr + 1) & 0xffff] != written[2 * k + 1]))) {
            fail(op, n, rr, "memory written by the instruction differs from the run without a fault");
            break;
        }
    if (mem.count - from - 26 != cycles - next) {
        fail(op, n, rr, "number of bus cycles after the RTE");
        return;
    }
    for (int k = next, i = from + 26; k < cycles; k++, i++)
        if (!(mem.log[i] == clean[k])) {
            fail(op, n, rr, "bus cycles after the RTE differ");
            return;
        }
}

// Every opcode in one mode with the given extension words and operands. twice: also a second fault in each cycle after
// the first one
long testAll(unsigned first, unsigned last, uint16_t sr, uint16_t ext, uint16_t data) {
    long left = 0;
    for (unsigned o = first; o <= last; o++) {
        const uint16_t op = (uint16_t)o;
        start(op, sr, ext, data);
        cpu.step();
        cpu.getRegisters(want);
        cycles = mem.count;
        pushedLow = SSP - pushed(op, ext, (sr & 0x2000) != 0);
        for (int k = 0; k < cycles; k++) {
            written[2 * k] = mem.m[mem.log[k].addr & 0xffff];
            written[2 * k + 1] = mem.m[(mem.log[k].addr + 1) & 0xffff];
        }
        mem.undo();
        // Also left out: an SSP at the end that is odd (MOVEA to A7 from memory full of NOPs: a fault then is a double
        // fault) or low (MOVEA, EXG to A7 from a data register: the frame would overwrite the vectors)
        if (cpu.halted() || want.pc == handler(3) || (want.ssp & 1) || want.ssp < 0x400 || cycles > 1024) {
            left++;
            continue;
        }
        memcpy(clean, mem.log, sizeof(Access) * (size_t)cycles);
        for (int n = 0; n < cycles; n++) {
            for (int rr = 0; rr < 2; rr++) {
                runs++;
                start(op, sr, ext, data);
                mem.failAt = n;
                cpu.step();
                const uint32_t frame = inHandler(op, n, rr);
                if (!frame) {
                    mem.undo();
                    continue;
                }
                for (int i = 0; i < n; i++)
                    if (!(mem.log[i] == clean[i])) {
                        fail(op, n, rr, "bus cycles before the fault differ");
                        break;
                    }
                const int next = nextCycle(n, rr);
                if (clobbered(next, frame)) {
                    skipped++;
                    mem.undo();
                    continue;
                }
                const int from = mem.count;
                cpu.step(); // RTE
                compareEnd(op, n, rr, from, next);
                mem.undo();
                // A second fault, in a cycle after the first one, in the instruction that RTE runs again
                for (int k = next; k < cycles; k++) {
                    for (int rr2 = 0; rr2 < 2; rr2++) {
                        runs++;
                        start(op, sr, ext, data);
                        mem.failAt = n;
                        cpu.step();
                        const uint32_t f1 = inHandler(op, n, rr);
                        mem.failAt = mem.count + 26 + (k - next);
                        cpu.step(); // RTE, a fault in clean cycle k
                        const uint32_t f2 = f1 ? inHandler(op, k, rr2) : 0;
                        const int next2 = nextCycle(k, rr2);
                        if (!f2 || clobbered(next, f1) || clobbered(next2, f2)) {
                            mem.undo();
                            continue;
                        }
                        const int from2 = mem.count;
                        cpu.step(); // RTE
                        compareEnd(op, k, rr2, from2, next2);
                        mem.undo();
                    }
                }
            }
        }
    }
    return left;
}

} // namespace

int main(int argc, char** argv) {
    mem.cpu = &cpu;
    memset(mem.m, 0, sizeof mem.m);
    for (uint32_t a = 0; a < 0x10000; a += 2) mem.base16(a, NOP);
    for (int v = 2; v < 256; v++) {
        mem.base16(4 * (uint32_t)v, (uint16_t)(handler(v) >> 16));
        mem.base16(4 * (uint32_t)v + 2, (uint16_t)handler(v));
    }
    mem.base16(handler(2), RTE);
    if (!cpu.setModel(m68k::Model::M68010)) {
        printf("FAIL: no 68010\n");
        return 1;
    }
    unsigned first = 0, last = 0xffff;
    if (argc == 3) { // a range of opcodes, for a quick run
        sscanf(argv[1], "%x", &first);
        sscanf(argv[2], "%x", &last);
    }
    long left = 0;
    const uint16_t kModes[] = {0x2700, 0x0700};
    for (uint16_t sr : kModes) {
        left += testAll(first, last, sr, 0x3000, 0);
        // MOVEM to registers with A7 and others in the mask, from operands that A7 can take
        // and MOVEM to memory with the same masks: empty, A7 (bit 15, or bit 0 for -(An)), some, all
        const uint16_t kMasks[] = {0x0000, 0x8000, 0x8001, 0xc0ff, 0xffff};
        const unsigned kMovem[][2] = {{0x4880, 0x48ff}, {0x4c80, 0x4cff}};
        for (uint16_t mask : kMasks)
            for (const unsigned* range : kMovem) {
                const unsigned lo = first > range[0] ? first : range[0], hi = last < range[1] ? last : range[1];
                if (lo <= hi) left += testAll(lo, hi, sr, mask, 0x6000);
            }
        // MOVES register to memory, and with an address register (the other extension words)
        const uint16_t kMoves[] = {0x3800, 0xb000, 0xb800};
        for (uint16_t ext : kMoves) {
            const unsigned lo = first > 0x0e00 ? first : 0x0e00, hi = last < 0x0eff ? last : 0x0eff;
            if (lo <= hi) left += testAll(lo, hi, sr, ext, 0);
        }
    }
    printf("%ld runs (%ld not compared: data below SP that the frame overwrites, as an interrupt's would), %ld opcodes "
           "left out, at most %ld words of read data in a frame\n",
           runs, skipped, left, maxLog);
    printf(failures ? "FAIL: m68010 continuation (%d failures)\n" : "PASS: m68010 continuation (%d failures)\n",
           failures);
    return failures ? 1 : 0;
}

#endif
