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
// is not kept on the chip either (an interrupt overwrites it); and a handler repair of TAS (A7)+ / -(A7) in supervisor
// mode, which would have to move the handler's own frame. A read-modify-write with DF set is run again as a whole
// (UM 6-26), so its reads come again.
// Ports of 32, 16 and 8 bits, even and odd address registers (misaligned operands). DBG=1 in the environment prints
// the calls of a failing run.
// Also checked in each run: between the fault and the handler only the frame is written and the vector read; the frame
// does not overlap data pushed before the fault; the fault address, RW and FC2-FC0 are those of the faulted cycle; RM
// is set exactly for a fault in the locked sequence of TAS / CAS / CAS2 (found from the opcode and the clean calls);
// SIZE covers whole cycles of one operand. Bus cycles are found by portWidth(), which m68k.h asks once per cycle before
// its calls (a cycle of 2 or 3 bytes can be two calls): only the first call of a cycle is failed.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MASK = 0xfffff;
const uint16_t RTE = 0x4e73, NOP = 0x4e71;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }

const uint16_t S_DF = 0x0100, S_RM = 0x0080, S_RW = 0x0040;

struct Access {
    char kind; // 'r' or 'w'; 'R' / 'W' for the call that failed
    int size;
    uint32_t addr;
    uint32_t value;
    int fc;
    bool first; // the first call of a bus cycle (portWidth() came before it)
    bool operator==(const Access& o) const {
        return kind == o.kind && size == o.size && addr == o.addr && value == o.value && fc == o.fc &&
               first == o.first;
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
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) != 1) return; // program and CPU space: not logged, never failed
        const bool first = cycleStart;
        cycleStart = false;
        if (count == failAt) {
            failAt = -1;
            if (count < 2048) log[count] = Access{kind == 'r' ? 'R' : 'W', size, a, v, fc, first}; // the failed call
            count++;
            cpu->busError(a, kind == 'w', fc);
        }
        if (count < 2048) log[count] = Access{kind, size, a, v, fc, first};
        count++;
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
    // Asked once per bus cycle, before its calls (m68k.h): the cycle boundaries
    int portWidth(uint32_t, int) override {
        cycleStart = true;
        return width;
    }
};

Mem mem;
m68k::Cpu cpu(&mem);
int failures = 0, reported = 0;
long runs, excluded, leftOut;

long failByHigh[256]; // failures by the opcode's high byte, printed at the end
void fail(uint16_t op, int n, int df, const char* what) {
    failures++;
    failByHigh[op >> 8]++;
    if (reported++ < 60)
        printf("  opcode %04x, data cycle %d, %s, %d-bit port: %s\n", op, n, df ? "DF set" : "handler repair",
               mem.width, what);
}

// sr: the supervisor or the user mode. ext: the extension words. odd: the address registers odd (misaligned operands)
m68k::Registers start(uint16_t op, uint16_t sr, uint16_t ext, bool odd) {
    for (int i = 0; i < 8; i++) mem.put(CODE + 2 + 2 * (uint32_t)i, 2, ext);
    mem.put(CODE, 2, op);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = 0x3000 + 0x100 * (uint32_t)i + (odd ? 1 : 0);
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = op;
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.sfc = c.dfc = 1;
    c.cacr = c.caar = 0;
    c.isp = SSP;
    c.msp = 0x9000;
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
        if (k > n && (c.kind != clean[n].kind || c.fc != clean[n].fc || c.addr != clean[k - 1].addr +
                      (uint32_t)clean[k - 1].size))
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
    const uint32_t end = clean[last].addr + (uint32_t)clean[last].size, begin = end - (uint32_t)size;
    for (int k = 0; k < cycles; k++)
        if (clean[k].addr < end && begin < clean[k].addr + (uint32_t)clean[k].size) return k;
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

// Memory after the run with the fault, against the run without: every byte that either run wrote, apart from the
// frame (which is not data of the program), must have the clean value. Returns false on a difference
uint32_t stamp[MASK + 1], stampNow;
bool sameMemory(uint32_t f) {
    for (int i = 0; i < cleanN; i++)
        if (mem.m[cleanAddr[i]] != cleanVal[i]) return false;
    stampNow++;
    for (int i = 0; i < cleanN; i++) stamp[cleanAddr[i]] = stampNow;
    // Written only by the faulted run (the first journal entry of a byte has its value before): unchanged
    for (int i = 0; i < mem.jN; i++) {
        const uint32_t a = mem.jAddr[i];
        if (stamp[a] == stampNow || a - f < 92) continue;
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
        if (c.kind != 'w' || (c.fc & 4) == 0 || c.addr < want.ssp || c.addr >= SSP) continue;
        if (c.addr < a + (uint32_t)size && a < c.addr + (uint32_t)c.size) return true;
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
        if ((c.fc & 4) == 0 || c.addr + (uint32_t)c.size <= f || c.addr >= f + 92) continue;
        if (c.kind == 'w' && c.addr < want.ssp) return true;
        if (c.kind == 'r' && k >= n && c.addr < SSP && !pushed(c.addr, c.size, n)) return true;
    }
    return false;
}


void testOpcode(uint16_t op, uint16_t sr, uint16_t ext, bool odd) {
    start(op, sr, ext, odd);
    mem.failAt = -1;
    cpu.step();
    cpu.getRegisters(want);
    cycles = mem.count;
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
            const uint32_t f = r.ssp;
            if ((mem.get(f + 6, 2) >> 12) != 0xb) fail(op, n, df, "not a $B frame");
            for (int i = 0; i < n; i++)
                if (!(mem.log[i] == clean[i])) {
                    fail(op, n, df, "data cycles before the fault differ");
                    break;
                }
            // Between the fault and the handler: only the frame's writes and the vector's read
            for (int i = n + 1; i < mem.count; i++) {
                const Access& a = mem.log[i];
                const bool frame = a.kind == 'w' && a.fc == 5 && a.addr - f < 92;
                const bool vector = a.kind == 'r' && a.fc == 5 && a.addr - 8 < 4;
                if (!frame && !vector) {
                    fail(op, n, df, "a data call between the fault and the handler other than the frame and vector");
                    break;
                }
            }
            if (pushed(f, 92, n)) fail(op, n, df, "the frame overlaps data pushed before the fault (decision b, #40)");
            const uint16_t ssw0 = (uint16_t)mem.get(f + 0x0a, 2);
            if (mem.get(f + 0x10, 4) != clean[n].addr) fail(op, n, df, "fault address is not the faulted cycle's");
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
            if (!df && rm && (sr & 0x2000) && want.ssp != SSP) {
                excluded++;
                mem.undo();
                continue;
            }
            if (!df) repair(f, n, &next);
            if (next < 0) {
                fail(op, n, df, "SIZE of the frame does not fit the calls of the faulted operand");
                mem.undo();
                continue;
            }
            const int from = mem.count;
            cpu.step(); // RTE
            cpu.getRegisters(r);
            if (cpu.halted()) {
                fail(op, n, df, "halted at the RTE");
                mem.undo();
                cpu.reset();
                continue;
            }
            if (!same(r, want)) fail(op, n, df, "registers differ from the run without a fault");
            // The data calls after the RTE, without the RTE's reads of its frame: those of the run without a fault from
            // next on: the faulted cycle (DF set), the cycle after the faulted operand (DF cleared), the start of the
            // locked sequence (a read-modify-write with DF set, UM 6-26), the end (one completed by the handler)
            int k = next;
            bool ok = mem.count <= 2048;
            for (int i = from; i < mem.count && ok; i++) {
                const Access& a = mem.log[i];
                if (a.kind == 'r' && (a.fc & 4) && a.addr - f < 92) continue;
                ok = k < cycles && a == clean[k];
                k++;
            }
            ok = ok && k == cycles;
            if (!ok || k != cycles) fail(op, n, df, "data cycles after the RTE differ from the run without a fault");
            if (getenv("DBG") && (!ok || k != cycles)) {
                printf("DBG ssw %04lx addr %lx next %d f %lx\n", (unsigned long)mem.get(f + 0x0a, 2),
                       (unsigned long)mem.get(f + 0x10, 4), next, (unsigned long)f);
                for (int i = 0; i < cycles; i++)
                    printf("DBG clean %c%d %lx %lx fc%d\n", clean[i].kind, clean[i].size, (unsigned long)clean[i].addr,
                           (unsigned long)clean[i].value, clean[i].fc);
                for (int i = from; i < mem.count && i < 2048; i++)
                    printf("DBG after %c%d %lx %lx fc%d first%d\n", mem.log[i].kind, mem.log[i].size,
                           (unsigned long)mem.log[i].addr, (unsigned long)mem.log[i].value, mem.log[i].fc,
                           mem.log[i].first);
            }
            if (!sameMemory(f)) fail(op, n, df, "memory differs from the run without a fault");
            mem.undo();
        }
    }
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
        mem.m[4 * v] = (uint8_t)(h >> 24);
        mem.m[4 * v + 1] = (uint8_t)(h >> 16);
        mem.m[4 * v + 2] = (uint8_t)(h >> 8);
        mem.m[4 * v + 3] = (uint8_t)h;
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
                for (unsigned o = first; o <= last; o++) testOpcode((uint16_t)o, sr, 0x3000, odd != 0);
    }
    // The runs left out may not grow unnoticed: a bug could hide there. The bound holds for the full run (all opcodes,
    // as ctest runs it); 1364 at the time of writing
    const long kExcludedMax = 1400;
    if (first == 0 && last == 0xffff && excluded > kExcludedMax) {
        printf("  %ld runs not compared, more than the bound %ld\n", excluded, kExcludedMax);
        failures++;
    }
    if (failures) {
        printf("failures by the opcode's high byte:");
        for (int h = 0; h < 256; h++)
            if (failByHigh[h]) printf(" %02x:%ld", h, failByHigh[h]);
        printf("\n");
    }
    printf("%ld runs, %ld not compared (memory below the supervisor SP where the frame lies, or a handler that would "
           "move its frame), %ld opcodes left out\n",
           runs, excluded, leftOut);
    printf(failures ? "FAIL: m68020 continuation (%d failures)\n" : "PASS: m68020 continuation (%d failures)\n",
           failures);
    return failures ? 1 : 0;
}
