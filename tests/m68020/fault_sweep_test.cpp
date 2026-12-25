// MC68020 bus faults (M10.8, #40): each bus call of an instruction fails in turn, and the instruction has to end as in
// the run without a fault.
// - Data faults: the $B frame, then RTE runs the instruction again, either with DF set (the faulted cycle is made
//   again) or after a handler that did the remaining bytes itself and cleared DF. Registers, memory (but the stack
//   under the frame) and the CPU space register must be those of the run without a fault, and no completed read or
//   write may be made again (a locked sequence, TAS / CAS / CAS2, runs again whole with DF set).
// - Instruction fetches (the "any" passes): a fault on a word that is used gives $B (an extension word) or $A (the
//   next opcode); one on a word that is not used gives no exception at all.
// - Odd branch targets ($A, vector 3), exception processing (interrupts with M = 1 and their $1 frame, trace), a
//   failed fetch kept by saveState() / loadState(), and RTE of a $B frame of another version (format error).
// Ports of 32, 16 and 8 bits; SR with S / M / T1 / T0 in several combinations. Sources: MC68020 User's Manual 5.5,
// 6.1.2, 6.1.3, 6.2 and 6.4; the independent tests are fault_test.cpp and continuation_test.cpp.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <vector>
#include "yac68k/m68k.h"
using namespace m68k;
static Cpu* gcpu;
struct B : Bus {
    uint8_t m[1 << 20];
    int width = 32;
    long dataCalls = 0, failAt = -1;
    bool any = false; // count every call, not only data ones
    struct Call { uint32_t a; bool w; int size, fc; uint32_t v; };
    std::vector<Call> log;
    bool dataFc(int fc) { return fc == 1 || fc == 5 || fc == 7; }
    uint32_t cpuReg = 0x5a5aa5a5; // a CPU space register for MOVES
    int curSize = 0;
    uint32_t failProg = 0; // fail the first program fetch at this long word (bit 0 set: the one at 0)
    uint32_t failData = 0; // fail the first data read at this address
    size_t stuck = 0; // a step that makes more calls than this: a bus error ends it (a test of steps that must return)
    bool wasStuck = false;
    void hit(uint32_t a, bool w, int fc) {
        if (failProg && (fc == 2 || fc == 6) && (a & ~3u) == (failProg & ~3u)) { failProg = 0; gcpu->busError(a, w, fc); }
        if (failData && !w && (fc == 1 || fc == 5) && a == failData) { failData = 0; gcpu->busError(a, w, fc); }
        log.push_back({a, w, curSize, fc, 0});
        if (stuck && log.size() > stuck) { wasStuck = true; log.clear(); gcpu->busError(a, w, fc); }
        if (!any && !dataFc(fc)) return;
        dataCalls++;
        if (dataCalls == failAt) { failAt = -1; log.pop_back(); gcpu->busError(a, w, fc); }
    }
    // 68030 data cache: only the operands at $20000 to $22FFF are cachable. The stack (the frames, which the test reads
    // and changes in memory as a handler would through its own writes) stays out of it
    bool cacheInhibit(uint32_t a, int) override { return a < 0x20000 || a >= 0x23000; }
    uint8_t read8(uint32_t a, int fc) override { curSize = 1; hit(a, false, fc); return m[a & 0xfffff]; }
    uint16_t read16(uint32_t a, int fc) override { curSize = 2; hit(a, false, fc); return (uint16_t)(m[a & 0xfffff] << 8 | m[(a + 1) & 0xfffff]); }
    uint32_t read32(uint32_t a, int fc) override { curSize = 4; hit(a, false, fc); uint32_t v = 0; for (int i = 0; i < 4; i++) v = v << 8 | m[(a + i) & 0xfffff]; return v; }
    void write8(uint32_t a, uint8_t v, int fc) override { curSize = 1; hit(a, true, fc); m[a & 0xfffff] = v; }
    void write16(uint32_t a, uint16_t v, int fc) override { curSize = 2; hit(a, true, fc); m[a & 0xfffff] = v >> 8; m[(a + 1) & 0xfffff] = (uint8_t)v; }
    void write32(uint32_t a, uint32_t v, int fc) override { curSize = 4; hit(a, true, fc); for (int i = 0; i < 4; i++) m[(a + i) & 0xfffff] = (uint8_t)(v >> (24 - 8 * i)); }
    uint8_t tasRead(uint32_t a, int fc) override { curSize = 1; hit(a, false, fc); return m[a & 0xfffff]; }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { curSize = 1; hit(a, true, fc); m[a & 0xfffff] = v; }
    int portWidth(uint32_t, int) override { return width; }
    std::vector<uint16_t> resp; // scripted replies of a coprocessor's response register ($xx000 in CPU space)
    size_t respPos = 0;
    int respAfter = -1; // the response register's value after the scripted ones (-1: cpuReg)
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        curSize = size; hit(a, false, 7);
        v = cpuReg;
        if ((a & 0xf0000) == 0x20000 && (a & 0x1fff) == 0) {
            if (respPos < resp.size()) v = resp[respPos++];
            else if (respAfter >= 0) v = (uint32_t)respAfter;
        }
        return true;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override { curSize = size; hit(a, true, 7); cpuReg = v; return true; }
    void w16(uint32_t a, uint16_t v) { m[a & 0xfffff] = v >> 8; m[(a + 1) & 0xfffff] = (uint8_t)v; }
    void w32(uint32_t a, uint32_t v) { w16(a, v >> 16); w16(a + 2, (uint16_t)v); }
    uint16_t r16(uint32_t a) { return (uint16_t)(m[a & 0xfffff] << 8 | m[(a + 1) & 0xfffff]); }
    uint32_t r32(uint32_t a) { return (uint32_t)r16(a) << 16 | r16(a + 2); }
};
static B b;
// The clocks of every step, folded into one number, to compare the time of all the cases between two builds
static uint64_t gClockHash = 0;
struct SweepCpu : Cpu {
    explicit SweepCpu(Bus* bus) : Cpu(bus) {}
    int step() {
        const int n = Cpu::step();
        gClockHash = gClockHash * 1000003u + (uint64_t)n;
        return n;
    }
};
static SweepCpu cpu(&b);
static int fails = 0, cases = 0, deferred = 0;
struct Test { const char* name; std::vector<uint16_t> code; uint32_t a0off, a1off; };
static const uint32_t HANDLER = 0x3000, CODE = 0x1000;
static Model gModel = Model::M68020;
static uint32_t gSspHigh = 0; // A31-A24 of the SSPs (the 68EC020 does not put them on the bus)
static uint32_t gCacr = 0;     // CACR in setup(): 1 enables the instruction cache
static void setup(const Test& t, uint16_t sr, int width) {
    memset(b.m, 0, sizeof b.m);
    b.resp.clear(); b.respPos = 0; b.respAfter = -1; b.failProg = 0; b.failData = 0;
    for (uint32_t i = 0; i < 0x2000; i++) b.m[0x20000 + i] = (uint8_t)(i * 7 + 3);
    b.w32(0x21000 + t.a1off, 0x22000); // a pointer for memory indirect
    for (int v = 2; v < 64; v++) b.w32(v * 4, HANDLER + v * 16);
    for (int v = 2; v < 64; v++) b.w16(HANDLER + v * 16, 0x4e73); // RTE
    for (size_t i = 0; i < t.code.size(); i++) b.w16(CODE + 2 * i, t.code[i]);
    b.w16(CODE + 2 * t.code.size(), 0x4e71);
    b.w16(CODE + 2 * t.code.size() + 2, 0x4e71);
    b.width = width;
    if (gCacr && !cpu.setModel(Model::M68000)) printf("no 68000\n"); // a change of model empties the cache
    if (!cpu.setModel(gModel)) printf("no 68020\n");
    ControlRegisters c; cpu.getControlRegisters(c); c.vbr = 0; c.sfc = c.dfc = 7; b.cpuReg = 0x5a5aa5a5; c.isp = gSspHigh | 0x8000; c.msp = gSspHigh | 0x9000; c.cacr = gCacr; if (!cpu.setControlRegisters(c)) printf("control\n");
    Registers r; cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111111u * (i + 1) ^ 0x80402010u;
    for (int i = 0; i < 7; i++) r.a[i] = 0x23000 + 0x100 * i;
    r.a[0] = 0x20000 + t.a0off; r.a[1] = 0x21000 + t.a1off;
    r.usp = 0x7000; r.sr = sr; r.ssp = gSspHigh | 0x8000;
    r.pc = CODE; r.prefetch[0] = b.r16(CODE); r.prefetch[1] = b.r16(CODE + 2);
    cpu.setRegisters(r);
}
static bool same(const char* what, const Registers& x, const Registers& y, B& mref, const std::vector<uint8_t>& mem) {
    bool ok = true;
    for (int i = 0; i < 8; i++) if (x.d[i] != y.d[i] || (i < 7 && x.a[i] != y.a[i])) ok = false;
    if (x.usp != y.usp || x.ssp != y.ssp || x.sr != y.sr || x.pc != y.pc) ok = false;
    // memory but the stack below the final SSP (the frame went there)
    for (uint32_t a = 0; a < 0x40000 && ok; a++) {
        if ((a >= x.ssp - 0x100 && a < x.ssp) || ((x.ssp < 0x7000 || x.ssp > 0x8000) && a >= 0x7f00 && a < 0x8000)) continue;
        if (mem[a] != mref.m[a]) { printf("  %s: memory at %x: %02x want %02x\n", what, a, mref.m[a], mem[a]); ok = false; }
    }
    if (!ok) {
        printf("  %s: got  sr %04x pc %x ssp %x usp %x d0 %x a0 %x a1 %x\n", what, y.sr, y.pc, y.ssp, y.usp, y.d[0], y.a[0], y.a[1]);
        printf("  %s: want sr %04x pc %x ssp %x usp %x d0 %x a0 %x a1 %x\n", what, x.sr, x.pc, x.ssp, x.usp, x.d[0], x.a[0], x.a[1]);
    }
    return ok;
}
// The handler repairs the fault itself (DF cleared): moves the remaining bytes, or emulates TAS
static Registers gRef; static std::vector<uint8_t> gMem;
// The 68030's data cache (CACR ED in gCacr): the test changes memory as a handler would with its own writes, which
// would go through the cache; it empties the cache instead (CD)
static bool dataCache() { return (gCacr & 0x100) != 0; }
static void flushDataCache() {
    ControlRegisters c; cpu.getControlRegisters(c);
    c.cacr |= 0x800;
    if (!cpu.setControlRegisters(c)) printf("  CD\n");
}
static void repair() {
    if (dataCache()) flushDataCache();
    Registers r; cpu.getRegisters(r);
    uint32_t sp = r.ssp;
    if (b.r16(sp + 6) == 0xa008) return; // the next opcode could not be fetched: RTE fetches it again
    if ((b.r16(sp + 6) >> 12) != 0xb) { printf("  not a $B frame\n"); fails++; return; }
    uint16_t ssw = b.r16(sp + 0xa);
    if (!(ssw & 0x100)) return;
    uint32_t fa = b.r32(sp + 0x10);
    int n = (ssw >> 4) & 3; if (!n) n = 4;
    if ((ssw & 0x80) && b.r16(b.r32(sp + 2)) >> 8 != 0x4a) { // CAS, CAS2: the result of the run without a fault
        Registers q; cpu.getRegisters(q);
        for (int i = 0; i < 8; i++) q.d[i] = gRef.d[i];
        cpu.setRegisters(q);
        b.w16(sp, (uint16_t)((b.r16(sp) & ~0xff) | (gRef.sr & 0xff)));
        for (uint32_t a = 0x20000; a < 0x22100; a++) b.m[a] = gMem[a];
    } else if (ssw & 0x80) { // TAS
        uint8_t v = b.m[fa]; uint16_t sr = b.r16(sp);
        sr = (uint16_t)((sr & ~0xf) | (v & 0x80 ? 8 : 0) | (v ? 0 : 4));
        b.w16(sp, sr); b.m[fa] = v | 0x80;
    } else if ((ssw & 7) == 7) { // CPU space: the whole operand, one call
        if (ssw & 0x40) b.w32(sp + 0x2c, b.cpuReg & (n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1));
        else b.cpuReg = b.r32(sp + 0x18);
    } else if (ssw & 0x40) { // read
        uint32_t v = 0; for (int i = 0; i < n; i++) v = v << 8 | b.m[(fa + i) & 0xfffff];
        b.w32(sp + 0x2c, v);
    } else {
        uint32_t v = b.r32(sp + 0x18);
        for (int i = 0; i < n; i++) b.m[(fa + i) & 0xfffff] = (uint8_t)(v >> (8 * (n - 1 - i)));
    }
    b.w16(sp + 0xa, ssw & ~0x100);
}
// The data calls of the rerun (after RTE has read its frame) must be those of the run without a fault from the faulted
// call on (or from the call before, for a cycle made of two calls), with writes under the frame made again
static bool checkCalls(const char* what, const std::vector<B::Call>& ref, const std::vector<B::Call>& rerun, long k,
                       uint32_t frame, bool cleared, bool locked) {
    std::vector<B::Call> r, x;
    for (auto& c : ref) if (b.dataFc(c.fc)) x.push_back(c);
    for (auto& c : rerun) {
        if (!b.dataFc(c.fc)) continue;
        if (!c.w && c.a >= frame && c.a < frame + 92) continue; // RTE reading the frame
        r.push_back(c);
    }
    // writes under the frame made again: drop those equal to a call before the suffix
    auto eq = [](const B::Call& p, const B::Call& q) { return p.a == q.a && p.w == q.w && p.size == q.size; };
    for (size_t j = 0; j <= x.size(); j++) {
        // try the suffix x[j..]
        std::vector<B::Call> rr;
        for (auto& c : r) {
            bool again = false;
            (void)frame;
            if (!again) rr.push_back(c);
        }
        if (rr.size() != x.size() - j) continue;
        bool ok = true;
        for (size_t i = 0; i < rr.size(); i++) if (!eq(rr[i], x[j + i])) ok = false;
        if (!ok) continue;
        // no completed read made again: a read before the faulted call only in the same bus cycle (two calls)
        for (size_t i = j; i < x.size() && i + 1 < (size_t)k && !x[i].w; i++) {
            bool sameCycle = i + 2 == (size_t)k && x[i].a + x[i].size == x[i + 1].a && x[i].size < 4;
            if (locked) sameCycle = true; // a read-modify-write runs again whole (UM 6-26)
            if (!sameCycle && !cleared) { printf("  %s: read %x made again\n", what, x[i].a); return false; }
        }
        return true;
    }
    printf("  %s: the calls of the rerun are not those of the run without a fault (%zu calls, ref %zu)\n", what, r.size(), x.size());
    return false;
}
static void run(const Test& t) {
    static const uint16_t srs[] = {0x2700, 0x0700, 0x3700, 0x1700, 0xa700, 0x6700};
    static const int widths[] = {32, 16, 8};
    for (int any = 0; any < 2; any++) for (uint16_t sr : srs) for (int width : widths) {
        b.any = any;
        setup(t, sr, width);
        b.dataCalls = 0; b.failAt = -1; b.log.clear();
        cpu.step();
        Registers ref; cpu.getRegisters(ref);
        std::vector<B::Call> refCalls = b.log;
        std::vector<uint8_t> mem(b.m, b.m + 0x40000);
        gRef = ref; gMem = mem;
        const uint32_t refCpu = b.cpuReg;
        long n = b.dataCalls;
        for (long k = 1; k <= n; k++) for (int fix = 0; fix < 2; fix++) {
            setup(t, sr, width);
            b.dataCalls = 0; b.failAt = k; b.log.clear();
            cpu.step();
            Registers r; cpu.getRegisters(r);
            const B::Call& fc = refCalls[0];
            (void)fc;
            char what[160]; snprintf(what, sizeof what, "%s sr %04x width %d %s call %ld/%ld %s", t.name, sr, width, any ? "any" : "data", k, n, fix ? "DF cleared" : "rerun");
            if (r.pc != HANDLER + 2 * 16) {
                // a deferred fetch fault whose word was not used: the instruction completed, each data call once
                cases++;
                // (with the data cache: also a fault in the cycles that only complete a fill, which takes no exception)
                bool ok = (any || dataCache()) && same(what, ref, r, b, mem);
                if (dataCache()) { // the calls differ: the fill stopped, so its long word misses again
                    if (!ok) { printf("  %s: no bus error handler, pc %x\n", what, r.pc); fails++; }
                    continue;
                }
                std::vector<B::Call> x, y;
                for (auto& c : refCalls) if (b.dataFc(c.fc)) x.push_back(c);
                for (auto& c : b.log) if (b.dataFc(c.fc)) y.push_back(c);
                if (ok && x.size() != y.size()) { printf("  %s: %zu data calls, want %zu\n", what, y.size(), x.size()); ok = false; }
                for (size_t i = 0; ok && i < x.size(); i++) if (x[i].a != y[i].a || x[i].w != y[i].w) { printf("  %s: data call %zu differs\n", what, i); ok = false; }
                if (!ok) { printf("  %s: no bus error handler, pc %x\n", what, r.pc); fails++; }
                deferred++;
                continue;
            }
            cases++;
            uint32_t frame = r.ssp;
            if (fix) repair();
            b.failAt = -1; b.log.clear();
            cpu.step(); // RTE: runs the instruction again
            cpu.getRegisters(r);
            bool ok = same(what, ref, r, b, mem);
            if (b.cpuReg != refCpu) { printf("  %s: CPU space register %x, want %x\n", what, b.cpuReg, refCpu); ok = false; }
            // the calls: those of the reference by data-call index
            long idx = 0, k2 = 0;
            for (auto& c : refCalls) { if (any || b.dataFc(c.fc)) idx++; if (b.dataFc(c.fc)) k2++; if (idx == k) break; }
            // (with the data cache the calls are not those of the reference: hits and fills differ)
            if (ok && !dataCache() && !checkCalls(what, refCalls, b.log, k2, frame, fix, strncmp(t.name, "TAS", 3) == 0 || strncmp(t.name, "CAS", 3) == 0)) ok = false;
            if (!ok) fails++;
        }
    }
}
int main() {
    gcpu = &cpu;
    std::vector<Test> tests = {
        {"MOVE.L D0,(A0)", {0x2080}, 0, 0},
        {"MOVE.L D0,(A0) odd", {0x2080}, 1, 0},
        {"MOVE.L D0,(A0) +2", {0x2080}, 2, 0},
        {"MOVE.L D0,(A0) +3", {0x2080}, 3, 0},
        {"MOVE.W D0,(A0) odd", {0x3080}, 1, 0},
        {"ADD.L D0,(A0)", {0xd190}, 0, 0},
        {"ADD.L D0,(A0) odd", {0xd190}, 3, 0},
        {"ADD.L (A1),D0", {0xd091}, 0, 1},
        {"MOVE.L (A1)+,(A0)+", {0x20d9}, 1, 2},
        {"MOVE.L ([A1]),D0", {0x2031, 0x0151}, 0, 0},
        {"MOVE.L ([A1]),(A0)", {0x20b1, 0x0151}, 1, 0},
        {"MOVE.L D0,-(A7)", {0x2f00}, 0, 0},
        {"MOVE.W D0,-(A7)", {0x3f00}, 0, 0},
        {"MOVE.L D0,-32(A7)", {0x2f40, 0xffe0}, 0, 0},
        {"MOVEM.W D0-D7/A0-A6,-(A7)", {0x48a7, 0xfffe}, 0, 0},
        {"PEA (A0)", {0x4850}, 0, 0},
        {"LINK A6,#-8", {0x4e56, 0xfff8}, 0, 0},
        {"MOVEM.L D0-D7/A0-A6,-(A7)", {0x48e7, 0xfffe}, 0, 0},
        {"MOVEM.L D0-D7,(A0)", {0x48d0, 0x00ff}, 1, 0},
        {"MOVEM.W D0-D3,-(A0)", {0x48a0, 0xf000}, 0, 0},
        {"MOVEM.L (A0)+,D0-D7/A1-A6", {0x4cd8, 0x7eff}, 0, 0},
        {"MOVEM.L (A0),D0-D3", {0x4cd0, 0x000f}, 3, 0},
        {"MOVEM.W (A0)+,D0-D3/A7", {0x4c98, 0x800f}, 0, 0},
        {"TAS (A0)", {0x4ad0}, 0, 0},
        {"TAS ([A1])", {0x4af1, 0x0151}, 0, 0},
        {"BSR.W", {0x6100, 0x0010}, 0, 0},
        {"JSR (A0)", {0x4e90}, 0, 0},
        {"TRAP #1", {0x4e41}, 0, 0},
        {"CHK.W (A0)+,D1", {0x4398}, 0, 0},
        {"DIVU.W (A0)+,D1 by zero", {0x82d8}, 0x100, 0},
        {"NOP", {0x4e71}, 0, 0},
        {"MOVE.L (A0),(xxx).L", {0x23d0, 0x0002, 0x0100}, 0, 0},
        {"BRA.W", {0x6000, 0x0010}, 0, 0},
        {"DBF D0", {0x51c8, 0x0010}, 0, 0},
        {"RTD #8", {0x4e74, 0x0008}, 0, 0},
        {"STOP #$2700", {0x4e72, 0x2700}, 0, 0},
        {"JMP (d16,A0)", {0x4ee8, 0x0010}, 0, 0},
        {"MOVES.L D0,(A0) CPU space", {0x0e90, 0x0800}, 0, 0},
        {"MOVES.L (A0),D1 CPU space", {0x0e90, 0x1000}, 0, 0},
        {"CAS.L D1,D2,(A0)", {0x0ed0, 0x0081}, 0, 0},
        {"CAS.L D0,D2,(A0) equal", {0x0ed0, 0x0080}, 0x200, 0},
        {"CAS2.L D0:D1,D2:D3,(A0):(A1)", {0x0efc, 0x8080, 0x90c1}, 0, 0},
        {"MOVE.L #imm,D0", {0x203c, 0x1234, 0x5678}, 0, 0},
        {"MOVE.L #imm,(A0)", {0x20bc, 0x1234, 0x5678}, 0, 0},
        {"BRA.L", {0x60ff, 0x0000, 0x0010}, 0, 0},
    };
    for (auto& t : tests) run(t);
    // The 68030 has the same frames (but tests/m68030/fault_recovery_test.cpp): the sweep again on it, with its
    // instruction cache on, so that a failed fetch is deferred also when the cache is in the path
    // (src/m68020_cache.inc)
    if (Cpu::modelAvailable(Model::M68030)) {
        // Then with the data cache on as well, with write allocation (CACR ED, WA): a hit is no bus cycle, a fault
        // in a fill or a write through it continues as one on the Bus
        for (uint32_t cacr : {1u, 0x2101u}) {
            const int before = cases;
            gModel = Model::M68030;
            gCacr = cacr;
            for (auto& t : tests) run(t);
            printf("  68030, CACR %x: %d cases\n", cacr, cases - before);
        }
        gModel = Model::M68020;
        gCacr = 0;
    }
    // 68030 with translation: a failed fetch is marked at its logical address (the Bus sees the physical one), and the
    // fault comes when the word is used. Program space (FC 6) is translated 64 KB up (a root pointer with DT = 1),
    // supervisor data (FC 5) is transparent (TT0)
    if (Cpu::modelAvailable(Model::M68030)) {
        for (uint32_t cacr : {0u, 1u}) {
            gModel = Model::M68030;
            gCacr = cacr;
            Test t = {"NOP, ADDQ.L, translated", {0x4e71, 0x5280}, 0, 0};
            setup(t, 0x2700, 32);
            for (uint32_t a = 0; a < 0x4000; a++) b.m[0x10000 + a] = b.m[a];
            MmuRegisters mmu;
            mmu.tc = 0x80c0aa00; // E, PS 4 KB, TIA = TIB = 10
            mmu.crp = (uint64_t)(0x7fffu << 16 | 1) << 32 | 0x10000; // DT = 1: physical = logical + $10000
            mmu.tt0 = 0x00ff8150; // FC 5 at every address, RWM
            if (!cpu.setMmuRegisters(mmu)) printf("  setMmuRegisters\n");
            b.failProg = 0x11004;
            cpu.step(); // NOP; the long word at $1004 fails
            CpuState st; cpu.saveState(st);
            cpu.step(); // ADDQ.L, then the opcode at $1004
            Registers q; cpu.getRegisters(q);
            cases++;
            if (st.failedFetch != 0x1007 || q.pc != HANDLER + 32) {
                printf("  68030 translated fetch (CACR %u): mark %x, pc %x\n", cacr, st.failedFetch, q.pc); fails++;
            }
            mmu.tc = 0;
            mmu.tt0 = 0;
            if (!cpu.setMmuRegisters(mmu)) printf("  setMmuRegisters off\n");
        }
        // A read across a page boundary with the data cache frozen (FD): its first long word goes straight to the host
        // memory of a fast page (a known ATC entry), its second to the Bus, which fails: the first is done (+$10, skip)
        {
            gCacr = 0x301; // ED, FD
            Test t = {"MOVE.L (A1),D1; MOVE.L (A0),D0", {0x2211, 0x2010}, 0, 0};
            setup(t, 0x2700, 32);
            Registers q; cpu.getRegisters(q);
            q.a[0] = 0x2fffe;
            q.a[1] = 0x2f000; // the page before the boundary: its ATC entry
            cpu.setRegisters(q);
            const uint32_t want = b.r32(0x2fffe);
            MmuRegisters mmu;
            mmu.tc = 0x80c0aa00;                           // E, PS 4 KB
            mmu.crp = (uint64_t)(0x7fffu << 16 | 1) << 32; // DT = 1: physical = logical
            if (!cpu.setMmuRegisters(mmu)) printf("  setMmuRegisters\n");
            cpu.setFastPage(true, 2, b.m + 0x20000, b.m + 0x20000);
            b.failData = 0x30000;
            cpu.step();
            cpu.step();
            cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || b.r32(q.ssp + 0x10) != 0x30000 || (b.r16(q.ssp + 0x2a) & 7) != 2) {
                printf("  host page, across: pc %x fault address %x skip %d\n", q.pc, b.r32(q.ssp + 0x10), b.r16(q.ssp + 0x2a) & 7); fails++;
            }
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != CODE + 4 || q.d[0] != want) { printf("  host page, across, after RTE: pc %x d0 %x/%x\n", q.pc, q.d[0], want); fails++; }
            cpu.clearFastPages();
            mmu.tc = 0;
            if (!cpu.setMmuRegisters(mmu)) printf("  setMmuRegisters off\n");
        }
        // The data cache: a read across two long words that fails in the second has done the first: the fault address
        // and the bytes done are those of the second (+$10, +$2A); RTE completes it
        {
            gCacr = 0x101;
            Test t = {"MOVE.L (A0),D0 across", {0x2010}, 2, 0};
            setup(t, 0x2700, 32);
            const uint32_t want = b.r32(0x20002);
            b.failData = 0x20004;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || b.r32(q.ssp + 0x10) != 0x20004 || (b.r16(q.ssp + 0x2a) & 7) != 2) {
                printf("  data cache, across: pc %x fault address %x skip %d\n", q.pc, b.r32(q.ssp + 0x10), b.r16(q.ssp + 0x2a) & 7); fails++;
            }
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != CODE + 2 || q.d[0] != want) { printf("  data cache, across, after RTE: pc %x d0 %x/%x\n", q.pc, q.d[0], want); fails++; }
            // A fill on a 16-bit port that fails in its second word: the first is done (+$10 $20002, skip 2), and
            // RTE does not read it again (the bytes in memory changed by then; the cache emptied as by the handler)
            for (int fix = 0; fix < 2; fix++) {
                Test u = {"MOVE.L (A0),D0 fill", {0x2010}, 0, 0};
                setup(u, 0x2700, 16);
                const uint32_t ref = b.r32(0x20000);
                b.failData = 0x20002;
                cpu.step();
                cpu.getRegisters(q);
                cases++;
                if (q.pc != HANDLER + 32 || b.r32(q.ssp + 0x10) != 0x20002 || (b.r16(q.ssp + 0x2a) & 7) != 2) {
                    printf("  data cache, fill: pc %x fault address %x skip %d\n", q.pc, b.r32(q.ssp + 0x10), b.r16(q.ssp + 0x2a) & 7); fails++;
                }
                b.w16(0x20000, (uint16_t)~(ref >> 16));
                flushDataCache();
                if (fix) repair();
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc != CODE + 2 || q.d[0] != ref) { printf("  data cache, fill, after RTE (%d): pc %x d0 %x/%x\n", fix, q.pc, q.d[0], ref); fails++; }
            }
            gCacr = 1;
        }
        // A PMMU instruction whose command word failed: the bus error, not line F
        Test t = {"NOP, PFLUSHA", {0x4e71, 0xf000, 0x2400}, 0, 0};
        setup(t, 0x2700, 32);
        b.failProg = 0x1004;
        cpu.step();
        cpu.step();
        Registers q; cpu.getRegisters(q);
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008) { printf("  PFLUSHA, failed command word: pc %x format %04x\n", q.pc, b.r16(q.ssp + 6)); fails++; }
        gModel = Model::M68020;
        gCacr = 0;
    }
    // Exception processing between instructions: an interrupt (autovector 27, level 3) with M = 1, its frame on the
    // MSP and the $1 frame on the ISP, and a trace; a fault on any of their writes, RTE of the $B frame, the same end
    {
        struct Exc { const char* name; uint16_t sr; int ipl; };
        const Exc excs[] = {{"interrupt M=1", 0x3000, 3}, {"interrupt M=0", 0x2000, 3}, {"trace T1", 0xa700, 0}, {"trace T0 BRA", 0x6700, 0}};
        for (const Exc& e : excs) for (int width : {32, 16, 8}) {
            Test t = {e.name, {(uint16_t)(e.ipl ? 0x4e71 : 0x6002), 0x4e71, 0x4e71}, 0, 0};
            auto prep = [&]() {
                setup(t, e.sr, width); b.any = false;
                b.w32(27 * 4, 0x3800); b.w32(9 * 4, 0x3900); b.w16(0x3800, 0x4e71); b.w16(0x3900, 0x4e71);
                cpu.setIPL(e.ipl);
            };
            prep();
            b.dataCalls = 0; b.failAt = -1;
            cpu.step();
            Registers ref; cpu.getRegisters(ref);
            ControlRegisters cref; cpu.getControlRegisters(cref);
            std::vector<uint8_t> mem(b.m, b.m + 0x40000);
            const long n = b.dataCalls;
            for (long k = 1; k <= n; k++) {
                prep();
                b.dataCalls = 0; b.failAt = k;
                cpu.step();
                Registers r; cpu.getRegisters(r);
                char what[96]; snprintf(what, sizeof what, "%s width %d call %ld/%ld", e.name, width, k, n);
                cases++;
                if (r.pc != HANDLER + 2 * 16 || b.r16(r.ssp + 6) != 0xb008) { printf("  %s: no $B, pc %x\n", what, r.pc); fails++; continue; }
                cpu.step(); // RTE: back to where exception processing began; it is made again
                for (int i = 0; i < 3; i++) { cpu.getRegisters(r); if (r.pc == ref.pc) break; cpu.step(); }
                cpu.getRegisters(r);
                ControlRegisters c; cpu.getControlRegisters(c);
                bool ok = same(what, ref, r, b, mem) && c.msp == cref.msp && c.isp == cref.isp;
                if (!ok) { printf("  %s: msp %x/%x isp %x/%x\n", what, c.msp, cref.msp, c.isp, cref.isp); fails++; }
            }
        }
    }
    // Odd targets: $A at the boundary, stacked PC the target; RTE after the handler changes the PC
    struct Odd { const char* name; std::vector<uint16_t> code; uint32_t push; };
    std::vector<Odd> odds = {{"JMP (A0)", {0x4ed0}, 0}, {"JSR (A0)", {0x4e90}, 4}, {"BRA.B *+3", {0x6001}, 0}, {"RTS", {0x4e75}, 0}};
    for (uint16_t osr : {0x2700, 0xa700, 0x6700}) for (auto& o : odds) {
        Test t = {o.name, o.code, 1, 0};
        setup(t, osr, 32);
        b.w32(0x8000, 0x20001); // RTS pops this
        Registers r; cpu.getRegisters(r);
        Registers q;
        uint32_t target = o.code[0] == 0x6001 ? 0x1003 : 0x20001;
        uint32_t ssp0 = o.code[0] == 0x4e75 ? 0x8004 : 0x8000 - o.push;
        cases++;
        cpu.step(); // the instruction and the address error (UM 6.1.3)
        cpu.getRegisters(q);
        uint32_t sp = q.ssp;
        if (q.pc != HANDLER + 3 * 16 || sp != ssp0 - 32 || b.r16(sp + 6) != 0xa00c || b.r32(sp + 2) != target ||
            b.r16(sp + 0xa) != 0x3000 || b.r16(sp) != osr) {
            printf("  %s: $A: pc %x sp %x format %04x pc %x ssw %04x\n", o.name, q.pc, sp, b.r16(sp + 6), b.r32(sp + 2), b.r16(sp + 0xa));
            fails++;
        }
        b.w32(sp + 2, 0x1010); // the handler sends it elsewhere
        cpu.step();
        cpu.getRegisters(q);
        if (q.pc != 0x1010 || q.ssp != ssp0) { printf("  %s: after RTE pc %x ssp %x\n", o.name, q.pc, q.ssp); fails++; }
        // RTE without a change: the address error again
        setup(t, osr, 32);
        b.w32(0x8000, 0x20001);
        cpu.step(); cpu.step(); cpu.step(); cpu.step();
        cpu.getRegisters(q);
        if (q.pc != HANDLER + 3 * 16 || q.ssp != ssp0 - 32) { printf("  %s: again: pc %x ssp %x\n", o.name, q.pc, q.ssp); fails++; }
    }
    // Deferred prefetch faults
    {
        cases += 3;
        Test t1 = {"MOVE.L #imm,D0", {0x203c, 0x1234, 0x5678}, 0, 0};
        setup(t1, 0x2700, 32); b.failProg = 0x1004;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        uint32_t sp = q.ssp;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 0xa) & 0xf000) != 0xb000 || b.r32(sp + 2) != 0x1000 || b.r32(sp + 0x24) != 0x1006) {
            printf("  used extension word: pc %x format %04x ssw %04x pc %x stage B %x\n", q.pc, b.r16(sp + 6), b.r16(sp + 0xa), b.r32(sp + 2), b.r32(sp + 0x24)); fails++;
        }
        cpu.step(); cpu.getRegisters(q);
        if (q.pc != 0x1006 || q.d[0] != 0x12345678 || q.ssp != 0x8000) { printf("  used extension word, after RTE: pc %x d0 %x\n", q.pc, q.d[0]); fails++; }
        Test t2 = {"NOP NOP", {0x4e71, 0x4e71}, 0, 0};
        setup(t2, 0x2700, 32); b.failProg = 0x1004;
        cpu.step(); cpu.step(); cpu.getRegisters(q); sp = q.ssp; // the second NOP and the $A
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xa008 || b.r16(sp + 0xa) != 0xb000 || b.r32(sp + 2) != 0x1004) {
            printf("  next opcode: pc %x format %04x ssw %04x pc %x\n", q.pc, b.r16(sp + 6), b.r16(sp + 0xa), b.r32(sp + 2)); fails++;
        }
        cpu.step(); cpu.getRegisters(q);
        if (q.pc != 0x1004 || q.ssp != 0x8000) { printf("  next opcode, after RTE: pc %x ssp %x\n", q.pc, q.ssp); fails++; }
        // The mark survives saveState() / loadState()
        cases++;
        setup(t2, 0x2700, 32); b.failProg = 0x1004;
        cpu.step();
        CpuState st; cpu.saveState(st);
        if (st.failedFetch != (0x1004u | 1 | 2)) { printf("  saved mark %x\n", st.failedFetch); fails++; }
        cpu.reset();
        if (!cpu.loadState(st)) { printf("  loadState\n"); fails++; }
        cpu.step(); cpu.getRegisters(q); sp = q.ssp;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xa008) { printf("  after loadState: pc %x format %04x\n", q.pc, b.r16(sp + 6)); fails++; }
        Test t3 = {"NOP BRA", {0x4e71, 0x6004, 0x4e71, 0x4e71, 0x4e71, 0x4e71}, 0, 0};
        setup(t3, 0x2700, 32); b.failProg = 0x1004;
        cpu.step(); cpu.step(); cpu.step(); cpu.getRegisters(q);
        if (q.pc != 0x100a || q.ssp != 0x8000) { printf("  skipped by a branch: pc %x ssp %x\n", q.pc, q.ssp); fails++; }
    }
    // RTE of $B keeps its timing case (frame format, no throwaway frame) while it runs the instruction again, whose
    // handler sets its own (MOVES: its direction, MOVEM: its registers): RTE (Long Fault), best case 91 clocks, plus
    // 3 for each data cycle beyond its row's 24 (UM 8-40)
    {
        const Test ts[] = {{"MOVE.L D0,(d16,A0)", {0x2140, 0x0010}, 0, 0}, {"MOVES.L (A0),D1", {0x0e90, 0x1000}, 0, 0},
                           {"MOVEM.L D0,(A0)", {0x48d0, 0x0001}, 0, 0}, {"MOVEM.L D0-D7,(A0)", {0x48d0, 0x00ff}, 0, 0}};
        for (const Test& t : ts) {
            setup(t, 0x2700, 32);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008) { printf("  RTE timing, %s: no $B\n", t.name); fails++; continue; }
            const int clocks = cpu.step(); // RTE, DF set: the operand is made again
            if (clocks < 91 || clocks > 91 + 3 * 16) { printf("  RTE timing, %s: %d clocks\n", t.name, clocks); fails++; }
        }
    }
    // BKPT whose acknowledge cycle gives MOVE.L D0,(A0): the rerun by RTE of $B runs BKPT again, which sets the
    // timing's opcode and BKPT mark; RTE still takes RTE (Long Fault), at least 91 clocks
    // (the time of RTE alone, with MOVE.L D0,(A0) itself, plus 3 for the acknowledge cycle, a data cycle beyond the
    // row's)
    {
        int clocks[2] = {0, 0};
        for (int viaBkpt = 0; viaBkpt < 2; viaBkpt++) {
            Test t = {"BKPT #0", {viaBkpt ? (uint16_t)0x4848 : (uint16_t)0x2080}, 0, 0};
            setup(t, 0x2700, 32);
            const uint32_t keep = b.cpuReg;
            b.cpuReg = 0x2080;
            b.failAt = viaBkpt ? 2 : 1; b.dataCalls = 0; // (1: the acknowledge cycle)
            cpu.step();
            Registers q; cpu.getRegisters(q);
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008) { printf("  BKPT: no $B, pc %x\n", q.pc); fails++; }
            clocks[viaBkpt] = cpu.step();
            b.cpuReg = keep;
        }
        cases++;
        if (clocks[1] != clocks[0] + 3) { printf("  BKPT in the run again: RTE %d clocks, RTE of MOVE %d\n", clocks[1], clocks[0]); fails++; }
    }
    // The other way: RTE of $B run by a BKPT at the handler keeps BKPT's row (UM 8-39: 10 clocks in the cache case)
    {
        Test t = {"MOVE.L D0,(A0)", {0x2080}, 0, 0};
        int clocks[2] = {0, 0};
        for (int viaBkpt = 0; viaBkpt < 2; viaBkpt++) {
            setup(t, 0x2700, 32);
            if (viaBkpt) b.w16(HANDLER + 2 * 16, 0x4848);
            const uint32_t keep = b.cpuReg;
            b.cpuReg = 0x4e73; // the acknowledge cycle gives RTE
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008) { printf("  BKPT runs RTE: no $B\n"); fails++; }
            clocks[viaBkpt] = cpu.step();
            b.cpuReg = keep;
        }
        cases++;
        if (clocks[1] != clocks[0] + 10) { printf("  BKPT runs RTE of $B: %d clocks, RTE alone %d\n", clocks[1], clocks[0]); fails++; }
    }
    // RTE in RTE: the first handler's RTE (or a BKPT that runs it) faults on its first frame read; the second handler's
    // RTE (or a BKPT that runs it) runs it again, which runs the MOVE again. The step's unit is the outer RTE's: a BKPT
    // of the inner one adds only its acknowledge cycle (3 clocks), one of the outer one its row (10); also with T1 set,
    // where the trace after the run again is a unit of its own
    for (int traced = 0; traced < 2; traced++) {
        Test t = {"MOVE.L D0,(A0)", {0x2080}, 0, 0};
        int clocks[3] = {0, 0, 0};
        for (int how = 0; how < 3; how++) { // 0 neither, 1 the inner RTE by BKPT, 2 the outer one
            setup(t, traced ? 0xa700 : 0x2700, 32);
            if (how == 1) b.w16(HANDLER + 2 * 16, 0x4848);
            const uint32_t keep = b.cpuReg;
            b.cpuReg = 0x4e73;
            b.failAt = 1; b.dataCalls = 0;
            cpu.step(); // $B of the MOVE
            b.w32(2 * 4, 0x3800); b.w16(0x3800, how == 2 ? 0x4848 : 0x4e73); // the second handler
            b.failAt = how == 1 ? 2 : 1; b.dataCalls = 0;
            cpu.step(); // the first handler's RTE: $B on its first frame read
            Registers q; cpu.getRegisters(q);
            if (q.pc != 0x3800) { printf("  RTE in RTE: no second $B, pc %x\n", q.pc); fails++; }
            clocks[how] = cpu.step();
            b.cpuReg = keep;
        }
        cases++;
        if (clocks[1] != clocks[0] + 3 || clocks[2] != clocks[0] + 10) {
            printf("  RTE in RTE%s: %d, inner BKPT %d, outer BKPT %d clocks\n", traced ? ", traced" : "", clocks[0], clocks[1], clocks[2]);
            fails++;
        }
    }
    // A reserved address mode while RTE of $B runs the instruction again: its longjmp ends RTE's unit, and nothing of
    // that RTE is left for a later deferred fetch fault (the first NOP of the handler takes its own time)
    {
        int clocks[2] = {0, 0};
        for (int viaB = 0; viaB < 2; viaB++) {
            Test t = {"NOP, MOVE.L reserved", {0x4e71, 0x2030, 0x0100}, 0, 0};
            setup(t, 0x2700, 32);
            b.w32(4 * 4, 0x3040);
            for (uint32_t a = 0x3040; a < 0x3060; a += 2) b.w16(a, 0x4e71);
            if (viaB) b.failProg = 0x1004;
            Registers q;
            for (int i = 0; i < 6; i++) { cpu.step(); cpu.getRegisters(q); if (q.pc == 0x3040) break; }
            if (q.pc != 0x3040) { printf("  reserved EA in the run again: pc %x\n", q.pc); fails++; }
            b.failProg = 0x3044;
            clocks[viaB] = cpu.step();
        }
        cases++;
        if (clocks[1] != clocks[0]) { printf("  reserved EA in the run again: NOP %d clocks, %d without\n", clocks[1], clocks[0]); fails++; }
    }
    // Reset with an odd initial PC: the CPU halts (an address error in reset, UM 6-6); no odd target is left pending
    {
        Test t = {"NOP", {0x4e71}, 0, 0};
        setup(t, 0x2700, 32);
        b.w32(0, 0x8000); b.w32(4, 0x1001);
        cpu.reset();
        cases++;
        if (!cpu.halted()) { printf("  reset with an odd PC: not halted\n"); fails++; }
    }
    // DBcc whose count runs out, with an odd displacement: the target is not taken, no address error (68020)
    {
        Test t = {"DBF D0,odd", {0x51c8, 0x0003}, 0, 0};
        setup(t, 0x2700, 32);
        Registers q; cpu.getRegisters(q);
        q.d[0] = 0; cpu.setRegisters(q);
        cpu.step();
        cpu.getRegisters(q);
        cases++;
        if (q.pc != CODE + 4 || (q.d[0] & 0xffff) != 0xffff || q.ssp != gSspHigh + 0x8000) {
            printf("  DBF, count out, odd target: pc %x d0 %x ssp %x\n", q.pc, q.d[0], q.ssp); fails++;
        }
    }
    // A change to the 68000 or 68010 drops a pending failed fetch: the state saves and loads
    {
        Test t = {"NOP", {0x4e71, 0x4e71}, 0, 0};
        const Model to[] = {Model::M68000, Model::M68010};
        for (Model m : to) {
            if (!Cpu::modelAvailable(m)) continue; // the 68010 needs YAC68K_WITH_68010
            setup(t, 0x2700, 32);
            b.failProg = 0x1004;
            cpu.step();
            CpuState st; cpu.saveState(st);
            cases++;
            if (st.failedFetch != 0x1007) { printf("  model change: no mark (%x)\n", st.failedFetch); fails++; continue; }
            if (!cpu.setModel(m)) { printf("  model change: setModel\n"); fails++; continue; }
            cpu.saveState(st);
            if (st.failedFetch != 0 || !cpu.loadState(st)) { printf("  model change to %d: state %x\n", (int)m, st.failedFetch); fails++; }
        }
    }
    // A change between 32 and 24 address bits (the 68030 and the 68EC020) keeps a failed fetch: its mark takes the new
    // width, and the bus error comes when its word is reached (the PC at $01001000: on the 68EC020 $001000). So does a
    // change between the 68030 and the 68EC030, and a saved state of the 68EC030. From the 68EC020 at $00FFFFFC the
    // failed long word is at 0 on its bus, at $01000000 on the 68030's
    {
        struct Change { Model from, to; uint32_t pc; bool save; };
        const Change changes[] = {{Model::M68030, Model::M68EC020, 0x01001000, false},
                                  {Model::M68EC020, Model::M68030, 0x01001000, false},
                                  {Model::M68EC020, Model::M68030, 0x00fffffc, false},
                                  {Model::M68030, Model::M68EC030, 0x01001000, false},
                                  {Model::M68EC030, Model::M68030, 0x01001000, false},
                                  {Model::M68EC030, Model::M68EC030, 0x01001000, true}};
        for (const Change& ch : changes) {
            if (!Cpu::modelAvailable(ch.from) || !Cpu::modelAvailable(ch.to)) continue;
            const uint32_t mask = ch.from == Model::M68EC020 ? 0xffffff : 0xffffffff;
            gModel = ch.from;
            Test t = {"NOP", {0x4e71, 0x4e71, 0x4e71, 0x4e71}, 0, 0};
            setup(t, 0x2700, 32);
            for (uint32_t i = 0; i < 8; i += 2) b.w16(ch.pc + i, 0x4e71);
            Registers r; cpu.getRegisters(r);
            r.pc = ch.pc; r.prefetch[0] = r.prefetch[1] = 0x4e71;
            cpu.setRegisters(r);
            b.failProg = ((ch.pc + 4) & ~3u & mask) | 1;
            cpu.step();
            CpuState st; cpu.saveState(st);
            cases++;
            if (ch.save) {
                Cpu other(&b);
                if (!other.setModel(ch.to) || !other.loadState(st) || st.failedFetch == 0 || !cpu.loadState(st)) {
                    printf("  saved mark of %d: %x\n", (int)ch.from, st.failedFetch); fails++; continue;
                }
            } else if (!cpu.setModel(ch.to)) {
                printf("  width change: setModel\n"); fails++; continue;
            }
            for (int i = 0; i < 3 && r.pc != HANDLER + 32; i++) { cpu.step(); cpu.getRegisters(r); }
            if (r.pc != HANDLER + 32 || (b.r16(r.ssp + 6) >> 12) != 0xa) {
                printf("  change from %d to %d at %x: mark %x, pc %x\n", (int)ch.from, (int)ch.to, ch.pc, st.failedFetch, r.pc);
                fails++;
            }
        }
        gModel = Model::M68020;
    }
    // The same for a mark behind the PC, which loadState() takes: the long word before $01000000 on the 68EC020
    if (Cpu::modelAvailable(Model::M68030)) {
        gModel = Model::M68EC020;
        Test t = {"NOP", {0x4e71}, 0, 0};
        setup(t, 0x2700, 32);
        CpuState st; cpu.saveState(st);
        st.pc = 0x01000000;
        st.failedFetch = 0xfffffc | 3;
        cases++;
        if (!cpu.loadState(st) || !cpu.setModel(Model::M68030)) { printf("  a mark behind the PC: refused\n"); fails++; }
        cpu.saveState(st);
        if (st.failedFetch != (0x00fffffc | 3)) { printf("  a mark behind the PC: %x\n", st.failedFetch); fails++; }
        gModel = Model::M68020;
    }
    // loadState() refuses failed fetches that saveState() never writes: a mark without bit 0, a second without a
    // first, and any on the 68000
    {
        Test t = {"NOP", {0x4e71}, 0, 0};
        setup(t, 0x2700, 32);
        CpuState st; cpu.saveState(st);
        const uint32_t bad[][2] = {{0x1004, 0}, {0, 0x1005}, {0x1006, 0x100b}, {0x1007, 0x100a}};
        for (auto& f : bad) {
            CpuState x = st;
            x.failedFetch = f[0]; x.failedFetchNext = f[1];
            cases++;
            if (cpu.loadState(x)) { printf("  loadState took failedFetch %x %x\n", f[0], f[1]); fails++; }
        }
        // Two marks are a state of the 68020 (saveState() writes it); failedFetchAtc is the 68040's alone
        {
            CpuState x = st;
            x.failedFetch = 0x1007; x.failedFetchNext = 0x100b;
            cases++;
            if (!cpu.loadState(x)) { printf("  loadState refused two marks\n"); fails++; }
            x = st;
            x.failedFetchAtc = true;
            cases++;
            if (cpu.loadState(x)) { printf("  loadState took failedFetchAtc on the 68020\n"); fails++; }
            if (!cpu.loadState(st)) printf("  loadState\n");
        }
        if (!cpu.setModel(Model::M68000)) printf("no 68000\n");
        CpuState x; cpu.saveState(x);
        cases++;
        if (!cpu.loadState(x)) { printf("  loadState: a state of the 68000\n"); fails++; }
        x.failedFetch = 0x1003; // the long word of the opcode, as the 68040 leaves it: fetched again
        x.failedFetchNext = 0x1007; // a second one only on the 68020 and 68030
        if (cpu.loadState(x)) { printf("  loadState took a second failed fetch on the 68000\n"); fails++; }
        x.failedFetchNext = 0;
        if (!cpu.loadState(x)) { printf("  loadState: a failed fetch of the 68040 on the 68000\n"); fails++; }
        if (!cpu.setModel(gModel) || !cpu.loadState(st)) printf("  back to the 68020\n");
    }
    // CpuState version 5 (1.1.0) has no failedFetch: a state of the 68020 that 1.1.0 saved (it had no failed fetch
    // pending: its faults were taken at once) loads, whatever is in the field; version 6 keeps a mark
    {
        Test t = {"NOP", {0x4e71, 0x4e71, 0x4e71}, 0, 0};
        setup(t, 0x2700, 32);
        CpuState st; cpu.saveState(st);
        CpuState v5 = st;
        v5.version = 5;
        v5.failedFetch = 0x1234; v5.failedFetchNext = 0x5678; // (not looked at: version 5 has no such field)
        cases++;
        if (!cpu.loadState(v5)) { printf("  loadState of a version 5 state of the 68020\n"); fails++; }
        CpuState back; cpu.saveState(back);
        if (back.version != 6 || back.failedFetch != 0 || back.failedFetchNext != 0) {
            printf("  version 5: saved again as %u, marks %x %x\n", back.version, back.failedFetch, back.failedFetchNext); fails++;
        }
        cpu.step();
        Registers q; cpu.getRegisters(q);
        cases++;
        if (q.pc != CODE + 2 || q.ssp != gSspHigh + 0x8000) { printf("  version 5: pc %x ssp %x\n", q.pc, q.ssp); fails++; }
        setup(t, 0x2700, 32);
        b.failProg = 0x1004;
        cpu.step(); // a mark of $1004, not taken yet
        cpu.saveState(st);
        cpu.reset();
        cases++;
        if (!cpu.loadState(st)) { printf("  loadState of version 6\n"); fails++; }
        cpu.saveState(back);
        if (back.failedFetch != 0x1007) { printf("  version 6: mark %x\n", back.failedFetch); fails++; }
    }
    // Frames that a handler made up: the rest of the operand (skip) not below the size of the operand that the run
    // again makes (here a byte: a read makes the whole operand at the fault address, a write is the frame's, three
    // bytes of the data output buffer); stage C to fetch again (RC) with stage B's
    // image kept (RB clear)
    {
        const Test ts[] = {{"MOVE.B D0,(A0)", {0x1080}, 0, 0}, {"MOVE.B (A0),D0", {0x1010}, 0, 0}};
        for (const Test& t : ts) {
            setup(t, 0x2700, 32);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  made-up skip, %s: no $B\n", t.name); fails++; continue; }
            b.w16(sp + 0x2a, 0x0041); // size 4, skip 1
            cpu.step();
            cpu.getRegisters(q);
            const bool write = t.code[0] == 0x1080;
            const bool done = write ? b.r32(0x20000) >> 8 == (q.d[0] & 0xff) : (uint8_t)q.d[0] == b.m[0x20000];
            if (q.pc != CODE + 2 || q.ssp != gSspHigh + 0x8000 || !done) { printf("  made-up skip, %s: pc %x\n", t.name, q.pc); fails++; }
        }
        Test t = {"MOVE.L D0,(d16,A0)", {0x2140, 0x0010}, 0, 0};
        setup(t, 0x2700, 32);
        b.failAt = 1; b.dataCalls = 0;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        b.w16(sp + 0xa, (uint16_t)(b.r16(sp + 0xa) | 0x2000)); // RC: stage C fetched again
        cpu.step();
        cpu.getRegisters(q);
        cases++;
        if (q.pc != CODE + 4 || b.r32(0x20010) != q.d[0]) { printf("  made-up RC: pc %x\n", q.pc); fails++; }
    }
    // T0 (trace a change of flow): an instruction run again after a deferred fetch fault that does not change the flow
    // is not traced
    {
        Test t = {"NOP", {0x4e71, 0x4e71, 0x4e71, 0x4e71}, 0, 0};
        setup(t, 0x6700, 32);
        b.failProg = 0x1004;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        cases++;
        if (q.pc != CODE + 2 || q.ssp != gSspHigh + 0x8000) { printf("  T0, deferred fetch: pc %x ssp %x\n", q.pc, q.ssp); fails++; }
    }
    // A reserved effective address whose exception handler address is odd: $A at the end of that step
    {
        Test t = {"MOVE.L reserved", {0x2030, 0x0100}, 0, 0};
        setup(t, 0x2700, 32);
        b.w32(4 * 4, 0x4001);
        cpu.step();
        Registers q; cpu.getRegisters(q);
        cases++;
        if (q.pc != HANDLER + 3 * 16 || b.r16(q.ssp + 6) != 0xa00c) { printf("  reserved EA, odd handler: pc %x format %04x\n", q.pc, b.r16(q.ssp + 6)); fails++; }
    }
    // An interrupt whose handler address is odd: the $A frame in the same step, so that saveState() between the steps
    // loses nothing (the odd target is not in the state)
    {
        Test t = {"NOP", {0x4e71, 0x4e71, 0x4e71}, 0, 0};
        uint32_t pcs[2], ssps[2]; uint16_t fmts[2];
        for (int pass = 0; pass < 2; pass++) {
            setup(t, 0x2000, 32);
            b.w32(27 * 4, 0x4001);
            cpu.setIPL(3);
            cpu.step();
            cpu.setIPL(0);
            CpuState st; cpu.saveState(st);
            if (pass) { cpu.reset(); if (!cpu.loadState(st)) { printf("  odd interrupt vector: loadState\n"); fails++; } }
            cpu.step();
            Registers q; cpu.getRegisters(q);
            pcs[pass] = q.pc; ssps[pass] = q.ssp; fmts[pass] = b.r16(q.ssp + 6);
        }
        cases++;
        if (pcs[0] != pcs[1] || ssps[0] != ssps[1] || fmts[0] != fmts[1] || fmts[0] != 0xa00c) {
            printf("  odd interrupt vector: format %04x / %04x, ssp %x / %x\n", fmts[0], fmts[1], ssps[0], ssps[1]); fails++;
        }
    }
    // A fetch fault while RTE of $B runs the instruction, before it reaches the faulted operand: the operand stays the
    // faulted one (here done by the handler: not written again). Each time from a saved state: no RTE nesting is left
    {
        Test t = {"MOVE.L D0,(d16,A0)", {0x2140, 0x0010}, 0, 0};
        for (int round = 0; round < 10; round++) {
            setup(t, 0x2700, 32);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step(); // the write fails: $B
            Registers q; cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  pending operand: no $B, pc %x\n", q.pc); fails++; break; }
            b.w32(0x20010, b.r32(sp + 0x18)); // the handler writes the data output buffer
            b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            CpuState st; cpu.saveState(st);
            if (!cpu.loadState(st)) { printf("  pending operand: loadState\n"); fails++; }
            b.w32(0x20010, 0); // a write after RTE would show
            b.log.clear();
            b.failProg = 0x1004; // the long word after the extension word (CODE + 4)
            const int clocks = cpu.step(); // RTE: the fetch fails while the MOVE runs again; it runs once more, then $A
            cpu.getRegisters(q);
            // RTE (Long Fault) is charged before the run again: at least its best case, 91 clocks (UM 8-40)
            if (clocks < 91) { printf("  pending operand: RTE took %d clocks\n", clocks); fails++; }
            bool wrote = false;
            for (auto& c : b.log) if (c.w && c.a == 0x20010) wrote = true;
            sp = q.ssp;
            if (wrote || q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xa008 || b.r32(sp + 2) != 0x1004 || sp != 0x8000 - 32) {
                printf("  pending operand (round %d): wrote %d pc %x format %04x pc %x\n", round, wrote, q.pc, b.r16(sp + 6), b.r32(sp + 2));
                fails++;
                break;
            }
        }
    }
    // The same, where the failed fetch is of an extension word that the run needs: a second $B, which keeps the
    // faulted operand of the first; after both RTEs the write done by the handler is not made
    {
        Test t = {"MOVE.L D0,(xxx).L", {0x23c0, 0x0002, 0x0100}, 0, 0};
        for (int df = 0; df < 2; df++) {
            setup(t, 0x2700, 32);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  second $B: no first $B, pc %x\n", q.pc); fails++; continue; }
            if (!df) {
                b.w32(0x20100, b.r32(sp + 0x18));
                b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            }
            b.log.clear();
            b.failProg = 0x1004;
            cpu.step(); // RTE: the low address word cannot be fetched: $B again
            cpu.getRegisters(q);
            sp = q.ssp;
            const uint16_t ssw = b.r16(sp + 0xa);
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || !(ssw & 0x8000) || ((ssw & 0x100) != 0) != (df != 0)) {
                printf("  second $B (DF %d): pc %x format %04x ssw %04x\n", df, q.pc, b.r16(sp + 6), ssw); fails++; continue;
            }
            cpu.step(); // RTE
            cpu.getRegisters(q);
            int writes = 0;
            for (auto& c : b.log) if (c.w && c.a >= 0x20100 && c.a < 0x20104) writes++;
            if (q.pc != 0x1006 || q.ssp != 0x8000 || b.r32(0x20100) != q.d[0] || writes != (df ? 1 : 0)) {
                printf("  second $B (DF %d): pc %x ssp %x memory %x writes %d\n", df, q.pc, q.ssp, b.r32(0x20100), writes); fails++;
            }
        }
    }
    // A second $B before the replay reaches the completed operands: they stay completed (the count at $28 and their
    // log), so that RTE does not write D0 at the faulted address (DF set) or the handler's operand again (DF clear)
    {
        Test t = {"MOVEM.L D0-D1,($0100,A0)", {0x48e8, 0x0003, 0x0100}, 0, 0};
        for (int df = 0; df < 2; df++) {
            setup(t, 0x2700, 32);
            Registers q; cpu.getRegisters(q);
            const uint32_t d0 = q.d[0], d1 = q.d[1];
            b.failAt = 2; b.dataCalls = 0;
            cpu.step(); // D0 written, the D1 write fails
            cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || b.r32(sp + 0x10) != 0x20104) {
                printf("  MOVEM second $B: no first $B, pc %x fault %x\n", q.pc, b.r32(sp + 0x10)); fails++; continue;
            }
            const uint16_t n1 = b.r16(sp + 0x28);
            if (!df) {
                b.w32(0x20104, d1);
                b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            }
            b.log.clear();
            b.failProg = 0x1004; // the displacement
            cpu.step(); // RTE: $B again
            cpu.getRegisters(q);
            sp = q.ssp;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || b.r16(sp + 0x28) != n1) {
                printf("  MOVEM second $B (DF %d): pc %x format %04x count %x/%x\n", df, q.pc, b.r16(sp + 6), b.r16(sp + 0x28), n1); fails++; continue;
            }
            cpu.step(); // RTE
            cpu.getRegisters(q);
            std::vector<B::Call> w;
            for (auto& c : b.log) if (c.w && c.a >= 0x20100 && c.a < 0x20108) w.push_back(c);
            bool ok = q.pc == 0x1006 && q.ssp == 0x8000 && b.r32(0x20100) == d0 && b.r32(0x20104) == d1;
            if (df) ok = ok && w.size() == 1 && w[0].a == 0x20104 && b.r32(0x20104) == d1;
            else ok = ok && w.empty();
            if (!ok) {
                printf("  MOVEM second $B (DF %d): pc %x ssp %x writes %d", df, q.pc, q.ssp, (int)w.size());
                for (auto& c : w) printf(" %x", c.a);
                printf("\n"); fails++;
            }
        }
    }
    // The same for a completed read not replayed yet (ADD.L D0,(xxx).L: the read, then the write fails): its value
    // stays in the log, and it is not read again
    {
        Test t = {"ADD.L D0,(xxx).L", {0xd1b9, 0x0002, 0x0100}, 0, 0};
        for (int df = 0; df < 2; df++) {
            setup(t, 0x2700, 32);
            b.failAt = 2; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  ADD second $B: no first $B, pc %x\n", q.pc); fails++; continue; }
            const uint32_t sum = q.d[0] + b.r32(0x20100);
            if (!df) {
                b.w32(0x20100, sum);
                b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            }
            b.log.clear();
            b.failProg = 0x1004; // the low address word
            cpu.step(); // RTE: $B again
            cpu.getRegisters(q);
            sp = q.ssp;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  ADD second $B (DF %d): pc %x\n", df, q.pc); fails++; continue; }
            cpu.step();
            cpu.getRegisters(q);
            int reads = 0, writes = 0;
            for (auto& c : b.log) if (c.a >= 0x20100 && c.a < 0x20104 && (c.fc == 1 || c.fc == 5)) (c.w ? writes : reads)++;
            if (q.pc != 0x1006 || b.r32(0x20100) != sum || reads != 0 || writes != (df ? 1 : 0)) {
                printf("  ADD second $B (DF %d): pc %x memory %x/%x reads %d writes %d\n", df, q.pc, b.r32(0x20100), sum, reads, writes); fails++;
            }
        }
    }
    // MOVEM to registers whose run by RTE fails on an extension word before it reaches its transfers: the registers it
    // had loaded stay loaded (the second frame is a MOVEM one again), and are not read again
    {
        Test t = {"MOVEM.L ($0100,A0),D0-D2", {0x4ce8, 0x0007, 0x0100}, 0, 0};
        for (int df = 0; df < 2; df++) {
            setup(t, 0x2700, 32);
            const uint32_t v0 = b.r32(0x20100), v1 = b.r32(0x20104), v2 = b.r32(0x20108);
            b.failAt = 3; b.dataCalls = 0;
            cpu.step(); // D0, D1 loaded; the read of D2 fails
            Registers q; cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  MOVEM load second $B: no first $B, pc %x\n", q.pc); fails++; continue; }
            const uint16_t kind = b.r16(sp + 8), n1 = b.r16(sp + 0x28);
            if (!df) {
                b.w32(sp + 0x2c, v2); // the data input buffer
                b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            }
            b.log.clear();
            b.failProg = 0x1004; // the displacement
            cpu.step(); // RTE: $B again
            cpu.getRegisters(q);
            sp = q.ssp;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || b.r16(sp + 8) != kind || b.r16(sp + 0x28) != n1) {
                printf("  MOVEM load second $B (DF %d): pc %x internal %04x/%04x count %x/%x\n", df, q.pc, b.r16(sp + 8), kind, b.r16(sp + 0x28), n1); fails++; continue;
            }
            cpu.step();
            cpu.getRegisters(q);
            int reads = 0;
            for (auto& c : b.log) if (!c.w && c.a >= 0x20100 && c.a < 0x20108 && c.fc != 2 && c.fc != 6) reads++;
            if (q.pc != 0x1006 || q.d[0] != v0 || q.d[1] != v1 || q.d[2] != v2 || reads != 0) {
                printf("  MOVEM load second $B (DF %d): pc %x d0 %x/%x d1 %x/%x d2 %x/%x reads %d\n", df, q.pc, q.d[0], v0, q.d[1], v1, q.d[2], v2, reads); fails++;
            }
        }
    }
    // A second frame in a run by RTE, before the instruction's -(A7): it goes where the first was, below that
    // operand (CMPI.L #,-(A7) in supervisor mode: the read of -(A7) fails, then the immediate's second word)
    {
        Test t = {"CMPI.L #imm,-(A7)", {0x0ca7, 0x1234, 0x5678}, 0, 0};
        for (int ec = 0; ec < 2; ec++) for (int df = 0; df < 2; df++) {
            gModel = ec ? Model::M68EC020 : Model::M68020; // 68EC020: an SSP above 16 MB keeps A31-A24
            gSspHigh = ec ? 0x01000000 : 0;
            setup(t, 0x2700, 32);
            b.w32(0x7ffc, 0x12345678);
            cpu.step();
            Registers ref; cpu.getRegisters(ref);
            setup(t, 0x2700, 32);
            b.w32(0x7ffc, 0x12345678);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || sp + 92 != (gSspHigh | 0x7ffc)) { printf("  -(A7) second $B: first $B pc %x sp %x\n", q.pc, sp); fails++; continue; }
            const uint32_t first = sp;
            if (!df) {
                b.w32(sp + 0x2c, 0x12345678);
                b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100);
            }
            b.failProg = 0x1004;
            cpu.step(); // RTE: the immediate's second word fails
            cpu.getRegisters(q);
            sp = q.ssp;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || sp != first || b.r32(0x7ffc) != 0x12345678) {
                printf("  -(A7) second $B (DF %d): pc %x sp %x/%x operand %x\n", df, q.pc, sp, first, b.r32(0x7ffc)); fails++; continue;
            }
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != ref.pc || q.sr != ref.sr || q.ssp != ref.ssp) {
                printf("  -(A7) second $B (DF %d): pc %x/%x sr %x/%x ssp %x/%x\n", df, q.pc, ref.pc, q.sr, ref.sr, q.ssp, ref.ssp); fails++;
            }
        }
        gModel = Model::M68020;
        gSspHigh = 0;
    }
    // 68EC020, SSP above 16 MB: the frame of MOVEM to -(A7) goes below all that it pushes, on that SSP
    {
        // (SSP $01000000: the transfers are below A24, at $00FFFFxx)
        Test t = {"MOVEM.L D0-D3,-(A7)", {0x48e7, 0xf000}, 0, 0};
        gModel = Model::M68EC020;
        // df 2: DF set, and the write fails again in the run by RTE: the second frame where the first was. df 3: the
        // handler does D2, and the write of D1 fails in that run: again below all four
        for (uint32_t ssp : {0x01008000u, 0x01000000u}) for (int df = 0; df < 4; df++) {
            gSspHigh = ssp & 0xff000000u;
            setup(t, 0x2700, 32);
            Registers q; cpu.getRegisters(q);
            q.ssp = ssp;
            cpu.setRegisters(q);
            const uint32_t d3 = q.d[3], d2 = q.d[2], d1 = q.d[1];
            b.failAt = 2; b.dataCalls = 0; // D3 at SSP - 4 written, D2 at SSP - 8 fails
            cpu.step();
            cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || q.ssp != ssp - 16 - 92) { printf("  68EC020 MOVEM -(A7) at %x: pc %x ssp %x\n", ssp, q.pc, q.ssp); fails++; continue; }
            if (df == 0 || df == 3) {
                b.w32(ssp - 8, d2);
                b.w16(q.ssp + 0xa, b.r16(q.ssp + 0xa) & ~0x100);
            }
            if (df == 3) {
                b.failAt = 24; b.dataCalls = 0;
                cpu.step(); // RTE, the write of D1 fails
                cpu.getRegisters(q);
                if (q.pc != HANDLER + 32 || q.ssp != ssp - 16 - 92 || b.r32(ssp - 4) != d3 || b.r32(ssp - 8) != d2) {
                    printf("  68EC020 MOVEM -(A7) at %x, D1: pc %x ssp %x d3 %x/%x d2 %x/%x\n", ssp, q.pc, q.ssp, b.r32(ssp - 4), d3, b.r32(ssp - 8), d2); fails++; continue;
                }
                b.w32(ssp - 12, d1);
                b.w16(q.ssp + 0xa, b.r16(q.ssp + 0xa) & ~0x100);
            }
            if (df == 2) {
                b.failAt = 24; b.dataCalls = 0; // after the 23 long words of the frame that RTE reads
                cpu.step(); // RTE, the write of D2 fails again
                cpu.getRegisters(q);
                if (q.pc != HANDLER + 32 || q.ssp != ssp - 16 - 92 || b.r32(ssp - 4) != d3) {
                    printf("  68EC020 MOVEM -(A7) at %x, again: pc %x ssp %x d3 %x/%x\n", ssp, q.pc, q.ssp, b.r32(ssp - 4), d3); fails++; continue;
                }
            }
            cpu.step(); // RTE
            cpu.getRegisters(q);
            if (q.pc != 0x1004 || q.ssp != ssp - 16 || b.r32(ssp - 4) != d3 || b.r32(ssp - 8) != d2) {
                printf("  68EC020 MOVEM -(A7) at %x (DF %d): pc %x ssp %x d3 %x/%x d2 %x/%x\n", ssp, df, q.pc, q.ssp, b.r32(ssp - 4), d3, b.r32(ssp - 8), d2); fails++;
            }
        }
        gModel = Model::M68020;
        gSspHigh = 0;
    }
    // The SSP wraps: MOVEM to -(A7) from SSP 0, CMPI.L #,-(A7) from SSP 0 with a second fault, and MOVEM of 16
    // registers from an SSP that is not long-aligned: the frames go right below all that the instruction pushes
    {
        struct W { const char* name; std::vector<uint16_t> code; uint32_t ssp; long failAt; uint32_t keep, keepLen, pushed; };
        const W ws[] = {
            {"MOVEM.L D0-D3,-(A7) from SSP 0", {0x48e7, 0xf000}, 0, 2, 0xfffffffc, 4, 16},
            {"MOVEM.L D0-D7/A0-A7,-(A7) from $8002", {0x48e7, 0xffff}, 0x8002, 31, 0x7fc6, 60, 64},
        };
        for (const W& w : ws) for (int ec = 0; ec < 2; ec++) {
            gModel = ec ? Model::M68EC020 : Model::M68020;
            Test t = {w.name, w.code, 0, 0};
            const uint32_t ssp = ec && w.ssp ? w.ssp | 0x01000000 : w.ssp;
            gSspHigh = ssp & 0xff000000u;
            setup(t, 0x2700, 32);
            Registers q; cpu.getRegisters(q); q.ssp = ssp; cpu.setRegisters(q);
            cpu.step();
            std::vector<uint8_t> ref(w.keepLen);
            const uint32_t keep = ec && w.ssp ? w.keep | 0x01000000 : w.keep;
            for (uint32_t i = 0; i < w.keepLen; i++) ref[i] = b.m[(keep + i) & 0xfffff];
            Registers r0; cpu.getRegisters(r0);
            setup(t, 0x2700, 32);
            cpu.getRegisters(q); q.ssp = ssp; cpu.setRegisters(q);
            b.failAt = w.failAt; b.dataCalls = 0;
            cpu.step();
            cpu.getRegisters(q);
            cases++;
            const bool ok = q.pc == HANDLER + 32 && q.ssp + 92 == keep + w.keepLen - w.pushed; // below all that MOVEM pushes
            cpu.step(); // RTE, DF set
            Registers r; cpu.getRegisters(r);
            bool kept = true;
            for (uint32_t i = 0; i < w.keepLen; i++) kept = kept && b.m[(keep + i) & 0xfffff] == ref[i];
            if (!ok || !kept || r.pc != r0.pc || r.ssp != r0.ssp) {
                printf("  %s%s: frame at %x, after RTE pc %x/%x ssp %x/%x, pushed data %s\n", w.name, ec ? " (68EC020)" : "", q.ssp, r.pc, r0.pc, r.ssp, r0.ssp, kept ? "kept" : "overwritten"); fails++;
            }
        }
        gModel = Model::M68020;
        gSspHigh = 0;
        for (int df = 0; df < 2; df++) {
            Test t = {"CMPI.L #imm,-(A7) from SSP 0", {0x0ca7, 0x1234, 0x5678}, 0, 0};
            setup(t, 0x2700, 32);
            Registers q; cpu.getRegisters(q); q.ssp = 0; cpu.setRegisters(q);
            b.w32(0xfffffffc, 0x12345678);
            cpu.step();
            Registers ref; cpu.getRegisters(ref);
            setup(t, 0x2700, 32);
            cpu.getRegisters(q); q.ssp = 0; cpu.setRegisters(q);
            b.w32(0xfffffffc, 0x12345678);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t first = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || first != 0xfffffffcu - 92) { printf("  CMPI -(A7) from SSP 0: first frame at %x\n", first); fails++; continue; }
            if (!df) { b.w32(first + 0x2c, 0x12345678); b.w16(first + 0xa, b.r16(first + 0xa) & ~0x100); }
            b.failProg = 0x1004;
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != HANDLER + 32 || q.ssp != first || b.r32(0xfffffffc) != 0x12345678) { printf("  CMPI -(A7) from SSP 0 (DF %d): second frame at %x operand %x\n", df, q.ssp, b.r32(0xfffffffc)); fails++; continue; }
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != ref.pc || q.sr != ref.sr || q.ssp != ref.ssp) { printf("  CMPI -(A7) from SSP 0 (DF %d): pc %x/%x sr %x/%x ssp %x/%x\n", df, q.pc, ref.pc, q.sr, ref.sr, q.ssp, ref.ssp); fails++; }
        }
    }
    // RTE of $B takes the changes that the handler made to the stacked SR: X, the mask, M (the rest of the run with
    // them; S stays set: the frame was on the ISP, and with M set the MSP is the SP after RTE)
    for (int df = 0; df < 2; df++) {
        Test t = {"MOVE.L (A0),D1", {0x2210}, 0, 0};
        setup(t, 0x2700, 32);
        b.failAt = 1; b.dataCalls = 0;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008) { printf("  stacked SR: no $B, pc %x\n", q.pc); fails++; continue; }
        if (!df) { b.w32(sp + 0x2c, b.r32(0x20000)); b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x100); }
        b.w16(sp, (uint16_t)((b.r16(sp) & ~0x0700) | 0x1310)); // M, mask 3, X
        cpu.step();
        cpu.getRegisters(q);
        ControlRegisters c; cpu.getControlRegisters(c);
        if (q.pc != 0x1002 || (q.sr & 0xff10) != 0x3310 || q.d[1] != b.r32(0x20000) || c.isp != 0x8000 || q.ssp != 0x9000) {
            printf("  stacked SR (DF %d): pc %x sr %x d1 %x isp %x ssp %x\n", df, q.pc, q.sr, q.d[1], c.isp, q.ssp); fails++;
        }
    }
    // The same for a fault in exception processing, which had changed S, T and the mask before it: the handler's values
    // of the bits it changed, not the start SR's toggled (an interrupt from user mode: S cleared; from T1: T1 set)
    for (int tr = 0; tr < 2; tr++) {
        Test t = {"NOP", {0x4e71, 0x4e71}, 0, 0};
        const uint16_t sr0 = tr ? 0x8000 : 0x0000;
        setup(t, sr0, 32);
        cpu.setIPL(3);
        b.failAt = 1; b.dataCalls = 0;
        cpu.step();
        cpu.setIPL(0);
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 8) & 7) != 1) { printf("  exception SR: no $B, pc %x\n", q.pc); fails++; continue; }
        b.w16(sp, tr ? (uint16_t)(b.r16(sp) | 0x8000) : (uint16_t)(b.r16(sp) & ~0x2000));
        CpuState st; cpu.saveState(st);
        if (!cpu.loadState(st)) { printf("  exception SR: loadState\n"); fails++; }
        cpu.step(); // RTE
        cpu.getRegisters(q);
        // The start SR (mask 0) with the changed bit from +$00: user mode on the USP; T1 kept (not cleared again)
        if (q.pc != 0x1000 || q.sr != sr0 || q.usp != 0x7000) {
            printf("  exception SR (%s): pc %x sr %x usp %x\n", tr ? "T1 set" : "S cleared", q.pc, q.sr, q.usp); fails++;
        }
    }
    // A bus error in the dialog of a coprocessor instruction (cpGEN: the command is written, the read of the response
    // register fails): $B at once (kind 7), DF and FC 7, an empty log; its RTE reads the response again and goes on
    {
        Test t = {"cpGEN", {0xf200, 0x0000}, 0, 0};
        setup(t, 0x2700, 32);
        b.resp = {0x0802};
        b.failAt = 2; b.dataCalls = 0;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        // (the response register of coprocessor 1, a word: SIZE 2; the fault address that of the register)
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 8) & 7) != 7 || b.r16(sp + 0xa) != 0x1167 || b.r32(sp + 0x10) != 0x22000 || (b.r16(sp + 0x28) >> 8) != 0) {
            printf("  coprocessor dialog: pc %x format %04x ssw %04x address %x log %x\n", q.pc, b.r16(sp + 6), b.r16(sp + 0xa), b.r32(sp + 0x10), b.r16(sp + 0x28)); fails++;
        } else {
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != 0x1004 || q.ssp != sp + 92 || b.respPos != 1) { printf("  coprocessor dialog, RTE: pc %x ssp %x\n", q.pc, q.ssp); fails++; }
        }
    }
    // A failed write to an interface register in the dialog (the transfer operation word primitive, UM20 7.4.6, writes
    // the operation word to the operation word CIR): its data in the data output buffer (+$18), FC 7, the CIR's address
    {
        Test t = {"cpGEN operation word", {0xf200, 0x0000}, 0, 0};
        setup(t, 0x2700, 32);
        b.resp = {0x8700, 0x0802};
        b.failAt = 3; b.dataCalls = 0; // the command, the response, then the write of the operation word
        cpu.step();
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || b.r16(sp + 0xa) != 0x1127 || b.r32(sp + 0x10) != 0x22008 ||
            b.r32(sp + 0x18) != 0xf200) {
            printf("  cop CIR write: pc %x format %04x ssw %04x address %x dob %x\n", q.pc, b.r16(sp + 6),
                   b.r16(sp + 0xa), b.r32(sp + 0x10), b.r32(sp + 0x18));
            fails++;
        } else { // RTE: the write made again, then the next response
            b.cpuReg = 0;
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != 0x1004 || b.cpuReg != 0xf200 || b.respPos != 2) {
                printf("  cop CIR write, RTE: pc %x operation word %x\n", q.pc, b.cpuReg);
                fails++;
            }
        }
    }
    // A bus error in a memory cycle of a primitive (transfer to / from top of stack, UM20 7.4.12: DR = 1 writes the
    // operand to -(A7), DR = 0 reads it from (A7)+): also in the dialog, so $B at once with the operand's DF, RW, SIZE
    // and address, an empty log and nothing at +$30; its RTE makes the access again and goes on
    for (int toMem = 0; toMem < 2; toMem++) {
        Test t = {"cpGEN top of stack", {0xf200, 0x1234}, 0, 0}; // (the command: the CIR reads give it back)
        setup(t, 0x2700, 32);
        b.resp = {(uint16_t)(toMem ? 0xae04 : 0x8e04), 0x0802};
        Registers q; cpu.getRegisters(q);
        const uint32_t start = q.ssp, operand = toMem ? q.ssp - 4 : q.ssp;
        b.w32(q.ssp, 0x11223344);
        // the command written, the primitive read; DR = 1: the operand CIR read, then the failed write
        b.failAt = toMem ? 4 : 3; b.dataCalls = 0;
        cpu.step();
        cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        const uint16_t ssw = toMem ? 0x1105 : 0x1145; // RB, DF, RW, SIZE 0 (a long word), FC 5
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 8) & 7) != 7 || b.r16(sp + 0xa) != ssw ||
            b.r32(sp + 0x10) != operand || (b.r16(sp + 0x28) >> 8) != 0 || b.r32(sp + 0x30) != 0) {
            printf("  cop top of stack (%s): pc %x format %04x internal %04x ssw %04x address %x log %x part %x\n",
                   toMem ? "to memory" : "from memory", q.pc, b.r16(sp + 6), b.r16(sp + 8), b.r16(sp + 0xa),
                   b.r32(sp + 0x10), b.r16(sp + 0x28), b.r32(sp + 0x30));
            fails++;
        } else { // RTE: the failed access again (the operand CIR is not read again), A7 moved, the next response
            b.cpuReg = 0x55667788;
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t moved = toMem ? start - 4 : start + 4;
            const bool data = toMem ? b.r32(operand) == 0x1234 : b.cpuReg == 0x11223344;
            if (q.pc != 0x1004 || q.ssp != moved || !data) {
                printf("  cop top of stack, RTE: pc %x ssp %x (%x) data %d\n", q.pc, q.ssp, moved, data);
                fails++;
            }
        }
    }
    // The operand read from the top of the stack (a long word in two bus cycles) and written to the operand register:
    // that write fails: its value in the data output buffer (+$18, right-justified); or the read of the response
    // register after it: nothing there. In both +$30 has nothing of the operand read before
    for (int size = 1; size <= 4; size *= 2) {
        for (int after = 0; after < 2; after++) {
            Test t = {"cpGEN operand register", {0xf200, 0x0000}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {(uint16_t)(0x8e00 | size), 0x0802};
            Registers q; cpu.getRegisters(q);
            q.ssp += 2;
            cpu.setRegisters(q);
            b.w32(q.ssp, 0x11223344);
            // the command written, the primitive read, the operand read (4 bytes: two calls), then the write
            b.failAt = (size == 4 ? 5 : 4) + after; b.dataCalls = 0;
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            const uint16_t ssw = after ? 0x1167 : (uint16_t)(0x1107 | (size & 3) << 4); // RB, DF, RW, SIZE, FC 7
            const uint32_t out = after ? 0 : 0x11223344u >> (32 - 8 * size);
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || b.r16(sp + 0xa) != ssw ||
                b.r32(sp + 0x10) != (after ? 0x22000u : 0x22010u) || b.r32(sp + 0x18) != out || b.r32(sp + 0x30) != 0) {
                printf("  cop operand register (%d bytes, %s): pc %x format %04x ssw %04x address %x out %x part %x\n",
                       size, after ? "the read after it" : "the write", q.pc, b.r16(sp + 6), b.r16(sp + 0xa),
                       b.r32(sp + 0x10), b.r32(sp + 0x18), b.r32(sp + 0x30));
                fails++;
            }
        }
    }
    // An exception that the coprocessor's answer starts in the user state (supervisor check: privilege violation), a
    // fault on its frame or on its vector: the $B frame goes on the supervisor stack and holds the SR of the user state
    // (copTake() saves S, M and the trace bits, as exception processing does)
    for (int i = 0; i < 8; i++) {
        const bool vector = i & 1;
        const uint16_t sr = (uint16_t)((i & 2 ? 0x1000 : 0) | (i & 4 ? 0x8000 : 0)); // M, T1
        Test t = {"cpGEN supervisor check", {0xf200, 0x0000}, 0, 0};
        setup(t, sr, 32);
        b.resp = {0x0400};
        Registers q; cpu.getRegisters(q);
        const uint32_t usp = q.usp, ssp = q.ssp;
        // the command, the response, AB, then the frame (two long words) and the vector
        b.failAt = vector ? 6 : 4; b.dataCalls = 0;
        cpu.step();
        cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        if (q.pc != HANDLER + 32 || q.usp != usp || sp >= ssp || ssp - sp > 0x80 || b.r16(sp + 6) != 0xb008 ||
            b.r16(sp + 0x1c) != sr) {
            printf("  cop supervisor check, %s, SR %04x: pc %x usp %x (%x) ssp %x (%x) format %04x "
                   "SR at the start %04x\n",
                   vector ? "vector" : "frame", sr, q.pc, q.usp, usp, sp, ssp, b.r16(sp + 6), b.r16(sp + 0x1c));
            fails++;
        }
    }
    // A fetch of the handler that fails after the coprocessor's take exception primitive (UM20 7.4.18): the dialog has
    // ended with the frame, so it is an ordinary fetch fault, taken when the handler's opcode is used ($A: at the
    // boundary), whose RTE goes to the handler
    {
        Test t = {"cpGEN take exception", {0xf200, 0x0000}, 0, 0};
        setup(t, 0x2700, 32);
        b.resp = {0x1c30}; // take pre-instruction exception, vector 48
        b.failProg = HANDLER + 48 * 16;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        if (q.pc != HANDLER + 32) cpu.step(); // the handler's opcode is needed
        cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xa008 || b.r32(sp + 2) != HANDLER + 48 * 16) {
            printf("  cop take exception, failed fetch: pc %x format %04x pc %x\n", q.pc, b.r16(sp + 6), b.r32(sp + 2));
            fails++;
        } else {
            cpu.step(); // RTE
            cpu.getRegisters(q);
            if (q.pc != HANDLER + 48 * 16) { printf("  cop take exception, failed fetch, RTE: pc %x\n", q.pc); fails++; }
        }
    }
    // A fetch fault in the dialog (transfer from instruction stream, its long word fails): $B at once, stage C the
    // word that failed. The handler gives both words as images and clears RC and RB without mapping the page: RTE
    // takes them and does not fetch the long word again (68020 UM 6.4.1); with RC and RB still set it fetches again;
    // with only RC cleared (the page repaired) stage C comes from the frame and stage B from memory
    for (int fill = 0; fill < 3; fill++) {
        Test t = {"cpGEN stream", {0xf200, 0x1234, 0xaaaa, 0xbbbb, 0x4e71, 0x4e71}, 0, 0};
        setup(t, 0x2700, 32);
        b.resp = {0x8f04, 0x0802};
        b.failProg = 0x1004;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        const uint32_t sp = q.ssp;
        const uint16_t ssw = b.r16(sp + 0xa);
        cases++;
        if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 8) & 7) != 7 || !(ssw & 0x2000) ||
            b.r32(sp + 0x24) != 0x1006) {
            printf("  cop stream fetch: pc %x format %04x internal %04x ssw %04x stage B %x\n", q.pc, b.r16(sp + 6),
                   b.r16(sp + 8), ssw, b.r32(sp + 0x24));
            fails++;
            continue;
        }
        if (fill) {
            b.w16(sp + 0x0c, 0x1111);
            b.w16(sp + 0x0e, 0x2222);
            b.w16(sp + 0xa, ssw & (fill == 1 ? ~0x3000 : ~0x2000));
            if (fill == 1) b.failProg = 0x1004; // still not there
        }
        cpu.step();
        cpu.getRegisters(q);
        const uint32_t want = fill == 1 ? 0x11112222 : fill == 2 ? 0x1111bbbb : 0xaaaabbbb;
        if (q.pc != 0x1008 || b.cpuReg != want || b.respPos != 2) {
            printf("  cop stream fetch, RTE (%d): pc %x operand %x\n", fill, q.pc, b.cpuReg);
            fails++;
        }
    }
    // A coprocessor instruction that waits (busy, interrupts allowed) and an interrupt: a fault on the interrupt's
    // frame is one in the dialog before its response read (kind 7), not a return to the command word as an opcode:
    // RTE reads the response and goes on. The next primitive moves an operand to the top of the user stack: it goes
    // there, not to the frame's fault address
    {
        Test t = {"cpGEN busy", {0xf200, 0x1234}, 0, 0};
        setup(t, 0x0000, 32);
        b.resp = {0x8900, 0xae04, 0x0802};
        Registers u; cpu.getRegisters(u);
        const uint32_t usp = u.usp;
        cpu.step(); // the command, busy: it waits
        CpuState st; cpu.saveState(st);
        cases++;
        if (st.copState != 1) { printf("  cop wait: copState %d\n", st.copState); fails++; }
        else {
            cpu.setIPL(3);
            b.failAt = 1; b.dataCalls = 0;
            cpu.step();
            cpu.setIPL(0);
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            if (q.pc != HANDLER + 32 || b.r16(sp + 6) != 0xb008 || (b.r16(sp + 8) & 7) != 7) {
                printf("  cop wait, interrupt frame: pc %x format %04x internal %04x\n", q.pc, b.r16(sp + 6), b.r16(sp + 8)); fails++;
            } else {
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc != 0x1004 || b.respPos != 3 || q.usp != usp - 4 || b.r32(usp - 4) != 0x1234) {
                    printf("  cop wait, interrupt frame, RTE: pc %x usp %x operand %x\n", q.pc, q.usp, b.r32(usp - 4));
                    fails++;
                }
            }
        }
        // RTE of frame $9 whose fetch of the instruction fails: taken at once, the dialog not left waiting
        cases++;
        setup(t, 0x2000, 32);
        b.resp = {0x8900, 0x0802};
        b.w32(27 * 4, 0x3800); b.w16(0x3800, 0x4e73);
        cpu.step();
        cpu.setIPL(3);
        cpu.step(); // frame $9, the handler (RTE)
        cpu.setIPL(0);
        Registers q; cpu.getRegisters(q);
        if (q.pc != 0x3800) { printf("  cop frame 9: pc %x\n", q.pc); fails++; }
        else {
            b.failProg = 0x1000;
            cpu.step(); // RTE: the fetch of the instruction's long word fails
            cpu.getRegisters(q);
            cpu.saveState(st);
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008 || st.copState != 0) {
                printf("  cop frame 9, failed fetch: pc %x format %04x copState %d\n", q.pc, b.r16(q.ssp + 6), st.copState); fails++;
            }
        }
        // A coprocessor branch that ends in a later step at an odd target: $A at the end of that step
        cases++;
        Test t2 = {"cpBcc.W odd", {0xf280, 0x0005}, 0, 0};
        setup(t2, 0x2000, 32);
        b.resp = {0x8900, 0x0801};
        cpu.step(); cpu.step();
        cpu.getRegisters(q);
        if (q.pc != HANDLER + 3 * 16 || b.r16(q.ssp + 6) != 0xa00c || b.r32(q.ssp + 2) != 0x1007) {
            printf("  cop branch to an odd target: pc %x format %04x pc %x\n", q.pc, b.r16(q.ssp + 6), b.r32(q.ssp + 2)); fails++;
        }
    }
    // A post-instruction exception with T1 set, the fetch of its handler fails: the trace frame still goes on top of
    // the exception's frame $2 and the trace handler runs first, as without the fault (both frames compared, with their
    // instruction addresses); the handler is fetched again after the trace's RTE. On the 68020 and the 68030, with M
    // clear and set; the state saved and loaded in the trace handler
    for (Model m : {Model::M68020, Model::M68030})
        for (uint16_t sr : {0xa700, 0xb700}) {
            if (!Cpu::modelAvailable(m)) continue;
            gModel = m;
            Test t = {"cpGEN post-instruction exception, T1", {0xf200, 0x0000}, 0, 0};
            uint8_t want[24];
            uint32_t wantSp = 0;
            for (int fault = 0; fault < 2; fault++) {
                setup(t, sr, 32);
                b.resp = {0x1e30}; // take post-instruction exception, vector 48
                if (fault) b.failProg = HANDLER + 48 * 16;
                cpu.step();
                Registers q; cpu.getRegisters(q);
                const uint32_t sp = q.ssp; // (the MSP with M set: the active stack)
                cases++;
                if (q.pc != HANDLER + 9 * 16 || b.r16(sp + 6) != 0x2024 || b.r16(sp + 18) != 0x20c0) {
                    printf("  cop post-instruction, T1 (%d, sr %04x, %d): pc %x formats %04x %04x\n", (int)m, sr, fault,
                           q.pc, b.r16(sp + 6), b.r16(sp + 18));
                    fails++;
                    break;
                }
                if (!fault) {
                    for (int i = 0; i < 24; i++) want[i] = b.m[sp + i];
                    wantSp = sp;
                    continue;
                }
                if (sp != wantSp || memcmp(want, &b.m[sp], 24) != 0) {
                    printf("  cop post-instruction, T1 (%d, sr %04x): frames differ from the run without the fault\n",
                           (int)m, sr);
                    fails++;
                }
                CpuState st; cpu.saveState(st);
                if (!cpu.setModel(Model::M68000) || !cpu.setModel(gModel) || !cpu.loadState(st)) {
                    printf("  cop post-instruction, T1: state\n");
                    fails++;
                }
                cpu.step(); // the trace handler's RTE
                cpu.getRegisters(q);
                const uint32_t pc1 = q.pc;
                cpu.step(); // that of the exception's handler
                cpu.getRegisters(q);
                if (pc1 != HANDLER + 48 * 16 || q.pc != 0x1004) {
                    printf("  cop post-instruction, T1 (%d, sr %04x), RTEs: pc %x, %x\n", (int)m, sr, pc1, q.pc);
                    fails++;
                }
            }
        }
    gModel = Model::M68020;
    // Kind 7 (the dialog of a coprocessor instruction goes on after RTE), what the frame holds and what RTE takes
    {
        // A failed write of a register to the operand CIR (transfer single main processor register, D3): made again
        // with the frame's data output buffer. The handler changes D3, or the buffer
        for (int change = 0; change < 2; change++) {
            Test t = {"cpGEN D3", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x8c03, 0x0802};
            Registers q; cpu.getRegisters(q);
            const uint32_t d3 = q.d[3];
            b.failAt = 3; b.dataCalls = 0; // the command, the response, the operand
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || (b.r16(sp + 8) & 7) != 7 || b.r32(sp + 0x18) != d3) {
                printf("  cop D3: pc %x internal %04x dob %x\n", q.pc, b.r16(sp + 8), b.r32(sp + 0x18));
                fails++;
                continue;
            }
            if (change == 0) {
                q.d[3] = 0x55555555;
                cpu.setRegisters(q);
            } else {
                b.w32(sp + 0x18, 0x99999999);
            }
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t sent = change == 0 ? d3 : 0x99999999, kept = change == 0 ? 0x55555555 : d3;
            if (q.pc != 0x1004 || b.cpuReg != sent || q.d[3] != kept || b.respPos != 2) {
                printf("  cop D3, RTE (%d): pc %x sent %x d3 %x\n", change, q.pc, b.cpuReg, q.d[3]);
                fails++;
            }
        }
        // A failed write of an operand to memory (top of stack, to memory), the handler changes the data output buffer:
        // that is written
        {
            Test t = {"cpGEN top of stack", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0xae04, 0x0802};
            Registers q; cpu.getRegisters(q);
            const uint32_t operand = q.ssp - 4;
            b.failAt = 4; b.dataCalls = 0;
            cpu.step();
            cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || b.r32(q.ssp + 0x10) != operand) {
                printf("  cop memory write: pc %x address %x\n", q.pc, b.r32(q.ssp + 0x10));
                fails++;
            } else {
                b.w32(q.ssp + 0x18, 0x77665544);
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc != 0x1004 || b.r32(operand) != 0x77665544) {
                    printf("  cop memory write, RTE: pc %x operand %x\n", q.pc, b.r32(operand));
                    fails++;
                }
            }
        }
        // The position: the steps done (+$40) fewer than those of the primitive (transfer operation word: one) when the
        // fault was on a step's access, else a format error; any other internal word changed: the CPU does not hang
        auto frame = [&]() {
            Test t = {"cpGEN operation word", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x8700, 0x0802};
            b.failAt = 3; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            return q.pc == HANDLER + 32 ? q.ssp : 0u;
        };
        for (uint16_t steps : {0, 1, 2, 0xffff}) {
            const uint32_t sp = frame();
            cases++;
            if (!sp) { printf("  cop position: no frame\n"); fails++; break; }
            b.w16(sp + 0x40, steps);
            b.cpuReg = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const bool good = steps == 0;
            if (good ? q.pc != 0x1004 || b.cpuReg != 0xf200u : q.pc != HANDLER + 14 * 16) {
                printf("  cop position, %x steps done: pc %x operation word %x\n", steps, q.pc, b.cpuReg);
                fails++;
            }
        }
        // A phase that does not exist, or one that does not fit the instruction (that of cpSAVE for a cpGEN): a format
        // error
        for (uint16_t phase : {5, 3}) {
            const uint32_t sp = frame();
            if (!sp) break;
            cases++;
            b.w16(sp + 0x3c, phase);
            cpu.step();
            Registers q; cpu.getRegisters(q);
            if (q.pc != HANDLER + 14 * 16) { printf("  cop position, phase %d: pc %x\n", phase, q.pc); fails++; }
        }
        // The state saved and loaded in the handler of a kind 7 frame: RTE goes on as without
        {
            const uint32_t sp = frame();
            cases++;
            CpuState st; cpu.saveState(st);
            if (!sp || !cpu.setModel(Model::M68000) || !cpu.setModel(gModel) || !cpu.loadState(st)) {
                printf("  cop kind 7, state in the handler\n");
                fails++;
            } else {
                b.cpuReg = 0;
                cpu.step();
                Registers q; cpu.getRegisters(q);
                if (q.pc != 0x1004 || b.cpuReg != 0xf200) { printf("  cop kind 7, state in the handler: pc %x\n", q.pc); fails++; }
            }
        }
        // The end of a general instruction (its last prefetch fails): a selector of a conditional one, or the step
        // done, is a format error, not a store or a PC inside the instruction
        for (int change = 0; change < 3; change++) {
            Test t = {"cpGEN (A0) end", {0x4e71, 0xf210, 0x0000}, 0, 0}; // (its last prefetch in a long word of its own)
            setup(t, 0x2700, 32);
            b.resp = {0x0802};
            b.failProg = 0x1008;
            cpu.step();
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 0x3c) != 2) { printf("  cop end: pc %x phase %x\n", q.pc, b.r16(sp + 0x3c)); fails++; break; }
            if (change == 1) b.w32(sp + 0x4c, 3);
            if (change == 2) b.w16(sp + 0x40, 1);
            const uint8_t before = b.m[0x20000];
            cpu.step();
            cpu.getRegisters(q);
            const uint32_t want = change ? HANDLER + 14 * 16 : 0x1006;
            if (q.pc != want || b.m[0x20000] != before) {
                printf("  cop end (%d): pc %x (%x) (A0) %x\n", change, q.pc, want, b.m[0x20000]);
                fails++;
            }
        }
        // A failed write to the PC CIR, the step skipped by a changed frame: what was pending for it (the write again
        // with the DOB, or the write that the handler made) does not go to the next write, the operation word
        for (int dfClear = 0; dfClear < 2; dfClear++) {
            Test t = {"cpGEN PC", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0xc700, 0x0802}; // PC, then transfer operation word
            b.failAt = 3; b.dataCalls = 0; // the command, the response, the PC
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32) { printf("  cop PC: pc %x\n", q.pc); fails++; continue; }
            b.w16(sp + 0x40, 1);
            if (dfClear) b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x0100);
            b.cpuReg = 0;
            cpu.step();
            cpu.getRegisters(q);
            if (q.pc != 0x1004 || b.cpuReg != 0xf200) {
                printf("  cop PC skipped (%d): pc %x last write %x\n", dfClear, q.pc, b.cpuReg);
                fails++;
            }
        }
        // cpBcc.W whose target's fetch fails: a displacement in the frame wider than a word is taken as a word
        {
            Test t = {"cpBcc.W", {0xf280, 0x0010}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x0801};
            b.failProg = 0x1010;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r32(sp + 0x50) != 0x10) { printf("  cop cpBcc.W: pc %x held %x\n", q.pc, b.r32(sp + 0x50)); fails++; }
            else {
                b.w32(sp + 0x50, 0x00010010);
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc != 0x1012) { printf("  cop cpBcc.W, wide displacement: pc %x\n", q.pc); fails++; }
            }
        }
        // Words of the frame changed (the internal words, the SR, the operation word), for three positions: the
        // operation word written (frame()), the response read before a wait ($8900), and the restore register read of
        // cpRESTORE (A0), which answers "not ready" after RTE. The CPU does not hang, and after each step the state
        // that saveState() gives is one that loadState() takes (a wait that RTE lets in has to be a valid state)
        auto frameAt = [&](int which) -> uint32_t {
            if (which == 0) return frame();
            Test t = {"cpGEN wait", {0xf200, 0x0000}, 0, 0};
            Test r = {"cpRESTORE (A0)", {0xf350}, 0, 0};
            setup(which == 1 ? t : r, 0x2700, 32);
            if (which == 1) b.resp = {0x8900, 0x0802};
            b.failAt = which == 1 ? 2 : 3; b.dataCalls = 0; // the response; the format word, its write, the read
            cpu.step();
            Registers q; cpu.getRegisters(q);
            b.cpuReg = 0x0100; // the restore register: not ready
            return q.pc == HANDLER + 32 ? q.ssp : 0u;
        };
        std::vector<std::pair<uint32_t, uint16_t>> changes;
        for (uint32_t o = 0x38; o < 0x5c; o += 2)
            for (uint16_t v : {0x0000, 0x0001, 0x0002, 0x00ff, 0x7fff, 0xffff}) changes.push_back({o, v});
        for (uint16_t v : {0x0000, 0x0700, 0x2000, 0x2700, 0x3700, 0x6700, 0xa700, 0xffff}) changes.push_back({0x00, v});
        for (uint16_t v : {0xf201, 0xf350, 0xf280, 0xf000, 0x4e71}) changes.push_back({0x1e, v});
        for (int which = 0; which < 3; which++)
            for (const auto& ch : changes) {
                const uint32_t o = ch.first;
                const uint16_t v = ch.second;
                const uint32_t sp = frameAt(which);
                cases++;
                if (!sp) { printf("  cop frame changed (%d): no frame\n", which); fails++; break; }
                b.w16(sp + o, v);
                size_t calls = b.log.size();
                bool hang = false, refused = false;
                for (int i = 0; i < 20 && !cpu.halted(); i++) {
                    cpu.step();
                    if (b.log.size() - calls > 2000) hang = true;
                    calls = b.log.size();
                    CpuState st; cpu.saveState(st);
                    if (!refused && !cpu.loadState(st)) {
                        refused = true;
                        printf("  cop frame changed (%d), word %x = %x: loadState() refuses the state after step %d "
                               "(copState %d, S %d)\n", which, o, v, i, st.copState, st.sflag);
                        fails++;
                    }
                }
                if (hang) { printf("  cop frame changed (%d), word %x = %x: too many accesses in a step\n", which, o, v); fails++; }
            }
        // The fault address (+$10) changed by the handler, to another interface register: the failed access is told by
        // the internal words, so RTE still takes it as the one that failed. A read (transfer to D3) and a write (the
        // operation word), DF clear (the handler made it: not made again; a read takes the data input buffer) and set
        // (made again at the register of the step, a write with the data output buffer). On the 68020 and the 68030
        for (Model m : {Model::M68020, Model::M68030})
            for (int write = 0; write < 2; write++)
                for (int dfClear = 0; dfClear < 2; dfClear++) {
                    if (!Cpu::modelAvailable(m)) continue;
                    gModel = m;
                    Test t = {"cpGEN fault address", {0xf200, 0x1234}, 0, 0};
                    setup(t, 0x2700, 32);
                    b.resp = {(uint16_t)(write ? 0x8700 : 0xac03), 0x0802}; // operation word, or operand CIR to D3
                    b.failAt = 3; b.dataCalls = 0; // the command, the response, the access
                    cpu.step();
                    Registers q; cpu.getRegisters(q);
                    const uint32_t sp = q.ssp, cir = write ? 0x22008 : 0x22010, other = write ? 0x22010 : 0x22008;
                    cases++;
                    if (q.pc != HANDLER + 32 || b.r32(sp + 0x10) != cir) {
                        printf("  cop fault address (%d, %d, %d): pc %x address %x\n", (int)m, write, dfClear, q.pc,
                               b.r32(sp + 0x10));
                        fails++;
                        continue;
                    }
                    b.w32(sp + 0x10, other);
                    if (dfClear) b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x0100);
                    b.w32(sp + 0x18, 0x00001111);
                    b.w32(sp + 0x2c, 0x12345678);
                    b.cpuReg = 0xabcdef01;
                    b.log.clear();
                    cpu.step();
                    cpu.getRegisters(q);
                    bool atCir = false, atOther = false;
                    for (const B::Call& c : b.log) {
                        if (c.fc != 7) continue;
                        if (c.a == cir && c.w == (write != 0)) atCir = true;
                        if (c.a == other) atOther = true;
                    }
                    const bool ok = q.pc == 0x1004 && !atOther && atCir == !dfClear &&
                                    (write ? b.cpuReg == (dfClear ? 0xabcdef01 : 0x1111)
                                           : q.d[3] == (dfClear ? 0x12345678 : 0xabcdef01));
                    if (!ok) {
                        printf("  cop fault address changed (%d, %s, DF %s): pc %x d3 %x last write %x, at the register "
                               "%d, at +$10 %d\n", (int)m, write ? "write" : "read", dfClear ? "clear" : "set", q.pc,
                               q.d[3], b.cpuReg, atCir, atOther);
                        fails++;
                    }
                }
        gModel = Model::M68020;
        // The response read fails, the handler reads it ($8C03, transfer D3), puts it in the data input buffer, clears
        // DF and changes +$10: RTE takes the buffer as the response and goes on with the transfer
        for (Model m : {Model::M68020, Model::M68030}) {
            if (!Cpu::modelAvailable(m)) continue;
            gModel = m;
            Test t = {"cpGEN response", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x8c03, 0x0802};
            b.failAt = 2; b.dataCalls = 0; // the command, the response
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp, d3 = q.d[3];
            cases++;
            if (q.pc != HANDLER + 32 || b.r32(sp + 0x10) != 0x22000) {
                printf("  cop response, handler (%d): pc %x address %x\n", (int)m, q.pc, b.r32(sp + 0x10));
                fails++;
                continue;
            }
            b.respPos = 1; // (read by the handler)
            b.w32(sp + 0x10, 0x00012345);
            b.w16(sp + 0xa, b.r16(sp + 0xa) & ~0x0100);
            b.w32(sp + 0x2c, 0x8c03);
            b.log.clear();
            cpu.step();
            cpu.getRegisters(q);
            bool first = false; // the first access to the coprocessor: the write of D3
            for (const B::Call& c : b.log)
                if (c.fc == 7) {
                    first = c.w && c.a == 0x22010;
                    break;
                }
            if (q.pc != 0x1004 || b.respPos != 2 || !first) {
                printf("  cop response, handler (%d), +$10 changed: pc %x responses %d d3 written first %d (%x)\n",
                       (int)m, q.pc, (int)b.respPos, first, d3);
                fails++;
            }
        }
        gModel = Model::M68020;
        // The T bits of the frame's SR, changed by the handler, do not change the trace of the instruction, which goes
        // on: T1 set, it is not traced and the next instruction is; T1 cleared, it is traced and the next one is not
        for (Model m : {Model::M68020, Model::M68030})
            for (int set = 0; set < 2; set++) {
                if (!Cpu::modelAvailable(m)) continue;
                gModel = m;
                Test t = {"cpGEN operation word", {0xf200, 0x1234}, 0, 0};
                setup(t, set ? 0x2700 : 0xa700, 32);
                b.resp = {0x8700, 0x0802};
                b.failAt = 3; b.dataCalls = 0;
                cpu.step();
                Registers q; cpu.getRegisters(q);
                cases++;
                if (q.pc != HANDLER + 32) { printf("  cop T1 (%d, %d): pc %x\n", (int)m, set, q.pc); fails++; continue; }
                b.w16(q.ssp, set ? 0xa700 : 0x2700);
                cpu.step(); // RTE: the instruction ends
                cpu.getRegisters(q);
                uint32_t pc1 = q.pc, pc2;
                if (!set) {
                    cpu.step(); // the trace handler's RTE
                    cpu.getRegisters(q);
                    pc2 = q.pc;
                }
                cpu.step(); // the NOP after it
                cpu.getRegisters(q);
                const bool ok = set ? pc1 == 0x1004 && q.pc == HANDLER + 9 * 16
                                    : pc1 == HANDLER + 9 * 16 && pc2 == 0x1004 && q.pc == 0x1006;
                if (!ok) {
                    printf("  cop T1 %s by the handler (%d): pc %x, then %x\n", set ? "set" : "cleared", (int)m, pc1, q.pc);
                    fails++;
                }
            }
        gModel = Model::M68020;
        // The supervisor check in user mode: AB, then the privilege violation, whose frame fails. RTE takes the
        // privilege violation again without a second AB
        {
            Test t = {"cpGEN supervisor check", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x0700, 32);
            b.resp = {0x8400};
            b.failAt = 4; b.dataCalls = 0; // the command, the response, AB, the frame
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || (b.r16(sp + 8) & 7) != 7 || b.r16(sp + 0x40) != 1) {
                printf("  cop AB in user mode: pc %x internal %04x steps %d\n", q.pc, b.r16(sp + 8), b.r16(sp + 0x40));
                fails++;
            } else {
                b.log.clear();
                cpu.step();
                cpu.getRegisters(q);
                int abs = 0;
                for (const B::Call& c : b.log) abs += c.fc == 7 && c.w && (c.a & 0x1f) == 2;
                if (q.pc != HANDLER + 8 * 16 || abs) { printf("  cop AB in user mode, RTE: pc %x, AB %d times\n", q.pc, abs); fails++; }
            }
        }
        // Kind 6 is the 68030's (a failed opcode): on the 68020 its RTE is a format error
        {
            const uint32_t sp = frame();
            cases++;
            if (sp) {
                b.w16(sp + 8, (uint16_t)((b.r16(sp + 8) & ~7) | 6));
                cpu.step();
                Registers q; cpu.getRegisters(q);
                if (q.pc != HANDLER + 14 * 16) { printf("  kind 6 on the 68020: pc %x\n", q.pc); fails++; }
            }
        }
        // A cpRESTORE frame whose position says that the restore register answered not ready after the last step (the
        // prefetch: +$54 is then the next opcode): RTE waits, in a state that loadState() takes (IRD the operation word)
        for (Model m : {Model::M68020, Model::M68030}) {
            if (!Cpu::modelAvailable(m)) continue;
            gModel = m;
            Test t = {"cpRESTORE (A0)", {0xf350}, 0, 0};
            setup(t, 0x2700, 32);
            b.failAt = 3; b.dataCalls = 0; // the format word, its write, the restore register read
            cpu.step();
            Registers q; cpu.getRegisters(q);
            const uint32_t sp = q.ssp;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(sp + 0x3c) != 4) { printf("  cop restore wait (%d): pc %x\n", (int)m, q.pc); fails++; continue; }
            b.w16(sp + 0x3c, 0x104);
            b.w16(sp + 0x40, 2);
            b.w32(sp + 0x4c, 1);
            b.w16(sp + 0x54, 0x4e71);
            b.cpuReg = 0x0100;
            cpu.step();
            CpuState st; cpu.saveState(st);
            if (st.copState != 2 || !cpu.loadState(st)) {
                printf("  cop restore wait (%d), position changed: copState %d ird %04x, loadState() refuses\n", (int)m,
                       st.copState, st.ird);
                fails++;
            }
        }
        gModel = Model::M68020;
        // Frames of kind 7 with two to four words changed at random (the internal words, +$08 and +$1E; seeded), from
        // several positions in the dialog, the coprocessor's answers after RTE also at random: after RTE and each of up
        // to 8 steps, the state that saveState() gives is one that loadState() takes, and no step hangs. Both models
        {
            // (reg: the CPU space register's value, which the first access of cpSAVE reads; -1: as setup() leaves it)
            struct Base { Test t; std::vector<uint16_t> resp; long failAt; uint32_t failProg; int steps; long reg; };
            const Base bases[] = {
                {{"cpGEN operation word", {0xf200, 0x1234}, 0, 0}, {0x8700, 0x0802}, 3, 0, 1, -1},
                {{"cpGEN wait", {0xf200, 0x0000}, 0, 0}, {0x8900, 0x0802}, 2, 0, 1, -1},
                {{"cpRESTORE (A0)", {0xf350}, 0, 0}, {}, 3, 0, 1, -1},
                {{"cpGEN D3", {0xf200, 0x1234}, 0, 0}, {0x8c03, 0x0802}, 3, 0, 1, -1},
                {{"cpGEN (A0) end", {0x4e71, 0xf210, 0x0000}, 0, 0}, {0x0802}, -1, 0x1008, 2, -1},
                {{"cpBcc.W", {0xf280, 0x0010}, 0, 0}, {0x0801}, -1, 0x1010, 1, -1},
                // Evaluate effective address and transfer data: D0, an immediate byte, (A0)+ (its address, the read,
                // the write, A0 moved), three bytes at (A0); the control register primitive; cpSAVE (A0)
                {{"cpGEN D0", {0xf200, 0x1234}, 0, 0}, {0x9504, 0x0802}, 3, 0, 1, -1},
                {{"cpGEN #imm byte", {0xf23c, 0x1234, 0x00ab}, 0, 0}, {0x9501, 0x0802}, 3, 0, 1, -1},
                {{"cpGEN #imm byte, next response", {0xf23c, 0x1234, 0x00ab}, 0, 0}, {0x9501, 0x0802}, 4, 0, 1, -1},
                {{"cpGEN (A0)+", {0xf218, 0x1234}, 0, 0}, {0x9504, 0x0802}, 4, 0, 1, -1},
                {{"cpGEN (A0) 3 bytes", {0xf210, 0x1234}, 0, 0}, {0x9503, 0x0802}, 4, 0, 1, -1},
                {{"cpGEN control register", {0xf200, 0x1234}, 0, 0}, {0x8d00, 0x0802}, 4, 0, 1, 0x0801},
                {{"cpSAVE (A0)", {0xf310}, 0, 0}, {}, 2, 0, 1, 0},
                {{"cpSAVE (d16,A0)", {0xf328, 0x0010}, 0, 0}, {}, 2, 0, 1, 0},
            };
            const uint16_t answers[] = {0x0802, 0x0801, 0x0800, 0x8900, 0x0900, 0x8700, 0x8c03, 0xac03, 0x9504,
                                        0x8104, 0x1e30, 0x0100, 0x0000, 0x1c08, 0x8e00, 0xc700};
            static uint8_t saved[sizeof b.m];
            uint64_t seed = 0x2220001;
            auto rnd = [&](uint32_t n) {
                seed = seed * 6364136223846793005ull + 1442695040888963407ull;
                return (uint32_t)(seed >> 33) % n;
            };
            const int perBase = getenv("YAC68K_COP_FRAMES") ? atoi(getenv("YAC68K_COP_FRAMES")) : 8000;
            long frames = 0, refused = 0, hangs = 0;
            for (Model m : {Model::M68020, Model::M68030})
                for (const Base& base : bases) {
                    if (!Cpu::modelAvailable(m)) continue;
                    gModel = m;
                    setup(base.t, 0x2700, 32);
                    b.resp = base.resp;
                    b.failAt = base.failAt; b.dataCalls = 0;
                    b.failProg = base.failProg;
                    if (base.reg >= 0) b.cpuReg = (uint32_t)base.reg;
                    for (int i = 0; i < base.steps; i++) cpu.step();
                    Registers q; cpu.getRegisters(q);
                    const uint32_t sp = q.ssp;
                    cases++;
                    if (q.pc != HANDLER + 32 || (b.r16(sp + 8) & 7) != 7) {
                        printf("  cop random frames (%d, %s): no kind 7 frame, pc %x\n", (int)m, base.t.name, q.pc);
                        fails++;
                        continue;
                    }
                    CpuState st0; cpu.saveState(st0);
                    memcpy(saved, b.m, sizeof b.m);
                    for (int f = 0; f < perBase; f++) {
                        memcpy(b.m, saved, sizeof b.m);
                        if (!cpu.loadState(st0)) { printf("  cop random frames: base state\n"); fails++; break; }
                        b.failAt = -1; b.failProg = 0; b.failData = 0; b.log.clear();
                        b.resp.clear(); b.respPos = 0;
                        for (int i = 0; i < 4; i++) b.resp.push_back(answers[rnd(sizeof answers / 2)]);
                        // After the four the response register says release (null, CA = 0): a coprocessor that sends
                        // primitives for ever keeps the CPU in the instruction, as README allows. The other registers:
                        // the restore register's not ready, ready and invalid, or other values
                        b.respAfter = 0x0802;
                        const uint16_t regs[] = {0x0100, 0x0000, 0x0208, 0x1c08, 0x0802};
                        b.cpuReg = rnd(4) ? regs[rnd(sizeof regs / 2)] : rnd(0x10000);
                        // The words of the position, often with values that they have in other frames (so that the
                        // changes fit together more often than at random), else any value
                        static const uint16_t ops[] = {0xf200, 0xf210, 0xf350, 0xf310, 0xf280, 0xf2c0, 0xf248,
                                                       0xf27a, 0xf240, 0xf250, 0x4e71, 0xf201, 0xf300, 0xf338,
                                                       0xf23c, 0xf218};
                        const int words = 2 + (int)rnd(3);
                        for (int i = 0; i < words; i++) {
                            static const uint8_t offs[] = {0x08, 0x1e, 0x38, 0x3a, 0x3c, 0x3e, 0x40, 0x42, 0x44, 0x46,
                                                           0x48, 0x4a, 0x4c, 0x4e, 0x50, 0x52, 0x54, 0x56, 0x58, 0x5a,
                                                           0x1e, 0x3c, 0x3c, 0x40, 0x40, 0x4e, 0x4e, 0x54, 0x54, 0x56};
                            const uint32_t o = offs[rnd(sizeof offs)];
                            const uint16_t old = b.r16(sp + o);
                            uint16_t v;
                            if (rnd(4) == 0) {
                                const int how = (int)rnd(3);
                                v = how == 0 ? (uint16_t)rnd(0x10000) : how == 1 ? (uint16_t)(old ^ (1u << rnd(16)))
                                                                          : (uint16_t)(old + rnd(5) - 2);
                            } else if (o == 0x1e || o == 0x54) {
                                v = ops[rnd(sizeof ops / 2)];
                            } else if (o == 0x3c) {
                                v = (uint16_t)(rnd(5) | (rnd(2) ? 0x100 : 0));
                            } else if (o == 0x3e) {
                                v = answers[rnd(sizeof answers / 2)];
                            } else if (o == 0x42) {
                                static const uint16_t formats[] = {0x0000, 0x0100, 0x1008, 0x1c04, 0x0208, 0x100c};
                                v = formats[rnd(sizeof formats / 2)];
                            } else if (o == 0x56) {
                                v = rnd(2) ? 0 : (uint16_t)(0x8000 | (rnd(2) ? 0x4000 : 0) | (1 + rnd(4)) << 8 | 2 * rnd(16));
                            } else {
                                v = (uint16_t)rnd(5);
                            }
                            b.w16(sp + o, v);
                        }
                        frames++;
                        if (getenv("YAC68K_COP_FRAMES_SHOW")) printf("  %d %s %d\n", (int)m, base.t.name, f);
                        bool bad = false;
                        for (int i = 0; i < 9 && !cpu.halted() && !bad; i++) {
                            b.log.clear();
                            b.stuck = getenv("YAC68K_STUCK") ? (size_t)atol(getenv("YAC68K_STUCK")) : 4000;
                            b.wasStuck = false;
                            cpu.step();
                            b.stuck = 0;
                            if (b.wasStuck) {
                                if (hangs++ < 8)
                                    printf("  cop random frames (%d, %s, frame %d): step %d does not end\n", (int)m,
                                           base.t.name, f, i);
                                bad = true;
                                continue;
                            }
                            CpuState st; cpu.saveState(st);
                            if (!cpu.loadState(st)) {
                                if (refused++ < 8) {
                                    printf("  cop random frames (%d, %s, frame %d): loadState() refuses the state after "
                                           "step %d (copState %d)\n", (int)m, base.t.name, f, i, st.copState);
                                }
                                bad = true;
                            }
                        }
                    }
                }
            gModel = Model::M68020;
            b.respAfter = -1;
            cases++;
            if (refused || hangs) {
                printf("  cop random frames: %ld frames, %ld refused states, %ld steps that hang\n", frames, refused, hangs);
                fails++;
            }
        }
        // +$56, the failed access to an interface register, of a size that no access has: a format error
        {
            Test t = {"cpGEN operation word", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x8700, 0x0802};
            b.failAt = 3; b.dataCalls = 0;
            cpu.step();
            Registers q; cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 0x56) != 0xc208) {
                printf("  cop failed access word: pc %x word %04x\n", q.pc, b.r16(q.ssp + 0x56));
                fails++;
            } else {
                b.w16(q.ssp + 0x56, 0xc008);
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc != HANDLER + 14 * 16) { printf("  cop failed access word, size 0: pc %x\n", q.pc); fails++; }
            }
        }
        // A continuation that waits again (busy), the state saved and loaded into a new Cpu state: it goes on
        {
            Test t = {"cpGEN", {0xf200, 0x0000}, 0, 0};
            setup(t, 0x2700, 32);
            b.resp = {0x8900, 0x0802};
            b.failAt = 2; b.dataCalls = 0; // the response read
            cpu.step();
            Registers q; cpu.getRegisters(q);
            cases++;
            if (q.pc != HANDLER + 32) { printf("  cop wait after RTE: pc %x\n", q.pc); fails++; }
            else {
                cpu.step(); // RTE: the response again, busy
                CpuState st; cpu.saveState(st);
                if (st.copState != 1 || !cpu.setModel(Model::M68000) || !cpu.setModel(gModel) || !cpu.loadState(st)) {
                    printf("  cop wait after RTE: copState %d\n", st.copState);
                    fails++;
                } else {
                    cpu.step();
                    cpu.getRegisters(q);
                    if (q.pc != 0x1004 || b.respPos != 2) { printf("  cop wait after RTE, loaded: pc %x\n", q.pc); fails++; }
                }
            }
        }
        // The interrupt in a wait whose frame fails: taken once, when the device still requests it (here after the
    // instruction, as the bus error's handler runs at the interrupt's mask)
        {
            Test t = {"cpGEN busy", {0xf200, 0x1234}, 0, 0};
            setup(t, 0x0000, 32);
            b.resp = {0x8900, 0x0802};
            cpu.step(); // busy
            cpu.setIPL(3);
            b.failAt = 1; b.dataCalls = 0;
            int taken = 0;
            Registers q;
            for (int i = 0; i < 12; i++) {
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc == HANDLER + 27 * 16) { taken++; cpu.setIPL(0); } // the device is served
                if (q.pc == 0x1004 && taken) break;
            }
            cases++;
            if (taken != 1 || q.pc != 0x1004 || b.respPos != 2 || q.ssp != 0x8000) {
                printf("  cop wait, interrupt: taken %d pc %x ssp %x\n", taken, q.pc, q.ssp);
                fails++;
            }
            cpu.setIPL(0);
        }
    }
    // An extension word that the instruction takes from IRC without readExt(), whose fetch failed: $B before it is used
    {
        struct Ext { const char* name; std::vector<uint16_t> code; uint32_t bad, instr; };
        const Ext exts[] = {
            {"MOVE.L (A0),(xxx).L, low address word", {0x4e71, 0x4e71, 0x23d0, 0x0002, 0x0100}, 0x1008, 0x1004},
            {"BRA.W", {0x4e71, 0x6000, 0x0010}, 0x1004, 0x1002},
            {"DBF D0", {0x4e71, 0x51c8, 0x0010}, 0x1004, 0x1002},
            {"RTD", {0x4e71, 0x4e74, 0x0008}, 0x1004, 0x1002},
            {"STOP", {0x4e71, 0x4e72, 0x2700}, 0x1004, 0x1002},
            {"JMP (d16,A0)", {0x4e71, 0x4ee8, 0x0010}, 0x1004, 0x1002},
            {"MOVEC", {0x4e71, 0x4e7a, 0x0801}, 0x1004, 0x1002},
        };
        for (const Ext& e : exts) {
            Test t = {e.name, e.code, 0, 0};
            setup(t, 0x2700, 32);
            b.failProg = e.bad;
            b.log.clear();
            Registers q;
            for (int i = 0; i < 4; i++) {
                cpu.step();
                cpu.getRegisters(q);
                if (q.pc >= HANDLER) break;
            }
            bool wrote = false;
            for (auto& c : b.log) if (c.w && c.a != 0 && (c.a < q.ssp || c.a >= 0x8000)) wrote = true;
            cases++;
            if (q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xb008 || b.r32(q.ssp + 2) != e.instr || wrote) {
                printf("  %s: pc %x format %04x pc %x wrote %d\n", e.name, q.pc, b.r16(q.ssp + 6), b.r32(q.ssp + 2), wrote);
                fails++;
            }
        }
    }
    // An interrupt whose handler's second long word cannot be fetched: the first instruction there runs, then $A
    {
        Test t = {"NOP", {0x4e71}, 0, 0};
        setup(t, 0x2000, 32);
        b.w32(27 * 4, 0x4002); b.w16(0x4002, 0x7007); // MOVEQ #7,D0
        b.failProg = 0x4004;
        cpu.setIPL(3);
        cpu.step(); // the interrupt
        cpu.setIPL(0);
        cpu.step(); // MOVEQ, then $A for the opcode at $4004
        Registers q; cpu.getRegisters(q);
        cases++;
        if (q.d[0] != 7 || q.pc != HANDLER + 32 || b.r16(q.ssp + 6) != 0xa008 || b.r32(q.ssp + 2) != 0x4004) {
            printf("  handler's second long word: d0 %x pc %x format %04x pc %x\n", q.d[0], q.pc, b.r16(q.ssp + 6), b.r32(q.ssp + 2)); fails++;
        }
    }
    // A $B frame with another version: format error, the frame stays
    {
        Test t = {"version", {0x2080}, 0, 0};
        setup(t, 0x2700, 32);
        b.failAt = 1; b.dataCalls = 0;
        cpu.step();
        Registers q; cpu.getRegisters(q);
        uint32_t sp = q.ssp;
        b.w16(sp + 0x36, 0x2000);
        cpu.step();
        cpu.getRegisters(q);
        cases++;
        if (q.pc != HANDLER + 14 * 16 || q.ssp != sp - 8) { printf("  version: pc %x ssp %x (frame at %x)\n", q.pc, q.ssp, sp); fails++; }
    }
    printf("  clocks of all steps: %016llx\n", (unsigned long long)gClockHash);
    printf("%s: %d cases (%d deferred fetch faults without exception), %d failures\n", fails ? "FAIL" : "ok", cases, deferred, fails);
    return fails != 0;
}
