// MC68020 bus faults (M10.8, #181): the cases that fault_test.cpp and fault_sweep_test.cpp do not reach, each with its
// outcome checked against a run without the fault, or the frame against the MC68020 User's Manual (UM) 6.1.2, 6.1.3,
// 6.2 and 6.4 and the README ("Bus and address errors").
// - MOVEM to registers through a memory indirect address: the pointer is a completed read before MOVEM's transfers,
//   logged in the frame of a fault in a transfer, and in the log of a deferred fetch fault at its end. A second fault
//   in the run after RTE, on its extension word, keeps what the first frame had not replayed yet.
// - Three failed fetches: the third is taken at once.
// - The stage C and B images of a $B frame (RC or RB cleared by the handler) are for the run after RTE only: an
//   exception that ends that run does not leave them for the next time the instruction is fetched.
// - CALLM with a change of stack copies its arguments one byte at a time: more completed reads than the frame or the
//   log of a deferred fetch can hold. Its fault is kind 2 (README: the format error at RTE).
// - A reserved extension word, traced, in the run again after a deferred fetch: no trace.
// - RTE of a $1 frame to a frame on the USP whose read fails: the CPU is in user mode at the fault.
// - A halted CPU with a marked opcode, and a coprocessor instruction that waits with a mark (also traced): neither
//   takes the mark's $A at the end of the step.
// - MOVEM that loads A7 in a run by RTE with two marks: a third failed fetch after A7.
// - Nested RTE of $B, a trace, and a failed fetch of the trace handler: RTE's time once.
// - A mark behind the PC, from 24 to 32 address bits.
#include <stdio.h>
#include <string.h>

#include <vector>

#include "yac68k/m68k.h"

using namespace m68k;

namespace {

Cpu* gcpu;
int fails = 0, cases = 0;

const uint32_t CODE = 0x1000, HANDLER = 0x3000, SSP = 0x8000;
uint32_t handler(int v) { return HANDLER + 16 * (uint32_t)v; }

struct B : Bus {
    uint8_t m[1 << 20];
    struct Call {
        uint32_t a;
        bool w;
        int size, fc;
    };
    std::vector<Call> log;
    long dataCalls = 0, failAt = -1; // the data call that fails (1 = the first), once
    uint32_t failProg = 0;           // the first program fetch of this long word fails
    int failProgCount = 0;           // ... this many times
    uint8_t accessStatus = 4;        // CALLM type $01: the access status (4: a change of stack)
    std::vector<uint16_t> resp;      // the coprocessor's response CIR, read by read
    size_t respPos = 0;
    static bool dataFc(int fc) { return fc == 1 || fc == 5; }
    void hit(uint32_t a, bool w, int fc, int size) {
        if (failProgCount && (fc == 2 || fc == 6) && (a & ~3u) == failProg) {
            failProgCount--;
            gcpu->busError(a, w, fc);
        }
        if (dataFc(fc) && ++dataCalls == failAt) {
            failAt = -1;
            gcpu->busError(a, w, fc);
        }
        log.push_back({a, w, size, fc});
    }
    uint32_t get(uint32_t a, int n) {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xfffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) m[(a + (uint32_t)i) & 0xfffff] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int fc) override { return hit(a, false, fc, 1), (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int fc) override { return hit(a, false, fc, 2), (uint16_t)get(a, 2); }
    uint32_t read32(uint32_t a, int fc) override { return hit(a, false, fc, 4), get(a, 4); }
    void write8(uint32_t a, uint8_t v, int fc) override { hit(a, true, fc, 1), put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int fc) override { hit(a, true, fc, 2), put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int fc) override { hit(a, true, fc, 4), put(a, 4, v); }
    // The access control hardware of CALLM type $01 (UM 9-18): the current level 0, the status as set
    bool cpuSpaceRead(uint32_t a, int, uint32_t& v) override {
        v = a == 0x10004 ? accessStatus : 0;
        if ((a & 0xf0000) == 0x20000 && (a & 0x1f) == 0 && respPos < resp.size()) v = resp[respPos++];
        return true;
    }
    bool cpuSpaceWrite(uint32_t, int, uint32_t) override { return true; }
    void w16(uint32_t a, uint16_t v) { put(a, 2, v); }
    uint16_t r16(uint32_t a) { return (uint16_t)get(a, 2); }
    uint32_t r32(uint32_t a) { return get(a, 4); }
};
B b;
Cpu cpu(&b);

bool expect(const char* name, const char* what, bool ok) {
    cases++;
    if (!ok) {
        printf("  %s: %s\n", name, what);
        fails++;
    }
    return ok;
}
bool check(const char* name, const char* what, uint32_t got, uint32_t want) {
    cases++;
    if (got == want) return true;
    printf("  %s: %s: got %x, want %x\n", name, what, got, want);
    fails++;
    return false;
}

// Memory: data from $20000, a pointer at $21000 to $22000, vectors to handlers of one RTE; the code at `at`
void setup(const std::vector<uint16_t>& code, uint32_t at = CODE) {
    memset(b.m, 0, sizeof b.m);
    for (uint32_t i = 0; i < 0x3000; i++) b.m[0x20000 + i] = (uint8_t)(i * 7 + 3);
    b.put(0x21000, 4, 0x22000);
    for (int v = 2; v < 64; v++) {
        b.put(4 * (uint32_t)v, 4, handler(v));
        b.w16(handler(v), 0x4e73); // RTE
    }
    for (uint32_t a = CODE; a < CODE + 0x100; a += 2) b.w16(a, 0x4e71); // NOP
    for (size_t i = 0; i < code.size(); i++) b.w16(at + 2 * (uint32_t)i, code[i]);
    b.failAt = -1;
    b.failProgCount = 0;
    b.dataCalls = 0;
    b.accessStatus = 4;
    b.resp.clear();
    b.respPos = 0;
    if (!cpu.setModel(Model::M68020)) printf("no 68020\n");
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.isp = SSP;
    c.msp = 0x9000;
    c.cacr = 8; // the instruction cache off and empty
    if (!cpu.setControlRegisters(c)) printf("control\n");
    Registers r;
    cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111111u * (uint32_t)(i + 1) ^ 0x80402010u;
    for (int i = 0; i < 7; i++) r.a[i] = 0x23000 + 0x100 * (uint32_t)i;
    r.a[0] = 0x20000;
    r.a[1] = 0x21000;
    r.usp = 0x7000;
    r.sr = 0x2700;
    r.ssp = SSP;
    r.pc = CODE;
    r.prefetch[0] = b.r16(CODE);
    r.prefetch[1] = b.r16(CODE + 2);
    cpu.setRegisters(r);
    b.log.clear();
}

Registers regs() {
    Registers r;
    cpu.getRegisters(r);
    return r;
}

// The registers (D0-D7, A0-A6, USP, SR, PC) of two runs; SSP only where no frame is left
bool sameRegs(const char* name, const Registers& x, const Registers& y) {
    bool ok = x.usp == y.usp && x.sr == y.sr && x.pc == y.pc && x.ssp == y.ssp;
    for (int i = 0; i < 8; i++) ok = ok && x.d[i] == y.d[i] && (i == 7 || x.a[i] == y.a[i]);
    if (!expect(name, "registers as in the run without the fault", ok))
        printf("    got  pc %x sr %04x ssp %x d0 %x d3 %x a0 %x a1 %x\n    want pc %x sr %04x ssp %x d0 %x d3 %x a0 %x a1 "
               "%x\n",
               y.pc, y.sr, y.ssp, y.d[0], y.d[3], y.a[0], y.a[1], x.pc, x.sr, x.ssp, x.d[0], x.d[3], x.a[0], x.a[1]);
    return ok;
}
// How often each data read of [lo, hi) is on the Bus
std::vector<int> readCounts(const std::vector<B::Call>& log, uint32_t lo, uint32_t hi) {
    std::vector<int> n(hi - lo);
    for (const B::Call& c : log)
        if (!c.w && B::dataFc(c.fc) && c.a >= lo && c.a < hi) n[c.a - lo]++;
    return n;
}

// ---- MOVEM.L ([A1]),D0-D3: the pointer at $21000, then four long words at $22000 ----

const std::vector<uint16_t> MOVEM_INDIRECT = {0x4cf1, 0x000f, 0x0151};

// A fault on each data read, then RTE with DF set (the read is made again) or cleared by a handler that put the long
// word into the data input buffer (+$2C, UM 6-25). The end: the registers of the run without the fault, each other
// read once
void testMovemData() {
    setup(MOVEM_INDIRECT);
    cpu.step();
    const Registers ref = regs();
    const std::vector<int> refReads = readCounts(b.log, 0x20000, 0x23000);
    const long n = b.dataCalls;
    check("MOVEM.L ([A1]),D0-D3", "data calls", (uint32_t)n, 5);
    for (long k = 1; k <= n; k++)
        for (int df = 1; df >= 0; df--) {
            char name[96];
            snprintf(name, sizeof name, "MOVEM.L ([A1]),D0-D3, read %ld, DF %s", k, df ? "set" : "cleared");
            setup(MOVEM_INDIRECT);
            b.failAt = k;
            cpu.step();
            Registers r = regs();
            const uint32_t sp = r.ssp;
            if (!check(name, "the bus error handler", r.pc, handler(2))) continue;
            check(name, "format $B, vector 2", b.r16(sp + 6), 0xb008);
            check(name, "stacked PC: the instruction", b.r32(sp + 2), CODE);
            const uint16_t ssw = b.r16(sp + 0x0a);
            check(name, "SSW: DF, RW, size long, supervisor data", ssw & 0x1ff, 0x145);
            const uint32_t fault = b.r32(sp + 0x10);
            check(name, "fault address", fault, k == 1 ? 0x21000u : 0x22000u + 4 * (uint32_t)(k - 2));
            if (!df) {
                b.put(sp + 0x2c, 4, b.r32(fault));
                b.w16(sp + 0x0a, (uint16_t)(ssw & ~0x100));
            }
            cpu.step(); // RTE
            r = regs();
            sameRegs(name, ref, r);
            std::vector<int> reads = readCounts(b.log, 0x20000, 0x23000);
            // (the failed call is not in the log: DF set makes it again, once; DF cleared does not)
            for (uint32_t a = 0; a < reads.size(); a++)
                if (reads[a] != refReads[a] - (!df && a == fault - 0x20000)) {
                    printf("  %s: read of %x %d times\n", name, 0x20000 + a, reads[a]);
                    fails++;
                    break;
                }
        }
}

// The run after RTE of a fault in the third transfer fails on its extension word (the full format word at $1004, a
// stage that the handler leaves to be fetched again): the second $B. Its log still has the pointer and its transfers
// done; RTE of it completes MOVEM
void testMovemTwice() {
    const char* name = "MOVEM.L ([A1]),D0-D3, a fault in the run after RTE";
    setup(MOVEM_INDIRECT);
    cpu.step();
    const Registers ref = regs();
    setup(MOVEM_INDIRECT);
    b.failAt = 4; // D2
    cpu.step();
    Registers r = regs();
    if (!check(name, "the first $B", r.pc, handler(2))) return;
    const uint32_t first = r.ssp;
    check(name, "first frame: MOVEM, kind 4", b.r16(first + 8) & 7, 4);
    b.log.clear();
    b.failProg = 0x1004;
    b.failProgCount = 1;
    cpu.step(); // RTE: the run again fails on the long word at $1004
    r = regs();
    if (!check(name, "the second $B", r.pc, handler(2))) return;
    const uint32_t sp = r.ssp;
    check(name, "second frame: format $B, vector 2", b.r16(sp + 6), 0xb008);
    check(name, "second frame: stacked PC", b.r32(sp + 2), CODE);
    // The faulted transfer of the first frame is not reached yet: the second keeps it, DF and its fault address
    // (README: a fetch in a run by RTE of $B)
    check(name, "second frame: SSW FC, RC, RB, DF", b.r16(sp + 0x0a) & 0xf100, 0xb100);
    check(name, "second frame: the fault address of the first", b.r32(sp + 0x10), 0x22008);
    check(name, "second frame: MOVEM, kind 4", b.r16(sp + 8) & 7, 4);
    check(name, "second frame at the place of the first", sp, first);
    const std::vector<int> reads = readCounts(b.log, 0x20000, 0x23000);
    int made = 0;
    for (int x : reads) made += x;
    check(name, "no operand read before the failed fetch", (uint32_t)made, 0);
    b.log.clear();
    cpu.step(); // RTE
    r = regs();
    sameRegs(name, ref, r);
    const std::vector<int> after = readCounts(b.log, 0x20000, 0x23000);
    check(name, "then the pointer is not read again", (uint32_t)after[0x1000], 0);
    for (uint32_t a = 0x2000; a < 0x2008; a++) check(name, "nor D0 and D1", (uint32_t)after[a], 0);
    check(name, "D2 is read again", (uint32_t)after[0x2008], 1);
    check(name, "and D3", (uint32_t)after[0x200c], 1);
}

// MOVEM at $1000 to $1005, NOPs after it. The long word at $1008 fails when MOVEM fetches the word after its next
// opcode: the fetch is deferred, MOVEM runs again with its reads from the log, and the fault is taken where the word
// is used: as the opcode after the NOP at $1006, $A at the boundary (UM 6-22), stacked PC $1008, FC, RC and RB
void testMovemDeferred() {
    const char* name = "MOVEM.L ([A1]),D0-D3, deferred fetch";
    setup(MOVEM_INDIRECT);
    cpu.step();
    cpu.step();
    cpu.step();
    const Registers ref = regs();
    const std::vector<int> refReads = readCounts(b.log, 0x20000, 0x23000);
    setup(MOVEM_INDIRECT);
    b.failProg = 0x1008;
    b.failProgCount = 1;
    cpu.step(); // MOVEM
    Registers r = regs();
    check(name, "no exception after MOVEM", r.pc, 0x1006);
    check(name, "D3", r.d[3], ref.d[3]);
    check(name, "the pointer", r.a[1], ref.a[1]);
    CpuState st;
    cpu.saveState(st);
    check(name, "the mark of $1008", st.failedFetch, 0x100b);
    const std::vector<int> reads = readCounts(b.log, 0x20000, 0x23000);
    for (uint32_t a = 0; a < reads.size(); a++)
        if (reads[a] != refReads[a]) {
            printf("  %s: read of %x %d times, want %d\n", name, 0x20000 + a, reads[a], refReads[a]);
            fails++;
            break;
        }
    cpu.step(); // NOP at $1006, then the opcode at $1008
    r = regs();
    if (check(name, "the bus error handler", r.pc, handler(2))) {
        check(name, "format $A, vector 2", b.r16(r.ssp + 6), 0xa008);
        check(name, "stacked PC", b.r32(r.ssp + 2), 0x1008);
        check(name, "SSW: FC, RC, RB", b.r16(r.ssp + 0x0a), 0xb000);
    }
    cpu.step(); // RTE
    cpu.step(); // NOP at $1008
    sameRegs(name, ref, regs());
}

// Two marks from loadState(): $1004 (the word after the opcode at $1002) and $2000. BRA.S at $1002 to $1010, whose
// fetch fails: a third failed fetch is taken at once, $B with FC and RC (README: at most two marks). RTE runs BRA
// again
void testThirdMark() {
    const char* name = "a third failed fetch";
    const std::vector<uint16_t> code = {0x4e71, 0x600c};
    setup(code);
    cpu.step();
    cpu.step();
    const Registers ref = regs();
    check(name, "the reference: BRA to $1010", ref.pc, 0x1010);
    setup(code);
    cpu.step(); // NOP
    CpuState st;
    cpu.saveState(st);
    st.failedFetch = 0x1007;     // $1004, supervisor program
    st.failedFetchNext = 0x2007; // $2004
    if (!expect(name, "loadState() with two marks", cpu.loadState(st))) return;
    b.failProg = 0x1010;
    b.failProgCount = 1;
    cpu.step(); // BRA
    Registers r = regs();
    if (!check(name, "the bus error handler at once", r.pc, handler(2))) return;
    const uint32_t sp = r.ssp;
    check(name, "format $B, vector 2", b.r16(sp + 6), 0xb008);
    check(name, "stacked PC: BRA", b.r32(sp + 2), 0x1002);
    check(name, "SSW: FC, RC, RB, no DF", b.r16(sp + 0x0a) & 0xf100, 0xb000);
    check(name, "kind 0: an instruction", b.r16(sp + 8) & 7, 0);
    cpu.saveState(st);
    check(name, "no mark left", st.failedFetch | st.failedFetchNext, 0);
    cpu.step(); // RTE: BRA again
    sameRegs(name, ref, regs());
}

// MOVE.L (d8,A0,D1.W),D0 or MOVE.L (d16,A1),(d8,A0,D1.W) at $1002 or $1004: a fault on the data access, then the handler
// clears RC or RB and puts a reserved extension word (full format, bit 3 set) into the stage image. The run after
// RTE: the next long word fails on its fetch (deferred), then the reserved word is the illegal instruction exception
// (vector 4, stacked PC the instruction). The images were for that run only (README): when the handler of vector 4
// returns, the instruction fetches its words from memory and completes
void testImages() {
    struct Case {
        const char* name;
        std::vector<uint16_t> code;
        bool stageB;   // the reserved word is the image of stage B (instruction + 4), else of stage C (+ 2)
        bool rc;       // RC set: stage C is fetched again, only stage B's image is used
        uint32_t fail; // the long word whose fetch fails in the run after RTE
        bool cache;    // with the instruction cache
    };
    const Case cs[] = {
        {"stage C image", {0x4e71, 0x2030, 0x1000}, false, false, 0x1008, false},
        {"stage C image, no failed fetch", {0x4e71, 0x2030, 0x1000}, false, false, 0, false},
        {"stage B image", {0x4e71, 0x21a9, 0x0010, 0x1000}, true, true, 0x1008, false},
        {"stage C and B images", {0x4e71, 0x21a9, 0x0010, 0x1000}, true, false, 0x1008, false},
        // At 4n stage C is in the long word of the opcode: fetched again from the Bus, or found in the cache
        {"stage B image at 4n", {0x4e71, 0x4e71, 0x21a9, 0x0010, 0x1000}, true, true, 0, false},
        {"stage B image at 4n, cache on", {0x4e71, 0x4e71, 0x21a9, 0x0010, 0x1000}, true, true, 0, true},
    };
    for (const Case& t : cs) {
        char name[96];
        snprintf(name, sizeof name, "images: %s", t.name);
        const uint32_t nops = t.code[1] == 0x4e71 ? 2 : 1, instr = CODE + 2 * nops;
        const auto start = [&] { // up to the instruction
            setup(t.code);
            if (t.cache) {
                ControlRegisters c;
                cpu.getControlRegisters(c);
                c.cacr = 1; // E
                expect(name, "CACR", cpu.setControlRegisters(c));
            }
            for (uint32_t i = 0; i < nops; i++) cpu.step();
        };
        start();
        cpu.step();
        const Registers ref = regs();
        const std::vector<uint8_t> refMem(b.m + 0x20000, b.m + 0x30000);
        start();
        b.failAt = b.dataCalls + 1;
        cpu.step();
        Registers r = regs();
        if (!check(name, "the first $B", r.pc, handler(2))) continue;
        const uint32_t sp = r.ssp;
        const uint16_t ssw = b.r16(sp + 0x0a);
        // (a data fault leaves RC clear and sets RB)
        b.w16(sp + 0x0a, (uint16_t)((t.rc ? ssw | 0x2000 : ssw & ~0x2000) & ~(t.stageB ? 0x1000 : 0)));
        b.w16(sp + (t.stageB ? 0x0e : 0x0c), 0x0118); // full format, bit 3: reserved
        b.failProg = t.fail;
        b.failProgCount = t.fail != 0;
        b.log.clear();
        cpu.step(); // RTE: the run again
        if (nops == 2) {
            uint32_t n = 0;
            for (const B::Call& k : b.log) n += k.a == instr;
            check(name, "bus reads of the long word of the opcode and stage C", n, t.cache ? 0 : 1);
        }
        r = regs();
        if (!check(name, "illegal instruction", r.pc, handler(4))) continue;
        check(name, "stacked SR", b.r16(r.ssp), 0x2700);
        check(name, "stacked PC: the instruction", b.r32(r.ssp + 2), instr);
        check(name, "format $0, vector 4", b.r16(r.ssp + 6), 0x0010);
        check(name, "the frame at the SSP of the start", r.ssp, SSP - 8);
        cpu.step(); // RTE of vector 4: the instruction again, its words from memory
        cpu.step();
        r = regs();
        check(name, "the instruction completed", r.pc, ref.pc);
        check(name, "D0", r.d[0], ref.d[0]);
        size_t i = 0;
        while (i < refMem.size() && b.m[0x20000 + i] == refMem[i]) i++;
        if (!check(name, "memory as in the run without the fault: first difference", 0x20000 + (uint32_t)i,
                   0x20000 + (uint32_t)refMem.size()))
            printf("    %02x, want %02x\n", b.m[0x20000 + i], refMem[i]);
        check(name, "SSP", r.ssp, ref.ssp);
    }
}

// ---- CALLM (A0) with a change of stack: type $01, opt 000, access status 4 (UM 9-17 to 9-19) ----

// The descriptor at $20000: type $01, the entry at $1100 (D7 gets the data pointer), the new stack at $9800. The
// arguments are copied a byte at a time: with `count` of them more reads than the log has
void callmSetup(uint8_t count) {
    setup({0x06d0, count});
    b.put(0x20000, 4, 0x01000000);
    b.put(0x20004, 4, 0x1100);
    b.put(0x20008, 4, 0x12345678);
    b.put(0x2000c, 4, 0x9800);
    b.w16(0x1100, 0x7000);
    for (uint32_t a = 0x1102; a < 0x1120; a += 2) b.w16(a, 0x4e71);
    for (uint32_t i = 0; i < 256; i++) b.m[SSP + i] = (uint8_t)(0xa0 + i);
}

// A fault on a read late in the copy: the log does not fit, kind 2. RTE of it is the format error (vector 14, frame
// $0, stacked PC CALLM; README), below the $B frame
// With 255 bytes it has more bus accesses than the core counts in 8 bits: the first write of the module's frame fails
void testCallmData(bool frame) {
    const char* name = frame ? "CALLM, 255 bytes of arguments, a fault in the module's frame"
                             : "CALLM, 20 bytes of arguments, a fault in the copy";
    const uint8_t count = frame ? 255 : 20;
    callmSetup(count);
    cpu.step();
    const Registers ref = regs();
    if (!check(name, "the reference: the module's entry", ref.pc, 0x1102)) return;
    check(name, "the reference: D7", ref.d[7], 0x12345678);
    callmSetup(count);
    // head, entry, data, the byte at SP, the new SP, then a read and a write for each byte: the 15th. Or after all of
    // them the entry word, and the write
    b.failAt = frame ? 5 + 2 * 255 + 2 : 34;
    cpu.step();
    Registers r = regs();
    if (!check(name, "the bus error handler", r.pc, handler(2))) return;
    const uint32_t sp = r.ssp;
    check(name, "format $B, vector 2", b.r16(sp + 6), 0xb008);
    check(name, "stacked PC: CALLM", b.r32(sp + 2), CODE);
    check(name, "fault address", b.r32(sp + 0x10), frame ? 0x9800 - 255 - 4 : SSP + 14);
    check(name, "kind 2: the log does not fit", b.r16(sp + 8) & 7, 2);
    check(name, "SP at the start", r.ssp + 92, SSP);
    cpu.step(); // RTE: the format error
    r = regs();
    if (!check(name, "RTE: the format error", r.pc, handler(14))) return;
    check(name, "format $0, vector 14", b.r16(r.ssp + 6), 0x0038);
    check(name, "below the $B frame", r.ssp, sp - 8);
}

// The long word at $1104 fails on its fetch after a copy of `count` bytes (the module's code: NOPs from $1102): the
// fetch is deferred (UM 5-55), and the fault comes when the opcode at $1104 is used, after the NOP at $1102: $A at
// the boundary, stacked PC $1104 (UM 6-22). Each read of CALLM is made once. With more completed reads than the log
// of a run again holds (32 long words: 40 bytes copied) the fault is taken at once instead (README): $B, kind 2, whose
// RTE is the format error
void testCallmFetch(uint8_t count) {
    char name[96];
    snprintf(name, sizeof name, "CALLM, %u bytes of arguments, the module's code fails", count);
    callmSetup(count);
    cpu.step();
    const Registers ref = regs();
    const std::vector<int> refReads = readCounts(b.log, 0, 0x30000);
    callmSetup(count);
    b.failProg = 0x1104;
    b.failProgCount = 1;
    cpu.step(); // CALLM
    Registers r = regs();
    if (5 + count > 32) { // 5 reads before the copy, then one for each byte
        if (!check(name, "taken at once", r.pc, handler(2))) return;
        check(name, "format $B, vector 2", b.r16(r.ssp + 6), 0xb008);
        check(name, "stacked PC: CALLM", b.r32(r.ssp + 2), CODE);
        check(name, "FC and RC", b.r16(r.ssp + 0x0a) & 0xa000, 0xa000);
        check(name, "kind 2: the log does not fit", b.r16(r.ssp + 8) & 7, 2);
        const uint32_t sp = r.ssp;
        cpu.step(); // RTE: the format error
        r = regs();
        if (!check(name, "RTE: the format error", r.pc, handler(14))) return;
        check(name, "below the $B frame", r.ssp, sp - 8);
        return;
    }
    if (!check(name, "no exception after CALLM", r.pc, ref.pc)) return;
    check(name, "D7", r.d[7], ref.d[7]);
    check(name, "SSP", r.ssp, ref.ssp);
    const std::vector<int> reads = readCounts(b.log, 0, 0x30000);
    for (uint32_t a = 0; a < reads.size(); a++)
        if (reads[a] != refReads[a]) {
            printf("  %s: read of %x %d times, want %d\n", name, a, reads[a], refReads[a]);
            fails++;
            break;
        }
    cpu.step(); // NOP at $1102, then the opcode at $1104
    r = regs();
    if (!check(name, "the bus error handler, $A", r.pc, handler(2))) return;
    check(name, "format $A, vector 2", b.r16(r.ssp + 6), 0xa008);
    check(name, "stacked PC", b.r32(r.ssp + 2), 0x1104);
}

// A change from the 68EC020 to the 68020 with two marks, their addresses in 24 bits: the one after the PC and one
// behind it get the PC's bits 31-24, so the distance to the PC is signed
void testWiderBus() {
    const char* name = "68EC020 to 68020 with marks before and after the PC";
    setup({0x4e71, 0x4e71});
    if (!expect(name, "setModel(M68EC020)", cpu.setModel(Model::M68EC020))) return;
    CpuState st;
    cpu.saveState(st);
    st.pc = 0x01001002;
    st.failedFetch = 0x1007;     // $1004, supervisor program
    st.failedFetchNext = 0x0ff3; // $0FF0
    if (!expect(name, "loadState()", cpu.loadState(st))) return;
    if (!expect(name, "setModel(M68020)", cpu.setModel(Model::M68020))) return;
    cpu.saveState(st);
    check(name, "the mark after the PC", st.failedFetch, 0x01001007);
    check(name, "the mark behind it", st.failedFetchNext, 0x01000ff3);
}

} // namespace


// MOVE.L (d16,A1),(bd,A0,Xn) at $1002 whose second extension word ($1006) is reserved (full format, bit 3), traced
// (T1): the long word at $1008 fails on its fetch, so the instruction runs again (deferred, UM 5-55); in that run the
// reserved word is the illegal instruction exception, and an instruction that is not executed is not traced (UM 6-21)
void testReservedTraced() {
    const char* name = "reserved extension word, traced, after a deferred fetch";
    setup({0x4e71, 0x21a9, 0x0010, 0x0118});
    Registers r = regs();
    r.pc = 0x1002;
    r.prefetch[0] = 0x21a9;
    r.prefetch[1] = 0x0010;
    r.sr = 0xa700;
    cpu.setRegisters(r);
    b.failProg = 0x1008;
    b.failProgCount = 1;
    cpu.step();
    r = regs();
    if (!check(name, "the illegal instruction handler, no trace", r.pc, handler(4))) return;
    check(name, "format $0, vector 4", b.r16(r.ssp + 6), 0x0010);
    check(name, "stacked PC", b.r32(r.ssp + 2), 0x1002);
    check(name, "stacked SR", b.r16(r.ssp), 0xa700);
    check(name, "the fetch failed", (uint32_t)b.failProgCount, 0);
}

// RTE of a $1 frame whose SR has S = 0: the next frame is on the USP (README), and the read of it fails. The $B frame
// goes below the SSP at the start of RTE (UM 6-26) though the CPU is in user mode at the fault; RTE of it runs RTE
// again, which ends as without the fault
void testRteUserFrame() {
    const char* name = "RTE of $1 to a frame on the USP";
    for (int pass = 0; pass < 2; pass++) {
        setup({0x4e73});
        b.w16(SSP, 0x0000); // $1: SR (user), PC, format $1
        b.put(SSP + 2, 4, 0x1040);
        b.w16(SSP + 6, 0x1000 | 4 * 26);
        b.w16(0x7000, 0x0004); // on the USP: SR, PC $1080, format $0
        b.put(0x7002, 4, 0x1080);
        b.w16(0x7006, 0x0000 | 4 * 27);
        static Registers ref;
        static long call;
        static uint32_t addr;
        if (pass == 0) {
            cpu.step();
            ref = regs();
            check(name, "the reference: PC", ref.pc, 0x1080);
            call = 0; // the first data read of the frame on the USP
            for (const B::Call& c : b.log) {
                if (!B::dataFc(c.fc)) continue;
                call++;
                if (c.fc == 1) {
                    addr = c.a;
                    break;
                }
            }
            continue;
        }
        b.failAt = call;
        cpu.step();
        Registers r = regs();
        if (!check(name, "the bus error handler", r.pc, handler(2))) return;
        check(name, "format $B, vector 2", b.r16(r.ssp + 6), 0xb008);
        check(name, "the frame below the SSP of the start", r.ssp, SSP - 92);
        check(name, "the stacked SR: that at the fault", b.r16(r.ssp), 0x0000);
        check(name, "the fault address", b.r32(r.ssp + 0x10), addr);
        check(name, "SSW: DF, read, user data", b.r16(r.ssp + 0x0a) & 0x01c7, 0x0141);
        cpu.step(); // RTE of $B: RTE again
        sameRegs(name, ref, regs());
    }
}

// A halted CPU with a mark on its opcode (a state that loadState() takes): a step stays halted, and does not take the
// $A frame of the mark
void testHaltWithMark() {
    const char* name = "halted with a mark";
    setup({0x4e71});
    CpuState st;
    cpu.saveState(st);
    st.halted = true;
    st.failedFetch = 0x1003; // the long word at $1000: the opcode, supervisor program
    if (!expect(name, "loadState()", cpu.loadState(st))) return;
    b.log.clear();
    cpu.step();
    expect(name, "halted", cpu.halted());
    check(name, "PC", regs().pc, 0x1000);
    check(name, "no bus cycle", (uint32_t)b.log.size(), 0);
}

// cpGEN at $1000 (cpID 1), whose fetch of $1004 fails (deferred: the instruction runs again from its start); the
// coprocessor answers null with CA = 1, so the instruction waits (UM20 7.5.2.1). The end of that step leaves the mark:
// pc_ is inside the instruction. The next step ends cpGEN, and the opcode at $1004 is the $A frame. Traced (T1): the
// step that waits is not traced; cpGEN waits for PF = 1 (UM20 7.5.2.5), then the trace exception comes (UM20 7.3.6),
// stacked PC $1004, and the mark goes, as the handler's opcode is not the marked one
void testCopWaitWithMark(bool traced) {
    const char* name = traced ? "a waiting coprocessor instruction with a mark, traced"
                              : "a waiting coprocessor instruction with a mark";
    setup({0xf200, 0x0000});
    Registers r = regs();
    r.sr = traced ? 0xa700 : 0x2700;
    cpu.setRegisters(r);
    b.resp = {0x8800, (uint16_t)(traced ? 0x0802 : 0x0800)};
    b.failProg = 0x1004;
    b.failProgCount = 1;
    cpu.step();
    r = regs();
    check(name, "the fetch failed", (uint32_t)b.failProgCount, 0);
    if (!check(name, "waits: no exception", r.pc < HANDLER ? 1u : 0u, 1u)) return;
    cpu.step();
    r = regs();
    if (traced) {
        if (!check(name, "the trace handler", r.pc, handler(9))) return;
        check(name, "format $2, vector 9", b.r16(r.ssp + 6), 0x2024);
        check(name, "stacked PC", b.r32(r.ssp + 2), 0x1004);
        CpuState st;
        cpu.saveState(st);
        check(name, "no mark", st.failedFetch, 0);
        return;
    }
    if (!check(name, "the bus error handler", r.pc, handler(2))) return;
    check(name, "format $A, vector 2", b.r16(r.ssp + 6), 0xa008);
    check(name, "stacked PC: the opcode at $1004", b.r32(r.ssp + 2), 0x1004);
}

// MOVEM.L (A0),A7 at $1002 ($9000 at $20000): a fault on its read, then its RTE (at $3022) starts with two marks (a
// state from loadState(): $3024 and $2004). The run again loads A7, and its fetch of $1008 fails: a third failed
// fetch is taken at once, $B after A7 is loaded (kind 4, README). That frame goes below the SSP of the start, the
// lower one, and its RTE gives A7 its new value without loading it again: the end is as without the faults
void testMovemA7ThirdMark() {
    const char* name = "MOVEM to A7, then a third failed fetch";
    const std::vector<uint16_t> code = {0x4e71, 0x4cd0, 0x8000};
    setup(code);
    b.put(0x20000, 4, 0x9000);
    cpu.step();
    cpu.step();
    const Registers ref = regs();
    check(name, "the reference: A7", ref.ssp, 0x9000);
    setup(code);
    b.put(0x20000, 4, 0x9000);
    b.put(8, 4, 0x3022); // the bus error handler: RTE at $3022, so that its next word is in another long word
    b.w16(0x3022, 0x4e73);
    cpu.step(); // NOP
    b.failAt = b.dataCalls + 1;
    cpu.step(); // MOVEM: its read fails
    Registers r = regs();
    if (!check(name, "the first $B", r.pc, 0x3022)) return;
    CpuState st;
    cpu.saveState(st);
    st.failedFetch = 0x3027;     // $3024, supervisor program
    st.failedFetchNext = 0x2007; // $2004
    if (!expect(name, "loadState() with two marks", cpu.loadState(st))) return;
    b.failProg = 0x1008;
    b.failProgCount = 1;
    cpu.step(); // RTE: MOVEM again, loads A7; the fetch of $1008 fails
    r = regs();
    if (!check(name, "the second $B at once", r.pc, 0x3022)) return;
    check(name, "kind 4: MOVEM", b.r16(r.ssp + 8) & 7, 4);
    check(name, "one long word in the log", b.r16(r.ssp + 0x28) >> 8, 1);
    check(name, "the log: A7's read", b.r32(r.ssp + 0x3c), 0x9000);
    check(name, "the frame below the SSP of the start, the lower one", r.ssp, SSP - 92);
    cpu.step(); // RTE: MOVEM goes on after A7
    r = regs();
    check(name, "PC", r.pc, ref.pc);
    check(name, "A7", r.ssp, ref.ssp);
}

// Traced MOVE.L (A0),D0 whose read fails; with `nested` the read of the frame by the handler's RTE fails too. RTE (of
// the outer frame) runs the instruction again, which takes its trace; the fetch of the trace handler's second long word
// ($3094, its opcode at $3092) fails with `failFetch` (deferred in exception processing). The clocks of that step
int rteTraceClocks(bool nested, bool failFetch) {
    setup({0x2010});
    b.put(4 * 9, 4, 0x3092); // the trace handler at $3092: its jump fetches $3090 and $3094
    b.w16(0x3092, 0x4e73);
    Registers r = regs();
    r.sr = 0xa700;
    cpu.setRegisters(r);
    b.failAt = b.dataCalls + 1;
    cpu.step();
    if (nested) {
        b.failAt = b.dataCalls + 1;
        cpu.step();
    }
    if (regs().pc != handler(2)) return -1;
    b.failProg = 0x3094;
    b.failProgCount = failFetch;
    const int clocks = cpu.step();
    return regs().pc == 0x3092 && b.failProgCount == 0 ? clocks : -2;
}

// The failed fetch of the trace handler costs the same after one RTE of $B as after two nested ones: the time of RTE
// is counted once (README, "Time of the 68020")
void testNestedRteTrace() {
    const char* name = "nested RTE of $B, trace, a failed fetch of its handler";
    const int one = rteTraceClocks(false, false), oneFail = rteTraceClocks(false, true);
    const int two = rteTraceClocks(true, false), twoFail = rteTraceClocks(true, true);
    if (!expect(name, "the trace handler in each run", one > 0 && oneFail > 0 && two > 0 && twoFail > 0)) {
        printf("    %d %d %d %d\n", one, oneFail, two, twoFail);
        return;
    }
    check(name, "the failed fetch's clocks, nested", (uint32_t)(twoFail - two), (uint32_t)(oneFail - one));
}

// A halted 68EC020 with a mark behind its PC (loadState() takes any mark when halted), then a change to the 68030:
// the mark's address is the PC's less the distance in 24 bits, across bit 24 ($00FFFFF8 below the PC $01000004)
void testHaltedMarkBehind() {
    const char* name = "a mark behind the PC to 32 address bits";
    if (!Cpu::modelAvailable(Model::M68EC020) || !Cpu::modelAvailable(Model::M68030)) return;
    setup({0x4e71});
    if (!expect(name, "68EC020", cpu.setModel(Model::M68EC020))) return;
    CpuState st;
    cpu.saveState(st);
    st.pc = 0x01000004;
    st.halted = true;
    st.failedFetch = 0x00fffffb; // $FFFFF8 on its bus, supervisor program
    if (!expect(name, "loadState()", cpu.loadState(st))) return;
    if (!expect(name, "68030", cpu.setModel(Model::M68030))) return;
    cpu.saveState(st);
    check(name, "the mark", st.failedFetch, 0x00fffffb);
}

int main() {
    gcpu = &cpu;
    if (!Cpu::modelAvailable(Model::M68020)) {
        printf("m68020 fault_gaps_test: no 68020 in this build\n");
        return 0;
    }
    testMovemData();
    testMovemTwice();
    testMovemDeferred();
    testThirdMark();
    testImages();
    testCallmData(false);
    testCallmData(true);
    testCallmFetch(20);
    testCallmFetch(40);
    testCallmFetch(255);
    testReservedTraced();
    testRteUserFrame();
    testHaltWithMark();
    testCopWaitWithMark(false);
    testCopWaitWithMark(true);
    testMovemA7ThirdMark();
    testNestedRteTrace();
    testWiderBus();
    testHaltedMarkBehind();
    printf("m68020 fault_gaps_test: %s (%d cases, %d failures)\n", fails ? "FAIL" : "PASS", cases, fails);
    return fails != 0;
}
