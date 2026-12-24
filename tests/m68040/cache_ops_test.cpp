// CINV, CPUSH and MOVE16 of the MC68040. Sources: PRM, the M68000 Family Programmer's Reference Manual, 4-126 (MOVE16),
// 6-3 (CINV) and 6-8 (CPUSH); UM, the M68040 User's Manual, Rev. 1, 4-5, 4-7, 4-10, Tables 4-3 and 4-4 (their rows for
// CINV and CPUSH), 7-37 and 8-24 to 8-31. Written without reading the core.
//
// 1. CINV and CPUSH: which lines leave which cache, and what is written.
// 2. MOVE16: its calls, the lines, the registers, bus errors and page faults.
// 3. Random programs of both with ordinary accesses, against a plain memory.
//
// Choices of yac68k (issue #167); a check of one says "(choice)":
// - Scope 00 of CINV and CPUSH is a line F exception (UM 9-20; PRM 6-4 has an illegal instruction trap).
// - The page size of CINVP and CPUSHP is TC.P with TC.E = 0 too.
// - A push that fails in CPUSH: the instruction runs again after the handler and pushes the rest.
// - CINV and CPUSH take no interrupt inside (the chip can, UM 4-5): an instruction is one step() here, as elsewhere.
// - MOVE16 (Ax)+,(Ay)+ ignores the other bits of its second word. A noncachable read or write pushes and invalidates
//   as others do (UM 4-7); a write in the other modes only invalidates.
// - The burst of MOVE16 starts with the long word that its address points to, and wraps (the text of PRM 4-126, and UM
//   7-12). The example of PRM 4-126 starts with long word 0 for A0 = $1400F.
// - The access errors of MOVE16 have TT = 1, for a read too, and the address as the instruction gives it. A bus error
//   of the write has write-back 1 valid (UM 8-29, item 4, and Table 8-6; 8-26 says the opposite).
#include <stdio.h>
#include <string.h>

#include "cache_bus.h"

namespace {

using namespace model040;

uint16_t cacheOp(bool push, int caches, int scope, int reg) {
    return (uint16_t)(0xf400 | caches << 6 | (push ? 0x20 : 0) | scope << 3 | reg);
}
const int NEITHER = 0, DATA = 1, INST = 2, BOTH = 3, LINES = 1, PAGE = 2, ALL = 3;

// ---- 1. CINV and CPUSH ----

// Lines of different sets, so that they and the probes don't replace each other. The operand has the address of the
// first: the second is on its page of 4 KB, the third on its page of 8 KB, the last on neither
const uint32_t kLine[4] = {0x0100a020, 0x0100a830, 0x0100b040, 0x0100c050};
bool selected(int scope, int line, bool large) {
    return scope == ALL || line == 0 || (scope == PAGE && (line == 1 || (line == 2 && large)));
}

// The calls are the pushes of these lines, whole and each only once, in any order of the lines (UM 4-13)
void pushes(const uint32_t* lines, int n, int dirty, const uint32_t (*data)[4]) {
    const bool one = dirty && !(dirty & (dirty - 1));
    const int each = !dirty ? 0 : one ? 1 : 4;
    if (!check("calls", (unsigned)mem.count, (unsigned)(n * each))) return;
    unsigned seen = 0;
    for (int at = 0; each && at < mem.logged(); at += each) {
        int which = -1;
        for (int i = 0; i < n; i++)
            if ((mem.log[at].addr & ~15u) == lines[i]) which = i;
        if (!expect("a push of another line", which >= 0)) return;
        seen |= 1u << which;
        for (int i = 0, k = 0; k < 4; k++) {
            if (one && !(dirty >> k & 1)) continue;
            const Call want = {'w', 4, lines[which] + 4 * (uint32_t)k, data[which][k], 5, false};
            expect("a push", mem.log[at + i++] == want);
        }
    }
    check("lines pushed", seen, dirty ? (1u << n) - 1 : 0);
}

void testLines() {
    for (int k = 0; k < 2 * 4 * 3 * 2 * 5 * 2; k++) {
        static const int kDirty[] = {0, 1, 8, 6, 15};
        const bool push = k & 1, large = k >> 1 & 1, on = k >> 2 & 1;
        const int caches = k / 8 % 4, scope = 1 + k / 32 % 3, dirty = kDirty[k / 96 % 5];
        const int reg = ((k >> 1 & 3) + k / 96 * 9 / 2) % 8; // every one with each operation, cache and scope
        title = push ? "CPUSH" : "CINV";
        start();
        m68k::Mmu040Registers m;
        cpu.getMmu040Registers(m);
        m.tc = large ? 0x4000 : 0;
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
        setCacr(DE | IE);
        uint32_t data[4][4], before[4][4];
        for (int i = 0; i < 4; i++) {
            startCode(kLine[i]);
            jump(kLine[i]);
            load(kLine[i]);
            for (uint32_t w = 0; w < 4; w++) {
                before[i][w] = data[i][w] = in(kLine[i] + 4 * w);
                if (dirty >> w & 1) store(kLine[i] + 4 * w, data[i][w] = 0x72507250 + 0x10001 * w); // MOVEQ, too
            }
        }
        if (!on) setCacr(0); // UM 4-5: they work with the caches off
        uint32_t& an = reg == 7 ? regs.ssp : regs.a[reg];
        an = kLine[0] | (scope == LINES ? 15 : scope == PAGE ? 0x3f5 : 0x1234567);
        regs.sr = 0x271f;
        const uint32_t operand = an;
        exec({cacheOp(push, caches, scope, reg), NOP, NOP});
        check("PC", regs.pc, CODE + 2);
        check("SR", regs.sr, 0x271f);
        check("An", an, operand);
        uint32_t gone[4], goneData[4][4];
        int n = 0;
        for (int i = 0; i < 4; i++)
            if ((caches & DATA) && selected(scope, i, large)) {
                gone[n] = kLine[i];
                memcpy(goneData[n++], data[i], sizeof data[i]);
            }
        pushes(gone, push ? n : 0, dirty, goneData);
        const bool left = dirty && (!(caches & DATA) || scope != ALL);
        check("hasDirtyCacheLines()", cpu.hasDirtyCacheLines(), left);
        setCacr(DE | IE);
        for (int i = 0; i < 4; i++) {
            const bool sel = selected(scope, i, large), dataGone = sel && (caches & DATA);
            // First the instructions: their probe reads memory, but does not change the data cache
            const uint32_t code = jump(kLine[i]);
            check("the line of instructions is there", mem.fetches == 0, !(sel && (caches & INST)));
            const bool newCode = (dirty & 1) && sel && (caches & INST) && dataGone && push;
            check("the instruction", code, newCode ? 0x50 : 1);
            const uint32_t v = load(kLine[i]);
            check("the line of data is there", mem.count == 0, !dataGone);
            check("the data", v, dataGone && !push ? before[i][0] : data[i][0]);
            for (uint32_t w = 0; w < 4; w++)
                check("memory", in(kLine[i] + 4 * w), dataGone && push ? data[i][w] : before[i][w]);
        }
        cases++;
    }
}

void testCacheOps() {
    title = "scope 00"; // (choice)
    for (int k = 0; k < 16; k++) {
        const bool user = k & 8;
        start();
        regs.sr = user ? 0 : 0x2700;
        exec({cacheOp(k & 1, k >> 1 & 3, 0, 1)});
        check("PC", regs.pc, handler(11));
        check("stacked PC", in(regs.ssp + 2), CODE);
    }
    title = "CINV and CPUSH in user mode"; // PRM 6-3, 6-8: privileged
    for (int k = 0; k < 8; k++) {
        for (int scope = 1; scope < 4; scope++) {
            start();
            store(CB, 0x01020304);
            regs.a[1] = CB;
            regs.sr = 0;
            exec({cacheOp(k & 1, k >> 1, scope, 1)});
            check("PC", regs.pc, handler(8));
            check("stacked PC", in(regs.ssp + 2), CODE);
            regs.ssp = SSP;
            check("the line", load(CB), 0x01020304);
            none("the line");
        }
    }
    title = "the instruction after CPUSH"; // UM 4-10: the prefetches are repeated
    for (int k = 0; k < 4; k++) {
        const uint32_t code = 0x0100d000;
        start();
        setCacr(DE | IE);
        mem.memory.put(code, 4, 0x4e714e71);
        mem.memory.put(code + 4, 2, cacheOp(k & 1, k & 1 ? BOTH : k & 2 ? INST : NEITHER, ALL, 0));
        mem.memory.put(code + 6, 2, 0x7201); // MOVEQ #1,D1
        mem.memory.put(code + 8, 4, 0x74027402);
        jump(code);
        if (k & 1) store(code + 6, 0x7255, W), store(code + 8, 0x74667466); // dirty
        jump(code); // two NOPs, then the operation, with its next words prefetched
        cpu.step();
        if (k == 2) mem.memory.put(code + 6, 2, 0x7255), mem.memory.put(code + 8, 4, 0x74667466);
        for (int i = 0; i < 3; i++) cpu.step();
        cpu.getRegisters(regs);
        check("PC", regs.pc, code + 10);
        check("D1", regs.d[1], k ? 0x55 : 1);
        check("D2", regs.d[2], k ? 0x66 : 2);
    }
    title = "trace on a change of flow"; // UM 8-10
    for (int push = 0; push < 2; push++) {
        start();
        regs.sr = 0x6700;
        exec({cacheOp(push, DATA, ALL, 0)});
        if (regs.pc != handler(9)) { // the trace exception may be the next step
            cpu.step();
            cpu.getRegisters(regs);
        }
        check("PC", regs.pc, handler(9));
        check("stacked PC", in(regs.ssp + 2), CODE + 2);
    }
    title = "a physical address"; // PRM 6-3: no translation
    for (int push = 0; push < 2; push++) {
        const uint32_t one = 0x01000000, real = 0x0200a000;
        for (int scope = LINES; scope <= PAGE; scope++) {
            startMmu();
            page(one, real, COPYBACK);
            store(one, 0x01020304);
            regs.a[1] = one;
            exec({cacheOp(push, DATA, scope, 1)});
            none("the logical address");
            expect("the line went by its logical address", cpu.hasDirtyCacheLines());
            regs.a[1] = real;
            exec({cacheOp(push, DATA, scope, 1)});
            if (push) calls("the physical address", {{'w', 4, real, 0x01020304, 5, false}});
            else none("the physical address");
            expect("the line stays", !cpu.hasDirtyCacheLines());
        }
    }
    title = "CPUSH of one long word and a bus error"; // UM 8-29, 8-30: PD0 to PD3 have the whole line
    for (uint32_t w = 0; w < 4; w++) {
        start();
        store(CB + 4 * w, 0x01020304);
        regs.a[1] = CB;
        mem.failAt = 0;
        exec({cacheOp(true, DATA, LINES, 1)});
        Frame f;
        if (!faulted("the push", f)) continue;
        check("SSW", f.ssw, 0);
        check("fault address", f.fa, CB + 4 * w);
        for (uint32_t k = 0; k < 4; k++) check("push data", f.pd[k], k == w ? 0x01020304 : in(CB + 4 * k));
    }
    title = "CPUSH and a bus error"; // UM 7-37, 8-29
    for (int bad = 0; bad < 12; bad++) {
        start();
        for (uint32_t i = 0; i < 3; i++)
            for (uint32_t w = 0; w < 4; w++) store(kLine[i] + 4 * w, 16 * i + w);
        regs.a[1] = kLine[0];
        mem.failAt = bad;
        exec({cacheOp(true, DATA, ALL, 1)});
        Frame f;
        if (!faulted("the push", f)) continue;
        check("SSW", f.ssw, 0x0060);
        check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
        check("write-back 1 address (UM 8-26)", f.a1, f.fa);
        check("stacked PC (choice)", f.pc, CODE);
        int which = -1;
        for (int i = 0; i < 3; i++)
            if (f.fa == kLine[i]) which = i;
        if (!expect("fault address", which >= 0)) continue;
        for (uint32_t w = 0; w < 4; w++) {
            check("push data", f.pd[w], 16 * (uint32_t)which + w);
            mem.memory.put(f.fa + 4 * w, 4, f.pd[w]);
        }
        const uint32_t first = f.fa;
        handlerRte();
        next();
        check("PC", regs.pc, CODE + 2);
        check("calls for the rest", (unsigned)mem.count, 4 * (unsigned)(2 - bad / 4));
        for (int i = 0; i < mem.logged(); i++)
            expect("the line that failed is pushed again", (mem.log[i].addr & ~15u) != first);
        expect("a dirty line", !cpu.hasDirtyCacheLines());
        for (uint32_t i = 0; i < 3; i++)
            for (uint32_t w = 0; w < 4; w++) check("memory", in(kLine[i] + 4 * w), 16 * i + w);
    }
}

// ---- 2. MOVE16 ----

enum Form { AY_INC_ABS, ABS_AY_INC, AY_ABS, ABS_AY, BOTH_INC, FORMS }; // the first four: opmode
struct Move16 {
    int form, x, y; // BOTH_INC has Ax and Ay, the others Ay
    uint32_t from, to;
    bool sourceIsAn() const { return form == AY_INC_ABS || form == AY_ABS || form == BOTH_INC; }
    bool increments() const { return form != AY_ABS && form != ABS_AY; }
    // Writes the instruction to CODE and its addresses to the registers. Returns the PC after it
    uint32_t put() const {
        uint32_t end = CODE + 4;
        if (form == BOTH_INC) {
            mem.memory.put(CODE, 2, 0xf620 | (uint32_t)x);
            mem.memory.put(CODE + 2, 2, 0x8000 | (uint32_t)y << 12);
            address(y) = to;
            address(x) = from;
        } else {
            mem.memory.put(CODE, 2, 0xf600 | (uint32_t)form << 3 | (uint32_t)y);
            mem.memory.put(CODE + 2, 4, sourceIsAn() ? to : from);
            address(y) = sourceIsAn() ? from : to;
            end = CODE + 6;
        }
        mem.memory.put(end, 2, NOP);
        return end;
    }
    static uint32_t& address(int n) { return n < 7 ? regs.a[n] : regs.sr & 0x2000 ? regs.ssp : regs.usp; }
    // Whether An is as it has to be, after the instruction or, if it did not happen, before it
    void checkRegisters(bool done) const {
        const uint32_t add = done && increments() ? 16 : 0;
        if (form == BOTH_INC) {
            check("Ax", address(x), from + add);
            if (x != y) check("Ay", address(y), to + add);
        } else {
            check("An", address(y), (sourceIsAn() ? from : to) + add);
        }
    }
};
void run() { // the instruction at CODE
    regs.pc = CODE;
    regs.prefetch[0] = (uint16_t)in(CODE, W);
    regs.prefetch[1] = (uint16_t)in(CODE + 2, W);
    cpu.setRegisters(regs);
    mem.clear();
    cpu.step();
    cpu.getRegisters(regs);
}
// Four calls from the long word of a on, wrapping in the line (choice), at the place at in the log
void burst(const char* what, int at, char kind, uint32_t a, const uint32_t* line, int fc) {
    for (uint32_t i = 0; i < 4; i++) {
        const uint32_t k = ((a >> 2) + i) & 3;
        const Call want = {kind, 4, (a & ~15u) + 4 * k, line[k], fc, false};
        if (!expect(what, at + (int)i < mem.logged() && mem.log[at + (int)i] == want)) return;
    }
}

void testMove16() {
    Random r;
    title = "MOVE16";
    for (int n = 0; n < 20000; n++) {
        // The two lines: in different banks or the same, sets mostly different
        static const Mode kModes[] = {WRITE_THROUGH, COPYBACK, SERIALIZED, NONCACHABLE};
        start(COPYBACK, COPYBACK);
        Move16 m;
        m.form = (int)r.below(FORMS);
        m.x = (int)r.below(7);
        m.y = (int)r.below(7);
        const uint32_t fromLow = r.below(16), toLow = r.below(16);
        m.from = 0x0100a100 + fromLow;
        m.to = (r.below(8) ? 0x0200b200 : 0x0100a100) + toLow;
        if (m.form == BOTH_INC && m.x == m.y) m.to = m.from;
        const uint32_t from = m.from & ~15u, to = m.to & ~15u;
        const bool same = from == to;
        // The lines beforehand: none, valid or dirty
        const uint32_t source = r.below(3), target = same ? source : r.below(3);
        const int dirty = 1 + (int)r.below(15);
        uint32_t data[4], replaced[4];
        for (uint32_t w = 0; w < 4; w++) data[w] = in(from + 4 * w), replaced[w] = in(to + 4 * w);
        if (source) load(from);
        if (target) load(to);
        for (uint32_t w = 0; w < 4; w++) {
            if (source == 2 && dirty >> w & 1) store(from + 4 * w, data[w] = 0x51000000 + w);
            if (target == 2 && !same && dirty >> w & 1) store(to + 4 * w, replaced[w] = 0x61000000 + w);
        }
        const Mode fromMode = kModes[r.below(4)], other = kModes[r.below(4)];
        setModes(fromMode, other);
        const bool on = r.below(4) != 0, user = r.below(3) == 0;
        setCacr(on ? DE : 0);
        const uint32_t inMemory[4] = {in(from), in(from + 4), in(from + 8), in(from + 12)};
        const uint32_t ccr = r.below(32);
        regs.sr = (uint16_t)((user ? 0 : 0x2700) | ccr);
        const uint32_t end = m.put();
        run();
        cases++;
        if (!check("PC", regs.pc, end)) continue;
        check("SR", regs.sr, (user ? 0 : 0x2700) | ccr);
        m.checkRegisters(true);
        const int fc = user ? 1 : 5;
        const bool cachable = fromMode == WRITE_THROUGH || fromMode == COPYBACK;
        const bool hit = on && source && cachable; // UM 4-7: read from the cache
        const bool push = on && source == 2 && !cachable;
        const uint32_t* moved = on ? data : inMemory;
        int at = 0;
        const bool one = !(dirty & (dirty - 1));
        auto pushed = [&](uint32_t line, const uint32_t* values) {
            for (int k = 0; k < 4; k++) {
                if (one && !(dirty >> k & 1)) continue;
                expect("the push", mem.log[at++] == Call{'w', 4, line + 4 * (uint32_t)k, values[k], 5, false});
            }
        };
        if (push) pushed(from, data); // (choice)
        if (!hit) {
            burst("the read", at, 'r', m.from, moved, fc);
            at += 4;
        }
        const bool uncached = other == SERIALIZED || other == NONCACHABLE;
        if (on && target == 2 && !same && uncached) pushed(to, replaced); // before the write (UM 4-7)
        burst("the write", at, 'w', m.to, moved, fc);
        check("calls", (unsigned)mem.count, (unsigned)at + 4);
        check("questions to cacheInhibit() (choice)", (unsigned)mem.asked, 0);
        for (uint32_t w = 0; w < 4; w++) check("the destination", in(to + 4 * w), moved[w]);
        // The lines afterwards
        regs.sr = 0x2700;
        setCacr(DE);
        setModes(COPYBACK, COPYBACK);
        if (!on) {
            check("the source line, with the cache off", present(from), source != 0);
            if (!same) check("the destination line, with the cache off", present(to), target != 0);
            continue;
        }
        expect("the destination line stays, or is a new one", !present(to));
        if (same) continue;
        const uint32_t v = load(from);
        check("the source line", mem.count == 0, hit);
        check("the source", v, data[0]);
    }

    title = "MOVE16, the second word"; // (choice)
    start();
    regs.a[1] = CB;
    regs.a[2] = NC;
    exec({0xf621, 0x2fff});
    check("PC", regs.pc, CODE + 4);
    check("A1", regs.a[1], CB + 16);
    check("A2", regs.a[2], NC + 16);

    title = "$F628 to $F63F"; // no instructions
    for (uint32_t op = 0xf628; op < 0xf640; op++) {
        start();
        exec({(uint16_t)op, 0x9000});
        check("PC", regs.pc, handler(11));
    }

    title = "MOVE16 and the instruction cache"; // it does not see data writes (UM 4-10)
    start();
    setCacr(DE | IE);
    startCode(LINE);
    startCode(CB);
    mem.memory.put(CB, 2, 0x7255);
    jump(LINE);
    Move16 m = {AY_ABS, 0, 2, CB, LINE};
    m.put();
    run();
    check("the line of instructions", jump(LINE), 1);
    check("memory", in(LINE, W), 0x7255);

    title = "MOVE16 on fast pages";
    start();
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(2)];
    expect("setExtension()", cpu.setExtension(ext, sizeof ext));
    for (uint32_t bank = 1; bank < 3; bank++)
        expect("setFastPage32()", cpu.setFastPage32(true, bank << 8, mem.memory.m[bank], mem.memory.m[bank]));
    const uint32_t want[4] = {in(CB), in(CB + 4), in(CB + 8), in(CB + 12)};
    m = Move16{ABS_AY_INC, 0, 3, CB + 9, NC + 0x106};
    m.put();
    run();
    none("fast pages");
    for (uint32_t w = 0; w < 4; w++) check("the destination", in(NC + 0x100 + 4 * w), want[w]);
    expect("setExtension(nullptr)", cpu.setExtension(nullptr, 0));
}

// The frame of a MOVE16 that failed. SIZE = 3 (line), TT = 1
const uint32_t READ = 0x0168, WRITE = 0x0068, ATC = 0x0400;

// The five forms with A7, the user's and the supervisor's, and with another register: without and with a bus error in
// each long word of the read and the write. A supervisor's frame lies below A7, and after a failed write below the new
// A7, so that it covers the line at the old one
void testMove16Errors() {
    for (int form = 0; form < FORMS; form++) {
        for (int k = 0; k < 2 * 3 * 9; k++) {
            const bool user = k & 1;
            const int regsUsed = k / 2 % 3, bad = k / 6 - 1; // -1: none, 0 to 3: read, 4 to 7: write
            title = user ? "MOVE16 and a bus error, user" : "MOVE16 and a bus error, supervisor";
            start(NONCACHABLE, NONCACHABLE);
            regs.sr = user ? 0x001f : 0x271f;
            Move16 m;
            m.form = form;
            // A7 as An; for (Ax)+,(Ay)+ as Ax, as Ay, and as both
            m.x = regsUsed == 1 ? 2 : 7;
            m.y = form == BOTH_INC ? (regsUsed == 0 ? 3 : 7) : regsUsed == 2 ? 3 : 7;
            m.from = CB + 0x106;
            m.to = m.form == BOTH_INC && m.x == m.y ? m.from : NC + 0x20c;
            const uint32_t from = m.from & ~15u, to = m.to & ~15u;
            uint32_t data[4];
            for (uint32_t w = 0; w < 4; w++) data[w] = in(from + 4 * w);
            const uint32_t end = m.put();
            const uint32_t top = regs.ssp;
            const int fc = user ? 1 : 5;
            mem.failAt = bad;
            run();
            cases++;
            const bool superA7 = !user && (m.form == BOTH_INC ? m.x == 7 || m.y == 7 : m.y == 7);
            const uint32_t added = superA7 && m.increments() ? 16 : 0;
            if (bad < 0) {
                check("PC", regs.pc, end);
                m.checkRegisters(true);
                burst("the read", 0, 'r', m.from, data, fc);
                burst("the write", 4, 'w', m.to, data, fc);
                check("calls", (unsigned)mem.count, 8);
                continue;
            }
            const bool write = bad > 3;
            Frame f;
            if (!faulted("the access", f)) continue;
            const uint32_t s = regs.ssp;
            check("SSP", s, top + (write ? added : 0) - FRAME);
            check("stacked SR", in(s, W), user ? 0x001f : 0x271f);
            check("stacked PC", f.pc, write ? end : CODE);
            check("SSW", f.ssw, (write ? WRITE : READ) | (uint32_t)fc);
            check("fault address", f.fa, write ? m.to : m.from);
            check("write-back 2", write ? f.s2 & V : f.s2, 0); // UM 8-29, item 1: zero for a read
            check("write-back 3", f.s3 & V, 0);
            check("write-back 1", f.s1, write ? V | WRITE | (uint32_t)fc : 0);
            // The calls up to the one that failed, then those of the frame and the vector alone: each byte of the frame
            // is written once
            if (write) burst("the read", 0, 'r', m.from, data, fc);
            for (int i = write ? 4 : 0; i <= bad && i < mem.logged(); i++) {
                const uint32_t w = (((write ? m.to : m.from) >> 2) + (uint32_t)i) & 3;
                const Call want = {write ? 'w' : 'r', 4, (write ? to : from) + 4 * w, data[w], fc, false};
                expect("the calls up to the error", mem.log[i] == want);
            }
            int bytes = 0, vectors = 0;
            for (int i = bad + 1; i < mem.logged(); i++) {
                const Call& c = mem.log[i];
                if (c.kind == 'w') bytes += c.addr >= s && c.addr + (uint32_t)c.size <= s + FRAME ? c.size : 1000;
                else vectors += c.addr == 8 ? 1 : 1000;
            }
            check("bytes written after the error", (unsigned)bytes, FRAME);
            check("reads after the error", (unsigned)vectors, 1);
            if (write) {
                check("write-back 1, address", f.a1, m.to);
                for (uint32_t w = 0; w < 4; w++) check("PD0 to PD3", f.pd[w], data[w]);
            }
            // The other A7, or An, before the handler's RTE changes the stack pointer
            if (superA7) regs.ssp = s + FRAME;
            const uint32_t super = regs.sr;
            regs.sr = user ? 0 : 0x2700;
            m.checkRegisters(write);
            regs.sr = (uint16_t)super;
            regs.ssp = s;
            handlerRte();
            if (write) {
                check("PC after the handler", regs.pc, end);
                m.checkRegisters(true);
                continue;
            }
            check("PC after the handler", regs.pc, CODE);
            uint32_t now[4]; // part of the line can lie under the frame
            for (uint32_t w = 0; w < 4; w++) now[w] = in(from + 4 * w);
            next();
            check("PC of the MOVE16 again", regs.pc, end);
            m.checkRegisters(true);
            burst("the read again", 0, 'r', m.from, now, fc);
            for (uint32_t w = 0; w < 4; w++) check("the destination", in(to + 4 * w), now[w]);
        }
    }

    title = "MOVE16, a bus error and the lines";
    for (int k = 0; k < 4; k++) { // the source in the cache; the destination too; the write fails
        start();
        setModes(COPYBACK, COPYBACK);
        store(CB, 0x01020304);
        store(NC, 0x05060708);
        const uint32_t before = in(NC);
        Move16 m = {AY_INC_ABS, 0, 4, CB, NC};
        const uint32_t end = m.put();
        mem.failAt = k;
        run();
        Frame f;
        if (!faulted("the write", f)) continue;
        check("SSW", f.ssw, WRITE | 5);
        check("stacked PC", f.pc, end);
        check("A4", regs.a[4], CB + 16);
        check("PD0", f.pd[0], 0x01020304);
        check("memory", in(NC), k ? 0x01020304 : before);
        regs.ssp = SSP;
        expect("the destination line stays", !present(NC));
        check("the source line", load(CB), 0x01020304);
        none("the source line");
    }
    for (int k = 0; k < 8; k++) { // a read that fails changes no line
        start();
        setModes(k & 1 ? WRITE_THROUGH : COPYBACK, COPYBACK);
        store(NC, 0x05060708);
        Move16 m = {ABS_AY_INC, 0, 4, CB, NC};
        m.put();
        mem.failAt = k / 2;
        run();
        Frame f;
        if (!faulted("the read", f)) continue;
        regs.ssp = SSP;
        check("A4", regs.a[4], NC);
        check("the destination line", load(NC), 0x05060708);
        none("the destination line");
        expect("a new line of the source", !present(CB));
    }

    title = "MOVE16, a push that fails"; // before a noncachable read (choice)
    start();
    for (uint32_t w = 0; w < 4; w++) store(CB + 4 * w, 0x01020304 + w);
    setModes(NONCACHABLE, NONCACHABLE);
    Move16 m = {AY_INC_ABS, 0, 4, CB, NC};
    const uint32_t end = m.put();
    mem.failAt = 2;
    run();
    Frame f;
    if (faulted("the push", f)) {
        check("SSW", f.ssw, 0x0060);
        check("fault address", f.fa, CB);
        check("write-back 1 address (UM 8-26)", f.a1, f.fa);
        check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
        check("stacked PC", f.pc, CODE);
        check("A4", regs.a[4], CB);
        for (uint32_t w = 0; w < 4; w++) mem.memory.put(CB + 4 * w, 4, f.pd[w]);
        handlerRte();
        next();
        check("PC", regs.pc, end);
        for (uint32_t w = 0; w < 4; w++) check("the destination", in(NC + 4 * w), 0x01020304 + w);
    }

    // Before a noncachable write: the line, or its only dirty long word
    title = "MOVE16, a push at the destination that fails";
    for (Mode mode : {NONCACHABLE, SERIALIZED})
        for (int one = 0; one < 2; one++) {
            start();
            for (uint32_t w = 0; w < 4; w++) store(CB + 4 * w, 0x01020304 + w);
            setModes(WRITE_THROUGH, COPYBACK);
            uint32_t line[4];
            for (uint32_t w = 0; w < 4; w++) {
                line[w] = one && w != 2 ? in(NC + 4 * w) : 0x05060708 + w;
                if (!one || w == 2) store(NC + 4 * w, line[w]);
            }
            setModes(COPYBACK, mode);
            m.put();
            mem.failAt = one ? 0 : 1;
            run();
            if (!faulted("the push", f)) continue;
            check("SSW", f.ssw, one ? 0 : 0x0060);
            check("fault address", f.fa, one ? NC + 8 : NC);
            check("write-back 1 address (UM 8-26)", f.a1, f.fa);
            check("write-backs", (f.s1 | f.s2 | f.s3) & V, 0);
            check("stacked PC", f.pc, CODE);
            check("A4", regs.a[4], CB);
            for (uint32_t w = 0; w < 4; w++) check("PD0 to PD3", f.pd[w], line[w]);
            handlerRte();
            next();
            check("PC", regs.pc, end);
            for (uint32_t w = 0; w < 4; w++) check("the destination", in(NC + 4 * w), 0x01020304 + w);
        }

    title = "MOVE16 and page faults"; // UM 8-29, item 5
    const uint32_t one = 0x01000000, two = 0x01001000, real = 0x0200a000, realTwo = 0x0200c000;
    for (int k = 0; k < 8; k++) {
        const bool write = k & 1, protect = write && (k & 2), user = k & 4;
        startMmu();
        page(one, real, COPYBACK);
        page(two, realTwo, COPYBACK);
        load(one);
        store(two, 0x05060708);
        const uint32_t there[4] = {in(realTwo), in(realTwo + 4), in(realTwo + 8), in(realTwo + 12)};
        const uint32_t descriptor = PAGES + 4 * (write ? 1 : 0), was = in(descriptor);
        mem.memory.put(descriptor, 4, protect ? was | 4 : 0); // W, or not resident
        m68k::Mmu040Registers mmu;
        cpu.getMmu040Registers(mmu);
        mmu.itt0 = mmu.dtt0 = 0x0000c000;
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(mmu)); // flushes the ATCs
        m = Move16{BOTH_INC, 1, 2, one + 5, two + 0x0a};
        const uint32_t after = m.put();
        regs.sr = user ? 0 : 0x2700;
        run();
        if (!faulted("the access", f)) continue;
        const uint32_t fc = user ? 1 : 5, s = regs.ssp;
        check("SSW", f.ssw, ATC | (write ? WRITE : READ) | fc);
        check("fault address", f.fa, write ? m.to : m.from);
        check("stacked PC", f.pc, CODE);
        check("write-back 1", f.s1, 0); // UM 8-29, items 1 and 5
        check("write-back 3", f.s3 & V, 0);
        check("write-back 2", f.s2, write ? V | WRITE | fc : 0);
        check("A1", regs.a[1], m.from);
        check("A2", regs.a[2], m.to);
        if (write) {
            check("write-back 2, address", in(s + 0x20), m.to);
            for (uint32_t w = 0; w < 4; w++) check("PD0 to PD3", f.pd[w], in(real + 4 * w));
        }
        for (uint32_t w = 0; w < 4; w++) check("the destination in memory", in(realTwo + 4 * w), there[w]);
        // The line of the destination, by its physical address
        const m68k::Registers inHandler = regs;
        m68k::Mmu040Registers without = mmu;
        without.tc = without.itt0 = without.dtt0 = 0;
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(without));
        for (uint32_t w = 0; w < 4; w++) {
            check("the destination line", load(realTwo + 4 * w), w ? there[w] : 0x05060708);
            none("the destination line is gone");
        }
        m.put();
        regs = inHandler;
        cpu.setRegisters(regs);
        mem.memory.put(descriptor, 4, was);
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(mmu));
        handlerRte();
        next();
        check("PC after the handler", regs.pc, after);
        check("A1", regs.a[1], m.from + 16);
        check("A2", regs.a[2], m.to + 16);
        for (uint32_t w = 0; w < 4; w++) check("the destination", in(realTwo + 4 * w), in(real + 4 * w));
    }

    // The user writes to a page of the supervisor, just where the frame of the access error goes: write-back 2 is there
    // as after any page fault of the write (UM 8-29, item 5); it is not to be written (UM 8-30, note d)
    title = "MOVE16 to where its frame goes";
    startMmu();
    page(one, real, WRITE_THROUGH);
    page(two, realTwo, WRITE_THROUGH, 0x98); // S
    regs.sr = 0;
    regs.ssp = two + 0x100;
    m = Move16{BOTH_INC, 1, 2, one, two + 0xe0};
    m.put();
    run();
    check("PC", regs.pc, handler(2));
    check("SSP", regs.ssp, two + 0x100 - FRAME);
    const uint32_t s = realTwo + 0x100 - FRAME; // the frame, by its physical address
    check("SSW", in(s + 0x0c, W) & ~0x80u, ATC | WRITE | 1);
    check("fault address", in(s + 0x14), m.to);
    check("write-back 2", in(s + 0x10, W), V | WRITE | 1);
    check("write-back 2, address", in(s + 0x20), m.to);
    for (uint32_t w = 0; w < 4; w++) check("PD0 to PD3", in(s + 0x2c + 4 * w), in(real + 4 * w));
}

// The clocks of the manual (UM 10-8, 10-12) and what the bus adds (README). The fetches after the instruction do not count
void testTime() {
    const auto clocks = [](int data, bool fetched, unsigned long want) {
        cpu.addCycles(100); // the bus is idle
        const uint64_t before = cpu.cycles();
        run();
        check("data cycles", (unsigned)mem.count, (unsigned)data);
        check("fetches", mem.fetches > 0, fetched);
        check("clocks", cpu.cycles() - before, want);
        cases++;
    };
    for (int cached = 0; cached < 2; cached++) { // whether the instruction and those after it are in the cache
        const auto prepare = [&](uint16_t first, uint16_t second) {
            start();
            setCacr(cached ? DE | IE : DE);
            for (uint32_t i = 0; i < 16; i += 2) mem.memory.put(CODE + i, 2, NOP);
            if (cached) jump(CODE);
            for (uint32_t i = 0; i < 3; i++) // lines with 1, 2 and 3 dirty long words: pushes of 1, 4 and 4 cycles
                for (uint32_t w = 0; w <= i; w++) {
                    regs.a[0] = CB + 0x10 * i + 4 * w;
                    regs.pc = CODE + 0x100;
                    mem.memory.put(regs.pc, 2, 0x2081); // MOVE.L D1,(A0)
                    regs.prefetch[0] = 0x2081;
                    regs.prefetch[1] = (uint16_t)in(regs.pc + 2, W);
                    cpu.setRegisters(regs);
                    cpu.step();
                    cpu.getRegisters(regs);
                }
            mem.memory.put(CODE, 2, first);
            mem.memory.put(CODE + 2, 2, second);
        };
        for (int scope : {LINES, ALL}) {
            title = "time of CINV";
            prepare(cacheOp(false, DATA, scope, 1), NOP);
            regs.a[1] = CB;
            clocks(0, !cached, 9);
            title = "time of CPUSH";
            prepare(cacheOp(true, DATA, scope, 1), NOP);
            regs.a[1] = CB;
            // The pushes take 2, 5 and 5 clocks, of which CPUSHA has 1 for each line in its time
            clocks(scope == ALL ? 9 : 1, !cached, scope == ALL ? 267 + 1 + 4 + 4 : 6 + 2);
        }
        for (int hit = 0; hit < 2; hit++) {
            title = hit ? "time of MOVE16 of a line in the cache" : "time of MOVE16";
            prepare(0xf621, 0xa000); // MOVE16 (A1)+,(A2)+
            regs.a[1] = hit ? CB : CB + 0x100;
            regs.a[2] = CB + 0x200;
            // 6 / 1L + 7, and the first cycle of a read. setRegisters() started a new program, so the lead overlaps
            // nothing
            clocks(hit ? 4 : 8, !cached, 1 + 7 + (hit ? 0 : 2));
        }
    }
}

// ---- 3. Random programs ----

// Loads, stores, MOVE16 and CPUSH with changing modes: every read has to give what a memory without caches has. CINV
// only for the instruction cache or after CPUSH, as it loses data
void testRandom(uint32_t seed, int steps, bool failing) {
    title = failing ? "random operations with bus errors" : "random operations";
    static Memory plain;
    static const Mode kModes[] = {WRITE_THROUGH, COPYBACK, COPYBACK, SERIALIZED, NONCACHABLE};
    Random r;
    r.s = seed;
    start(COPYBACK, COPYBACK);
    plain = mem.memory;
    int bad = failures, errors = 0;
    for (int n = 0; n < steps && failures < bad + 5; n++) {
        const uint32_t bank = 1 + r.below(2), tag = r.below(6), set = r.below(3), byte = r.below(16);
        const uint32_t a = bank << 24 | (0xa000 + tag * 0x400 + set * 0x10 + byte);
        const uint32_t v = r.next();
        const int op = (int)r.below(12), size = 1 << r.below(3);
        cases++;
        const auto fail = [&]() {
            if (failing) mem.failAt = (int)r.below(8);
        };
        // The handler: a push is written from its data, a failed MOVE16 write too; then the instruction again, or the
        // next one
        const auto handle = [&]() {
            for (int i = 0; i < 4 && regs.pc == handler(2); i++) {
                Frame f;
                faulted("the handler", f);
                errors++;
                mem.failAt = -1;
                if (!(f.ssw & 0x0100) && (f.ssw & 0x60) != 0x60) mem.memory.put(f.fa & ~3u, 4, f.pd[f.fa >> 2 & 3]);
                if (!(f.ssw & 0x0100) && (f.ssw & 0x60) == 0x60)
                    for (uint32_t w = 0; w < 4; w++) mem.memory.put((f.fa & ~15u) + 4 * w, 4, f.pd[w]);
                const bool again = f.pc == CODE;
                handlerRte();
                if (again) next();
            }
            mem.failAt = -1;
            regs.ssp = SSP;
        };
        if (op < 3) { // ordinary accesses without bus errors: cache_test.cpp has them
            const uint32_t want = plain.get(a, size);
            check("a read", load(a, size), want);
        } else if (op < 7) {
            store(a, v, size);
            plain.put(a, size, low(v, size));
        } else if (op < 10) {
            const uint32_t otherBank = 1 + r.below(2), otherTag = r.below(6), otherSet = r.below(3);
            Move16 m;
            m.form = (int)r.below(FORMS);
            m.x = 1;
            m.y = 2;
            m.from = otherBank << 24 | (0xa000 + otherTag * 0x400 + otherSet * 0x10 + r.below(16));
            m.to = a;
            const uint32_t end = m.put();
            regs.pc = CODE;
            fail();
            run();
            handle();
            check("PC after MOVE16", regs.pc, end);
            m.checkRegisters(true);
            uint32_t line[4];
            for (uint32_t w = 0; w < 4; w++) line[w] = plain.get((m.from & ~15u) + 4 * w, 4);
            for (uint32_t w = 0; w < 4; w++) plain.put((m.to & ~15u) + 4 * w, 4, line[w]);
        } else if (op == 10) {
            const int scope = 1 + (int)r.below(3), caches = (int)r.below(4);
            regs.a[1] = a;
            mem.memory.put(CODE + 2, 2, NOP);
            mem.memory.put(CODE, 2, cacheOp(true, caches, scope, 1));
            fail();
            run();
            handle();
            check("PC after CPUSH", regs.pc, CODE + 2);
            if (!(caches & DATA)) continue;
            for (uint32_t w = 0; w < 4; w++)
                check("memory after CPUSH", in((a & ~15u) + 4 * w), plain.get((a & ~15u) + 4 * w, 4));
            regs.a[1] = a;
            exec({cacheOp(false, DATA, scope, 1), NOP}); // nothing to lose
        } else {
            const Mode first = kModes[r.below(5)], second = kModes[r.below(5)];
            setModes(first, second);
        }
    }
    regs.a[1] = 0;
    exec({cacheOp(true, BOTH, ALL, 1), NOP});
    for (uint32_t bank = 1; bank < 3; bank++)
        for (uint32_t i = 0; i < 0x10000; i += 4)
            if (!check("memory at the end", in(bank << 24 | i), plain.get(bank << 24 | i, 4))) return;
    if (failing) expect("few bus errors", errors > steps / 20);
}

} // namespace

int main() {
    mem.cpu = &cpu;
    cpu.set68040(&unit, &fpu);
    testLines();
    testCacheOps();
    testMove16();
    testMove16Errors();
    testTime();
    for (uint32_t seed = 1; seed <= 8; seed++) testRandom(seed * 7919, 6000, seed % 2 == 0);
    return summary("m68040 cache operations");
}
