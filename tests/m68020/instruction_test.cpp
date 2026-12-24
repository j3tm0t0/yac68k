// Tests of the integer instructions that the MC68020 adds to the MC68010, and of the ones it extends (PRM section 4):
// long MUL, DIV, CHK, LINK, Bcc, BRA and BSR; EXTB, PACK, UNPK, TRAPcc, CHK2, CMP2; CMPI and TST with more addressing
// modes; MOVEM to -(An) with An in the list; MOVES and BKPT, whose bus cycles differ from the MC68010's. Traps have the
// frame with format 2 (UM table 6-5), but see FORMAT_2 in model.h. Bit fields are in
// bitfield_test.cpp.
//
// Left out, because the PRM does not define them or is not clear:
// - long MUL with a 64-bit product and Dh = Dl
// - CHK2 and CMP2 with bounds that are in the wrong order both as signed and as unsigned numbers
// - PACK from -(A7) and UNPK to -(A7): how far a two-byte operand moves the stack pointer
// - branches to odd addresses (address errors)
// - MOVES to or from An with (An)+ or -(An) of the same register
//
// Decisions of yac68k, not from the manuals:
// - The calls of the Bus in CPU space: one per operand, of its size (issue #36)
// - LINK.L A7 pushes the A7 from before the instruction, as the MC68000's LINK.W does (SingleStepTests). "SP - 4 -> SP;
//   An -> (SP)" in the PRM (4-111) would give the decremented one, for LINK.W too
#include "model.h"

using namespace m68020;

namespace {

Tester t;

int coverage[10]; // how often special results came up, so that the test can't lose them unnoticed
enum { MUL_OVERFLOW, DIV_OVERFLOW, DIV_RESULT, DIV_ZERO, CHECK_TRAP, CHECK_PASS, CMP2_IN, CMP2_OUT, CHK2_IN, CHK2_OUT };

void testMultiply() {
    for (uint32_t seed = 1; seed <= 20000; seed++) {
        Random rnd(seed);
        const bool sgn = rnd.chance(2), quad = rnd.chance(2);
        const int dl = (int)rnd.below(8), dh = (int)rnd.below(8);
        if (quad && dl == dh) continue;
        Code c;
        c.add(0).add((uint32_t)(dl << 12 | (sgn ? 0x800 : 0) | (quad ? 0x400 : 0) | dh));
        const int field = randomEa(c, rnd, DATA_MODES, 4);
        c.w[0] = (uint16_t)(0x4c00 | field);
        t.prepare(c, seed);
        t.run("MUL.L", [&](Model& m) {
            m.word();
            const uint32_t src = m.get(m.ea(field, 4), 4), dst = m.d[dl];
            const uint64_t p = sgn ? (uint64_t)((int64_t)(int32_t)src * (int32_t)dst) : (uint64_t)src * dst;
            const uint32_t high = (uint32_t)(p >> 32), low = (uint32_t)p;
            m.d[dl] = low;
            if (quad) m.d[dh] = high;
            const uint32_t fits = sgn && (low & 0x80000000) ? 0xffffffff : 0;
            const bool v = !quad && high != fits;
            if (v) coverage[MUL_OVERFLOW]++;
            m.setFlags(N | Z | V | C, ((quad ? high : low) & 0x80000000 ? N : 0) |
                                          ((quad ? p == 0 : low == 0) ? Z : 0) | (v ? V : 0));
        });
    }
}

void testDivide() {
    for (uint32_t seed = 1; seed <= 40000; seed++) {
        Random rnd(seed);
        const bool sgn = rnd.chance(2), quad = rnd.chance(2), built = rnd.chance(2);
        const int dq = (int)rnd.below(8), dr = (int)rnd.below(8);
        Code c;
        c.add(0).add((uint32_t)(dq << 12 | (sgn ? 0x800 : 0) | (quad ? 0x400 : 0) | dr));
        // One case in 16: -2^63 / -1, whose quotient does not fit into 64 bits either
        const bool limit = built && sgn && quad && dq != dr && rnd.chance(2);
        const uint32_t divisor = limit ? 0xffffffff : rnd.value();
        int field = 0x3c;
        if (built) c.addLong(divisor);
        else field = randomEa(c, rnd, DATA_MODES, 4);
        c.w[0] = (uint16_t)(0x4c40 | field);
        // Half of the time a dividend made from a quotient near the limits
        const uint64_t q = sgn ? (uint64_t)(int64_t)(int32_t)rnd.value() : rnd.value();
        const uint64_t dividend = q * (sgn ? (uint64_t)(int64_t)(int32_t)divisor : divisor) + rnd.below(5) - 2;
        t.prepare(c, seed);
        if (built) {
            t.m.d[dr] = limit ? 0x80000000 : (uint32_t)(dividend >> 32);
            t.m.d[dq] = limit ? 0 : (uint32_t)dividend;
        }
        t.run("DIV.L", [&](Model& m) {
            m.word();
            const uint32_t src = m.get(m.ea(field, 4), 4);
            if (!src) {
                m.undefined = N | Z | V;
                m.setFlags(C, 0);
                m.exception(5, 2);
                coverage[DIV_ZERO]++;
                return;
            }
            // Sizes without sign, and the signs apart
            uint64_t n = quad ? (uint64_t)m.d[dr] << 32 | m.d[dq] : m.d[dq];
            uint32_t d = src;
            const bool minusN = sgn && (quad ? m.d[dr] : m.d[dq]) >> 31, minusD = sgn && src >> 31;
            if (minusN) n = quad ? 0 - n : (uint32_t)(0 - m.d[dq]);
            if (minusD) d = 0 - d;
            const uint64_t quotient = n / d;
            const uint32_t rest = (uint32_t)(n % d);
            const bool minusQ = minusN != minusD;
            if (quotient > (!sgn ? 0xffffffffu : minusQ ? 0x80000000u : 0x7fffffffu)) {
                m.undefined = N | Z;
                m.setFlags(V | C, V);
                coverage[DIV_OVERFLOW]++;
                return;
            }
            const uint32_t result = minusQ ? 0 - (uint32_t)quotient : (uint32_t)quotient;
            m.d[dr] = minusN ? 0 - rest : rest;
            m.d[dq] = result; // with Dr = Dq only the quotient is returned
            m.nz(result, 4);
            coverage[DIV_RESULT]++;
        });
    }
}

// CHK (word and long), and the frames of the other traps that the MC68000 already has
void testCheck() {
    for (uint32_t seed = 1; seed <= 20000; seed++) {
        Random rnd(seed);
        const int size = rnd.chance(3) ? 2 : 4, dn = (int)rnd.below(8);
        Code c;
        c.add(0);
        const int field = randomEa(c, rnd, DATA_MODES, size);
        c.w[0] = (uint16_t)(0x4000 | dn << 9 | (size == 4 ? 0x100 : 0x180) | field);
        t.prepare(c, seed);
        t.run("CHK", [&](Model& m) {
            const int32_t bound = (int32_t)extend(m.get(m.ea(field, size), size), size);
            const int32_t v = (int32_t)extend(m.d[dn], size);
            m.undefined = Z | V | C;
            const bool trap = v < 0 || v > bound;
            coverage[trap ? CHECK_TRAP : CHECK_PASS]++;
            if (!trap) {
                m.undefined |= N;
                return;
            }
            m.setFlags(N, v < 0 ? N : 0);
            m.exception(6, 2);
        });
    }
    for (uint32_t seed = 1; seed <= 200; seed++) {
        t.prepare(Code().add(0x4e76), seed);
        t.run("TRAPV", [](Model& m) {
            if (m.sr & V) m.exception(7, 2);
        });
        const uint32_t divide = seed & 1 ? 0x82fc : 0x83fc; // DIVU.W, DIVS.W #0,D1
        t.prepare(Code().add(divide).add(0), seed);
        t.run("DIV.W #0", [](Model& m) {
            m.word();
            m.undefined = N | Z | V;
            m.setFlags(C, 0);
            m.exception(5, 2);
        });
    }
}

void testBounds() {
    for (uint32_t seed = 1; seed <= 40000; seed++) {
        Random rnd(seed);
        const int sizeCode = (int)rnd.below(3), size = 1 << sizeCode, rn = (int)rnd.below(16);
        const bool chk2 = rnd.chance(2);
        Code c;
        c.add(0).add((uint32_t)(rn << 12 | (chk2 ? 0x800 : 0)));
        const int field = randomEa(c, rnd, CONTROL, size);
        c.w[0] = (uint16_t)(0x00c0 | sizeCode << 9 | field);
        t.prepare(c, seed);
        bool defined = true;
        // Bounds in order as signed or as unsigned numbers, often close to the register. The model finds the address
        {
            Model where = t.m;
            where.count = 0;
            where.pc += 4;
            const uint32_t at = where.ea(field, size).addr;
            const uint32_t reg = rn < 8 ? where.d[rn] : where.a[rn - 8];
            uint32_t lower = rnd.chance(2) ? reg + rnd.below(3) - 1 : rnd.value();
            uint32_t upper = rnd.chance(2) ? reg + rnd.below(3) - 1 : rnd.value();
            lower = extend(lower, size);
            upper = extend(upper, size);
            if (rnd.chance(2) ? lower > upper : (int32_t)lower > (int32_t)upper) std::swap(lower, upper);
            for (int i = 0; i < 2 * size; i++) defined = defined && !reserved(at + (uint32_t)i);
            if (defined) {
                t.m.m.write(at, size, lower);
                t.m.m.write(at + (uint32_t)size, size, upper);
                // The bounds may have changed a pointer that led to them
                Model again = t.m;
                again.count = 0;
                again.pc += 4;
                defined = again.ea(field, size).addr == at;
            }
        }
        if (!defined) {
            t.skipped++; // the bounds would hit the code (mostly PC-relative ones), or change their own address
            continue;
        }
        t.run(chk2 ? "CHK2" : "CMP2", [&](Model& m) {
            m.word();
            const Operand o = m.ea(field, size);
            uint32_t lower = m.read(o.addr, size, o.space), upper = m.read(o.addr + (uint32_t)size, size, o.space);
            uint32_t v = rn < 8 ? m.d[rn] & mask(size) : m.a[rn - 8];
            const int width = rn < 8 ? size : 4;
            if (rn >= 8) lower = extend(lower, size), upper = extend(upper, size);
            bool out;
            if (lower <= upper) out = v < lower || v > upper; // in order as unsigned numbers
            else {
                const int32_t s = (int32_t)extend(v, width);
                out = s < (int32_t)extend(lower, width) || s > (int32_t)extend(upper, width);
            }
            coverage[(chk2 ? CHK2_IN : CMP2_IN) + (out ? 1 : 0)]++;
            m.undefined = N | V;
            m.setFlags(Z | C, (v == lower || v == upper ? Z : 0) | (out ? C : 0));
            if (chk2 && out) m.exception(6, 2);
        });
    }
}

void testBranches() {
    for (uint32_t seed = 1; seed <= 200; seed++) {
        Random rnd(seed);
        for (uint32_t cc = 0; cc < 16; cc++) { // 0 is BRA, 1 is BSR
            const uint32_t d = rnd.chance(4) ? rnd.below(256) * 2 - 256 + 0x1000 : rnd.next() & ~1u;
            t.prepare(Code().add(0x60ff | cc << 8).addLong(d), seed * 16 + cc);
            t.run("Bcc.L", [&](Model& m) {
                const uint32_t base = m.pc, target = base + m.longWord();
                if (cc == 1) {
                    m.a[7] -= 4;
                    m.write(m.a[7], 4, m.pc);
                }
                if (cc == 1 || m.condition((int)cc)) m.pc = target;
            });
            for (uint32_t mode = 2; mode <= 4; mode++) {
                Code c;
                c.add(0x50f8 | cc << 8 | mode);
                if (mode < 4) c.add(rnd.next());
                if (mode == 3) c.add(rnd.next());
                t.prepare(c, seed * 16 + cc);
                t.run("TRAPcc", [&](Model& m) {
                    if (mode < 4) m.word();
                    if (mode == 3) m.word();
                    if (m.condition((int)cc)) m.exception(7, 2);
                });
            }
        }
    }
}

void testPack() {
    for (uint32_t seed = 1; seed <= 20000; seed++) {
        Random rnd(seed);
        const bool pack = rnd.chance(2), memory = rnd.chance(2);
        const int src = (int)rnd.below(8), dst = (int)rnd.below(8);
        if (memory && (pack ? src : dst) == 7) continue;
        const uint32_t adjust = rnd.chance(4) ? 0 : rnd.next() & 0xffff;
        const int op = (pack ? 0x8140 : 0x8180) | dst << 9 | (memory ? 8 : 0) | src;
        t.prepare(Code().add((uint32_t)op).add(adjust), seed);
        t.run(pack ? "PACK" : "UNPK", [&](Model& m) {
            m.word();
            const int from = pack ? 2 : 1, to = pack ? 1 : 2;
            uint32_t v;
            if (memory) {
                m.a[src] -= src == 7 ? 2 : (uint32_t)from;
                v = m.read(m.a[src], from);
            } else {
                v = m.d[src];
            }
            if (pack) {
                v += adjust;
                v = (v >> 4 & 0xf0) | (v & 0x0f);
            } else {
                v = ((v & 0xf0) << 4 | (v & 0x0f)) + adjust;
            }
            if (memory) {
                m.a[dst] -= dst == 7 ? 2 : (uint32_t)to;
                m.write(m.a[dst], to, v);
            } else {
                m.setD(dst, to, v);
            }
        });
    }
}

void testOthers() {
    for (uint32_t seed = 1; seed <= 4000; seed++) {
        Random rnd(seed);
        const int r = (int)rnd.below(8);
        t.prepare(Code().add((uint32_t)(0x49c0 | r)), seed);
        t.run("EXTB.L", [&](Model& m) {
            m.d[r] = extend(m.d[r], 1);
            m.nz(m.d[r], 4);
        });

        t.prepare(Code().add((uint32_t)(0x4808 | r)).addLong(rnd.next()), seed);
        t.run("LINK.L", [&](Model& m) {
            const uint32_t pushed = m.a[r];
            m.a[7] -= 4;
            m.write(m.a[7], 4, pushed);
            m.a[r] = m.a[7];
            m.a[7] += m.longWord();
        });

        const int code = (int)rnd.below(3), size = 1 << code;
        Code tst;
        tst.add(0);
        const int field = randomEa(tst, rnd, size == 1 ? ALL & ~2u : ALL, size);
        tst.w[0] = (uint16_t)(0x4a00 | code << 6 | field);
        t.prepare(tst, seed);
        t.run("TST", [&](Model& m) { m.nz(m.get(m.ea(field, size), size), size); });

        Code cmpi;
        cmpi.add(0);
        const uint32_t value = rnd.value() & mask(size);
        if (size == 4) cmpi.addLong(value);
        else cmpi.add(value);
        const int dst = randomEa(cmpi, rnd, DATA_MODES & ~(1u << 11), size);
        cmpi.w[0] = (uint16_t)(0x0c00 | code << 6 | dst);
        t.prepare(cmpi, seed);
        t.run("CMPI", [&](Model& m) {
            m.pc += size == 4 ? 4 : 2;
            m.compare(m.get(m.ea(dst, size), size), value, size);
        });

        const int width = rnd.chance(2) ? 2 : 4;
        const uint32_t list = rnd.next() & 0xffff; // bit 0 is A7, bit 15 is D0
        t.prepare(Code().add((uint32_t)(0x48a0 | (width == 4 ? 0x40 : 0) | r)).add(list), seed);
        t.run("MOVEM to -(An)", [&](Model& m) {
            m.word();
            uint32_t at = m.a[r];
            const uint32_t own = m.a[r] - (uint32_t)width;
            for (int i = 0; i < 16; i++) {
                if (!(list >> i & 1)) continue;
                at -= (uint32_t)width;
                m.write(at, width, i == 7 - r ? own : i < 8 ? m.a[7 - i] : m.d[15 - i]);
            }
            m.a[r] = at;
        });
    }
}

void testMoves() {
    for (uint32_t seed = 1; seed <= 30000; seed++) {
        Random rnd(seed);
        const int code = (int)rnd.below(3), size = 1 << code, rn = (int)rnd.below(16);
        const bool write = rnd.chance(2);
        Code c;
        c.add(0).add((uint32_t)(rn << 12 | (write ? 0x800 : 0)));
        const int field = randomEa(c, rnd, MEMORY_ALTERABLE, size);
        const int mode = field >> 3;
        if ((mode == 3 || mode == 4) && rn == 8 + (field & 7)) continue;
        c.w[0] = (uint16_t)(0x0e00 | code << 6 | field);
        t.prepare(c, seed);
        if (rnd.below(8)) { // mostly in supervisor mode
            if (!t.m.super()) std::swap(t.m.a[7], t.m.otherSp);
            t.m.sr |= 0x2000;
        }
        const uint32_t used = rnd.below(8), other = rnd.below(8);
        m68k::ControlRegisters control;
        t.cpu().getControlRegisters(control);
        control.sfc = write ? other : used;
        control.dfc = write ? used : other;
        t.expect(t.cpu().setControlRegisters(control), "MOVES", "setControlRegisters()");
        Bus& bus = t.bus();
        bus.answer = Bus::VALUE;
        bus.answerValue = rnd.next();
        const bool cpuSpace = t.m.super() && used == 7;
        uint32_t addr = 0, value = 0;
        const bool ran = t.run("MOVES", [&](Model& m) {
            if (!m.super()) {
                m.exception(8, 0);
                return;
            }
            m.word();
            addr = m.ea(field, size).addr;
            uint32_t& reg = rn < 8 ? m.d[rn] : m.a[rn - 8];
            value = reg & mask(size);
            if (!cpuSpace) m.touch(addr, size, write, (int)used);
            if (write) {
                if (!cpuSpace) m.m.write(addr, size, value);
                return;
            }
            const uint32_t v = cpuSpace ? bus.answerValue : m.m.read(addr, size);
            if (rn < 8) m.setD(rn, size, v);
            else reg = extend(v, size);
        });
        if (!ran) continue;
        t.expect(bus.callCount == (cpuSpace ? 1 : 0), "MOVES", "number of calls in CPU space");
        if (!cpuSpace || !bus.callCount) continue;
        const Bus::Call& call = bus.calls[0];
        t.expect(call.addr == addr && call.size == size && call.write == write, "MOVES", "call in CPU space");
        t.expect(!write || (call.value & mask(size)) == value, "MOVES", "value written to CPU space");
        // Nothing answers: a bus error
        bus.answer = rnd.chance(2) ? Bus::REFUSE : Bus::BUS_ERROR;
        t.prepare(c, seed);
        if (!t.m.super()) std::swap(t.m.a[7], t.m.otherSp);
        t.m.sr |= 0x2000;
        t.runToVector("MOVES without an answer", 2);
    }
    m68k::ControlRegisters control;
    t.cpu().getControlRegisters(control);
    control.sfc = control.dfc = 0;
    t.expect(t.cpu().setControlRegisters(control), "MOVES", "setControlRegisters()");
}

// The word that the Bus returns is executed in place of BKPT, with the words after BKPT as its extension words (UM
// 5-50, 6-18). Without one: an illegal instruction exception with the address of BKPT (UM 6-7)
void testBreakpoint() {
    for (uint32_t seed = 1; seed <= 4000; seed++) {
        Random rnd(seed);
        const uint32_t n = rnd.below(8), extra = rnd.next() & 0xfffe, kind = seed % 8;
        static const uint16_t replacement[] = {0x4e71, 0x7a85, 0x0641, 0x6000, 0x4e43, 0x4afc, 0, 0};
        t.prepare(Code().add(0x4848 | n).add(extra), seed);
        Bus& bus = t.bus();
        bus.answer = kind < 6 ? Bus::VALUE : kind == 6 ? Bus::REFUSE : Bus::BUS_ERROR;
        bus.answerValue = (rnd.next() & 0xffff0000) | replacement[kind];
        const bool ran = t.run("BKPT", [&](Model& m) {
            switch (kind) {
            case 0: return; // NOP
            case 1:         // MOVEQ #$85,D5
                m.d[5] = 0xffffff85;
                m.nz(m.d[5], 4);
                return;
            case 2: { // ADDI.W #,D1
                const uint32_t dst = m.d[1] & 0xffff, src = m.word(), r = (src + dst) & 0xffff;
                m.setD(1, 2, r);
                m.nz(r, 2);
                m.setFlags(V | C | X, ((src ^ r) & (dst ^ r) & 0x8000 ? V : 0) | (r < dst ? C | X : 0));
                return;
            }
            case 3: { // BRA.W: from the address after BKPT
                const uint32_t base = m.pc;
                m.pc = base + extend(m.word(), 2);
                return;
            }
            case 4: { // TRAP #3
                const uint32_t start = m.start;
                m.start = m.pc; // a frame of format 0 with the next instruction
                m.exception(35, 0);
                m.start = start;
                return;
            }
            default: m.exception(4, 0); // ILLEGAL, or no word
            }
        });
        if (!ran) continue;
        t.expect(bus.callCount == 1, "BKPT", "number of calls in CPU space");
        const Bus::Call& call = bus.calls[0];
        t.expect(call.addr == n << 2 && call.size == 2 && !call.write, "BKPT", "call in CPU space");
    }
}

// Decisions of yac68k (issue #36): a BKPT that the Bus returns for a BKPT is the next instruction, with an acknowledge
// cycle of its own; and MOVES never uses the fast pages
void testBreakpointChainAndPages() {
    Bus bus;
    Cpu cpu(&bus);
    bus.cpu = &cpu;
    bus.m.clear(1);
    static uint8_t fast[0x10000];
    memset(fast, 0x55, sizeof fast);
    const uint32_t data = 0x00450000;
    const uint16_t code[] = {0x484b, 0x0e10, 0x1000, 0x0e11, 0x1800, 0x1410}; // BKPT #3; MOVES.B (A0),D1;
                                                                              // MOVES.B D1,(A1); MOVE.B (A0),D2
    for (uint32_t i = 0; i < 6; i++) bus.m.write(CODE + 2 * i, 2, code[i]);
    bus.m.write(data, 1, 0x77);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.sr = 0x2000;
    r.ssp = 0x00500000;
    r.pc = CODE;
    r.a[0] = data;
    r.a[1] = data + 1;
    r.prefetch[0] = code[0];
    r.prefetch[1] = code[1];
    cpu.setRegisters(r);
    cpu.setFastPage(true, 0x45, fast, fast);
    m68k::ControlRegisters control;
    cpu.getControlRegisters(control);
    control.sfc = control.dfc = 5;
    t.expect(cpu.setControlRegisters(control), "MOVES", "setControlRegisters()");

    bus.answer = Bus::VALUE;
    bus.answerValue = 0x484e; // BKPT #6
    cpu.step();
    cpu.getRegisters(r);
    t.expect(bus.callCount == 1 && bus.calls[0].addr == 3 << 2, "BKPT", "the first cycle");
    t.expect(r.pc == CODE, "BKPT", "PC after the first cycle");
    bus.answerValue = 0x4e71; // NOP
    cpu.step();
    cpu.getRegisters(r);
    t.expect(bus.callCount == 2 && bus.calls[1].addr == 6 << 2, "BKPT", "the second cycle");
    t.expect(r.pc == CODE + 2, "BKPT", "PC after the second cycle");

    for (int i = 0; i < 3; i++) cpu.step();
    cpu.getRegisters(r);
    t.expect(r.d[1] == 0x77, "MOVES", "a read past the fast page");
    t.expect(bus.m.get(data + 1) == 0x77 && fast[1] == 0x55, "MOVES", "a write past the fast page");
    t.expect(r.d[2] == 0x55, "MOVE", "a read from the fast page");
    t.expect(r.pc == CODE + 12, "MOVE", "PC");
}

// MOVES above the first 16 MB: 32 address bits on the MC68020, 24 on the MC68EC020 (UM 1-4 ff.), in memory and in CPU
// space, also at odd addresses and across the end of the first 16 MB
void testMovesAddresses() {
    static const uint32_t addresses[] = {0x01000000, 0x01400001, 0x81450003, 0xff450000, 0x00fffffe, 0x00ffffff};
    for (int k = 0; k < 2 * 6 * 2 * 2; k++) {
        const bool full = k & 1, write = k & 2, cpuSpace = k & 4;
        const uint32_t addr = addresses[k >> 3], width = full ? 0xffffffff : 0xffffff;
        Bus bus;
        Cpu cpu(&bus);
        bus.cpu = &cpu;
        const m68k::Model model = full ? m68k::Model::M68020 : m68k::Model::M68EC020;
        t.expect(cpu.setModel(model), "MOVES", "setModel()");
        bus.m.clear((uint32_t)k);
        bus.m.write(CODE, 2, 0x0e90); // MOVES.L with (A0) and D1
        bus.m.write(CODE + 2, 2, write ? 0x1800 : 0x1000);
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        r.sr = 0x2000;
        r.ssp = 0x00500000;
        r.pc = CODE;
        r.a[0] = addr;
        r.d[1] = 0x12345678;
        r.prefetch[0] = 0x0e90;
        r.prefetch[1] = write ? 0x1800 : 0x1000;
        cpu.setRegisters(r);
        m68k::ControlRegisters control;
        cpu.getControlRegisters(control);
        control.sfc = control.dfc = cpuSpace ? 7 : 1;
        t.expect(cpu.setControlRegisters(control), "MOVES", "setControlRegisters()");
        bus.answer = Bus::VALUE;
        bus.answerValue = 0x9abcdef0;
        uint32_t value = 0; // in memory, before a write
        for (uint32_t i = 0; i < 4; i++) value = value << 8 | bus.m.get((addr + i) & width);
        cpu.step();
        cpu.getRegisters(r);
        t.expect(r.pc == CODE + 4, "MOVES", "PC: no address error");
        t.expect(r.a[0] == addr, "MOVES", "A0 keeps its 32 bits");
        t.expect(r.d[1] == (write ? 0x12345678 : cpuSpace ? 0x9abcdef0 : value), "MOVES", "D1");
        int seen[4] = {0, 0, 0, 0}, other = 0; // the bytes of the operand
        for (int i = 0; i < bus.count; i++) {
            const Touch& b = bus.log[i];
            if ((b.fc & 3) == 2) continue; // instruction words
            const uint32_t at = (b.addr - addr) & width;
            if (at < 4 && b.addr == ((addr + at) & width) && b.fc == 1 && b.write == write) seen[at]++;
            else other++;
        }
        const int want = cpuSpace ? 0 : 1;
        for (int n : seen) t.expect(n == want, "MOVES", "accesses to a byte of the operand");
        t.expect(other == 0, "MOVES", "other accesses");
        t.expect(bus.callCount == (cpuSpace ? 1 : 0), "MOVES", "number of calls in CPU space");
        if (cpuSpace)
            t.expect(bus.calls[0].addr == (addr & width) && bus.calls[0].size == 4, "MOVES", "call in CPU space");
        if (!write || cpuSpace) continue;
        value = 0;
        for (uint32_t i = 0; i < 4; i++) value = value << 8 | bus.m.get((addr + i) & width);
        t.expect(value == 0x12345678, "MOVES", "value written");
    }
}

// First words that no instruction has, next to the new ones. UM 6.1.5
void testIllegal() {
    static const uint16_t first[] = {
        0x00c0, 0x02c8, 0x04d8, 0x00e0, 0x02fc,         // CHK2 and CMP2: Dn, An, (An)+, -(An), #
        0x4108, 0x4c08, 0x4c48,                         // CHK.L, MUL.L and DIV.L: An
        0x4a08, 0x0c3c,                                 // TST.B An, CMPI.B to #
        0x0e00, 0x0e48, 0x0eba, 0x0e3c,                 // MOVES: Dn, An, (d16,PC), #
        0x50fd, 0x57fe, 0x5fff,                         // TRAPcc with opmode 5 to 7
        0xe8c8, 0xe9d8, 0xebe0, 0xedfc,                 // BFTST, BFEXTU, BFEXTS, BFFFO: An, (An)+, -(An), #
        0xeac8, 0xecd8, 0xeee0, 0xeffa, 0xeafb, 0xecfc, // BFCHG, BFCLR, BFSET, BFINS: also (d16,PC) and (d8,PC,Xn)
    };
    for (uint16_t word : first) {
        for (uint32_t seed = 0; seed < 4; seed++) {
            t.prepare(Code().add(word).add(0).add(0).add(0), seed);
            t.run("illegal instruction", [](Model& m) { m.exception(4, 0); });
        }
    }
}

} // namespace

int main() {
    testMultiply();
    testDivide();
    testCheck();
    testBounds();
    testBranches();
    testPack();
    testOthers();
    testMoves();
    testMovesAddresses();
    testBreakpoint();
    testBreakpointChainAndPages();
    testIllegal();
    for (int i = 0; i < 10; i++) {
        if (coverage[i] >= 500) continue;
        printf("  special result %d came up only %d times\n", i, coverage[i]);
        t.failures++;
    }
    return t.finish("m68020 instruction_test");
}
