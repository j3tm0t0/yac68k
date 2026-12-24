// CALLM and RTM of the MC68020, compared with the model in model.h.
//
// Written from the M68000 Family Programmer's Reference Manual (PRM), 4-64 (CALLM) and 4-167 (RTM), and from the
// MC68020 User's Manual (UM), 9.7 and 9.8 (9-15 to 9-20), 6.1.8 (format error), and the numbers of bus cycles in the
// timing tables of section 8.
//
// Not compared, as the manuals leave it open:
// - The value of the reserved word of the module frame (+6), the access level in the frame of type $00, and the saved
//   stack pointer in the frame of type $00 with the arguments on the stack ("does not save the stack pointer", 9-19).
//   These bytes may also stay as they are
// - How many bytes the read at the stack pointer has, by which CALLM verifies the caller's right to read there: 1 to 4.
//   If the arguments are copied, this read may also be the one of the first arguments
// - The size of the accesses to the access level registers, which are bytes on D31-D24
// - Whether the reserved fields are read, and what else is read before a format error is found
// Not tested: an odd entry address or return address (address error), and bits that are not 0 in the reserved fields of
// the descriptor, in the entry word and in the high byte of the argument count.
//
// Where the UM contradicts itself, the decisions of yac68k (issue #14):
// - A format error has a frame of format $0, as in table 6-5. The text in 6.1.8 names the short bus fault frame.
// - The descriptor address goes to $40 + 4 x the function code of the access. Figure 9-13 has these numbers too, but
//   calls 4 supervisor data and 5 supervisor program, which are 5 and 6 everywhere else.
// - RTM of type $01 loads the saved stack pointer for each valid access status, as in 9.8.2. Table 9-6 has "no change
//   of stack pointer" for $01 to $03; CALLM saves the pointer in all of these cases, so that a frame made by CALLM
//   gives the same result either way.
#include "model.h"

using namespace m68020;

namespace {

Tester t;

// Registers of the access level hardware in CPU space (UM figure 9-13)
const uint32_t CAL = 0x10000, STATUS = 0x10004, IAL = 0x10008, DAL = 0x1000c, DESCRIPTOR = 0x10040;

// Does the external hardware reject the change, or not answer? (UM table 9-6, 9-18)
bool refused(bool call) {
    const Bus& b = t.bus();
    const uint32_t f = b.failAt;
    const bool descriptor = f >= DESCRIPTOR && f < DESCRIPTOR + 32;
    if (f == STATUS || (call ? f == CAL || f == IAL || descriptor : f == DAL)) return true;
    return b.accessStatus == 0 || b.accessStatus > 7;
}

bool recognized(uint32_t firstByte) {
    const uint32_t opt = firstByte >> 5, type = firstByte & 31;
    return (opt == 0 || opt == 4) && type <= 1;
}

void callm(Model& m, int field) {
    const uint32_t arguments = m.word();
    const uint32_t oldSp = m.a[7];
    const Operand o = m.ea(field, 4);
    const uint32_t descriptor = o.addr;
    const uint32_t first = m.read(descriptor, 1, o.space), opt = first >> 5;
    const bool levels = (first & 31) == 1;
    const uint32_t entry = m.m.read(descriptor + 4, 4), data = m.m.read(descriptor + 8, 4);
    if (!recognized(first) || (levels && refused(true))) {
        // Nothing is changed (UM 9-19), and nothing is written before the frame of the exception
        m.mayRead(descriptor + 1, 15, o.space);
        m.mayRead(entry, 2, 2);
        // The right to read the stack is verified before the hardware is asked
        const bool verified = recognized(first) && t.bus().failAt != CAL;
        if (verified) m.read(oldSp, 1);
        m.mayRead(oldSp + verified, 3);
        if (!verified) m.mayRead(oldSp + 3, 1);
        m.exception(14, 0);
        return;
    }
    if (levels) m.read(descriptor + 1, 1, o.space);
    else m.mayRead(descriptor + 1, 1, o.space);
    m.mayRead(descriptor + 2, 2, o.space);
    m.touch(descriptor + 4, 8, false, m.fc(o.space));
    const bool copy = levels && t.bus().accessStatus >= 4 && opt == 0;
    if (levels) {
        // The value of this first read may also serve as the first argument to copy
        if (copy && arguments) m.mayRead(oldSp, 1);
        else m.read(oldSp, 1);
        m.mayRead(oldSp + 1, 3);
    }
    const uint32_t word = m.read(entry, 2, 2);
    uint32_t sp = oldSp;
    if (levels && t.bus().accessStatus >= 4) {
        sp = m.read(descriptor + 12, 4, o.space);
        if (copy) {
            sp -= arguments;
            for (uint32_t i = 0; i < arguments; i++) m.write(sp + i, 1, m.read(oldSp + i, 1));
        }
    }
    uint32_t& reg = word & 0x8000 ? m.a[word >> 12 & 7] : m.d[word >> 12 & 7];
    sp -= 24;
    m.write(sp, 1, first);
    if (levels) m.write(sp + 1, 1, t.bus().currentLevel);
    else m.writeAny(sp + 1, 1);
    m.write(sp + 2, 2, m.sr & 31);
    m.write(sp + 4, 2, arguments);
    m.writeAny(sp + 6, 2);
    m.write(sp + 8, 4, descriptor);
    m.write(sp + 12, 4, m.pc);
    m.write(sp + 16, 4, reg);
    if (levels || opt == 4) m.write(sp + 20, 4, oldSp);
    else m.writeAny(sp + 20, 4);
    reg = data;
    m.a[7] = sp; // also if the entry word names A7 (UM 9-17)
    m.pc = entry + 2;
}

void rtm(Model& m, int field) {
    const uint32_t frame = m.a[7];
    const uint32_t first = m.read(frame, 1);
    const bool levels = (first & 31) == 1;
    if (!recognized(first) || (levels && refused(false))) {
        if (recognized(first)) { // all that 9.8.2 names is read before the hardware is asked
            m.read(frame + 1, 1);
            m.mayRead(frame + 2, 1);
            m.read(frame + 3, 1);
            m.mayRead(frame + 4, 8);
            m.touch(frame + 12, 12, false, m.fc(1));
        } else {
            m.mayRead(frame + 1, 23);
        }
        m.exception(14, 0);
        return;
    }
    if (levels) m.read(frame + 1, 1);
    else m.mayRead(frame + 1, 1);
    m.mayRead(frame + 2, 1);
    m.setFlags(31, (int)m.read(frame + 3, 1));
    m.mayRead(frame + 4, 1);
    const uint32_t arguments = m.read(frame + 5, 1);
    m.mayRead(frame + 6, 6);
    m.pc = m.read(frame + 12, 4);
    const uint32_t data = m.read(frame + 16, 4);
    uint32_t sp = frame + 24;
    if (levels) sp = m.read(frame + 20, 4);
    else m.mayRead(frame + 20, 4);
    (field & 8 ? m.a : m.d)[field & 7] = data;
    m.a[7] = sp + arguments; // also if the register is A7 (PRM 4-167)
}

// Data for the test here would change the program or the vectors
bool inTheWay(uint32_t a, uint32_t size) {
    return a - (CODE - size) < size + 64 || a - (HANDLERS - size) < size + 0x400 || a - (VECTORS - size) < size + 0x400;
}

uint32_t randomPc() { // even, and not where the program is
    uint32_t a;
    do a = t.random().next() & ~1u;
    while (reserved(a));
    return a;
}

// The calls in CPU space: the value and the address of each, and their order as far as UM 9-19 and 9-20 give it
void checkCalls(const char* name, bool call, bool levels, uint32_t descriptor, int fc, uint32_t level) {
    Bus& b = t.bus();
    const uint32_t descriptorRegister = DESCRIPTOR + 4 * (uint32_t)fc;
    // Read before the hardware is asked. CALLM: the byte at the stack pointer, after the current access level. RTM: the
    // access level, the CCR, the PC, the saved data area pointer and the saved stack pointer in the frame
    const uint32_t before = call ? 1 : 0xfff00a;
    int cal = -1, status = -1, access = -1, address = -1, others = 0, early = 0;
    for (int i = 0; i < b.callCount; i++) {
        const Bus::Call& c = b.calls[i];
        if (c.size < 1 || c.size > 4) continue; // Tester has counted a failure
        const uint32_t top = c.value >> (8 * (c.size - 1)) & 0xff;
        if (c.write && (c.watched & before) != before) early++;
        if (c.addr == STATUS && !c.write && status < 0) status = i;
        else if (call && c.addr == CAL && !c.write && cal < 0) cal = i;
        else if (c.addr == (call ? IAL : DAL) && c.write && top == level && access < 0) access = i;
        else if (call && c.addr == descriptorRegister && c.write && c.size == 4 && c.value == descriptor && address < 0)
            address = i;
        else others++;
    }
    t.expect(others == 0, name, "other calls in CPU space, or wrong values");
    if (!levels) {
        t.expect(b.callCount == 0, name, "no calls in CPU space for type $00");
        return;
    }
    const int last = b.callCount - 1, all = call ? 4 : 2;
    if (b.failAt) t.expect(last >= 0 && b.calls[last < 0 ? 0 : last].addr == b.failAt, name, "no call after a failure");
    if (!b.failAt || b.failAt == STATUS) {
        t.expect(b.callCount == all, name, "all calls in CPU space");
        t.expect(status == last, name, "the access status comes last");
    } else {
        t.expect(status < 0, name, "no access status before a call that fails");
    }
    t.expect(early == 0, name, "the stack is read before the hardware is asked");
    if (call) t.expect(cal == 0, name, "the current access level comes first");
}

struct Hardware {
    uint8_t status;
    uint32_t failAt;
    Bus::Answer answer;
};

void setHardware(const Hardware& h, uint8_t level) {
    Bus& b = t.bus();
    b.accessLevels = true;
    b.currentLevel = level;
    b.accessStatus = h.status;
    b.failAt = h.failAt;
    b.answer = h.answer;
}

const int A0_INDIRECT = 020, PC_DISPLACEMENT = 072;

const int A7_INDIRECT = 027;

// One CALLM. `field`: one of these three, or -1 for a random mode. False if the case was left out
bool runCallm(uint32_t seed, int field, uint32_t first, uint32_t arguments, int reg, const Hardware& hardware) {
    Random rnd(seed ^ 0x43000000);
    Code c;
    c.add(0).add(arguments);
    if (field < 0) field = randomEa(c, rnd, CONTROL, 4);
    else if (field == PC_DISPLACEMENT) c.add(0x8000 | rnd.below(0x7000)); // below the program
    c.w[0] = (uint16_t)(0x06c0 | field);
    t.prepare(c, seed);
    // Where is the descriptor?
    static Model probe;
    probe = t.m;
    probe.count = 0;
    probe.pc += 4;
    const Operand o = probe.ea(field, 4);
    // Neither in the program nor in the stack (frame and arguments): the same byte would be read for two reasons
    // A descriptor at (A7) is the one exception: the bytes of the stack that CALLM reads are then the descriptor's too
    if (inTheWay(o.addr, 16) || (field != A7_INDIRECT && o.addr - (t.m.a[7] - 0x200) < 0x400)) return false;
    const uint32_t entry = randomPc(), level = rnd.below(256), current = rnd.below(256);
    t.m.m.write(o.addr, 1, first);
    t.m.m.write(o.addr + 1, 1, level);
    t.m.m.write(o.addr + 2, 2, 0);
    t.m.m.write(o.addr + 4, 4, entry);
    t.m.m.write(o.addr + 8, 4, rnd.value());
    t.m.m.write(o.addr + 12, 4, rnd.next());
    t.m.m.write(entry, 2, (uint32_t)(reg < 0 ? (int)rnd.below(16) : reg) << 12);
    const int fc = t.m.fc(o.space);
    t.bus().watch = t.m.a[7];
    t.bus().watchFc = t.m.fc(1);
    t.bus().watchFrom = 1;
    setHardware(hardware, (uint8_t)current);
    if (!t.run("CALLM", [&](Model& m) { callm(m, field); })) return false;
    checkCalls("CALLM", true, recognized(first) && (first & 31) == 1, o.addr, fc, level);
    return true;
}

bool runRtm(uint32_t seed, int reg, uint32_t first, uint32_t arguments, const Hardware& hardware) {
    Random rnd(seed ^ 0x43800000);
    Code c;
    c.add(0x06c0 | (uint32_t)reg);
    t.prepare(c, seed);
    const uint32_t frame = t.m.a[7], level = rnd.below(256), flags = rnd.below(32);
    if (inTheWay(frame, 24)) return false;
    t.m.m.write(frame, 1, first);
    t.m.m.write(frame + 1, 1, level);
    t.m.m.write(frame + 2, 2, flags);
    t.m.m.write(frame + 4, 2, arguments);
    t.m.m.write(frame + 8, 4, rnd.next());
    t.m.m.write(frame + 12, 4, randomPc());
    t.m.m.write(frame + 16, 4, rnd.value());
    t.m.m.write(frame + 20, 4, rnd.next());
    t.bus().watch = frame;
    t.bus().watchFc = t.m.fc(1);
    t.bus().watchFrom = 0;
    setHardware(hardware, 0);
    if (!t.run("RTM", [&](Model& m) { rtm(m, reg); })) return false;
    checkCalls("RTM", false, recognized(first) && (first & 31) == 1, 0, 0, level);
    return true;
}

// Runs the case with other random values until one is not left out
template <class F> void always(const char* name, uint32_t& seed, F one) {
    for (int i = 0; i < 20; i++)
        if (one(seed++)) return;
    t.expect(false, name, "every case has run");
}

const Hardware GRANTED = {1, 0, Bus::REFUSE};

// All 256 values of the option and the type
void testOptionsAndTypes() {
    uint32_t seed = 1;
    for (uint32_t first = 0; first < 256; first++) {
        for (int i = 0; i < 4; i++) {
            always("CALLM", seed, [&](uint32_t s) { return runCallm(s, -1, first, s % 256, -1, GRANTED); });
            always("RTM", seed, [&](uint32_t s) { return runRtm(s, (int)(s % 16), first, s % 256, GRANTED); });
        }
    }
}

// Every register as the one for the data area, and every number of arguments, but not each with each; both options and
// both types
void testRegistersAndArguments() {
    static const uint32_t firsts[] = {0x00, 0x80, 0x01, 0x81};
    uint32_t seed = 10000;
    for (uint32_t first : firsts) {
        for (uint32_t n = 0; n < 256; n++) {
            const Hardware h = {(uint8_t)(n % 7 + 1), 0, Bus::REFUSE};
            always("CALLM", seed, [&](uint32_t s) { return runCallm(s, -1, first, n, (int)(n % 16), h); });
            always("RTM", seed, [&](uint32_t s) { return runRtm(s, (int)(n % 16), first, n, h); });
        }
    }
}

// Every access status, and each access in CPU space without an answer or with a bus error: a format error (UM 9-18)
void testAccessLevels() {
    uint32_t seed = 20000;
    for (uint32_t opt = 0; opt < 2; opt++) {
        const uint32_t first = opt << 7 | 1;
        for (int status = 0; status < 256; status++) {
            const Hardware h = {(uint8_t)status, 0, Bus::REFUSE};
            for (int i = 0; i < (status < 9 ? 20 : 1); i++) {
                always("CALLM", seed, [&](uint32_t s) { return runCallm(s, -1, first, s % 8, -1, h); });
                always("RTM", seed, [&](uint32_t s) { return runRtm(s, (int)(s % 16), first, s % 8, h); });
            }
        }
        for (int k = 0; k < 2 * 20; k++) {
            const Bus::Answer answer = k & 1 ? Bus::BUS_ERROR : Bus::REFUSE;
            const uint8_t status = (uint8_t)(k % 7 + 1);
            static const uint32_t callRegisters[] = {CAL, IAL, STATUS}, returnRegisters[] = {DAL, STATUS};
            for (uint32_t at : callRegisters) {
                const Hardware h = {status, at, answer};
                always("CALLM", seed, [&](uint32_t s) { return runCallm(s, -1, first, 4, -1, h); });
            }
            for (uint32_t at : returnRegisters) {
                const Hardware h = {status, at, answer};
                always("RTM", seed, [&](uint32_t s) { return runRtm(s, k % 16, first, 4, h); });
            }
            // The descriptor address: CALLM (A0) and (d16,PC), whose function code depends on the mode of the processor
            for (int pc = 0; pc < 2; pc++) {
                always("CALLM", seed, [&](uint32_t s) {
                    Code c;
                    c.add(0);
                    t.prepare(c, s); // the SR of this seed
                    const Hardware h = {status, DESCRIPTOR + 4 * (uint32_t)t.m.fc(pc ? 2 : 1), answer};
                    return runCallm(s, pc ? PC_DISPLACEMENT : A0_INDIRECT, first, 4, -1, h);
                });
            }
        }
    }
}

// CALLM (A7): the descriptor at the stack pointer, where CALLM also reads to verify the caller's right to read the
// stack (UM 9.7). Both types and options, with and without arguments
void testDescriptorOnStack() {
    static const uint32_t firsts[] = {0x00, 0x80, 0x01, 0x81};
    uint32_t seed = 40000;
    for (uint32_t first : firsts) {
        for (uint32_t n = 0; n < 8; n++) {
            const Hardware h = {(uint8_t)(n % 7 + 1), 0, Bus::REFUSE};
            always("CALLM (A7)", seed, [&](uint32_t s) { return runCallm(s, A7_INDIRECT, first, n, -1, h); });
        }
    }
}

void testRandom() {
    for (uint32_t seed = 100000; seed < 130000; seed++) {
        Random rnd(seed);
        const uint32_t opt = rnd.below(2), type = rnd.below(2), arguments = rnd.below(rnd.chance(8) ? 256 : 9);
        const Hardware h = {(uint8_t)rnd.below(8), 0, Bus::REFUSE};
        const int reg = (int)rnd.below(16);
        const bool call = rnd.chance(2);
        uint32_t s = seed * 16;
        always(call ? "CALLM" : "RTM", s, [&](uint32_t k) {
            return call ? runCallm(k, -1, opt << 7 | type, arguments, -1, h)
                        : runRtm(k, reg, opt << 7 | type, arguments, h);
        });
    }
}

// (An)+, -(An) and # are no modes of CALLM
void testIllegal() {
    t.bus().accessLevels = false;
    for (uint32_t field = 0x18; field < 0x40; field++) {
        const uint32_t mode = field >> 3;
        if (mode != 3 && mode != 4 && field < 0x3c) continue;
        Code c;
        c.add(0x06c0 | field).add(0);
        for (uint32_t s = 0; s < 4; s++) {
            t.prepare(c, 200000 + field * 8 + s);
            t.run("no CALLM", [](Model& m) { m.exception(4, 0); });
        }
    }
}

// The MC68EC020 has both instructions too; the MC68000 has none. All addresses fit in 24 bits. CALLM (A0) with two
// bytes of arguments, then RTM D3 back
void testModels() {
    const uint32_t descriptor = 0x00600000, module = 0x00610000, stack = 0x00500000;
    static const m68k::Model models[] = {m68k::Model::M68000, m68k::Model::M68EC020};
    for (m68k::Model model : models) {
        Bus bus;
        Cpu cpu(&bus);
        bus.cpu = &cpu;
        bus.m.clear(1);
        t.expect(cpu.setModel(model), "CALLM", "setModel()");
        bus.m.write(CODE, 4, 0x06d00002);
        bus.m.write(CODE + 4, 2, 0x4e71);
        bus.m.write(descriptor, 4, 0);
        bus.m.write(descriptor + 4, 4, module);
        bus.m.write(descriptor + 8, 4, 0x12345678);
        bus.m.write(module, 4, 0x300006c3); // D3; RTM D3
        bus.m.write(module + 4, 2, 0x4e71);
        bus.m.write(4 * 4, 4, handler(4));
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        r.sr = 0x2015;
        r.ssp = stack;
        r.pc = CODE;
        r.a[0] = descriptor;
        r.d[3] = 0x9abcdef0;
        r.prefetch[0] = 0x06d0;
        r.prefetch[1] = 0x0002;
        cpu.setRegisters(r);
        cpu.step();
        cpu.getRegisters(r);
        if (model == m68k::Model::M68000) {
            t.expect(r.pc == handler(4), "CALLM", "illegal on the MC68000");
            bus.m.write(CODE, 4, 0x06c34e71);
            r.pc = CODE;
            r.prefetch[0] = 0x06c3;
            r.prefetch[1] = 0x4e71;
            cpu.setRegisters(r);
            cpu.step();
            cpu.getRegisters(r);
            t.expect(r.pc == handler(4), "RTM", "illegal on the MC68000");
            continue;
        }
        t.expect(r.pc == module + 2 && r.d[3] == 0x12345678 && r.ssp == stack - 24, "CALLM", "on the MC68EC020");
        r.sr = 0x2000;
        cpu.setRegisters(r);
        cpu.step();
        cpu.getRegisters(r);
        t.expect(r.pc == CODE + 4 && r.d[3] == 0x9abcdef0 && r.sr == 0x2015, "RTM", "on the MC68EC020");
        t.expect(r.ssp == stack + 2, "RTM", "removes the arguments");
    }
}

// A format error of CALLM or RTM with T1 set is traced, as that of RTE: it is part of the instruction (UM Table 6-4,
// group 2), and the trace frame goes below its frame
void testTrace() {
    const uint32_t descriptor = 0x00600000, stack = 0x00500000;
    // T1 T0 = 10 and 01: the format error is traced in both (README, CALLM and RTM: "with T1 T0 = 10 and with 01 (a
    // trap that is taken)"), in the same step (README, step(): "With T set it also takes the trace exception that
    // follows the instruction")
    for (int k = 0; k < 4; k++) {
        const int call = k & 1;
        const uint16_t sr = k < 2 ? 0xa700 : 0x6700;
        char name[64];
        snprintf(name, sizeof name, "%s, traced format error, T%d", call ? "CALLM" : "RTM", k < 2 ? 1 : 0);
        Bus bus; // no access level hardware: every access in CPU space gets no answer
        Cpu cpu(&bus);
        bus.cpu = &cpu;
        bus.m.clear(1);
        t.expect(cpu.setModel(m68k::Model::M68020), name, "setModel()");
        bus.m.write(CODE, 4, call ? 0x06d00002 : 0x06c34e71); // CALLM #2,(A0) / RTM D3; NOP
        bus.m.write(CODE + 4, 2, 0x4e71);
        bus.m.write(descriptor, 4, 0x01000000); // type $01
        bus.m.write(stack, 4, 0x01000000);      // RTM: a frame of type $01
        bus.m.write(VECTORS + 4 * 9, 4, handler(9));
        bus.m.write(VECTORS + 4 * 14, 4, handler(14));
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        r.sr = sr;
        r.ssp = stack;
        r.pc = CODE;
        r.a[0] = descriptor;
        r.prefetch[0] = (uint16_t)bus.m.read(CODE, 2);
        r.prefetch[1] = (uint16_t)bus.m.read(CODE + 2, 2);
        cpu.setRegisters(r);
        m68k::ControlRegisters cr;
        cpu.getControlRegisters(cr);
        cr.vbr = VECTORS;
        t.expect(cpu.setControlRegisters(cr), name, "setControlRegisters()");
        cpu.step();
        cpu.getRegisters(r);
        const uint32_t format = stack - 8, trace = format - 12;
        t.expect(r.pc == handler(9), name, "the trace handler runs");
        t.expect(r.ssp == trace, name, "two frames");
        t.expect(bus.m.read(format, 2) == sr && bus.m.read(format + 2, 4) == CODE &&
                     bus.m.read(format + 6, 2) == 14 * 4,
                 name, "format error frame: SR, the address of the instruction, format $0");
        t.expect(bus.m.read(trace, 2) == 0x2700 && bus.m.read(trace + 2, 4) == handler(14) &&
                     bus.m.read(trace + 6, 2) == (0x2000 | 9 * 4),
                 name, "trace frame below it: the format error handler, format $2");
    }
}

} // namespace

int main() {
    testOptionsAndTypes();
    testRegistersAndArguments();
    testAccessLevels();
    testDescriptorOnStack();
    testRandom();
    testIllegal();
    testModels();
    testTrace();
    return t.finish("m68020 module_test");
}
