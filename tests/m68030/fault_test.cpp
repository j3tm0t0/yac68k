// Bus and address errors of the MC68030, single cases: what the frames hold, which faults halt the processor, what RTE
// checks, faults of the MMU, and what a handler may change. continuation_test.cpp fails each cycle of many programs.
//
// Sources: UM30 8-7 to 8-9 (bus and address errors), 8-25 to 8-34 (RTE, special status word, frames), 7-82 to 7-88 and
// 7-94 (bus errors, bursts, double bus fault), 12-38 (double bus fault up to the first instruction of the handler),
// 9-14 to 9-19 (MMU faults), 9-82 to 9-85 (paging handler), and the README for the Bus.
// Choices of yac68k (issues #16 and #40) are marked as such.
#include <string>

#include "fault_machine.h"

using namespace fault030;

namespace {

Machine* machine;
Machine* clean;
const Config kPlain = {"", m68k::Model::M68030, false, false, false, false};
const Config kMmu = {"", m68k::Model::M68030, true, false, false, false};
const Config kCold = {"", m68k::Model::M68030, true, true, false, false};

template <size_t N> void putCode(Machine& m, uint32_t a, const uint16_t (&code)[N]) {
    for (size_t i = 0; i < N; i++) m.mem.put(a + 2 * (uint32_t)i, 2, code[i]);
}
m68k::Registers initial(const Machine& m, bool super = true) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x01020304u * (uint32_t)(i + 1);
    for (int i = 0; i < 7; i++) r.a[i] = m.base() + D32 + 0x100 * (uint32_t)(i + 1);
    r.ssp = m.base() + SUPER_STACK;
    r.usp = m.base() + USER_STACK;
    r.sr = super ? 0x2700 : 0;
    r.pc = m.base() + CODE;
    return r;
}
// From the bus error handler back to the program, and to its end
bool finish(const char* name, Machine& m, uint32_t end) {
    m.cpu.step();
    return check(name, "end of the program", m.run(end), Machine::END);
}

// ---- The frame, literally ----

// The example of issue #140: logical $40801234 is physical $00222234. The Bus reports the physical address, and the
// frame has the logical one
void testLogicalAddress() {
    const char* name = "logical address";
    Machine& m = *machine;
    m.setup(kMmu);
    m.mem.wide = true;
    for (int write = 0; write < 2; write++) {
        m.mem.restore();
        m.mem.put(CODE, 2, write ? 0x2080 : 0x2010); // MOVE.L D0,(A0); MOVE.L (A0),D0
        m.mem.put(PTES + 4, 4, (PHY + 0x22000) | 1);
        m.mem.put(0x22234, 4, 0xcafebabe);
        m68k::Registers r = initial(m, false);
        r.a[0] = 0x40801234;
        m.start(r);
        m.mem.failFrom = 0x22234;
        m.mem.failBytes = 4;
        m.mem.failTimes = 1;
        if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) continue;
        const uint32_t frame = m.ssp();
        if (!checkFormat(name, m, frame)) continue;
        check(name, "data fault address", m.longWord(frame + FAULT), 0x40801234);
        // DF, a long word, user data
        check(name, "special status word", m.word(frame + SSW) & 0x01f7, write ? 0x0101 : 0x0141);
        check(name, "stacked SR", m.word(frame), 0);
        if (write) check(name, "data output buffer", m.longWord(frame + DOB), 0x01020304);
        if (!finish(name, m, CODE + 2)) continue;
        if (write) check(name, "memory", m.longWord(0x22234), 0x01020304);
        else check(name, "D0", m.registers().d[0], 0xcafebabe);
    }
    m.mem.wide = false;
}

// Operands of several cycles: SIZE has the bytes that are left (UM30 table 7-2, 7-83, 8-29)
void testSizes() {
    const struct {
        uint32_t area;
        uint32_t address;
        int fail; // this byte's cycle fails
        uint32_t fault;
        int size;
    } cases[] = {
        {D32, 1, 0, 1, 4}, {D32, 1, 3, 4, 1}, {D32, 2, 2, 4, 2}, {D32, 3, 1, 4, 3}, {D16, 0, 2, 2, 2},
        {D16, 1, 0, 1, 4}, {D16, 1, 1, 2, 3}, {D16, 1, 3, 4, 1}, {D8, 0, 0, 0, 4},  {D8, 0, 1, 1, 3},
        {D8, 0, 2, 2, 2},  {D8, 0, 3, 3, 1},
    };
    Machine& m = *machine;
    m.setup(kPlain);
    for (const auto& c : cases)
        for (int write = 0; write < 2; write++) {
            char name[80];
            snprintf(name, sizeof name, "%s of a long word at %lx, byte %d fails", write ? "write" : "read",
                     (unsigned long)(c.area + c.address), c.fail);
            m.mem.restore();
            m.mem.put(CODE, 2, write ? 0x2080 : 0x2010);
            m68k::Registers r = initial(m);
            r.a[0] = m.base() + c.area + c.address;
            m.start(r);
            m.mem.failFrom = c.area + c.address + (uint32_t)c.fail;
            m.mem.failBytes = 1;
            m.mem.failTimes = 1;
            if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) continue;
            const uint32_t frame = m.ssp();
            // A cycle of two calls (a byte, then a word): the second part may be reported as such (README)
            checkDataFrame(name, m, frame, c.area + c.fault, c.size, write != 0, 5, false);
            if (write)
                check(name, "data output buffer", m.longWord(frame + DOB) & (0xffffffffu >> (32 - 8 * c.size)),
                      0x01020304u & (0xffffffffu >> (32 - 8 * c.size)));
        }
}

// The frame goes to the stack that M selects (UM30 8-7: the active supervisor stack), and M stays set
void testMasterStack() {
    const char* name = "master stack";
    Machine& m = *machine;
    m.setup(kPlain);
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    m68k::Registers r = initial(m);
    r.sr = 0x3700;
    m.start(r);
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.msp = m.base() + MASTER_STACK;
    c.isp = m.base() + SUPER_STACK;
    check(name, "setControlRegisters()", m.cpu.setControlRegisters(c), true);
    m.mem.failAt = 0;
    if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return;
    const uint32_t frame = MASTER_STACK - 92;
    check(name, "MSP", m.ssp(), frame);
    check(name, "S and M in the handler", m.registers().sr & 0x3000, 0x3000);
    check(name, "format and vector offset", m.word(frame + FORMAT), 0xb008);
    check(name, "stacked SR", m.word(frame), 0x3700);
    if (finish(name, m, CODE + 2)) check(name, "MSP at the end", m.ssp(), MASTER_STACK);
}

// MOVES to CPU space that nothing answers: function code 7 and the address as it is, with the MMU on as well
void testCpuSpace() {
    const char* name = "MOVES in CPU space";
    Machine& m = *machine;
    m.setup(kMmu);
    m.mem.restore();
    const uint16_t code[] = {0x0e50, 0x0000}; // MOVES.W (A0),D0
    putCode(m, CODE, code);
    m68k::Registers r = initial(m);
    r.a[0] = 0x00012344;
    m.start(r);
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.sfc = 7;
    check(name, "setControlRegisters()", m.cpu.setControlRegisters(c), true);
    if (!check(name, "stopped", m.run(CODE + 4), Machine::FAULTED)) return;
    const uint32_t frame = m.ssp();
    if (!checkFormat(name, m, frame)) return;
    check(name, "special status word", m.word(frame + SSW) & 0x01f7, 0x0167); // DF, read, a word, FC 7
    check(name, "data fault address", m.longWord(frame + FAULT), 0x00012344);
    m.mem.put(frame + DIB, 4, 0x0000beef);
    m.mem.put(frame + SSW, 2, m.word(frame + SSW) & ~(uint32_t)DF);
    if (finish(name, m, CODE + 4)) check(name, "D0", m.registers().d[0], 0x0102beef);
}

// ---- What the handler supplies ----

// DF cleared: the data input buffer is the operand, right-justified, whatever the memory holds (UM30 8-30)
void testInputBuffer() {
    const struct {
        const char* name;
        uint16_t op;
        uint32_t buffer, d1;
    } cases[] = {
        {"MOVE.B (A0),D1, input buffer", 0x1210, 0x000000a5, 0x020406a5},
        {"MOVE.W (A0),D1, input buffer", 0x3210, 0x0000a55a, 0x0204a55a},
        {"MOVE.L (A0),D1, input buffer", 0x2210, 0xa55a1234, 0xa55a1234},
        {"ADD.L (A0),D1, input buffer", 0xd290, 0x00000001, 0x02040609},
    };
    Machine& m = *machine;
    m.setup(kPlain);
    for (const auto& c : cases) {
        m.mem.restore();
        m.mem.put(CODE, 2, c.op);
        m.start(initial(m));
        m.mem.failFrom = D32 + 0x100;
        m.mem.failBytes = 4;
        m.mem.failTimes = -1; // always: RTE must not read it again
        if (!check(c.name, "stopped", m.run(CODE + 2), Machine::FAULTED)) continue;
        const uint32_t frame = m.ssp();
        if (!checkFormat(c.name, m, frame)) continue;
        m.mem.put(frame + DIB, 4, c.buffer);
        m.mem.put(frame + SSW, 2, m.word(frame + SSW) & ~(uint32_t)DF);
        if (finish(c.name, m, CODE + 2)) check(c.name, "D1", m.registers().d[1], c.d1);
    }
}

// RC and RB cleared: the stage images are the instruction words (UM30 8-28, 8-29). The words' memory fails always, and
// the handler gives others: the CPU has to run them, and never reads the memory after the RTE without a new fault
void testStageImages() {
    const char* name = "MOVE.L #,D0, words from the handler";
    Machine& m = *machine;
    m.setup(kPlain);
    m.mem.restore();
    const uint16_t branch[] = {0x6000, 0x0040}; // BRA to CODE + $42
    putCode(m, CODE, branch);
    const uint16_t code[] = {0x203c, 0x1234, 0x5678};
    putCode(m, CODE + 0x42, code); // the data is the long word at CODE + $44
    m.start(initial(m));
    m.mem.failFrom = CODE + 0x44;
    m.mem.failBytes = 4;
    m.mem.failTimes = -1;
    int faults = 0;
    Machine::Stop stop;
    while ((stop = m.run(CODE + 0x48)) == Machine::FAULTED && faults++ < 4) {
        const uint32_t frame = m.ssp();
        if (!checkFetchFrame(name, m, frame, CODE + 0x44, 4)) return;
        uint32_t ssw = m.word(frame + SSW);
        for (int b = 0; b < 2; b++) {
            if (!(ssw & (b ? RB : RC))) continue;
            const uint32_t a = m.stageAddress(frame, b != 0);
            const uint32_t word = a == CODE + 0x44 ? 0x1111 : a == CODE + 0x46 ? 0x2222 : m.word(a);
            m.mem.put(frame + (b ? STAGE_B : STAGE_C), 2, word);
            ssw &= ~(uint32_t)(b ? RB : RC);
        }
        m.mem.put(frame + SSW, 2, ssw);
        m.cpu.step();
    }
    check(name, "end of the program", stop, Machine::END);
    expect(name, "no bus error", faults > 0);
    check(name, "D0", m.registers().d[0], 0x11112222);
}

// A handler may have bus errors of its own (UM30 7-94: no double bus fault)
void testNested() {
    const char* name = "bus error in the handler";
    Machine& m = *machine;
    m.setup(kPlain);
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    const uint32_t other = m.base() + D32 + 0x700;
    const uint16_t code[] = {0x2e39, (uint16_t)(other >> 16), (uint16_t)other, RTE}; // MOVE.L other,D7
    putCode(m, handler(BUS_ERROR), code);
    m.start(initial(m));
    m.mem.failAt = 0;
    if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return;
    const uint32_t frame = m.ssp();
    m.mem.failFrom = D32 + 0x700;
    m.mem.failBytes = 4;
    m.mem.failTimes = 1;
    m.cpu.step();
    check(name, "PC, second fault", m.pc(), handler(BUS_ERROR));
    check(name, "SSP, second fault", m.ssp(), frame - 92);
    for (int i = 0; i < 12 && !m.cpu.halted() && m.pc() != CODE + 2; i++) m.cpu.step();
    check(name, "PC at the end", m.pc(), CODE + 2);
    check(name, "D0", m.registers().d[0], m.longWord(D32 + 0x100));
    check(name, "D7", m.registers().d[7], m.longWord(D32 + 0x700));
    check(name, "SSP at the end", m.ssp(), SUPER_STACK);
}

// The bus lock ends with the bus error of a read-modify-write, and RTE takes it again (README)
void testLock() {
    const char* name = "TAS, lock";
    Machine& m = *machine;
    m.setup(kPlain);
    for (int n = 0; n < 2; n++) {
        m.mem.restore();
        m.mem.put(CODE, 2, 0x4ad0);
        m.mem.put(D32 + 0x100, 1, 0x05);
        m.start(initial(m));
        m.mem.failFrom = D32 + 0x100;
        m.mem.failBytes = 1;
        m.mem.failTimes = 1;
        m.mem.failKind = n ? 'w' : 'r';
        if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) continue;
        expect(name, "locked in the handler", !m.mem.locked);
        for (const Call& c : m.mem.log)
            if (c.write && c.addr != D32 + 0x100) expect(name, "the frame is written with the bus locked", !c.lock);
        const uint32_t frame = m.ssp();
        checkDataFrame(name, m, frame, D32 + 0x100, 1, n != 0, 5, true);
        const size_t from = m.mem.log.size();
        if (!finish(name, m, CODE + 2)) continue;
        int cycles = 0;
        for (size_t i = from; i < m.mem.log.size(); i++)
            if (m.mem.log[i].addr == D32 + 0x100) cycles += m.mem.log[i].lock;
        check(name, "locked cycles after the RTE", (unsigned long)cycles, 2);
        check(name, "memory", m.mem.get(D32 + 0x100, 1), 0x85);
        check(name, "condition codes", m.registers().sr & 15, 0);
        expect(name, "locked at the end", !m.mem.locked);
    }
}

// ---- Instruction fetches ----

// The memory after a jump always fails. The words there are fetched but never used: no exception (UM30 7-82, 8-7)
void testSkippedFetch() {
    const struct {
        const char* name;
        uint16_t op;
        int before; // where the instruction is before the failing long word
    } cases[] = {
        {"JMP (A0) before memory that fails", 0x4ed0, 2},  {"JSR (A0) before memory that fails", 0x4e90, 2},
        {"BRA.B before memory that fails", 0x60de, 2},     {"RTS before memory that fails", 0x4e75, 2},
        {"JMP (A0), 2 words before memory that fails", 0x4ed0, 4},
    };
    Machine& m = *machine;
    m.setup(kPlain);
    for (const auto& c : cases) {
        m.mem.restore();
        const uint32_t edge = CODE + 0x100, target = edge - 0x22;
        m.mem.put(edge - (uint32_t)c.before, 2, c.op);
        m68k::Registers r = initial(m);
        r.a[0] = m.base() + target;
        r.pc = m.base() + edge - (uint32_t)c.before;
        r.ssp -= 4;
        m.mem.put(SUPER_STACK - 4, 4, r.a[0]);
        m.start(r);
        m.mem.failFrom = edge;
        m.mem.failBytes = 0x10;
        m.mem.failTimes = -1;
        check(c.name, "stopped", m.run(target), Machine::END);
        check(c.name, "stopped, 4 instructions later", m.run(target + 8), Machine::END);
    }
}

// The word is used after all: when the program goes on into the memory that failed. The handler finds it
void testRunInto() {
    Machine& m = *machine;
    m.setup(kPlain);
    for (int n = 0; n < 4; n++) {
        char name[60];
        snprintf(name, sizeof name, "%d NOPs, then memory that fails once", n);
        m.mem.restore();
        const uint32_t edge = CODE + 0x100;
        m68k::Registers r = initial(m);
        // The first two words come with setRegisters()
        r.pc = m.base() + edge - 2 * (uint32_t)n - 4;
        m.start(r);
        m.mem.failFrom = edge;
        m.mem.failBytes = 4;
        m.mem.failTimes = 1;
        if (!check(name, "stopped", m.run(edge + 0x10), Machine::FAULTED)) continue;
        checkFetchFrame(name, m, m.ssp(), edge, 4);
        const uint32_t pc = m.offset(m.longWord(m.ssp() + 2));
        expect(name, "stacked PC: more than one instruction away", pc >= edge - 2 && pc <= edge);
        if (finish(name, m, edge + 0x10)) check(name, "SSP", m.ssp(), SUPER_STACK);
    }
}

// Data and the next instruction words fail together (UM30 8-29: "may be pending simultaneously"). However many
// exceptions that gives, each frame names only what failed, and the program ends as without the faults
void testBoth() {
    const uint16_t ops[] = {0x2010, 0x2080, 0xd190}; // MOVE.L (A0),D0; MOVE.L D0,(A0); ADD.L D0,(A0)
    Machine& m = *machine;
    m.setup(kPlain);
    for (uint16_t op : ops)
        for (uint32_t at = 0; at < 4; at += 2)
            for (int software = 0; software < 2; software++) {
                char name[80];
                snprintf(name, sizeof name, "%04x at %lx, data and prefetch fail%s", op, (unsigned long)(CODE + at),
                         software ? ", completed by the handler" : "");
                m68k::Registers want;
                uint32_t wantMemory = 0;
                for (int faulty = 0; faulty < 2; faulty++) {
                    m.mem.restore();
                    m.mem.put(CODE + at, 2, op);
                    m68k::Registers r = initial(m);
                    r.pc += at;
                    m.start(r);
                    const uint32_t end = CODE + at + 8;
                    if (!faulty) {
                        check(name, "without faults", m.run(end), Machine::END);
                        want = m.registers();
                        wantMemory = m.longWord(D32 + 0x100);
                        continue;
                    }
                    // A0's long word fails once, and the next fetch of the code after the instruction
                    m.mem.failFrom = D32 + 0x100;
                    m.mem.failBytes = 4;
                    m.mem.failTimes = 1;
                    m.mem.failFetch = CODE + 6;
                    int count = 0;
                    Machine::Stop stop;
                    while ((stop = m.run(end)) == Machine::FAULTED && count++ < 4) {
                        const uint32_t frame = m.ssp();
                        if (!checkFormat(name, m, frame)) return;
                        const uint32_t ssw = m.word(frame + SSW);
                        expect(name, "no cause in the special status word", (ssw & (DF | FC | FB)) != 0);
                        if (ssw & DF)
                            check(name, "data fault address", m.longWord(frame + FAULT), m.base() + D32 + 0x100);
                        if (software) {
                            if (ssw & DF) repairData(m, frame);
                            repairStages(m, frame);
                        }
                        m.cpu.step();
                    }
                    if (!check(name, "end of the program", stop, Machine::END)) continue;
                    expect(name, "no exception", count > 0);
                    expect(name, "a failure is left", !m.mem.failTimes && !m.mem.failFetch);
                    const m68k::Registers got = m.registers();
                    for (int i = 0; i < 8; i++) check(name, "Dn", got.d[i], want.d[i]);
                    check(name, "SR", got.sr, want.sr);
                    check(name, "SSP", got.ssp, want.ssp);
                    check(name, "memory", m.longWord(D32 + 0x100), wantMemory);
                }
            }
}

// ---- Address errors (UM30 8-8, 8-27 to 8-30) ----

void testAddressError() {
    const struct {
        const char* name;
        uint16_t code[2];
        bool pushed; // the return address is on the stack before the fetch, or not: not in the manual
    } cases[] = {
        {"JMP to an odd address", {0x4ed0, NOP}, false},
        {"JSR to an odd address", {0x4e90, NOP}, true},
        {"BRA to an odd address", {0x6000, 0x0041}, false},
        {"RTS to an odd address", {0x4e75, NOP}, false},
    };
    for (const Config& c : {kPlain, kCold}) {
        Machine& m = *machine;
        m.setup(c);
        for (const auto& k : cases) {
            m.mem.restore();
            putCode(m, CODE, k.code);
            const uint32_t target = CODE + 0x43;
            m68k::Registers r = initial(m, false);
            r.a[0] = m.base() + target;
            m.mem.put(USER_STACK, 4, r.a[0]);
            m.start(r);
            if (!check(k.name, "stopped", m.run(CODE + 0x60), Machine::OTHER)) continue;
            check(k.name, "PC", m.pc(), handler(ADDRESS_ERROR));
            const uint32_t frame = m.ssp();
            const uint32_t format = m.word(frame + FORMAT);
            if (!expect(k.name, "the frame is neither $A nor $B", format >> 12 == 0xa || format >> 12 == 0xb)) continue;
            check(k.name, "vector offset", format & 0xfff, ADDRESS_ERROR * 4);
            check(k.name, "end of the frame", frame + (uint32_t)frameSize(format), SUPER_STACK);
            // "Either RB and RC are both set, or RC alone", and no fault bits
            check(k.name, "FC, FB, RC and DF", m.word(frame + SSW) & (FC | FB | RC | DF), RC);
            check(k.name, "stacked SR", m.word(frame) & 0xff00, 0);
            if (format >> 12 == 0xa) check(k.name, "stacked PC (table 8-6)", m.longWord(frame + 2), r.a[0]);
            for (const Call& a : m.mem.log)
                if (a.fc == 2) expect(k.name, "a bus cycle at the target", a.addr < CODE + 0x40);
            // RTE cannot correct it (8-31): the same error again
            m.cpu.step();
            if (!check(k.name, "after the RTE", m.run(CODE + 0x60), Machine::OTHER)) continue;
            check(k.name, "PC, second address error", m.pc(), handler(ADDRESS_ERROR));
            check(k.name, "SSP, second address error", m.ssp() + (uint32_t)frameSize(m.word(m.ssp() + FORMAT)),
                  SUPER_STACK);
        }
    }
}

// ---- Double bus faults (UM30 7-94, 8-8, 12-38) ----

void testDoubleFault() {
    Machine& m = *machine;
    m.setup(kPlain);
    const uint16_t ops[] = {0x2010, 0x2080}; // MOVE.L (A0),D0 and MOVE.L D0,(A0)
    for (uint16_t op : ops) {
        size_t calls = 0;
        for (size_t n = 0; n <= calls; n++) { // n = 0: only the first fault
            char name[60];
            snprintf(name, sizeof name, "%04x, double fault, cycle %d of the exception", op, (int)n);
            m.mem.restore();
            m.mem.put(CODE, 2, op);
            m.start(initial(m));
            // The operand is the first or the second call
            m.mem.failFrom = D32 + 0x100;
            m.mem.failBytes = 4;
            m.mem.failTimes = 1;
            size_t first = 0;
            if (!n) {
                if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return;
                while (!m.mem.log[first].failed) first++;
                calls = m.mem.log.size() - first - 1;
                expect(name, "too few cycles", calls >= 9);
                clean->mem.log = m.mem.log; // to know them below
                clean->mem.failAt = (int)first;
                continue;
            }
            first = (size_t)clean->mem.failAt + n;
            const Call& c = clean->mem.log[first];
            // The second fetch of the handler is not needed before its first instruction is executed
            const bool later = c.fetch() && c.addr > handler(BUS_ERROR);
            m.mem.failAt = (int)first;
            m.cpu.step();
            if (!later && !m.cpu.halted() && c.fetch()) m.cpu.step(); // the word is used
            check(name, later ? "halted for a word that is not used" : "halted", m.cpu.halted(), !later);
        }
    }
    const char* name = "bus error with an odd vector";
    m.mem.restore();
    m.mem.put(BUS_ERROR * 4, 4, m.base() + handler(BUS_ERROR) + 1);
    m.mem.put(CODE, 2, 0x2010);
    m.start(initial(m));
    m.mem.failAt = 0;
    m.cpu.step();
    m.cpu.step();
    check(name, "halted", m.cpu.halted(), true);
    name = "address error with an odd vector";
    m.mem.restore();
    m.mem.put(ADDRESS_ERROR * 4, 4, m.base() + handler(ADDRESS_ERROR) + 1);
    m.mem.put(CODE, 2, 0x4ed0);
    m68k::Registers r = initial(m);
    r.a[0]++;
    m.start(r);
    for (int i = 0; i < 3 && !m.cpu.halted(); i++) m.cpu.step();
    check(name, "halted", m.cpu.halted(), true);
}

// With the MMU: a stack, a vector or a handler whose page is absent or write-protected, or whose table search fails
void testDoubleFaultMmu() {
    const struct {
        const char* name;
        uint32_t page;
        uint32_t bits;
        bool halts;
    } cases[] = {
        {"stack page absent", SUPER_STACK - PAGE, 0, true},
        {"stack page write-protected", SUPER_STACK - PAGE, 5, true},
        {"vector page absent", 0, 0, true},
        {"vector page write-protected", 0, 5, false},
        {"handler page absent", 0x2000, 0, true},
        {"handler page write-protected", 0x2000, 5, false},
    };
    Machine& m = *machine;
    m.setup(kCold);
    for (const auto& c : cases) {
        m.mem.restore();
        m.mem.put(CODE, 2, 0x2010);
        m68k::Registers r = initial(m, false);
        r.ssp = m.base() + SUPER_STACK - PAGE + 0x400;
        m.setDescriptor(D32, 0); // the first fault
        m.setDescriptor(c.page, c.bits);
        m.start(r);
        m.cpu.step();
        if (c.halts && !m.cpu.halted()) m.cpu.step();
        check(c.name, "halted", m.cpu.halted(), c.halts);
        if (!c.halts) check(c.name, "PC", m.pc(), handler(BUS_ERROR));
    }
    const char* name = "bus error in the table search for the stack";
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    m68k::Registers r = initial(m, false);
    r.ssp = m.base() + SUPER_STACK - PAGE + 0x400;
    m.setDescriptor(D32, 0);
    m.start(r);
    m.mem.failFrom = PTES + SUPER_STACK / PAGE * 4 - 4;
    m.mem.failBytes = 4;
    m.mem.failTimes = 1;
    m.cpu.step();
    check(name, "halted", m.cpu.halted(), true);
}

// A bus error in the processing of any other exception is a bus error exception, no double bus fault: the manual's list
// (7-94, 8-8) has only bus errors, address errors and reset. After the RTE the first exception is taken as if nothing
// had failed
void testFaultInException() {
    enum { TRAP, INTERRUPT, TRACED, ILLEGAL, KINDS };
    static const char* const names[] = {"TRAP #0", "interrupt", "trace", "illegal instruction"};
    static const uint16_t ops[] = {0x4e40, NOP, NOP, 0x4afc};
    static const int vectors[] = {TRAP0, 24 + 3, TRACE, 4};
    for (int kind = 0; kind < KINDS; kind++) {
        for (int super = 0; super < 2; super++) {
            std::vector<Call> log;
            uint32_t want[2][4] = {};
            for (int n = -1; n < (int)log.size(); n++) {
                char name[80];
                snprintf(name, sizeof name, "%s in %s mode, bus error in its call %d", names[kind],
                         super ? "supervisor" : "user", n);
                Machine& m = *machine;
                if (n < 0) m.setup(kPlain);
                m.mem.restore();
                m.mem.put(CODE, 2, ops[kind]);
                m68k::Registers r = initial(m, super != 0);
                r.sr = (uint16_t)(super << 13 | (kind == TRACED ? 0x8000 : 0));
                m.start(r);
                m.cpu.setIPL(kind == INTERRUPT ? 3 : 0);
                m.mem.failAt = n;
                const uint32_t target = handler(vectors[kind]);
                Machine::Stop stop = m.run(CODE + 0x20);
                if (n >= 0) {
                    const Call& c = log[(size_t)n];
                    if (c.fetch() && stop == Machine::OTHER) continue; // a word that is not needed yet
                    if (!check(name, "stopped", stop, Machine::FAULTED)) continue;
                    const uint32_t frame = m.ssp();
                    if (c.fetch()) {
                        if (!checkFetchFrame(name, m, frame, c.addr, c.size)) continue;
                    } else {
                        if (!checkFormat(name, m, frame)) continue;
                        const uint32_t ssw = m.word(frame + SSW);
                        check(name, "special status word", ssw & (DF | RM | RW | 7),
                              (unsigned long)(DF | (c.write ? 0 : RW) | 5));
                        check(name, "data fault address", m.longWord(frame + FAULT), m.base() + c.addr);
                    }
                    m.cpu.step();
                    stop = m.run(CODE + 0x20);
                }
                m.cpu.setIPL(0);
                if (!check(name, "stopped in the handler", stop, Machine::OTHER)) continue;
                check(name, "PC", m.pc(), target);
                if (n < 0) {
                    log = m.mem.log;
                    // The interrupt acknowledge is not in the log; a fault before the exception's first write is that
                    // of the program's own fetch
                    for (int i = 0; i < 4; i++) want[super][i] = m.longWord(m.ssp() + 4 * (uint32_t)i);
                }
                const uint32_t size = m.word(m.ssp() + FORMAT) >> 12 == 2 ? 12 : 8;
                check(name, "SSP", m.ssp(), SUPER_STACK - size);
                for (uint32_t i = 0; i < size / 4; i++)
                    check(name, "frame", m.longWord(m.ssp() + 4 * i), want[super][i]);
                check(name, "SR", m.registers().sr & 0xf700, kind == INTERRUPT ? 0x2300 : 0x2000);
            }
        }
    }
    machine->cpu.setIPL(0);
}

// An instruction that is traced and has a bus error: the trace comes once, after the RTE has completed it
void testTraced() {
    const char* name = "traced MOVE.L (A0),D0";
    Machine& m = *machine;
    m.setup(kPlain);
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    m68k::Registers r = initial(m);
    r.sr = 0xa700;
    m.start(r);
    m.mem.failFrom = D32 + 0x100;
    m.mem.failBytes = 4;
    m.mem.failTimes = 1;
    if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return;
    check(name, "stacked SR", m.word(m.ssp()) & 0xff00, 0xa700);
    m.cpu.step();
    if (!check(name, "stopped after the RTE", m.run(CODE + 8), Machine::OTHER)) return;
    check(name, "PC", m.pc(), handler(TRACE));
    check(name, "SSP", m.ssp(), SUPER_STACK - 12);
    check(name, "format and vector offset", m.word(m.ssp() + FORMAT), 0x2000 | TRACE * 4);
    check(name, "stacked PC", m.longWord(m.ssp() + 2), m.base() + CODE + 2);
    check(name, "address of the instruction", m.longWord(m.ssp() + 8), m.base() + CODE);
    check(name, "D0", m.registers().d[0], m.longWord(D32 + 0x100));
}

// ---- RTE (UM30 8-25 to 8-27) ----

// Brings the CPU to the handler of a bus error in MOVE.L (A0),D0
uint32_t inHandler(const char* name, Machine& m) {
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    m.start(initial(m));
    m.mem.failAt = 0;
    if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return 0;
    const uint32_t frame = m.ssp();
    if (!check(name, "SSP", frame, SUPER_STACK - 92)) return 0;
    m.mem.log.clear();
    return frame;
}

// Another version is a format error, whose frame lies below the one that is refused; that stays as it is, and is good
// once it is repaired
void testVersion() {
    const char* name = "another version in frame $B";
    Machine& m = *machine;
    m.setup(kPlain);
    for (int bit = 12; bit < 16; bit++) {
        const uint32_t frame = inHandler(name, m);
        if (!frame) return;
        const uint32_t version = m.word(frame + VERSION);
        m.mem.put(frame + VERSION, 2, version ^ (1u << bit));
        std::vector<uint8_t> before(m.mem.m.begin() + frame, m.mem.m.begin() + frame + 92);
        m.cpu.step();
        check(name, "PC", m.pc(), handler(FORMAT_ERROR));
        check(name, "SSP", m.ssp(), frame - 8);
        check(name, "format and vector offset", m.word(frame - 2), FORMAT_ERROR * 4);
        check(name, "stacked PC", m.longWord(frame - 6), m.base() + handler(BUS_ERROR));
        expect(name, "the refused frame has changed",
               std::equal(before.begin(), before.end(), m.mem.m.begin() + frame));
        m.mem.put(frame + VERSION, 2, version);
        m.cpu.step(); // back to the RTE of the bus error handler
        if (!check(name, "PC after the format error", m.pc(), handler(BUS_ERROR))) continue;
        if (finish(name, m, CODE + 2)) check(name, "D0", m.registers().d[0], m.longWord(D32 + 0x100));
    }
}

// Choice (issue #16): the version of the 68030 is not that of the 68020, so that neither takes the other's frame
void testVersionOf68020() {
    Machine& m = *machine;
    m.setup(kPlain);
    const uint32_t frame = inHandler("version", m);
    if (!frame) return;
    const uint32_t version = m.word(frame + VERSION) >> 12;
    check("version", "that of the 68030 (README)", version, 2);
    Mem mem;
    m68k::Cpu cpu(&mem);
    if (!cpu.setModel(m68k::Model::M68020)) return;
    mem.cpu = &cpu;
    mem.m = m.mem.m;
    m68k::Registers r = initial(m);
    r.prefetch[0] = 0x2010;
    r.prefetch[1] = NOP;
    m68k::ControlRegisters c;
    c.vbr = PHY;
    check("68020", "setControlRegisters()", cpu.setControlRegisters(c), true);
    cpu.setRegisters(r);
    mem.failAt = 0;
    cpu.step();
    cpu.getRegisters(r);
    if (!check("68020", "SSP", r.ssp - PHY, SUPER_STACK - 92)) return;
    expect("version", "the 68030's is that of the 68020", mem.get(SUPER_STACK - 92 + VERSION, 2) >> 12 != version);
}

// Bus errors while RTE reads a frame: first it only checks the frame, both ends of it, and a bus error is an exception
// whose frame goes below the one that it could not read. Once it loads the frame, a bus error is a double bus fault
void testFrameNotReadable() {
    Machine& m = *machine;
    m.setup(kPlain);
    const char* name = "RTE of frame $B";
    uint32_t frame = inHandler(name, m);
    if (!frame) return;
    m.cpu.step();
    int reads = 0;
    bool seen[92] = {};
    const std::vector<Call> log = m.mem.log;
    int endChecked = -1, formatRead = -1;
    for (const Call& c : log) {
        if (c.write || c.addr + (uint32_t)c.size <= frame || c.addr >= frame + 92) break;
        for (uint32_t a = c.addr; a < c.addr + (uint32_t)c.size; a++)
            if (a >= frame && a < frame + 92) seen[a - frame] = true;
        if (endChecked < 0 && seen[91]) endChecked = reads;
        if (formatRead < 0 && seen[FORMAT]) formatRead = reads;
        reads++;
    }
    if (!expect(name, "the end of the frame is not read", endChecked >= 0 && formatRead >= 0)) return;
    bool halted = false;
    for (int n = 0; n < reads; n++) {
        frame = inHandler(name, m);
        m.mem.failAt = n;
        const std::vector<uint8_t> before(m.mem.m.begin() + frame, m.mem.m.begin() + frame + 92);
        m.cpu.step();
        if (m.cpu.halted()) {
            expect(name, "halted by a bus error while it checks the frame", n > endChecked && n > formatRead);
            halted = true;
            continue;
        }
        expect(name, "an exception after a read that halts", !halted);
        check(name, "PC", m.pc(), handler(BUS_ERROR));
        const uint32_t second = m.ssp();
        if (!checkFormat(name, m, second)) return;
        check(name, "SSP", second, frame - (uint32_t)frameSize(m.word(second + FORMAT)));
        check(name, "data fault address", m.longWord(second + FAULT), m.base() + log[(size_t)n].addr);
        expect(name, "the frame has changed", std::equal(before.begin(), before.end(), m.mem.m.begin() + frame));
        m.cpu.step(); // continues the first RTE
        for (int i = 0; i < 4 && m.pc() == handler(BUS_ERROR) && !m.cpu.halted(); i++) m.cpu.step();
        check(name, "PC at the end", m.pc(), CODE + 2);
        check(name, "D0 at the end", m.registers().d[0], m.longWord(D32 + 0x100));
        check(name, "SSP at the end", m.ssp(), SUPER_STACK);
    }
    expect(name, "no read of the frame halts", halted);

    // Frame $0: nothing but bus errors
    name = "RTE of frame $0";
    for (int n = 0; n < 4; n++) {
        m.mem.restore();
        m.mem.put(CODE, 2, RTE);
        m68k::Registers r = initial(m);
        r.ssp -= 8;
        m.mem.put(SUPER_STACK - 8, 4, m.base() >> 16); // SR 0 and the PC
        m.mem.put(SUPER_STACK - 4, 4, (m.base() + CODE + 0x40) << 16);
        m.start(r);
        m.mem.failAt = n;
        const Machine::Stop stop = m.run(CODE + 0x40);
        const Call& c = m.mem.log[(size_t)n];
        if (c.fc != 5 || c.write) break;
        if (!check(name, "stopped", stop, Machine::FAULTED)) continue;
        if (!checkFormat(name, m, m.ssp())) continue;
        check(name, "data fault address", m.longWord(m.ssp() + FAULT), m.base() + c.addr);
        check(name, "end of the bus error's frame", m.ssp() + (uint32_t)frameSize(m.word(m.ssp() + FORMAT)),
              SUPER_STACK - 8);
        if (!finish(name, m, CODE + 0x40)) continue;
        check(name, "SR at the end", m.registers().sr, 0);
        check(name, "SSP at the end", m.ssp(), SUPER_STACK);
    }
}

// ---- The MMU ----

// The entry of a failed search stays in the ATC (UM30 9-17): RTE alone fails again, though the bus error is gone.
// PLOAD replaces it. A fault leaves MMUSR as it is (choice)
void testFailedSearch() {
    const char* name = "bus error in a table search";
    Machine& m = *machine;
    m.setup(kCold);
    m.mem.restore();
    m.mem.put(CODE, 2, 0x2010);
    m.start(initial(m));
    m68k::MmuRegisters before, after;
    m.cpu.getMmuRegisters(before);
    m.mem.failFrom = PTES + D32 / PAGE * 4;
    m.mem.failBytes = 4;
    m.mem.failTimes = 1;
    for (int i = 0; i < 2; i++) {
        if (!check(name, "stopped", m.run(CODE + 2), Machine::FAULTED)) return;
        checkDataFrame(name, m, m.ssp(), D32 + 0x100, 4, false, 5, false);
        check(name, "SSP", m.ssp(), SUPER_STACK - 92);
        if (!i) m.cpu.step();
    }
    m.cpu.getMmuRegisters(after);
    check(name, "MMUSR", after.mmusr, before.mmusr);
    const m68k::Registers r = m.registers();
    m.load(D32, 5);
    m.setRegisters(r);
    if (finish(name, m, CODE + 2)) check(name, "D0", m.registers().d[0], m.longWord(D32 + 0x100));
}

// The jump goes to the last word of a page that is absent. The handler finds that page, not the one after it: the
// address of stage C is PC + 2 in frame $A and that of stage B less 2 in frame $B (UM30 8-27)
void testLastWordOfPage() {
    Machine& m = *machine;
    m.setup(kCold);
    for (uint32_t before = 2; before <= 6; before += 2) {
        char name[80];
        snprintf(name, sizeof name, "jump to %d bytes before the end of an absent page", (int)before);
        m.mem.restore();
        m.mem.put(CODE, 2, 0x4ed0);
        const uint32_t target = CODE + 3 * PAGE - before;
        m68k::Registers r = initial(m, false);
        r.a[0] = m.base() + target;
        m.setDescriptor(target, 0);
        m.setDescriptor(target + PAGE, 0);
        m.start(r);
        const uint32_t first = target / PAGE * PAGE;
        bool present = false;
        int faults = 0;
        Machine::Stop stop;
        while ((stop = m.run(first + PAGE + 4)) == Machine::FAULTED && faults++ < 4) {
            const uint32_t frame = m.ssp();
            // The second page may fail in the same exception, as the word in the other stage
            if (!checkFetchFrame(name, m, frame, first, 2 * PAGE)) break;
            const uint32_t ssw = m.word(frame + SSW);
            for (int stageB = 0; stageB < 2; stageB++) {
                if (!(ssw & (stageB ? FB : FC))) continue;
                const uint32_t page = m.stageAddress(frame, stageB != 0) / PAGE * PAGE;
                present = present || page == first;
                m.setDescriptor(page, 1);
            }
            expect(name, "the first frame does not name the page of the jump's target", present);
            m.flush();
            m.cpu.step();
        }
        check(name, "end of the program", stop, Machine::END);
        expect(name, "more than one page fault for a page", faults == 1 || faults == 2);
    }
}

// The handler of 9-84, as a program: it takes the fault address from the frame, makes the page present, flushes the ATC
// and returns. With the MMU, both caches and bursts. Copies 64 long words across a page boundary, from and to pages
// that are absent, at each alignment
void testHandlerProgram() {
    static const Config all = {"", m68k::Model::M68030, true, true, true, true};
    Machine& m = *machine;
    m.setup(all);
    for (uint32_t align = 0; align < 4; align++) {
        char name[60];
        snprintf(name, sizeof name, "paging handler as a program, alignment %d", (int)align);
        m.mem.restore();
        const uint32_t table = m.base() + PTES;
        const uint16_t code[] = {0x48e7, 0x80c0,                  // MOVEM.L D0/A0-A1,-(A7)
                                 0x202f, 0x001c,                  // MOVE.L $1c(A7),D0: the data fault address
                                 0x0280, 0x000f, 0xf000,          // ANDI.L #$ff000,D0
                                 0xe088, 0xe488,                  // LSR.L #8,D0; LSR.L #2,D0
                                 0x43f9, (uint16_t)(table >> 16), (uint16_t)table, // LEA table,A1
                                 0x52b1, 0x0800,                  // ADDQ.L #1,(A1,D0.L): DT = 1
                                 0xf000, 0x2400,                  // PFLUSHA
                                 0x4cdf, 0x0301,                  // MOVEM.L (A7)+,D0/A0-A1
                                 RTE};
        const uint32_t at = 0x5000;
        putCode(m, at, code);
        m.mem.put(BUS_ERROR * 4, 4, m.base() + at);
        const uint16_t copy[] = {0x7e3f, 0x22d8, 0x51cf, 0xfffc}; // MOVEQ #63,D7; MOVE.L (A0)+,(A1)+; DBF
        putCode(m, CODE, copy);
        m68k::Registers r = initial(m, false);
        const uint32_t from = D32 + PAGE - 0x80 + align, to = D32 + 5 * PAGE - 0x40 + (align ^ 1);
        r.a[0] = m.base() + from;
        r.a[1] = m.base() + to;
        for (uint32_t p : {from, from + PAGE, to, to + PAGE}) m.setDescriptor(p, 0);
        m.start(r);
        for (int i = 0; i < 2000 && !m.cpu.halted() && m.pc() != CODE + 8; i++) m.cpu.step();
        if (!check(name, "PC", m.pc(), CODE + 8)) continue;
        for (uint32_t i = 0; i < 256; i++)
            if (!check(name, "copied byte", m.mem.m[to + i], m.mem.m[from + i])) break;
        check(name, "A1", m.registers().a[1], r.a[1] + 256);
        check(name, "SSP", m.registers().ssp, r.ssp);
    }
}

// ---- Bursts (UM30 6-15 to 6-19, 7-83 to 7-88) ----

// MOVE.L (A0),D0 with the data cache and bursts. A bus error in a later cycle of a burst is no exception; if the
// operand goes on there, the cycle runs again, and a second bus error is one: with what is left of the operand
void testBurst() {
    static const Config burst = {"", m68k::Model::M68030, false, false, true, true};
    const struct {
        const char* name;
        uint32_t address, fail; // offsets in the line
        int times;
        bool exception;
        uint32_t fault;
        int size;
    } cases[] = {
        {"first cycle of a burst", 4, 4, 1, true, 4, 4},
        {"second cycle of a burst", 4, 8, 1, false, 0, 0},
        {"third cycle of a burst", 4, 12, 1, false, 0, 0},
        {"fourth cycle of a burst", 4, 0, 1, false, 0, 0},
        {"second cycle of a burst, the rest of the operand", 6, 8, 1, false, 0, 0},
        {"second cycle of a burst, the rest of the operand, twice", 6, 8, 2, true, 8, 2},
        {"second cycle of a burst, three bytes of the operand, twice (figure 7-53)", 3, 4, 2, true, 4, 3},
    };
    Machine& m = *machine;
    m.setup(burst);
    for (const auto& c : cases) {
        m.mem.restore();
        m.mem.put(CODE, 2, 0x2010);
        m68k::Registers r = initial(m);
        const uint32_t line = D32 + 0x100;
        r.a[0] = m.base() + line + c.address;
        m.start(r);
        m.mem.failFrom = line + c.fail;
        m.mem.failBytes = 4;
        m.mem.failTimes = c.times;
        const Machine::Stop stop = m.run(CODE + 2);
        if (!check(c.name, "stopped", stop, c.exception ? Machine::FAULTED : Machine::END)) continue;
        if (c.exception) {
            checkDataFrame(c.name, m, m.ssp(), line + c.fault, c.size, false, 5, false);
            if (!finish(c.name, m, CODE + 2)) continue;
        }
        check(c.name, "D0", m.registers().d[0], m.longWord(line + c.address));
    }
}

// The Bus calls in the line at offset `line` since the last start of the log: their offsets in it, 'w' before a write,
// '!' behind one that failed
std::string callsIn(const Machine& m, uint32_t line) {
    std::string s;
    for (const Call& c : m.mem.log) {
        if (c.addr / 16 != line / 16) continue;
        if (!s.empty()) s += ' ';
        if (c.write) s += 'w';
        s += "0123456789abcdef"[c.addr & 15];
        if (c.failed) s += '!';
    }
    return s;
}
void checkCalls(const char* name, const char* what, const Machine& m, uint32_t line, const char* want) {
    const std::string got = callsIn(m, line);
    if (got == want) return;
    failures()++;
    printf("  %s: %s: got \"%s\", want \"%s\"\n", name, what, got.c_str(), want);
}
// Which long words of a line are valid (bit 0: the first), for the tag of its address; 0 with another tag
uint32_t validIn(const Machine& m, uint32_t line, bool data, int fc) {
    m68k::Cache030State s;
    if (!expect("saveCache030State()", "refused", m.cpu.saveCache030State(s))) return 0;
    const m68k::Cache030State::Lines& lines = data ? s.data : s.inst;
    const uint32_t n = line >> 4 & 15, address = m.base() + line;
    const uint32_t tag = (address & ~0xffu) | (uint32_t)(data ? fc : fc >> 2 & 1);
    return lines.tag[n] == tag ? (uint32_t)(lines.valid >> (4 * n)) & 15 : 0;
}

// The data cache in the handler and after RTE (UM30 6-19). The line has four valid long words of another tag before. A
// bus error in the first cycle makes the whole line invalid, and RTE's cycle asks for the burst again; one in the
// second cycle leaves the first long word valid, and only the second is read again. The line beside it stays. Then a
// write that hits the entry that RTE's cycle filled, and a read of it: from the cache
void testDataCacheAfter() {
    static const Config burst = {"", m68k::Model::M68030, false, false, true, true};
    const struct {
        const char* name;
        uint32_t address, fail;
        int times;
        uint32_t atFault;
        const char *before, *after;
        uint32_t atEnd;
    } cases[] = {
        {"data cache, first cycle", 4, 4, 1, 0x0, "4!", "4 8 c 0 w4", 0xf},
        {"data cache, second cycle, twice", 6, 8, 2, 0x2, "4 8! 8!", "8 w6 w8", 0x6},
    };
    Machine& m = *machine;
    m.setup(burst);
    for (const auto& c : cases) {
        m.mem.restore();
        const uint32_t line = D32 + 0x140, other = line + 0x100, beside = line + 0x10;
        // MOVE.L (A1),D3; MOVE.L (A2),D4; MOVE.L (A0),D0; MOVE.L D1,(A0); MOVE.L (A0),D2
        const uint16_t code[] = {0x2611, 0x2812, 0x2010, 0x2081, 0x2410};
        for (uint32_t i = 0; i < 5; i++) m.mem.put(CODE + 2 * i, 2, code[i]);
        const uint32_t value = m.longWord(line + c.address);
        m68k::Registers r = initial(m);
        r.a[0] = m.base() + line + c.address;
        r.a[1] = m.base() + other;
        r.a[2] = m.base() + beside;
        m.start(r);
        if (!check(c.name, "the reads before", m.run(CODE + 4), Machine::END)) continue;
        check(c.name, "the other tag's long words", validIn(m, other, true, 5), 0xf);
        m.mem.log.clear();
        m.mem.failFrom = line + c.fail;
        m.mem.failBytes = 4;
        m.mem.failTimes = c.times;
        if (!check(c.name, "stopped", m.run(CODE + 10), Machine::FAULTED)) continue;
        checkCalls(c.name, "calls before the exception", m, line, c.before);
        check(c.name, "valid in the handler", validIn(m, line, true, 5), c.atFault);
        check(c.name, "valid in the handler, the other tag", validIn(m, other, true, 5), 0);
        check(c.name, "valid in the handler, the next line", validIn(m, beside, true, 5), 0xf);
        m.mem.log.clear();
        if (!finish(c.name, m, CODE + 10)) continue;
        checkCalls(c.name, "calls of RTE and behind it", m, line, c.after);
        check(c.name, "valid at the end", validIn(m, line, true, 5), c.atEnd);
        check(c.name, "valid at the end, the next line", validIn(m, beside, true, 5), 0xf);
        checkCalls(c.name, "calls in the next line", m, beside, "");
        check(c.name, "D0", m.registers().d[0], value);
        check(c.name, "the memory after the write", m.longWord(line + c.address), r.d[1]);
        check(c.name, "D2, from the cache", m.registers().d[2], r.d[1]);
    }
}

// The instruction cache, with the code that runs into the line. A failed prefetch waits until its word is used, then
// $A. A bus error in the first cycle: the whole line invalid (UM30 6-19); in the second: the first long word valid, and
// the second is fetched again alone (no CBREQ with a valid long word in the line), which fails too
void testInstructionCacheAfter() {
    static const Config burst = {"", m68k::Model::M68030, false, false, true, true};
    const struct {
        const char* name;
        uint32_t fail;
        int times;
        uint32_t atFault;
        const char *before, *after;
    } cases[] = {
        {"instruction cache, first cycle", 0, 1, 0x0, "0!", "0 4 8 c"},
        {"instruction cache, second cycle, twice", 4, 2, 0x1, "0 4! 4!", "4 8 c"},
    };
    Machine& m = *machine;
    m.setup(burst);
    for (const auto& c : cases) {
        m.mem.restore();
        const uint32_t line = CODE + 0x40, other = line + 0x100, end = line + 10;
        m68k::Registers r = initial(m);
        r.pc = m.base() + other - 4;
        m.start(r);
        if (!check(c.name, "the code before", m.run(other + 10), Machine::END)) continue;
        check(c.name, "the other tag's long words", validIn(m, other, false, 6), 0xf);
        r.pc = m.base() + line - 4;
        m.setRegisters(r);
        m.mem.log.clear();
        m.mem.failFrom = line + c.fail;
        m.mem.failBytes = 4;
        m.mem.failTimes = c.times;
        if (!check(c.name, "stopped", m.run(end), Machine::FAULTED)) continue;
        checkCalls(c.name, "calls before the exception", m, line, c.before);
        check(c.name, "format", m.word(m.ssp() + FORMAT) >> 12, 0xa);
        check(c.name, "stacked PC", m.offset(m.longWord(m.ssp() + 2)), line + c.fail);
        check(c.name, "valid in the handler", validIn(m, line, false, 6), c.atFault);
        check(c.name, "valid in the handler, the other tag", validIn(m, other, false, 6), 0);
        m.mem.log.clear();
        if (!finish(c.name, m, end)) continue;
        checkCalls(c.name, "calls of RTE and behind it", m, line, c.after);
        check(c.name, "valid at the end", validIn(m, line, false, 6), 0xf);
    }
}

} // namespace

int main() {
    Machine a, b;
    if (!a.ok) {
        printf("SKIP: no MC68030 in this build\n");
        return 0;
    }
    machine = &a;
    clean = &b;
    testLogicalAddress(); // MMU-ONLY
    testSizes();
    testMasterStack();
    testCpuSpace();
    testInputBuffer();
    testStageImages();
    testNested();
    testLock();
    testSkippedFetch();
    testRunInto();
    testBoth();
    testAddressError();
    testDoubleFault();
    testDoubleFaultMmu(); // MMU-ONLY
    testFaultInException();
    testTraced();
    testVersion();
    testVersionOf68020(); // MMU-ONLY
    testFrameNotReadable();
    testFailedSearch(); // MMU-ONLY
    testLastWordOfPage(); // MMU-ONLY
    testHandlerProgram(); // MMU-ONLY
    testBurst(); // MMU-ONLY
    testDataCacheAfter(); // MMU-ONLY
    testInstructionCacheAfter(); // MMU-ONLY
    if (failures()) {
        printf("fault_test: %d failures\n", failures());
        return 1;
    }
    printf("fault_test: all passed\n");
    return 0;
}
