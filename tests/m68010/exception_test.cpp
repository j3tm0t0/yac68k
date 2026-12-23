// Tests of the MC68010's registers, new instructions, privileges and short exception frames.
//
// The expected values come from the M68000 8-/16-/32-Bit Microprocessors User's Manual, ninth edition (UM), and the
// M68000 Family Programmer's Reference Manual (PRM). "Chosen" marks what they don't say; those choices are:
// - the stacked PC of an illegal instruction, line A, line F, BKPT and MOVEC with an unknown control register is the
//   address of the instruction, as for a privilege violation (UM 6.3.7) and as on the MC68000
// - the reads of table 9-19 are not checked, only clocks and writes: 5 reads for an illegal instruction or a privilege
//   violation are one more than the vector and two instruction words need, and the manual does not say what it reads
// - the breakpoint's 45 clocks (UM table 9-19) can't be right, being odd: 44 to 46 are accepted
// - the stacked PC of a format error may be the address of the RTE or of the word after it
#include "cpu010.h"
#include "timing_tables.h"

using namespace m68010;

namespace {

Mem mem;
Cpu cpu(&mem);

const uint32_t RESULT = DATA + 0x800;

void start(const Registers& r) {
    mem.cpu = &cpu;
    cpu.setIPL(0);
    setRegisters(cpu, r);
    mem.count = 0;
}

Registers load(uint16_t sr, const uint16_t* code, int words) {
    fill(mem);
    for (int i = 0; i < words; i++) mem.w16(CODE + 2 * (uint32_t)i, code[i]);
    return initial(mem, sr);
}

// The short frame (UM figure 6-6 and table 6-4), word by word, and the state in the handler. The SSP before was `ssp`
void checkShort(const char* name, int vector, uint16_t sr, uint32_t pc, uint32_t ssp = SUPER_STACK) {
    const Registers r = registers(cpu);
    check(name, "SSP", r.ssp, ssp - 8);
    check(name, "stacked SR", mem.r16(ssp - 8), sr);
    check(name, "stacked PC", mem.r32(ssp - 6), pc);
    check(name, "format/offset word", mem.r16(ssp - 2), (unsigned long)vector * 4);
    check(name, "PC", r.pc, handler(vector));
    check(name, "T and S", r.sr & 0xa000, 0x2000);
    int vectorReads = 0;
    for (int i = 0; i < mem.count; i++) {
        const Access& a = mem.log[i];
        if (a.write || a.addr < VECTORS || a.addr >= VECTORS + 0x400) continue;
        check(name, "function code of the vector read", a.fc, 5);
        expect(name, "read of another vector", a.addr / 4 == VECTORS / 4 + (uint32_t)vector);
        vectorReads++;
    }
    check(name, "reads of the vector", (unsigned long)vectorReads, 2);
}

struct Trap {
    const char* name;
    uint16_t code[3];
    int words;
    uint16_t sr;
    int vector;
    uint32_t pc;         // stacked, relative to the instruction
    const char* timing;  // row of table 9-19, nullptr if there is none
    bool maximum;        // the table gives the maximum
};

// D0 = 5, D1 = 0, D2.W < 0
const Trap kTraps[] = {
    {"ILLEGAL", {0x4afc}, 1, 0x0000, ILLEGAL, 0, "illegal instruction", false},
    {"$4AFA", {0x4afa}, 1, 0x2000, ILLEGAL, 0, "illegal instruction", false},
    {"line A", {0xa123}, 1, 0x0000, 10, 0, nullptr, false},
    {"line F", {0xf123}, 1, 0x0000, 11, 0, nullptr, false},
    {"TRAP #0", {0x4e40}, 1, 0x001f, 32, 2, "TRAP", false},
    {"TRAP #15", {0x4e4f}, 1, 0x2700, 47, 2, "TRAP", false},
    {"TRAPV", {0x4e76}, 1, 0x0002, 7, 2, "TRAPV", false},
    {"CHK D0,D2", {0x4580}, 1, 0x0000, 6, 2, "CHK", true},
    {"DIVU D1,D0", {0x80c1}, 1, 0x0000, 5, 2, "divide by zero", false},
    {"DIVS D1,D0", {0x81c1}, 1, 0x0000, 5, 2, "divide by zero", false},
    // Privileged in user mode (UM 6.3.7)
    {"ORI to SR", {0x007c, 0x0700}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"ANDI to SR", {0x027c, 0x0700}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"EORI to SR", {0x0a7c, 0x0700}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVE D0,SR", {0x46c0}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVE A0,USP", {0x4e60}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVE USP,A0", {0x4e68}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"RESET", {0x4e70}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"STOP", {0x4e72, 0x2000}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"RTE", {0x4e73}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
};
// Only the MC68010 has these or makes them privileged
const Trap kMoveFromSrTraps[] = {
    {"MOVE SR,D0", {0x40c0}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVE SR,(A0)", {0x40d0}, 1, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVE SR,8(A0)", {0x40e8, 0x0008}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
};
const Trap kMovecTraps[] = {
    {"MOVEC with $002", {0x4e7a, 0x0002}, 2, 0x2000, ILLEGAL, 0, "MOVEC, illegal control register", true},
    {"MOVEC with $802", {0x4e7b, 0x0802}, 2, 0x2000, ILLEGAL, 0, "MOVEC, illegal control register", true},
    {"MOVEC with $7FF", {0x4e7b, 0x07ff}, 2, 0x2000, ILLEGAL, 0, "MOVEC, illegal control register", true},
    {"MOVEC VBR,D0", {0x4e7a, 0x0801}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVEC D0,VBR", {0x4e7b, 0x0801}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
};
const Trap kMovesTraps[] = {
    {"MOVES.B (A0),D0", {0x0e10, 0x0000}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVES.W D0,(A0)", {0x0e50, 0x0800}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
    {"MOVES.L (A0),D0", {0x0e90, 0x0000}, 2, 0x0004, PRIVILEGE, 0, "privilege violation", false},
};

template <int N> void checkTraps(const Trap (&traps)[N]) {
    for (const Trap& t : traps) {
        // T set: after a trap instruction the trace exception follows in the same or in the next step, so only
        // without T is the exception alone
        Registers r = load(t.sr, t.code, t.words);
        r.d[0] = 5;
        r.d[1] = 0;
        r.d[2] = 0x8000;
        start(r);
        const int cycles = cpu.step();
        // N, Z, V and C after CHK and the divisions are partly undefined, so only the other bits are compared
        const uint16_t mask = t.vector == 5 || t.vector == 6 ? 0xfff0 : 0xffff;
        checkShort(t.name, t.vector, mem.r16(SUPER_STACK - 8), CODE + t.pc);
        check(t.name, "stacked SR", mem.r16(SUPER_STACK - 8) & mask, t.sr & mask);
        check(t.name, "writes", (unsigned long)mem.writes(0, mem.count), 4);
        for (int i = 0; i < 8; i++) check(t.name, "data register", registers(cpu).d[i], r.d[i]);
        if (!t.timing || !withClocks()) continue;
        const Cost c = cost("9-19", t.timing, 0);
        if (t.maximum) expect(t.name, "more cycles than the maximum", cycles <= c.clocks);
        else check(t.name, "cycles", (unsigned long)cycles, (unsigned long)c.clocks);
    }
}

void testTraps() { checkTraps(kTraps); }

// An instruction that was not executed is not traced (UM 6.3.8)
void checkNotTraced(uint16_t op, int vector) {
    start(load(0x8000, &op, 1));
    cpu.step();
    checkShort("not traced", vector, 0x8000, CODE);
    cpu.step();
    check("not traced", "PC after the next step", registers(cpu).pc, handler(vector) + 2);
}

// One cycle in CPU space before the frame is written: a word read with function code 7 at address 0, whatever the number
// of the breakpoint (UM 5.1.4, figure 5-10, and 6.3.6; from the 68020 on, the number is in the address)
void testBreakpoint() {
    for (int i = 0; i < 16; i++) {
        const uint16_t code[] = {(uint16_t)(0x4848 + (i & 7))};
        const uint16_t sr = i & 8 ? 0x2000 : 0x0000;
        start(load(sr, code, 1));
        mem.cpuSpaceFails = i & 1; // a bus error in this cycle changes nothing (UM 6.3.6)
        const int cycles = cpu.step();
        checkShort("BKPT", ILLEGAL, sr, CODE);
        int found = 0;
        for (int k = 0; k < mem.count; k++) {
            const Access& a = mem.log[k];
            if (a.fc != 7) continue;
            found++;
            check("BKPT", "address of the breakpoint cycle", a.addr, 0);
            check("BKPT", "size of the breakpoint cycle", a.size, 2);
            expect("BKPT", "the breakpoint cycle is a write", !a.write);
            check("BKPT", "writes before the breakpoint cycle", (unsigned long)mem.writes(0, k), 0);
        }
        check("BKPT", "breakpoint cycles", (unsigned long)found, 1);
        check("BKPT", "reads", (unsigned long)mem.reads(0, mem.count), 5); // table 9-19: 45(5/4)
        check("BKPT", "writes", (unsigned long)mem.writes(0, mem.count), 4);
        if (withClocks()) expect("BKPT", "cycles not 44 to 46", cycles >= 44 && cycles <= 46);
    }
    checkNotTraced(0x484a, ILLEGAL);
}

void testTrace() {
    const uint16_t nop[] = {NOP}, trap[] = {0x4e41};
    start(load(0x8015, nop, 1));
    checkClocks("trace", "cycles", (unsigned long)cpu.step(), 4 + 38);
    checkShort("trace", TRACE, 0x8015, CODE + 2);

    // First the trap, then the trace, which stacks the address of the trap's handler (UM 6.2.3)
    start(load(0x8000, trap, 1));
    cpu.step();
    if (registers(cpu).pc == handler(33)) cpu.step();
    const Registers r = registers(cpu);
    check("TRAP with T", "PC", r.pc, handler(TRACE));
    check("TRAP with T", "SSP", r.ssp, SUPER_STACK - 16);
    check("TRAP with T", "stacked PC of the trap", mem.r32(SUPER_STACK - 6), CODE + 2);
    check("TRAP with T", "offset of the trap", mem.r16(SUPER_STACK - 2), 33 * 4);
    check("TRAP with T", "stacked PC of the trace", mem.r32(SUPER_STACK - 14), handler(33));
    check("TRAP with T", "stacked SR of the trace", mem.r16(SUPER_STACK - 16) & 0x2000, 0x2000);
    check("TRAP with T", "offset of the trace", mem.r16(SUPER_STACK - 10), TRACE * 4);
}

void testInterrupts() {
    const struct {
        const char* name;
        int result;
        bool fails;
        int vector;
    } cases[] = {{"autovector", -1, false, 24 + 5},
                 {"vector $40", 0x40, false, 0x40},
                 {"vector $FF", 0xff, false, 0xff},
                 {"uninitialized", 15, false, 15},
                 {"spurious", -2, false, 24},
                 {"bus error in the acknowledge", -1, true, 24}};
    const uint16_t nop[] = {NOP};
    for (const auto& c : cases) {
        start(load(0x0011, nop, 1));
        mem.ackResult = c.result;
        mem.ackFails = c.fails;
        cpu.setIPL(5);
        const int cycles = cpu.step();
        checkShort(c.name, c.vector, 0x0011, CODE);
        check(c.name, "interrupt mask", registers(cpu).sr & 0x0700, 0x0500);
        check(c.name, "interrupt acknowledge cycles", (unsigned long)mem.acks, 1);
        // The autovector may add 4 clocks for VPA, as the MC68000 core does
        if (c.vector >= 0x40) checkClocks(c.name, "cycles", (unsigned long)cycles, 46);
    }
}

// Each short frame goes back with RTE: SR, PC and SSP restored, 24 clocks (UM table 9-18), and the vector offset is
// not looked at
void testRteShort() {
    const uint16_t rte[] = {RTE};
    const uint16_t offsets[] = {0x0000, 0x0010, 0x0038, 0x03fc};
    for (uint16_t offset : offsets) {
        for (int user = 0; user < 2; user++) {
            Registers r = load(0x2700, rte, 1);
            r.ssp -= 8;
            const uint16_t sr = user ? 0x0015 : 0x230a;
            mem.w16(r.ssp, sr);
            mem.w32(r.ssp + 2, CODE + 0x100);
            mem.w16(r.ssp + 6, offset);
            start(r);
            checkClocks("RTE, short", "cycles", (unsigned long)cpu.step(), 24);
            check("RTE, short", "reads", (unsigned long)mem.reads(0, mem.count), 6);
            Registers want = r;
            want.sr = sr;
            want.pc = CODE + 0x100;
            want.ssp = SUPER_STACK;
            want.prefetch[0] = want.prefetch[1] = NOP;
            sameRegisters("RTE, short", registers(cpu), want);
        }
    }
}

// Every format other than 0 and 8 is a format error (UM 6.4, table 6-4). SSP is not changed before it, so the new
// frame lies below the bad one
void testRteFormat() {
    const uint16_t rte[] = {RTE};
    for (uint32_t format = 1; format < 16; format++) {
        if (format == 8) continue;
        Registers r = load(0x2700, rte, 1);
        r.ssp -= 8;
        mem.w16(r.ssp, 0x0000);
        mem.w32(r.ssp + 2, CODE + 0x100);
        mem.w16(r.ssp + 6, (uint16_t)(format << 12 | 0x10));
        start(r);
        checkClocks("format error", "cycles", (unsigned long)cpu.step(), 50);
        const uint32_t pc = mem.r32(r.ssp - 6);
        expect("format error", "stacked PC", pc == CODE || pc == CODE + 2);
        checkShort("format error", FORMAT_ERROR, 0x2700, pc, r.ssp);
        check("format error", "bad frame", mem.r16(r.ssp + 6), format << 12 | 0x10);
    }
}

// MOVEC: every general register, both directions; the codes $000, $001, $800 and $801 (PRM 6-22). SFC and DFC have 3
// bits, the others read as zero. The flags don't change
void testMovec() {
    checkTraps(kMovecTraps);
    const struct {
        const char* name;
        uint16_t code;
        uint32_t mask;
    } control[] = {{"SFC", 0x000, 7}, {"DFC", 0x001, 7}, {"USP", 0x800, 0xffffffff}, {"VBR", 0x801, 0xffffffff}};
    const uint32_t value = 0x89abcdec;
    for (const auto& c : control) {
        for (uint32_t reg = 0; reg < 16; reg++) {
            const uint16_t ext = (uint16_t)(reg << 12 | c.code);
            const uint16_t to[] = {0x4e7b, ext}, from[] = {0x4e7a, ext};

            Registers r = load(0x271f, to, 2), want;
            (reg < 8 ? r.d[reg] : reg < 15 ? r.a[reg - 8] : r.ssp) = value;
            start(r);
            checkClocks(c.name, "MOVEC Rn,Rc: cycles", (unsigned long)cpu.step(), (unsigned long)cost("9-18", "MOVEC", 3).clocks);
            check(c.name, "MOVEC Rn,Rc: bus cycles", (unsigned long)mem.count, 2);
            want = r;
            want.pc += 4;
            want.prefetch[0] = want.prefetch[1] = NOP;
            if (c.code == 0x000) want.sfc = value & c.mask;
            if (c.code == 0x001) want.dfc = value & c.mask;
            if (c.code == 0x800) want.usp = value;
            if (c.code == 0x801) want.vbr = value;
            Registers got = registers(cpu);
            sameRegisters(c.name, got, want);
            check(c.name, "SFC", got.sfc, want.sfc);
            check(c.name, "DFC", got.dfc, want.dfc);
            check(c.name, "VBR", got.vbr, want.vbr);

            r = load(0x2700, from, 2);
            r.sfc = 5;
            r.dfc = 2;
            r.usp = value;
            r.vbr = value + 2;
            start(r);
            checkClocks(c.name, "MOVEC Rc,Rn: cycles", (unsigned long)cpu.step(), (unsigned long)cost("9-18", "MOVEC", 2).clocks);
            want = r;
            want.pc += 4;
            want.prefetch[0] = want.prefetch[1] = NOP;
            (reg < 8 ? want.d[reg] : reg < 15 ? want.a[reg - 8] : want.ssp) =
                c.code == 0x000 ? 5 : c.code == 0x001 ? 2 : c.code == 0x800 ? value : value + 2;
            sameRegisters(c.name, registers(cpu), want);
        }
    }
}

// MOVES: the operand cycles have the function code of SFC or DFC, all others that of the mode; a data register gets
// the low part, an address register the sign-extended operand; the flags don't change (PRM 6-24)
void testMoves() {
    checkTraps(kMovesTraps);
    for (int size = 0; size < 3; size++) {
        const int bytes = 1 << size;
        for (uint32_t reg = 0; reg < 16; reg++) {
            for (int store = 0; store < 2; store++) {
                for (int fc = 0; fc < 8; fc++) {
                    // 8(A6)
                    const uint16_t code[] = {(uint16_t)(0x0e2e | size << 6), (uint16_t)(reg << 12 | store << 11), 8};
                    Registers r = load(0x271f, code, 3);
                    r.sfc = (uint32_t)(store ? fc ^ 7 : fc);
                    r.dfc = (uint32_t)(store ? fc : fc ^ 7);
                    const uint32_t at = r.a[6] + 8, before = mem.r32(at);
                    start(r);
                    // Fast pages belong to function codes 5 and 6 (supervisor) and 1 and 2 (user). The pages that the
                    // operand must not use have other data
                    static uint8_t page[0x10000];
                    memset(page, 0xee, sizeof page);
                    memcpy(page + CODE, mem.m + CODE, 0x20);
                    if (fc != 5 && fc != 6) cpu.setFastPage(true, 0, page, page);
                    if (fc != 1 && fc != 2) cpu.setFastPage(false, 0, page, page);
                    cpu.step();
                    cpu.clearFastPages();

                    const uint32_t mask = size == 0 ? 0xff : size == 1 ? 0xffff : 0xffffffff;
                    const uint32_t source = reg < 8 ? r.d[reg] : reg < 15 ? r.a[reg - 8] : r.ssp;
                    const uint32_t operand = size == 0 ? before >> 24 : size == 1 ? before >> 16 : before;
                    Registers want = r;
                    want.pc += 6;
                    want.prefetch[0] = want.prefetch[1] = NOP;
                    if (!store) {
                        uint32_t& to = reg < 8 ? want.d[reg] : reg < 15 ? want.a[reg - 8] : want.ssp;
                        const uint32_t sign = size == 0 ? 0x80 : 0x8000;
                        if (reg < 8) to = (to & ~mask) | operand;
                        else to = size == 2 ? operand : (operand ^ sign) - sign;
                    }
                    sameRegisters("MOVES", registers(cpu), want);
                    if (store) {
                        const uint32_t got = mem.r32(at) >> (32 - 8 * bytes);
                        check("MOVES", "memory", got, source & mask);
                        check("MOVES", "memory after it", mem.r16(at + (uint32_t)bytes + (bytes & 1)),
                              (uint16_t)(0x1235 + (at + (uint32_t)bytes + (bytes & 1)) * 0x2b67));
                    }
                    int operands = 0;
                    for (int i = 0; i < mem.count; i++) {
                        const Access& a = mem.log[i];
                        const bool isOperand = a.addr >= DATA && a.addr < DATA + 0x1000;
                        check("MOVES", "function code", a.fc, isOperand ? (unsigned long)fc : 6);
                        if (isOperand) check("MOVES", "direction", a.write, (unsigned long)store);
                        operands += isOperand;
                    }
                    check("MOVES", "operand cycles", (unsigned long)operands, size == 2 ? 2 : 1);
                }
            }
        }
    }
    // MOVES.L A0,(A0)+ and A0,-(A0) store the changed A0 (PRM 6-26, "current implementations")
    for (int predec = 0; predec < 2; predec++) {
        const uint16_t code[] = {(uint16_t)(predec ? 0x0ea0 : 0x0e98), 0x8800};
        const Registers r = load(0x2700, code, 2);
        start(r);
        cpu.step();
        const uint32_t changed = r.a[0] + (predec ? (uint32_t)-4 : 4);
        check("MOVES.L A0,(A0)+ / -(A0)", "A0", registers(cpu).a[0], changed);
        check("MOVES.L A0,(A0)+ / -(A0)", "stored", mem.r32(predec ? changed : r.a[0]), changed);
    }
}

// MOVES with function code 7 uses CPU space, and "no device answers" is a bus error like any other
void testMovesCpuSpaceFault() {
    for (uint16_t store = 0; store < 2; store++) {
        const uint16_t code[] = {0x0e6e, (uint16_t)(store << 11), 8}; // MOVES.W 8(A6),D0 or D0,8(A6)
        Registers r = load(0x2700, code, 3);
        r.sfc = r.dfc = 7;
        start(r);
        mem.cpuSpaceFails = true;
        cpu.step();
        const uint32_t frame = SUPER_STACK - 58;
        check("MOVES, CPU space fault", "PC", registers(cpu).pc, handler(BUS_ERROR));
        check("MOVES, CPU space fault", "SSP", registers(cpu).ssp, frame);
        check("MOVES, CPU space fault", "format/offset word", mem.r16(frame + 6), 0x8008);
        // DF, RW and the function code (UM figure 6-9)
        check("MOVES, CPU space fault", "special status word", mem.r16(frame + 8) & 0x1107, store ? 0x0007 : 0x1107);
        check("MOVES, CPU space fault", "fault address", mem.r32(frame + 10) & 0xffffff, r.a[6] + 8);
        check("MOVES, CPU space fault", "D0", registers(cpu).d[0], r.d[0]);
    }
}

// Inferred, as no manual describes MOVES.L with function code 7: it is two cycles of two bytes, one call each (the bus has
// 16 bits), in the order and at the addresses of MOVES.L with any other function code and the same addressing mode, and
// nothing follows a cycle that failed. The test compares the two and does not say which word comes first
void testMovesCpuSpaceLong() {
    const uint16_t modes[] = {0x0e96, 0x0e9e, 0x0ea6, 0x0eae}; // (A6), (A6)+, -(A6), 8(A6)
    for (uint16_t mode : modes) {
        for (uint16_t store = 0; store < 2; store++) {
            const uint16_t code[] = {mode, (uint16_t)(store << 11), (uint16_t)(mode == 0x0eae ? 8 : NOP)};
            Access memory[2] = {};
            for (int run = 0; run < 3; run++) { // ordinary memory, CPU space, CPU space that fails
                Registers r = load(0x2700, code, 3);
                r.sfc = r.dfc = run ? 7 : 5;
                start(r);
                mem.cpuSpaceFails = run == 2;
                cpu.step();
                int found = 0;
                for (int i = 0; i < mem.count; i++) {
                    const Access& a = mem.log[i];
                    if (a.addr < DATA || a.addr >= DATA + 0x1000) continue;
                    if (found < 2) {
                        if (!run) memory[found] = a;
                        check("MOVES.L, CPU space", "function code", a.fc, r.sfc);
                        check("MOVES.L, CPU space", "size", a.size, 2);
                        check("MOVES.L, CPU space", "address", a.addr, memory[found].addr);
                        check("MOVES.L, CPU space", "value", a.value, memory[found].value);
                        check("MOVES.L, CPU space", "direction", a.write, store);
                    }
                    found++;
                }
                check("MOVES.L, CPU space", "cycles", (unsigned long)found, run == 2 ? 1 : 2);
            }
        }
    }
}

void testRtd() {
    const uint16_t displacements[] = {0, 2, 0x0010, 0x7ffe, 0x8000, 0xfffc};
    for (int user = 0; user < 2; user++) {
        for (uint16_t d : displacements) {
            const uint16_t code[] = {0x4e74, d};
            Registers r = load(user ? 0x001f : 0x2700, code, 2), want = r;
            uint32_t& sp = user ? r.usp : r.ssp;
            sp -= 4;
            mem.w32(sp, CODE + 0x200);
            want.pc = CODE + 0x200;
            want.prefetch[0] = want.prefetch[1] = NOP;
            (user ? want.usp : want.ssp) += (uint32_t)(int32_t)(int16_t)d;
            start(r);
            checkClocks("RTD", "cycles", (unsigned long)cpu.step(), (unsigned long)cost("9-18", "RTD", 0).clocks);
            sameRegisters("RTD", registers(cpu), want);
        }
    }
}

// A word with zeros above the flags, also in user mode
void testMoveFromCcr() {
    for (uint16_t ccr = 0; ccr < 32; ccr++) {
        for (int super = 0; super < 2; super++) {
            const uint16_t sr = (uint16_t)(ccr | (super ? 0x2300 : 0));
            const uint16_t toD0[] = {0x42c0}, toMemory[] = {0x42f8, (uint16_t)RESULT};
            Registers r = load(sr, toD0, 1);
            start(r);
            cpu.step();
            check("MOVE CCR,D0", "D0", registers(cpu).d[0], (r.d[0] & 0xffff0000) | ccr);
            check("MOVE CCR,D0", "SR", registers(cpu).sr, sr);
            start(load(sr, toMemory, 2));
            cpu.step();
            check("MOVE CCR,(xxx).W", "memory", mem.r16(RESULT), ccr);
            check("MOVE CCR,(xxx).W", "SR", registers(cpu).sr, sr);
            for (int i = 0; i < mem.count; i++)
                expect("MOVE CCR,(xxx).W", "the operand is read", mem.log[i].write || mem.log[i].addr != RESULT);
        }
    }
}

// Privileged; in supervisor mode it gives all of SR
void testMoveFromSr() {
    checkTraps(kMoveFromSrTraps);
    checkNotTraced(0x40c0, PRIVILEGE);
    for (uint16_t ccr = 0; ccr < 32; ccr++) {
        const uint16_t sr = 0x2300 | ccr, code[] = {0x40c0};
        const Registers r = load(sr, code, 1);
        start(r);
        cpu.step();
        check("MOVE SR,D0", "D0", registers(cpu).d[0], (r.d[0] & 0xffff0000) | sr);
        check("MOVE SR,D0", "SR", registers(cpu).sr, sr);
    }
}

// Reset clears VBR and reads the vectors at 0 from supervisor program space (UM 6.3.1, table 6-2). SFC and DFC are not
// mentioned, so they are not checked. A saved state holds all three registers
void testResetAndState() {
    const uint16_t nop[] = {NOP};
    Registers r = load(0x0000, nop, 1);
    r.sfc = 3;
    r.dfc = 6;
    start(r);
    m68k::CpuState state;
    cpu.saveState(state);
    mem.w32(0, 0x7800);
    mem.w32(4, CODE + 0x40);
    cpu.reset();
    const Registers after = registers(cpu);
    Registers copy = after;
    check("reset", "VBR", copy.vbr, 0);
    check("reset", "SSP", after.ssp, 0x7800);
    check("reset", "PC", after.pc, CODE + 0x40);
    check("reset", "SR without the flags", after.sr & 0xff00, 0x2700);
    for (int i = 0; i < mem.count; i++) check("reset", "function code", mem.log[i].fc, 6);

    static Cpu other(&mem);
    expect("state", "loadState() refused the state", other.loadState(state));
    copy = registers(other);
    check("state", "VBR", copy.vbr, VECTORS);
    check("state", "SFC", copy.sfc, 3);
    check("state", "DFC", copy.dfc, 6);
}

} // namespace

int main(int argc, char** argv) {
    const Group groups[] = {
        {"testTraps", testTraps},
        {"testTrace", testTrace},
        {"testInterrupts", testInterrupts},
        {"testRteShort", testRteShort},
        {"testRteFormat", testRteFormat},
        {"testResetAndState", testResetAndState},
        {"testMoveFromSr", testMoveFromSr},
        {"testMoveFromCcr", testMoveFromCcr},
        {"testRtd", testRtd},
        {"testMovec", testMovec},
        {"testMoves", testMoves},
        {"testMovesCpuSpaceFault", testMovesCpuSpaceFault},
        {"testMovesCpuSpaceLong", testMovesCpuSpaceLong},
        {"testBreakpoint", testBreakpoint},
    };
    return runGroups("exception_test", groups, argc, argv);
}
