// The exceptions of the MC68060 (M14.1): the frames $0, $2, $3 and $4, RTE, address errors, trace, interrupts and the
// first instruction of a handler, the order of exceptions, the line F words, and the bus cycles of misaligned operands,
// CAS and MOVES.
//
// Sources:
// - UM: M68060 User's Manual (M68060UM/AD, Rev. 1): 4-20 (MOVES), 7-9, 7-10 (misaligned operands), 7-29 (CAS), 7-34
//   (interrupts), 7-36 (breakpoint cycle), 8-1 to 8-21 (exceptions, priorities, frames, RTE), 11-1, 11-2 (interrupts,
//   one stack), 11-4, 11-5 (PTEST, trace on change of flow), D-11 to D-26 (CPUSH, FRESTORE, FSAVE, MOVEC, PLPA,
//   PFLUSH)
// - PRM: M68000 Family Programmer's Reference Manual: the condition codes of CHK and DIV, the encodings of CINV
//   (6-4), PFLUSH, MOVE16 and the FP instructions
// - The design on yac68k issue #18, sections 1 and 2, for the choices of yac68k
//
// Choices, where the manual is silent or says two things:
// - PTEST is a line F word, vector 11 (UM 8-9; 11-4 calls it an illegal instruction exception).
// - CINV and CPUSH with scope 0 are line F words too (by the same page 8-9; D-12, CPUSH, and PRM 6-4, CINV, have
//   "causes illegal instruction trap").
// - FSAVE and FRESTORE with an addressing mode that they lack are line F words.
// - After an odd vector the stacked PC is that of the instruction that caused the first exception, and for an interrupt
//   that of the next instruction ("the instruction that caused the address error", UM 8-7).
// - The encoding T = 1 with bit 14 = 1 traces: the 68060 has no bit 14, and 11-5 is about bit 14 alone.
// - At an address error the instruction has done everything else, as in the model of the 68040 (README): BSR and JSR
//   have pushed the return address, RTS, RTR and RTD have popped theirs, DBcc has counted. The manual says it for RTE
//   only, which has done nothing (8-19). A Bcc or DBcc to an odd address takes the exception also when it does not
//   branch (8-7: "in which the branch target address is odd").
// - PC-relative operands are read as data (README; the manual gives program space to instructions only).
//
// Not compared: clocks, and the order in which a frame is written (UM 8-19: "not necessarily" in sequence). Later
// steps: the FPU (#190), PFLUSH and PLPA (#192), access errors (#193; here only the frame $4 of a simple read, write
// and instruction fetch, without LK, MA, SIZE and the registers), CINV, CPUSH and MOVE16 (#194). LPSTOP and more of
// vector 61: unimplemented_test.cpp.
//
// Written without reading the core.
#include "model_bus.h"

#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif

namespace {

using namespace m68060_test;

Mem mem;
m68k::Cpu cpu(&mem);
Storage storage;

uint32_t pcOf() { return cpu.pc(); }
uint16_t srOf() {
    Registers r;
    cpu.getRegisters(r);
    return r.sr;
}

void checkStacking(const char* name, uint32_t sp, uint32_t size, int vector, int first = 0) {
    checkStacking(mem, name, sp, size, vector, first);
}

// ---- The exceptions of instructions (UM 8-7 to 8-12, Table 8-1, 8-19 to 8-21) ----

struct Trap {
    const char* name;
    uint16_t sr; // S and the CCR
    int vector, format;
    int pc; // the stacked PC, from CODE. The address field of a frame $2 is CODE, the instruction
    int n;
    uint16_t words[5];
};
const Trap kTraps[] = {
    // Illegal instructions, line A and line F: the PC of the instruction
    {"ILLEGAL", 0x2000, 4, 0, 0, 1, {0x4afc}},
    {"ILLEGAL, user", 0x0000, 4, 0, 0, 1, {0x4afc}},
    {"$4AFA", 0x2000, 4, 0, 0, 1, {0x4afa}},
    {"CALLM #0,(A0)", 0x2000, 4, 0, 0, 2, {0x06d0, 0x0000}},
    {"RTM D0", 0x2000, 4, 0, 0, 1, {0x06c0}},
    {"BKPT #3", 0x2000, 4, 0, 0, 1, {0x484b}},
    {"MOVEC MSP,D0", 0x2000, 4, 0, 0, 2, {0x4e7a, 0x0803}},
    {"MOVEC D0,MMUSR", 0x2000, 4, 0, 0, 2, {0x4e7b, 0x0805}},
    {"CHK2.B D0 (not an addressing mode of it)", 0x2000, 4, 0, 0, 2, {0x00c0, 0x0800}},
    {"line A", 0x2000, 10, 0, 0, 1, {0xa123}},
    {"line A, user", 0x0000, 10, 0, 0, 1, {0xa123}},
    {"PTESTR (A0)", 0x2000, 11, 0, 0, 1, {0xf568}},
    {"PTESTW (A0), user", 0x0000, 11, 0, 0, 1, {0xf548}},
    {"68030 PMOVE (A0),TC", 0x2000, 11, 0, 0, 2, {0xf010, 0x4000}},
    {"68030 PMOVE (A0),TC, user", 0x0000, 11, 0, 0, 2, {0xf010, 0x4000}},
    {"line F with ID 7", 0x2000, 11, 0, 0, 1, {0xfe00}},
    // Privileged instructions in user mode (UM 8-9)
    {"RESET, user", 0x0000, 8, 0, 0, 1, {0x4e70}},
    {"STOP, user", 0x0000, 8, 0, 0, 2, {0x4e72, 0x2700}},
    {"RTE, user", 0x0000, 8, 0, 0, 1, {0x4e73}},
    {"MOVE to SR, user", 0x0000, 8, 0, 0, 2, {0x46fc, 0x2700}},
    {"MOVE from SR, user", 0x0000, 8, 0, 0, 1, {0x40c0}},
    {"ORI to SR, user", 0x0000, 8, 0, 0, 2, {0x007c, 0x0000}},
    {"ANDI to SR, user", 0x0000, 8, 0, 0, 2, {0x027c, 0xffff}},
    {"EORI to SR, user", 0x0000, 8, 0, 0, 2, {0x0a7c, 0x0000}},
    {"MOVE USP, user", 0x0000, 8, 0, 0, 1, {0x4e60}},
    {"MOVEC, user", 0x0000, 8, 0, 0, 2, {0x4e7a, 0x0808}},
    {"MOVES, user", 0x0000, 8, 0, 0, 2, {0x0e10, 0x1000}},
    {"PFLUSHA, user", 0x0000, 8, 0, 0, 1, {0xf518}},
    {"PLPAW (A0), user", 0x0000, 8, 0, 0, 1, {0xf588}},
    {"PLPAR (A0), user", 0x0000, 8, 0, 0, 1, {0xf5c8}},
    {"CINVA DC, user", 0x0000, 8, 0, 0, 1, {0xf458}},
    {"CPUSHA BC, user", 0x0000, 8, 0, 0, 1, {0xf4f8}},
    {"FSAVE -(A0), user", 0x0000, 8, 0, 0, 1, {0xf320}},
    {"FRESTORE (A0)+, user", 0x0000, 8, 0, 0, 1, {0xf358}},
    // Traps: the PC of the next instruction
    {"TRAP #0", 0x2000, 32, 0, 2, 1, {0x4e40}},
    {"TRAP #15, user", 0x001f, 47, 0, 2, 1, {0x4e4f}},
    {"TRAPV", 0x2002, 7, 2, 2, 1, {0x4e76}},
    {"TRAPT", 0x2000, 7, 2, 2, 1, {0x50fc}},
    {"TRAPT.W, user", 0x0000, 7, 2, 4, 2, {0x50fa, 0x1234}},
    {"TRAPNE.L", 0x2000, 7, 2, 6, 3, {0x56fb, 0x1234, 0x5678}},
    {"CHK.W #1,D1", 0x2000, 6, 2, 4, 2, {0x43bc, 0x0001}},
    {"CHK.L #1,D1, user", 0x0000, 6, 2, 6, 3, {0x433c, 0x0000, 0x0001}},
    {"DIVU.W #0,D1", 0x2000, 5, 2, 4, 2, {0x82fc, 0x0000}},
    {"DIVS.W #0,D1, user", 0x0000, 5, 2, 4, 2, {0x83fc, 0x0000}},
    {"DIVU.L #0,D1", 0x2000, 5, 2, 8, 4, {0x4c7c, 0x1001, 0x0000, 0x0000}},
    {"DIVS.L #0,D1", 0x2000, 5, 2, 8, 4, {0x4c7c, 0x1801, 0x0000, 0x0000}},
};

// The step after an exception runs the handler's first NOP: no trace exception is pending
void checkHandlerRuns(const char* name, int v, uint32_t sp) {
    cpu.step();
    Registers r;
    cpu.getRegisters(r);
    check(name, "PC after the first instruction of the handler", r.pc, handler(v) + 2);
    check(name, "SSP after the first instruction of the handler", r.ssp, sp);
}

void testTraps() {
    fill(mem);
    // M is stored but changes no stack (UM 11-1); a traced instruction with an exception of group 2 or 3 gets no trace
    // exception after it (UM 8-11, 8-18)
    const uint16_t kModes[] = {0, T, M, M | T, 0x0700, 0x001f};
    for (const Trap& t : kTraps)
        for (uint16_t mode : kModes) {
            const bool arithmetic = t.vector == 5 || t.vector == 6;
            if (mode == 0x001f && !arithmetic) continue; // the condition codes decide others
            char name[96];
            const uint16_t sr = (uint16_t)(t.sr | mode);
            snprintf(name, sizeof name, "%s, SR %04x", t.name, sr);
            program(mem, t.words, t.n);
            start(cpu, mem, sr);
            Registers before, r;
            cpu.getRegisters(before);
            cpu.step();
            cpu.getRegisters(r);
            const uint32_t size = frameSize(t.format), sp = SSP - size;
            // The condition codes that are defined, X among them: CHK above the bound N = 0 (PRM 4-69), a division by
            // zero C = 0 (4-92, 4-96)
            uint16_t ccr = sr & 0x1f;
            if (arithmetic) {
                const uint16_t defined = t.vector == 5 ? 0x11 : 0x18;
                ccr = (uint16_t)((mem.get(sp, 2) & 0x1f & ~defined) | (sr & 0x10));
            }
            const uint16_t stacked = (uint16_t)((sr & 0xffe0) | ccr);
            if (checkFrame(name, cpu, mem, sp, t.format, t.vector, stacked, CODE + (uint32_t)t.pc, CODE)) {
                checkHandlerSr(name, cpu, stacked);
                checkStacking(name, sp, size, t.vector);
                expect(name, "a general register changed", memcmp(r.d, before.d, sizeof r.d) == 0 &&
                                                               memcmp(r.a, before.a, sizeof r.a) == 0 &&
                                                               r.usp == before.usp);
            }
            checkHandlerRuns(name, t.vector, sp);
            mem.undo();
        }
}

// The vector comes from VBR + 4 * vector (UM 8-3)
void testVectorBase() {
    const char* name = "TRAP #2 with VBR = $20000";
    fill(mem);
    program(mem, 0x4e42, NOP);
    mem.put(0x20000 + 4 * 34, 4, 0x00055550);
    start(cpu, mem, 0x2000);
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0x20000;
    expect(name, "setControlRegisters() refused", cpu.setControlRegisters(c));
    cpu.step();
    check(name, "PC", pcOf(), 0x00055550);
    check(name, "vector offset in the frame", mem.get(SSP - 2, 2), 4 * 34);
    mem.undo();
}

// ---- Address errors (UM 8-7, 8-20): frame $2, the PC of the instruction, the target with bit 0 cleared ----

void testAddressErrors() {
    fill(mem);
    // A0 = $3001; the return addresses on the stack are odd
    const struct {
        const char* name;
        uint32_t target;
        int push, pop; // what the instruction does to the stack (choice)
        int n;
        uint16_t words[3];
    } kCases[] = {
        {"BRA.B, odd", CODE + 3, 0, 0, 1, {0x6001}},
        {"BRA.B, odd, back", CODE + 2 - 15, 0, 0, 1, {0x60f1}},
        {"BRA.W, odd", CODE + 0x105, 0, 0, 2, {0x6000, 0x0103}},
        {"BRA.L, odd", CODE + 0x105, 0, 0, 3, {0x60ff, 0x0000, 0x0103}},
        {"BNE.B, odd, taken", CODE + 0x21, 0, 0, 1, {0x661f}},
        {"BNE.W, odd, taken", CODE + 0x105, 0, 0, 2, {0x6600, 0x0103}},
        {"BEQ.B, odd, not taken", CODE + 0x21, 0, 0, 1, {0x671f}},
        {"BEQ.W, odd, not taken", CODE + 0x105, 0, 0, 2, {0x6700, 0x0103}},
        {"BEQ.L, odd, not taken", CODE + 0x105, 0, 0, 3, {0x67ff, 0x0000, 0x0103}},
        {"DBF, odd, taken", CODE + 0x105, 0, 0, 2, {0x51c9, 0x0103}},
        {"DBNE, odd, not taken", CODE + 0x105, 0, 0, 2, {0x56c9, 0x0103}},
        {"DBT, odd, not taken", CODE + 0x105, 0, 0, 2, {0x50c9, 0x0103}},
        {"JMP (A0), odd", 0x3001, 0, 0, 1, {0x4ed0}},
        {"JMP (xxx).L, odd", 0x12345, 0, 0, 3, {0x4ef9, 0x0001, 0x2345}},
        {"BSR.B, odd", CODE + 0x21, 4, 0, 1, {0x611f}},
        {"BSR.W, odd", CODE + 0x105, 4, 0, 2, {0x6100, 0x0103}},
        {"BSR.L, odd", CODE + 0x105, 4, 0, 3, {0x61ff, 0x0000, 0x0103}},
        {"JSR (A0), odd", 0x3001, 4, 0, 1, {0x4e90}},
        {"RTS, odd", 0x2345, 0, 4, 1, {0x4e75}},
        {"RTR, odd", 0x2345, 0, 6, 1, {0x4e77}},
        {"RTD, odd", 0x2345, 0, 0x14, 2, {0x4e74, 0x0010}},
    };
    const uint16_t kSr[] = {0x2000, 0x0000, 0x2000 | T, T, 0x3000, 0x2700};
    for (const auto& k : kCases)
        for (uint16_t sr : kSr) {
            char name[64];
            snprintf(name, sizeof name, "%s, SR %04x", k.name, sr);
            program(mem, k.words, k.n);
            const bool ret = k.words[0] >= 0x4e74 && k.words[0] <= 0x4e77;
            if (ret) {
                const uint32_t at = k.words[0] == 0x4e77 ? 2 : 0;
                mem.put(SSP + at, 4, k.target);
                mem.put(USP + at, 4, k.target);
                if (at) mem.put(SSP, 2, 0x0a), mem.put(USP, 2, 0x0a); // RTR: N and V
            }
            start(cpu, mem, sr, true);
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            const uint32_t moved = (uint32_t)(k.pop - k.push);
            const uint32_t sp = SSP - 12 + (sr & S ? moved : 0);
            check(name, "USP", r.usp, USP + (sr & S ? 0 : moved));
            if (k.push) check(name, "return address", mem.get((sr & S ? SSP : USP) - 4, 4), CODE + 2 * (uint32_t)k.n);
            check(name, "D1", r.d[1], k.words[0] == 0x51c9 ? 0x20041 : 0x20042);
            const uint16_t loaded = k.words[0] == 0x4e77 ? (uint16_t)(sr | 0x0a) : sr; // RTR has popped the CCR
            if (checkFrame(name, cpu, mem, sp, 2, 3, loaded, CODE, k.target & ~1u)) checkHandlerSr(name, cpu, loaded);
            checkHandlerRuns(name, 3, sp); // a traced instruction with an address error is not traced (UM 8-10)
            mem.undo();
        }
    // DBF whose count expires does not branch either, and has counted
    {
        const char* name = "DBF, odd, count expired";
        const uint16_t w[] = {0x51c9, 0x0103};
        program(mem, w, 2);
        start(cpu, mem, 0x2000);
        Registers r;
        cpu.getRegisters(r);
        r.d[1] = 0;
        cpu.setRegisters(r);
        cpu.step();
        checkFrame(name, cpu, mem, SSP - 12, 2, 3, 0x2000, CODE, CODE + 0x104);
        cpu.getRegisters(r);
        check(name, "D1", r.d[1], 0xffff);
        mem.undo();
    }
    // An odd vector: the first frame, then the address error (UM 8-7)
    const struct {
        const char* name;
        uint16_t op, sr;
        int vector, level;
        uint32_t pc; // stacked in the first frame
    } kVectors[] = {{"odd vector of TRAP #0", 0x4e40, 0x2000, 32, 0, CODE + 2},
                    {"odd vector of TRAP #0, M and trace", 0x4e40, 0x3000 | T, 32, 0, CODE + 2},
                    {"odd vector of line A, user", 0xa000, 0x0000, 10, 0, CODE},
                    {"odd vector of an interrupt", NOP, 0x3000, 27, 3, CODE}};
    for (const auto& k : kVectors) {
        program(mem, k.op, NOP);
        mem.put(4 * (uint32_t)k.vector, 4, 0x41235);
        start(cpu, mem, k.sr);
        mem.cpu = &cpu;
        cpu.setIPL(k.level);
        cpu.step();
        mem.cpu = nullptr;
        // The SR of the handler that was to start
        uint16_t inner = (uint16_t)((k.sr | S) & ~T);
        if (k.level) inner = (uint16_t)((inner & ~(M | 0x0700)) | k.level << 8);
        checkFrame(k.name, cpu, mem, SSP - 20, 2, 3, inner, CODE, 0x41234);
        check(k.name, "first frame: SR", mem.get(SSP - 8, 2), k.sr);
        check(k.name, "first frame: PC", mem.get(SSP - 6, 4), k.pc);
        check(k.name, "first frame: format and vector offset", mem.get(SSP - 2, 2), formatWord(0, k.vector));
        mem.undo();
    }
    // The vector of the address error is odd, and the PC of the reset vector: a double bus fault (UM 8-7, 8-14)
    {
        const char* name = "odd vector of the address error";
        program(mem, 0x6001, NOP);
        mem.put(4 * 3, 4, 0x41235);
        start(cpu, mem, 0x2000);
        cpu.step();
        expect(name, "not halted", cpu.halted());
        cpu.setIPL(7);
        cpu.step();
        checkStacking(name, SSP - 12, 12, 3); // the first frame alone: a halted CPU writes nothing (UM 8-7)
        expect(name, "an interrupt ended the halted state", cpu.halted());
        cpu.setIPL(0);
        mem.undo();
        name = "odd reset vector";
        mem.put(4, 4, CODE + 1);
        mem.count = 0;
        cpu.reset();
        cpu.step();
        expect(name, "not halted", cpu.halted());
        for (int i = 0; i < mem.count; i++) expect(name, "a write", mem.log[i].kind == 'r');
        mem.undo();
        cpu.reset();
        expect(name, "halted after another reset", !cpu.halted());
    }
}

// ---- BKPT (UM 7-36, 8-11): one read cycle at address 0 in CPU space, then vector 4 however it ends ----

void testBreakpoint() {
    fill(mem);
    for (int n = 0; n < 8; n++)
        for (int answered = 0; answered < 3; answered++) { // 2: a bus error
            char name[64];
            snprintf(name, sizeof name, "BKPT #%d%s", n, answered == 2 ? ", bus error" : answered ? ", answered" : "");
            program(mem, (uint16_t)(0x4848 + n), NOP);
            start(cpu, mem, 0x2000);
            mem.answer = answered == 1;
            mem.fail = answered == 2;
            mem.cpu = &cpu;
            mem.answerValue = 0x7055; // MOVEQ #$55,D0: a 68020 would run it
            mem.cpuAddr = 0xffffffff;
            cpu.step();
            mem.answer = mem.fail = false;
            mem.cpu = nullptr;
            checkFrame(name, cpu, mem, SSP - 8, 0, 4, 0x2000, CODE);
            check(name, "breakpoint cycles", (unsigned long long)mem.cpuReads, 1);
            check(name, "writes in CPU space", (unsigned long long)mem.cpuWrites, 0);
            check(name, "address", mem.cpuAddr, 0);
            Registers r;
            cpu.getRegisters(r);
            check(name, "D0", r.d[0], 0x40);
            mem.undo();
        }
}

// UM60 Table 10-26 has no row for BKPT: it takes that of the illegal instruction, with its cycle in CPU space (a choice
// of the README). RTE of the frame $3 takes the time of $2
void testTimes() {
    fill(mem);
    int clocks[4];
    const uint16_t ops[] = {0x4afc, 0x4848, RTE, RTE}; // ILLEGAL, BKPT, RTE with $2 and with $3
    for (int i = 0; i < 4; i++) {
        program(mem, ops[i], NOP);
        start(cpu, mem, 0x2700);
        if (i >= 2) {
            mem.put(SSP, 2, 0x2700);
            mem.put(SSP + 2, 4, CODE);
            mem.put(SSP + 6, 2, formatWord(i, 33));
        }
        clocks[i] = cpu.step();
        mem.undo();
    }
    check("BKPT", "clocks of ILLEGAL", (unsigned long long)clocks[1], (unsigned long long)clocks[0]);
    check("RTE, format $3", "clocks", (unsigned long long)clocks[3], (unsigned long long)clocks[2]);
}

// ---- RTE (UM 8-19 to 8-21) ----

void putFrame(uint32_t sp, uint16_t sr, uint32_t pc, int format, int v) {
    mem.put(sp, 2, sr);
    mem.put(sp + 2, 4, pc);
    mem.put(sp + 6, 2, formatWord(format, v));
    for (uint32_t i = 8; i < 0x5c; i += 2) mem.put(sp + i, 2, 0xa5a5);
}

void testRte() {
    fill(mem);
    const uint16_t kSr[] = {0x2000, 0x2700, 0x2000 | T, 0x3000, 0x3000 | T};
    const uint16_t kNew[] = {0x2015, 0x001f, 0x3304, 0x0700, 0x1700, 0xa000, 0x8000};
    const int kVectors[] = {2, 33, 255};
    for (uint16_t sr : kSr)
        for (uint16_t next : kNew)
            for (int odd = 0; odd < 2; odd++)
                for (int v : kVectors)
                    for (int format = 0; format < 16; format++) {
                        char name[96];
                        snprintf(name, sizeof name, "RTE, format $%x, vector %d, SR %04x to %04x%s", format, v, sr,
                                 next, odd ? ", odd PC" : "");
                        const uint32_t pc = 0x2000 + (uint32_t)odd, size = frameSize(format);
                        program(mem, RTE, NOP);
                        putFrame(SSP, next, pc, format, v);
                        start(cpu, mem, sr);
                        cpu.step();
                        // Only SR, PC and format are read, whatever the format (UM 8-19)
                        for (int i = 0; i < mem.count; i++)
                            if (mem.log[i].kind == 'r' && mem.log[i].addr >= 0x400)
                                expect(name, "a read outside SR, PC and format",
                                       mem.log[i].addr >= SSP &&
                                           mem.log[i].addr + (uint32_t)mem.log[i].size <= SSP + 8);
                        // The format word is looked at before SR and the upper half of the PC are read (UM 8-19)
                        for (int i = 0; i < mem.count && !size; i++)
                            expect(name, "SR read with an invalid format",
                                   mem.log[i].kind != 'r' || mem.log[i].addr + (uint32_t)mem.log[i].size <= SSP ||
                                       mem.log[i].addr >= SSP + 4);
                        // The format first, then the PC. The new frame has the SR of before RTE and the PC of RTE, and
                        // lies below the old one, because the SSP moves only with a valid format and PC (UM 8-19)
                        if (!size || odd) {
                            const uint32_t sp = SSP - (size ? 12 : 8);
                            if (size ? checkFrame(name, cpu, mem, sp, 2, 3, sr, CODE, 0x2000)
                                     : checkFrame(name, cpu, mem, sp, 0, 14, sr, CODE))
                                checkHandlerSr(name, cpu, sr);
                            check(name, "the old frame: SR", mem.get(SSP, 2), next);
                            check(name, "the old frame: PC", mem.get(SSP + 2, 4), pc);
                            check(name, "the old frame: format", mem.get(SSP + 6, 2), formatWord(format, v));
                            checkHandlerRuns(name, size ? 3 : 14, sp);
                            mem.undo();
                            continue;
                        }
                        Registers r;
                        cpu.getRegisters(r);
                        if (sr & T) { // traced (UM 8-10), with the SR and PC that RTE has loaded
                            if (checkFrame(name, cpu, mem, SSP + size - 12, 2, 9, next, 0x2000, CODE))
                                checkHandlerSr(name, cpu, next);
                        } else {
                            check(name, "PC", r.pc, 0x2000);
                            check(name, "SR", r.sr, next);
                            check(name, "SSP", r.ssp, SSP + size);
                            check(name, "bytes written", (unsigned long long)mem.jN, 18 + 92);
                        }
                        check(name, "USP", r.usp, USP);
                        mem.undo();
                    }
}

// ---- Trace (UM 8-10, 8-11, 11-5) ----

// Every first word, run without trace and with it. If the first run takes an exception, the second one takes the same
// and no trace. Otherwise it ends in a trace exception with the state that the first run left. Bit 14 of the SR, the
// "trace on change of flow" of the 68020 to 68040, does nothing
void testTrace() {
    fill(mem);
    const uint16_t kExt[] = {0x3000, 0x0000};
    long traced = 0, exceptions = 0;
    for (int user = 0; user < 2; user++)
        for (uint16_t ext : kExt)
            for (unsigned o = 0; o <= 0xffff; o++) {
                const uint16_t op = (uint16_t)o, sr = user ? 0x0000 : 0x2000;
                // Below: STOP, RTE and what writes the SR
                if (op == 0x4e72 || op == RTE || op == 0x007c || op == 0x027c || op == 0x0a7c ||
                    (op & 0xffc0) == 0x46c0)
                    continue;
                char name[80];
                snprintf(name, sizeof name, "trace, opcode %04x, ext %04x, SR %04x", op, ext, sr);
                program(mem, op, ext);
                start(cpu, mem, sr);
                cpu.step();
                Registers a, b;
                cpu.getRegisters(a);
                const int v = vectorOf(a.pc);
                const uint32_t frame = v ? mem.get(a.ssp + 6, 2) : 0;
                // What it changed, and the values
                const int changes = mem.jN - 18;
                static uint8_t after[256];
                static uint32_t where[256];
                expect(name, "too many bytes written", changes <= 256);
                for (int i = 0; i < changes && i < 256; i++) {
                    where[i] = mem.jAddr[18 + i];
                    after[i] = mem.m[where[i]];
                }
                const bool halted = cpu.halted(), stopped = cpu.stopped();
                expect(name, "halted or stopped", !halted && !stopped);
                mem.undo();
                program(mem, op, ext);
                start(cpu, mem, (uint16_t)(sr | BIT14));
                cpu.step();
                cpu.getRegisters(b);
                expect(name, "bit 14 of the SR changed the instruction",
                       a.pc == b.pc && a.sr == b.sr && a.ssp == b.ssp && a.usp == b.usp &&
                           memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0);
                mem.undo();
                for (int bit14 = 0; bit14 < 2; bit14++) {
                    program(mem, op, ext);
                    start(cpu, mem, (uint16_t)(sr | T | (bit14 ? BIT14 : 0)));
                    cpu.step();
                    cpu.getRegisters(b);
                    if (v) {
                        exceptions++;
                        check(name, "PC (the handler of the exception)", b.pc, a.pc);
                        check(name, "SSP (one frame)", b.ssp, a.ssp);
                        check(name, "format and vector offset", mem.get(b.ssp + 6, 2), frame);
                        check(name, "T in the stacked SR", mem.get(b.ssp, 2) & T, T);
                        checkHandlerRuns(name, v, a.ssp);
                    } else {
                        traced++;
                        // MOVE from SR reads T, the only difference: in Dn or in memory
                        const bool readsSr = (op & 0xffc0) == 0x40c0;
                        if (readsSr && !(op & 0x38)) {
                            check(name, "the SR read", b.d[op & 7], a.d[op & 7] | T);
                            b.d[op & 7] = a.d[op & 7];
                        }
                        if (checkFrame(name, cpu, mem, a.ssp - 12, 2, 9, (uint16_t)(a.sr | T), a.pc, CODE)) {
                            checkHandlerSr(name, cpu, a.sr);
                            expect(name, "the traced instruction left other registers",
                                   memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 &&
                                       a.usp == b.usp);
                            for (int i = 0; i < changes && i < 256 && !readsSr; i++)
                                if (where[i] - (a.ssp - 12) >= 12)
                                    expect(name, "the traced instruction left other bytes",
                                           mem.m[where[i]] == after[i]);
                        }
                        checkHandlerRuns(name, 9, a.ssp - 12);
                    }
                    mem.undo();
                }
            }
    printf("  trace: %ld traced, %ld exceptions without trace\n", traced, exceptions);
    // T at the start of the instruction decides (UM 8-10), and the frame has the SR that the instruction loaded
    const struct {
        const char* name;
        uint16_t sr, op, value, after;
        bool traced;
    } kWrites[] = {{"MOVE #$2000,SR, traced", 0xa000, 0x46fc, 0x2000, 0x2000, true},
                   {"MOVE #$A000,SR, traced", 0xa000, 0x46fc, 0xa000, 0xa000, true},
                   {"MOVE #$A000,SR, not traced", 0x2000, 0x46fc, 0xa000, 0xa000, false},
                   {"MOVE #0,SR, traced", 0xa000, 0x46fc, 0x0000, 0x0000, true},
                   {"MOVE #$C000,SR, traced", 0xb71f, 0x46fc, 0xc000, 0x8000, true},
                   {"ANDI #$7FFF,SR, traced", 0xb705, 0x027c, 0x7fff, 0x3705, true},
                   {"ORI #$8000,SR, not traced", 0x2000, 0x007c, 0x8000, 0xa000, false},
                   {"EORI #$8000,SR, traced", 0xa000, 0x0a7c, 0x8000, 0x2000, true},
                   {"STOP #$2000, traced", 0xa000, 0x4e72, 0x2000, 0x2000, true},
                   {"STOP #$A700, traced", 0xa000, 0x4e72, 0xa700, 0xa700, true},
                   {"STOP #$3004, traced", 0xa700, 0x4e72, 0x3004, 0x3004, true}};
    for (const auto& k : kWrites) {
        const uint16_t w[] = {k.op, k.value};
        program(mem, w, 2);
        start(cpu, mem, k.sr);
        cpu.step();
        expect(k.name, "stopped (a traced STOP never stops, UM 8-11)", !cpu.stopped());
        if (k.traced) {
            if (checkFrame(k.name, cpu, mem, SSP - 12, 2, 9, k.after, CODE + 4, CODE))
                checkHandlerSr(k.name, cpu, k.after);
            checkHandlerRuns(k.name, 9, SSP - 12);
        } else {
            check(k.name, "PC", pcOf(), CODE + 4);
            check(k.name, "SR", srOf(), k.after);
            cpu.step(); // the next instruction is traced
            checkFrame(k.name, cpu, mem, SSP - 12, 2, 9, k.after, CODE + 6, CODE + 4);
        }
        mem.undo();
    }
    // STOP that sets T but began without it: it stops, and the interrupt that ends it stacks T
    {
        const char* name = "STOP #$A000, not traced";
        const uint16_t w[] = {0x4e72, 0xa000};
        program(mem, w, 2);
        start(cpu, mem, 0x2700);
        mem.cpu = &cpu;
        cpu.step();
        expect(name, "not stopped", cpu.stopped());
        cpu.step();
        expect(name, "not stopped without an interrupt", cpu.stopped());
        cpu.setIPL(2);
        cpu.step();
        expect(name, "still stopped", !cpu.stopped());
        checkFrame(name, cpu, mem, SSP - 8, 0, 26, 0xa000, CODE + 4);
        mem.cpu = nullptr;
        mem.undo();
    }
}

// ---- Interrupts (UM 8-12 to 8-15, 7-34, 11-1, 11-2) ----

// An interrupt was taken: one frame $0, the mask is the level, T and M are clear
void checkInterrupt(const char* name, uint32_t sp, uint16_t sr, uint32_t pc, int level, int vector = -1) {
    const int v = vector < 0 ? 24 + level : vector;
    if (!checkFrame(name, cpu, mem, sp, 0, v, sr, pc)) return;
    check(name, "SR: S set, T and M clear, the mask is the level", srOf(),
          (uint16_t)(((sr | S) & ~(T | M | 0x0700)) | level << 8));
}

void testInterrupts() {
    fill(mem);
    mem.cpu = &cpu;
    // Every level against every mask (UM Table 8-2). Level 7 is taken with mask 7 too, because it is a change
    for (int mask = 0; mask < 8; mask++)
        for (int level = 1; level < 8; level++) {
            char name[64];
            snprintf(name, sizeof name, "interrupt level %d, mask %d", level, mask);
            program(mem, NOP, NOP);
            const uint16_t sr = (uint16_t)(0x2000 | mask << 8);
            start(cpu, mem, sr);
            cpu.setIPL(level);
            cpu.step();
            if (level > mask || level == 7) {
                checkInterrupt(name, SSP - 8, sr, CODE, level);
                check(name, "acknowledge cycles", (unsigned long long)mem.acks, 1);
                check(name, "level of the acknowledge cycle", (unsigned long long)mem.ackLevel,
                      (unsigned long long)level);
            } else {
                check(name, "PC (no interrupt)", pcOf(), CODE + 2);
                check(name, "acknowledge cycles", (unsigned long long)mem.acks, 0);
            }
            mem.undo();
        }
    // M and T: one frame $0 on the one stack, nothing else is written (no throwaway frame), and RTE brings M back
    const uint16_t kSr[] = {0x3000, 0x1000, 0x3204, 0xb01f, 0x9000, 0x2010, 0x0000};
    for (uint16_t sr : kSr) {
        char name[64];
        snprintf(name, sizeof name, "interrupt with SR %04x", sr);
        program(mem, NOP, NOP);
        mem.put(handler(27), 2, RTE);
        start(cpu, mem, sr);
        cpu.setIPL(3);
        cpu.step();
        checkInterrupt(name, SSP - 8, sr, CODE, 3);
        checkStacking(name, SSP - 8, 8, 27);
        cpu.step(); // RTE
        Registers r;
        cpu.getRegisters(r);
        check(name, "PC after RTE", r.pc, CODE);
        check(name, "SR after RTE", r.sr, sr);
        check(name, "SSP after RTE", r.ssp, SSP);
        check(name, "USP after RTE", r.usp, USP);
        mem.undo();
    }
    // The vector number: from the device, autovector, spurious (bus error), uninitialized (UM 8-14)
    const struct {
        const char* name;
        int result;
        bool fails;
        int vector;
    } kAcks[] = {{"vector from the device", 0x40, false, 0x40}, {"vector 255", 255, false, 255},
                 {"uninitialized interrupt", 15, false, 15},    {"autovector", -1, false, 29},
                 {"spurious interrupt", -2, false, 24},         {"bus error in the acknowledge cycle", 0x40, true, 24}};
    for (const auto& k : kAcks) {
        program(mem, NOP, NOP);
        start(cpu, mem, 0x3000);
        mem.ackResult = k.result;
        mem.ackFails = k.fails;
        cpu.setIPL(5);
        cpu.step();
        mem.ackResult = -1;
        mem.ackFails = false;
        checkInterrupt(k.name, SSP - 8, 0x3000, CODE, 5, k.vector);
        mem.undo();
    }
    // Pending while RTE and MOVE to SR lower the mask: taken before the next instruction
    for (int rte = 0; rte < 2; rte++) {
        const char* name = rte ? "RTE lowers the mask" : "MOVE to SR lowers the mask";
        const uint16_t move[] = {0x46fc, 0x3200};
        program(mem, NOP, NOP);
        if (rte) program(mem, RTE, NOP);
        else program(mem, move, 2);
        putFrame(SSP, 0x3200, CODE + 4, 0, 33);
        start(cpu, mem, 0x2600);
        cpu.setIPL(4);
        cpu.step();
        check(name, "PC", pcOf(), CODE + 4);
        cpu.step();
        checkInterrupt(name, rte ? SSP : SSP - 8, 0x3200, CODE + 4, 4);
        mem.undo();
    }
    mem.cpu = nullptr;
    // Level 7 (UM 8-12, 8-13, Figure 8-3). Without mem.cpu the request stays after the acknowledge cycle
    {
        const char* name = "level 7 held, then again";
        mem.put(handler(31) + 14, 2, RTE);
        program(mem, NOP, NOP);
        start(cpu, mem, 0x2500);
        cpu.setIPL(7);
        cpu.step();
        checkInterrupt(name, SSP - 8, 0x2500, CODE, 7);
        for (uint32_t i = 1; i <= 3; i++) {
            cpu.step();
            check(name, "PC (level 7 stays: no second interrupt)", pcOf(), handler(31) + 2 * i);
        }
        cpu.setIPL(3);
        cpu.step();
        check(name, "PC (level 3 with mask 7)", pcOf(), handler(31) + 8);
        cpu.setIPL(7); // a transition
        cpu.step();
        checkInterrupt(name, SSP - 16, 0x2700, handler(31) + 8, 7);
        mem.undo();
        for (int rte = 0; rte < 2; rte++) { // a level comparison when the mask is lowered
            name = rte ? "level 7 held, RTE lowers the mask" : "level 7 held, MOVE to SR lowers the mask";
            program(mem, NOP, NOP);
            mem.put(handler(31) + 2, 4, rte ? 0x4e734e71u : 0x46fc2600u);
            start(cpu, mem, 0x2500);
            cpu.setIPL(7);
            cpu.step();
            cpu.step();
            cpu.step();
            check(name, "PC (before the second interrupt)", pcOf(), rte ? CODE : handler(31) + 6);
            cpu.step();
            if (rte) checkInterrupt(name, SSP - 8, 0x2500, CODE, 7);
            else checkInterrupt(name, SSP - 16, 0x2600, handler(31) + 6, 7);
            mem.undo();
        }
        cpu.setIPL(0);
    }
}

// ---- No interrupt before the first instruction of a handler (UM 8-3, 8-14, 7-34, 11-1) ----

// What starts a handler
struct Cause {
    const char* name;
    int n;
    uint16_t words[2];
    uint16_t sr;
    int vector;
    uint32_t size; // of its frame
};
const Cause kCauses[] = {{"TRAP #0", 1, {0x4e40}, 0x2000, 32, 8},
                         {"TRAP #0, user", 1, {0x4e40}, 0x0000, 32, 8},
                         {"ILLEGAL", 1, {0x4afc}, 0x2000, 4, 8},
                         {"line A", 1, {0xa000}, 0x2000, 10, 8},
                         {"line F", 1, {0xfe00}, 0x2000, 11, 8},
                         {"a privilege violation", 1, {0x4e70}, 0x0000, 8, 8},
                         {"BKPT", 1, {0x4848}, 0x2000, 4, 8},
                         {"division by zero", 2, {0x82fc, 0x0000}, 0x2000, 5, 12},
                         {"CHK", 2, {0x43bc, 0x0001}, 0x2000, 6, 12},
                         {"TRAPT", 1, {0x50fc}, 0x2000, 7, 12},
                         {"trace", 1, {NOP}, 0xa000, 9, 12},
                         {"an address error", 1, {0x6001}, 0x2000, 3, 12},
                         {"a format error", 1, {RTE}, 0x2000, 14, 8},
                         {"an interrupt", 1, {NOP}, 0x2000, 25, 8}};

// Runs the instruction of the cause. The level is requested by the first write of the frame, or after the step
void startHandler(const char* name, const Cause& k, int level, bool inFrame) {
    program(mem, k.words, k.n);
    if (k.vector == 14) putFrame(SSP, 0x2000, 0x2000, 1, 33);
    start(cpu, mem, k.sr);
    if (inFrame) {
        // An interrupt: its acknowledge cycle ends the request of level 1, so the next one comes after that
        mem.raiseOnWrite = level;
    }
    if (k.vector == 25) {
        cpu.setIPL(1);
        mem.nextLevel = inFrame ? level : 0;
        mem.raiseOnWrite = 0;
    }
    cpu.step();
    Registers r;
    cpu.getRegisters(r);
    check(name, "PC after the exception (the handler)", r.pc, handler(k.vector));
    check(name, "SSP after the exception", r.ssp, SSP - k.size);
    if (!inFrame) cpu.setIPL(level);
}

void testFirstInstruction() {
    fill(mem);
    mem.cpu = &cpu;
    for (const Cause& k : kCauses)
        for (int inFrame = 0; inFrame < 2; inFrame++)
            for (int level = 1; level <= 7; level++) {
                if (k.vector == 25 && level == 1) continue; // masked by the first interrupt
                char name[96];
                const uint32_t h = handler(k.vector), sp = SSP - k.size;
                const char* when = inFrame ? "in the exception" : "after it";
                // A NOP, then the interrupt
                snprintf(name, sizeof name, "%s, level %d %s, NOP", k.name, level, when);
                startHandler(name, k, level, inFrame != 0);
                const uint16_t sr = srOf();
                expect(name, "CpuState::interruptHeld not set in the handler", held(cpu));
                cpu.step();
                check(name, "PC (the first instruction runs)", pcOf(), h + 2);
                expect(name, "CpuState::interruptHeld set after the first instruction", !held(cpu));
                cpu.step();
                checkInterrupt(name, sp - 8, sr, h + 2, level);
                mem.undo();
                // MOVE #$2700,SR, the use that the manual has for the rule: levels 1 to 6 are masked
                snprintf(name, sizeof name, "%s, level %d %s, MOVE #$2700,SR", k.name, level, when);
                mem.put(h, 4, 0x46fc2700);
                startHandler(name, k, level, inFrame != 0);
                cpu.step();
                check(name, "PC (the first instruction runs)", pcOf(), h + 4);
                check(name, "SR", srOf(), 0x2700);
                cpu.step();
                if (level == 7) checkInterrupt(name, sp - 8, 0x2700, h + 4, 7);
                else check(name, "PC (no interrupt)", pcOf(), h + 6);
                mem.undo();
            }
    // Other first instructions, after TRAP #0 with level 4 requested in its exception processing
    const Cause& trap = kCauses[0];
    const uint32_t h = handler(32), sp = SSP - 8;
    {
        const char* name = "the first instruction is STOP #$3000";
        mem.put(h, 4, 0x4e723000);
        startHandler(name, trap, 4, true);
        cpu.step();
        check(name, "SR (STOP runs)", srOf(), 0x3000);
        cpu.step();
        checkInterrupt(name, sp - 8, 0x3000, h + 4, 4);
        mem.undo();
    }
    {
        const char* name = "the first instruction is STOP #$2500 with level 4";
        mem.put(h, 4, 0x4e722500);
        startHandler(name, trap, 4, true);
        cpu.step();
        cpu.step();
        expect(name, "a masked level ended STOP", cpu.stopped());
        cpu.setIPL(6);
        cpu.step();
        checkInterrupt(name, sp - 8, 0x2500, h + 4, 6);
        mem.undo();
    }
    {
        // Its handler's first instruction runs too
        const char* name = "the first instruction is TRAP #1";
        mem.put(h, 2, 0x4e41);
        startHandler(name, trap, 4, true);
        cpu.step();
        checkFrame(name, cpu, mem, sp - 8, 0, 33, 0x2000, h + 2);
        cpu.step();
        check(name, "PC (the first instruction of the second handler)", pcOf(), handler(33) + 2);
        cpu.step();
        checkInterrupt(name, sp - 16, 0x2000, handler(33) + 2, 4);
        mem.undo();
    }
    {
        // Back in the program, the interrupt comes before its next instruction
        const char* name = "the first instruction is RTE";
        mem.put(h, 2, RTE);
        startHandler(name, trap, 4, true);
        cpu.step();
        check(name, "PC (RTE runs)", pcOf(), CODE + 2);
        cpu.step();
        checkInterrupt(name, sp, 0x2000, CODE + 2, 4);
        mem.undo();
    }
    {
        // T is set by the first instruction: that one is not traced, and the interrupt comes before the next one
        const char* name = "the first instruction is MOVE #$B000,SR";
        mem.put(h, 4, 0x46fcb000);
        startHandler(name, trap, 4, true);
        cpu.step();
        check(name, "PC (MOVE runs, not traced)", pcOf(), h + 4);
        cpu.step();
        checkInterrupt(name, sp - 8, 0xb000, h + 4, 4);
        mem.undo();
    }
    {
        // The request has gone when the first instruction ends
        const char* name = "level 4 ends in the first instruction";
        startHandler(name, trap, 4, true);
        cpu.setIPL(0);
        cpu.step();
        cpu.step();
        check(name, "PC (no interrupt)", pcOf(), h + 4);
        mem.undo();
    }
    // run() has the rule too
    {
        const char* name = "run()";
        mem.put(h, 4, 0x46fc2700);
        program(mem, 0x4e40, NOP);
        start(cpu, mem, 0x2000);
        mem.raiseOnWrite = 4;
        cpu.run(200);
        check(name, "acknowledge cycles", (unsigned long long)mem.acks, 0);
        Registers r;
        cpu.getRegisters(r);
        check(name, "SSP", r.ssp, SSP - 8);
        check(name, "SR", srOf(), 0x2700);
        mem.undo();
        start(cpu, mem, 0x2000);
        cpu.setIPL(0);
    }
    // After reset: "any exception" (UM 8-14). Level 7 comes after the first instruction; a lower one is masked
    for (int level = 1; level <= 7; level++)
        for (int before = 0; before < 2; before++) {
            char name[64];
            snprintf(name, sizeof name, "reset, level %d %s", level, before ? "during it" : "after it");
            program(mem, NOP, NOP);
            start(cpu, mem, 0x2000);
            if (before) cpu.setIPL(level);
            cpu.reset();
            if (!before) cpu.setIPL(level);
            cpu.step();
            check(name, "PC (the first instruction runs)", pcOf(), CODE + 2);
            cpu.step();
            // Level 7 asserted before reset ended: whether it counts as a change is not in the manual
            if (level < 7) check(name, "PC (no interrupt)", pcOf(), CODE + 4);
            else if (!before) checkInterrupt(name, SSP - 8, (uint16_t)(0x2700 | (srOf() & 0x1f)), CODE + 2, 7);
            cpu.setIPL(0);
            mem.undo();
        }
    // setRegisters() keeps the rule (README), and so does setModel() to the same model; another model ends it
    {
        const char* name = "setRegisters() in front of the first instruction";
        startHandler(name, trap, 4, true);
        Registers r;
        cpu.getRegisters(r);
        cpu.setRegisters(r);
        expect(name, "setModel() refused", cpu.setModel(Model::M68060));
        cpu.step();
        check(name, "PC (the first instruction runs)", pcOf(), h + 2);
        cpu.step();
        checkInterrupt(name, sp - 8, 0x2000, h + 2, 4);
        mem.undo();
        name = "another model in front of the first instruction";
        startHandler(name, trap, 0, false);
        expect(name, "setModel(68000) refused", cpu.setModel(Model::M68000));
        expect(name, "CpuState::interruptHeld on a 68000", !held(cpu));
        expect(name, "setModel(68060) refused", cpu.setModel(Model::M68060));
        cpu.setIPL(4);
        cpu.step();
        checkInterrupt(name, sp - 8, 0x2000, h, 4);
        mem.undo();
        // A step on the other model: the flag that leads to attend() agrees with the state (YAC68K_CHECK_ATTENTION
        // aborts otherwise)
        name = "another model in front of the first instruction, a step there";
        startHandler(name, trap, 0, false);
        // The 68000 if the build has no 68020
        const Model other = m68k::Cpu::modelAvailable(Model::M68020) ? Model::M68020 : Model::M68000;
        expect(name, "setModel() to the other model refused", cpu.setModel(other));
        cpu.step();
        check(name, "PC (the other model runs the instruction)", pcOf(), h + 2);
        expect(name, "setModel(68060) refused", cpu.setModel(Model::M68060));
        mem.undo();
    }
    // A level 7 request that goes while the first instruction holds it back is lost, and nothing stays pending (a
    // choice: UM60 8-13 asks for the level to stay until the acknowledge)
    {
        const char* name = "level 7 gone during the first instruction";
        startHandler(name, trap, 0, false);
        cpu.setIPL(7);
        cpu.step();
        cpu.setIPL(0);
        for (int i = 0; i < 3; i++) cpu.step();
        check(name, "PC (no interrupt)", pcOf(), h + 8);
        check(name, "interrupt acknowledge cycles", mem.acks, 0);
        static CpuState st;
        cpu.saveState(st);
        expect(name, "CpuState::nmiPending clear", !st.nmiPending);
        mem.undo();
    }
    // A saved state carries the rule
    {
        const char* name = "a state saved in front of the first instruction";
        startHandler(name, trap, 4, true);
        static CpuState st;
        cpu.saveState(st);
        cpu.step();
        cpu.step();
        checkInterrupt(name, sp - 8, 0x2000, h + 2, 4);
        cpu.step();
        expect(name, "loadState() refused", cpu.loadState(st));
        cpu.step();
        check(name, "PC after loadState() (the first instruction runs)", pcOf(), h + 2);
        cpu.step();
        checkInterrupt(name, sp - 8, 0x2000, h + 2, 4);
        mem.undo();
    }
    mem.cpu = nullptr;
}

// ---- The order of exceptions (UM Table 8-3, 8-17, 8-18) ----

void testPriorities() {
    fill(mem);
    mem.cpu = &cpu;
    {
        // The two examples of UM 8-18 in one: a traced instruction during which an interrupt comes, then a TRAP. Trace,
        // the first instruction of its handler, the interrupt, back; TRAP without a trace exception; then the trace
        // exception of the instruction after it. MOVE.B D0,(A0) requests the level
        const char* name = "trace, interrupt and TRAP";
        const uint16_t w[] = {0x1080, 0x4e41, NOP, NOP};
        program(mem, w, 4);
        mem.put(handler(9) + 2, 2, RTE);
        mem.put(handler(28), 2, RTE);
        mem.put(handler(33), 2, RTE);
        start(cpu, mem, 0xb000);
        mem.raiseOnWrite = 4;
        cpu.step();
        // MOVE.B #$40: X kept, N Z V C 0
        checkFrame(name, cpu, mem, SSP - 12, 2, 9, 0xb000, CODE + 2, CODE);
        cpu.step();
        check(name, "PC (the first instruction of the trace handler)", pcOf(), handler(9) + 2);
        cpu.step();
        checkInterrupt(name, SSP - 20, 0x3000, handler(9) + 2, 4);
        cpu.step(); // RTE to the trace handler
        check(name, "PC (back in the trace handler)", pcOf(), handler(9) + 2);
        check(name, "SR (back in the trace handler)", srOf(), 0x3000);
        cpu.step(); // RTE to the program
        check(name, "PC (back in the program)", pcOf(), CODE + 2);
        cpu.step(); // TRAP #1
        checkFrame(name, cpu, mem, SSP - 8, 0, 33, 0xb000, CODE + 4);
        cpu.step(); // RTE: not traced, T was clear in the handler
        check(name, "PC (the instruction after TRAP)", pcOf(), CODE + 4);
        cpu.step(); // NOP, traced
        checkFrame(name, cpu, mem, SSP - 12, 2, 9, 0xb000, CODE + 6, CODE + 4);
        mem.undo();
    }
    {
        // An interrupt that is pending when the traced instruction starts comes first: it ended the one before
        const char* name = "an interrupt before a traced instruction";
        program(mem, NOP, NOP);
        start(cpu, mem, 0xa000);
        cpu.setIPL(2);
        cpu.step();
        checkInterrupt(name, SSP - 8, 0xa000, CODE, 2);
        mem.undo();
    }
    {
        // The interrupt is requested while the instruction reads its operand, before it finds its exception
        const struct {
            const char* name;
            uint16_t op;
            int vector;
        } kReads[] = {{"CHK.W (A0),D1 with an interrupt", 0x4390, 6}, {"DIVU.W (A0),D1 with an interrupt", 0x82d0, 5}};
        for (const auto& k : kReads) {
            program(mem, k.op, NOP);
            mem.put(0x3000, 2, 0);
            start(cpu, mem, 0xa000);
            mem.raiseOnRead = 5;
            cpu.step();
            const uint16_t stacked = (uint16_t)(0xa000 | (mem.get(SSP - 12, 2) & 0x1f)); // some flags are undefined
            checkFrame(k.name, cpu, mem, SSP - 12, 2, k.vector, stacked, CODE + 2, CODE);
            cpu.step();
            cpu.step();
            checkInterrupt(k.name, SSP - 20, mem.get(SSP - 12, 2) & 0x3fff, handler(k.vector) + 2, 5);
            mem.undo();
        }
    }
    {
        const char* name = "a traced STOP with an interrupt pending";
        const uint16_t w[] = {0x4e72, 0x2000};
        program(mem, w, 2);
        start(cpu, mem, 0xa700);
        cpu.setIPL(3); // masked until STOP lowers the mask
        cpu.step();
        checkFrame(name, cpu, mem, SSP - 12, 2, 9, 0x2000, CODE + 4, CODE);
        cpu.step();
        cpu.step();
        checkInterrupt(name, SSP - 20, 0x2000, handler(9) + 2, 3);
        mem.undo();
    }
    mem.cpu = nullptr;
}

// ---- Line F, and every other first word against the 68040 ----

enum Rule {
    kException, // the vector, with frame $0 and the PC of the instruction
    kAs040,
    kLater // an instruction of a later step: not compared
};
struct Expected {
    Rule rule;
    int vector;
};

// The line F words of the 68060 (UM 8-9, appendix D; PRM section 5 for the forms of the FP instructions)
Expected lineF(uint16_t op, bool supervisor) {
    const Expected none = {kException, 11}, later = {kLater, 0};
    const Expected privileged = supervisor ? later : Expected{kException, 8}; // UM 8-9
    if (op == 0xf800) return none; // LPSTOP has $01C0 after it (UM D-20); without it a choice, unimplemented_test.cpp
    if (op >= 0xf300 && op <= 0xf37f) { // FSAVE (UM D-18), FRESTORE (D-15)
        const int mode = op >> 3 & 7, reg = op & 7;
        const bool restore = op & 0x40;
        const bool control = mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= (restore ? 3 : 1));
        return control || mode == (restore ? 3 : 4) ? privileged : none;
    }
    if (op >= 0xf200 && op <= 0xf3ff) return later;                      // the FPU (#190)
    if (op >= 0xf400 && op <= 0xf4ff) return op & 0x18 ? privileged : none; // CINV (PRM 6-4), CPUSH (UM D-12)
    if (op >= 0xf500 && op <= 0xf51f) return privileged;                 // PFLUSH (PRM 6-36; UM D-26)
    if ((op & 0xffb8) == 0xf588) return privileged;                      // PLPAW, PLPAR (UM D-24)
    if (op >= 0xf600 && op <= 0xf627) return later;                      // MOVE16 (PRM 4-127)
    return none;
}

// What the 68060 leaves to software, vector 61 (UM 8-8). With ext in the words after op, and the registers of start()
bool unimplementedInteger(uint16_t op, uint16_t ext, bool odd) {
    if ((op & 0xf138) == 0x0108) return true;               // MOVEP
    if (op == 0x0cfc || op == 0x0efc) return true;          // CAS2
    const int mode = op >> 3 & 7, reg = op & 7;
    if ((op & 0xf9c0) == 0x00c0 && op < 0x0600)             // CHK2, CMP2
        return mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 3);
    // MULx.L, DIVx.L with 64 bits: unimplemented_test.cpp, no ext here has bit 10
    if ((op & 0xfdc0) == 0x0cc0) { // CAS.W, CAS.L, misaligned
        const uint32_t size = op & 0x0200 ? 4 : 2;
        const uint32_t an = reg == 7 ? 0 : odd;                      // its low bits
        const uint32_t index = ext == 0x3000 ? 0x46 : 0x40;          // D3.W or D0.W
        if (mode >= 2 && mode <= 5) return (an & (size - 1)) != 0;   // the displacements are multiples of 4
        if (mode == 6) return ((an + index) & (size - 1)) != 0;
    }
    return false;
}

void testOpcodeMap() {
    fill(mem);
    static Mem mem40;
    fill(mem40);
    m68k::Cpu* other = nullptr;
#ifdef YAC68K_WITH_68040
    static m68k::Cpu cpu40(&mem40);
    static m68k::M68040Unit unit40;
    static m68k::M68040Fpu fpu40;
    if (expect("opcode map", "setModel(68040)", cpu40.set68040(&unit40, &fpu40) && cpu40.setModel(Model::M68040)))
        other = &cpu40;
#endif
    const uint16_t kSr[] = {0x2700, 0x0700};
    const uint16_t kExt[] = {0x3000, 0x0000};
    long compared = 0, own = 0, later = 0, open = 0;
    for (uint16_t sr : kSr)
        for (uint16_t ext : kExt)
            for (int odd = 0; odd < 2; odd++)
                for (unsigned o = 0; o <= 0xffff; o++) {
                    const uint16_t op = (uint16_t)o;
                    Expected e = {kAs040, 0};
                    if (op >= 0xf000) e = lineF(op, (sr & S) != 0);
                    else if (op >= 0xa000 && op <= 0xafff) e = Expected{kException, 10};
                    else if (unimplementedInteger(op, ext, odd != 0)) e = Expected{kException, 61};
                    else if (op == 0x4ac8) e = Expected{kException, sr & S ? 4 : 8}; // HALT (UM 9-30; a choice)
                    else if (op == 0x4acc) continue; // PULSE: NOP's handler, unimplemented_test.cpp
                    if (e.rule == kLater) {
                        later++;
                        if ((sr & S) && op >= 0xf000 && lineF(op, false).vector == 8) {
                            program(mem, op, ext);
                            start(cpu, mem, sr, odd != 0);
                            cpu.step();
                            char text[64];
                            snprintf(text, sizeof text, "opcode %04x, supervisor", op);
                            expect(text, "a privilege violation in supervisor mode", vectorOf(pcOf()) != 8);
                            mem.undo();
                            if (cpu.stopped() || cpu.halted()) cpu.reset();
                        }
                        continue;
                    }
                    if (e.rule == kAs040 && !other) continue;
                    char name[96];
                    snprintf(name, sizeof name, "opcode %04x, ext %04x, SR %04x%s", op, ext, sr, odd ? ", odd An" : "");
                    program(mem, op, ext);
                    start(cpu, mem, sr, odd != 0);
                    cpu.step();
                    if (e.rule == kException) {
                        own++;
                        checkFrame(name, cpu, mem, SSP - 8, 0, e.vector, sr, CODE);
                        check(name, "CPU space reads", (unsigned long long)mem.cpuReads, 0);
                        mem.undo();
                        continue;
                    }
                    program(mem40, op, ext);
                    start(*other, mem40, sr, odd != 0);
                    other->step();
                    Registers a, b;
                    other->getRegisters(a);
                    cpu.getRegisters(b);
                    if (a.pc == handler(3)) { // address errors: testAddressErrors()
                        open++;
                        expect(name, "an address error on the 68040 only", b.pc == handler(3));
                    } else if (a.sr & (M | BIT14)) { // the 68040 has T0 and another stack: registers_test.cpp
                        own++;
                        check(name, "SR", b.sr, a.sr & SR_BITS);
                        check(name, "PC", b.pc, a.pc);
                    } else {
                        compared++;
                        ControlRegisters c, d;
                        other->getControlRegisters(c);
                        cpu.getControlRegisters(d);
                        expect(name, "the 68060 differs from the 68040 (registers)",
                               memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 &&
                                   a.usp == b.usp && a.ssp == b.ssp && a.sr == b.sr && a.pc == b.pc &&
                                   other->halted() == cpu.halted() && other->stopped() == cpu.stopped() &&
                                   c.vbr == d.vbr && c.sfc == d.sfc && c.dfc == d.dfc && c.isp == d.isp);
                        bool same = true;
                        for (int i = 0; i < mem.jN && same; i++) same = mem.m[mem.jAddr[i]] == mem40.m[mem.jAddr[i]];
                        for (int i = 0; i < mem40.jN && same; i++)
                            same = mem.m[mem40.jAddr[i]] == mem40.m[mem40.jAddr[i]];
                        expect(name, "the 68060 differs from the 68040 (memory)", same);
                    }
                    mem40.undo();
                    mem.undo();
                }
    printf("  opcode map: %ld exceptions of the 68060, %ld as the 68040, %ld address errors, %ld of a later step\n",
           own, compared, open, later);
}

// ---- Misaligned operands (UM 7-9, 7-10, Table 7-1) ----

// Aligned bytes, words and long words in ascending order. The port width is ignored (UM 7-5)
int split(uint32_t addr, int size, Call* out) {
    int n = 0;
    while (size > 0) {
        const int part = (addr & 1) || size == 1 ? 1 : (addr & 2) || size < 4 ? 2 : 4;
        out[n].addr = addr;
        out[n++].size = part;
        addr += (uint32_t)part;
        size -= part;
    }
    return n;
}

void testOperands() {
    fill(mem);
    const int kSize[] = {1, 2, 4};
    const uint16_t kRead[] = {0x1210, 0x3210, 0x2210}, kWrite[] = {0x1081, 0x3081, 0x2081}; // MOVE (A0),D1; D1,(A0)
    for (int port = 8; port <= 32; port *= 2)
        for (int s = 0; s < 3; s++)
            for (uint32_t offset = 0; offset < 4; offset++)
                for (int write = 0; write < 2; write++)
                    for (int user = 0; user < 2; user++) {
                        char name[80];
                        snprintf(name, sizeof name, "%s of %d bytes at offset %d%s, port %d", write ? "write" : "read",
                                 kSize[s], (int)offset, user ? ", user" : "", port);
                        mem.port = port;
                        mem.put(0x3000, 4, 0x81828384);
                        mem.put(0x3004, 4, 0x85868788);
                        program(mem, write ? kWrite[s] : kRead[s], NOP);
                        start(cpu, mem, user ? 0x0000 : 0x2000);
                        Registers r;
                        cpu.getRegisters(r);
                        r.a[0] = 0x3000 + offset;
                        r.d[1] = write ? 0x11223344 : 0;
                        cpu.setRegisters(r);
                        const uint32_t before = mem.get(0x3000 + offset, kSize[s]);
                        cpu.step();
                        cpu.getRegisters(r);
                        check(name, "PC", r.pc, CODE + 2);
                        Call want[4];
                        const int n = split(0x3000 + offset, kSize[s], want);
                        check(name, "bus cycles", (unsigned long long)mem.count, (unsigned long long)n);
                        for (int i = 0; i < n && i < mem.count; i++) {
                            const Call& c = mem.log[i];
                            expect(name, "read or write", c.kind == (write ? 'w' : 'r'));
                            check(name, "address of a cycle", c.addr, want[i].addr);
                            check(name, "size of a cycle", (unsigned long long)c.size,
                                  (unsigned long long)want[i].size);
                            check(name, "function code", (unsigned long long)c.fc, user ? 1 : 5);
                        }
                        if (write)
                            check(name, "memory", mem.get(0x3000 + offset, kSize[s]),
                                  0x11223344u & (0xffffffffu >> (32 - 8 * kSize[s])));
                        else
                            check(name, "D1", r.d[1], before);
                        mem.undo();
                    }
    mem.port = 32;
    // An operand relative to the PC: MOVE.L (8,PC),D1 and BFEXTU (6,PC){0:32},D1
    for (int field = 0; field < 2; field++) {
        const char* name = field ? "BFEXTU (6,PC){0:32},D1" : "MOVE.L (8,PC),D1";
        const uint16_t move[] = {0x223a, 0x0008}, extract[] = {0xe9fa, 0x1000, 0x0006};
        program(mem, field ? extract : move, field ? 3 : 2);
        mem.put(CODE + 0xa, 4, 0x81828384);
        start(cpu, mem, 0x2000);
        cpu.step();
        Registers r;
        cpu.getRegisters(r);
        check(name, "D1", r.d[1], 0x81828384);
        check(name, "bus cycles in data space", (unsigned long long)mem.count, 2);
        for (int i = 0; i < mem.count; i++) check(name, "function code", (unsigned long long)mem.log[i].fc, 5);
        mem.undo();
    }
    // 32 address bits
    {
        const char* name = "MOVE.L $81000010,D1";
        const uint16_t w[] = {0x2239, 0x8100, 0x0010};
        program(mem, w, 3);
        start(cpu, mem, 0x2000);
        cpu.step();
        if (check(name, "bus cycles", (unsigned long long)mem.count, 1))
            check(name, "address", mem.log[0].addr, 0x81000010);
        mem.undo();
    }
    // An odd stack pointer: exceptions and RTE work (UM 7-9: no alignment is enforced for data)
    for (uint32_t offset = 1; offset < 4; offset++) {
        const char* name = "TRAP #0 and RTE with a misaligned SSP";
        program(mem, 0x4e40, NOP);
        mem.put(handler(32), 2, RTE);
        start(cpu, mem, 0x3000);
        Registers r;
        cpu.getRegisters(r);
        r.ssp = SSP + offset;
        cpu.setRegisters(r);
        cpu.step();
        checkFrame(name, cpu, mem, SSP + offset - 8, 0, 32, 0x3000, CODE + 2);
        cpu.step();
        cpu.getRegisters(r);
        check(name, "PC after RTE", r.pc, CODE + 2);
        check(name, "SR after RTE", r.sr, 0x3000);
        check(name, "SSP after RTE", r.ssp, SSP + offset);
        mem.undo();
    }
}

// CAS and TAS: a read and always a write; without a match CAS writes the value read (UM 7-29)
void testLocked() {
    fill(mem);
    const uint16_t kCas[] = {0x0ad0, 0x0cd0, 0x0ed0}; // CAS.B, .W, .L D1,D2,(A0)
    const int kSize[] = {1, 2, 4};
    for (int s = 0; s < 4; s++)
        for (int match = 0; match < 2; match++) {
            const bool tas = s == 3;
            const int size = tas ? 1 : kSize[s];
            char name[64];
            snprintf(name, sizeof name, "%s of %d bytes%s", tas ? "TAS" : "CAS", size, match ? "" : ", no match");
            const uint16_t w[] = {(uint16_t)(tas ? 0x4ad0 : kCas[s]), (uint16_t)(tas ? NOP : 0x0081)};
            program(mem, w, 2);
            mem.put(0x3000, 4, 0x41424344);
            const uint32_t value = mem.get(0x3000, size), mask = 0xffffffffu >> (32 - 8 * size);
            start(cpu, mem, 0x2000);
            Registers r;
            cpu.getRegisters(r);
            r.d[1] = match ? value : value ^ 1;
            r.d[2] = 0x11223344;
            cpu.setRegisters(r);
            mem.locks = mem.unlocks = 0;
            mem.countAtLock = mem.countAtUnlock = -1;
            cpu.step();
            cpu.getRegisters(r);
            if (check(name, "bus cycles", (unsigned long long)mem.count, 2)) {
                expect(name, "a read, then a write", mem.log[0].kind == 'r' && mem.log[1].kind == 'w');
                for (int i = 0; i < 2; i++) {
                    check(name, "address", mem.log[i].addr, 0x3000);
                    check(name, "size", (unsigned long long)mem.log[i].size, (unsigned long long)size);
                    check(name, "function code", (unsigned long long)mem.log[i].fc, 5);
                }
                check(name, "value written", mem.log[1].value, tas ? value | 0x80 : match ? 0x11223344 & mask : value);
            }
            if (!tas) {
                check(name, "D1 (the value read)", r.d[1], value);
                check(name, "Z", r.sr & 4, match ? 4 : 0);
                expect(name, "not one busLock(true) before the read and one busLock(false) after the write",
                       mem.locks == 1 && mem.unlocks == 1 && mem.countAtLock == 0 && mem.countAtUnlock == 2);
            }
            mem.undo();
        }
}

// MOVES: the instruction spaces (2, 6) become data spaces (1, 5); the others stay (UM 4-20, Table 4-2), and 7 is the
// alternate space 7 there, no CPU space cycle (choice)
void testMoves() {
    fill(mem);
    const int kFc[] = {0, 1, 1, 3, 4, 5, 5, 7};
    for (int fc = 0; fc < 8; fc++)
        for (int write = 0; write < 2; write++) {
            char name[64];
            snprintf(name, sizeof name, "MOVES.L %s function code %d", write ? "to" : "from", fc);
            const uint16_t w[] = {0x0e90, (uint16_t)(write ? 0x1800 : 0x1000)}; // (A0), D1
            program(mem, w, 2);
            mem.put(0x3000, 4, 0x81828384);
            start(cpu, mem, 0x2000);
            ControlRegisters c;
            cpu.getControlRegisters(c);
            c.sfc = (uint32_t)(write ? 1 : fc);
            c.dfc = (uint32_t)(write ? fc : 1);
            expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
            cpu.step();
            Registers r;
            cpu.getRegisters(r);
            check(name, "PC", r.pc, CODE + 4);
            check(name, "CPU space cycles", (unsigned long long)(mem.cpuReads + mem.cpuWrites), 0);
            if (check(name, "bus cycles", (unsigned long long)mem.count, 1)) {
                expect(name, "read or write", mem.log[0].kind == (write ? 'w' : 'r'));
                check(name, "function code", (unsigned long long)mem.log[0].fc, (unsigned long long)kFc[fc]);
            }
            if (write) check(name, "memory", mem.get(0x3000, 4), 0x20042);
            else check(name, "D1", r.d[1], 0x81828384);
            mem.undo();
        }
}

// Frame $4 (UM 8-21 to 8-24): SR, the PC of the instruction, the address, and of the FSLW the bits RW, TT, TM, IO, RE
// and WE; the bits of causes in the MMU and the buffers are 0. Another bus error while it is written halts (8-6). The
// PC of a fetch that fails is not compared: by 8-6 it is that of the instruction which cannot be fetched (#193)
void testAccessErrors() {
    fill(mem);
    mem.cpu = &cpu;
    const uint32_t FSLW = 0x019ffffdu; // without the reserved bits, LK, MA and SIZE
    const struct {
        const char* name;
        uint16_t op, sr;
        uint32_t at, pc, fslw;
    } kCases[] = {
        {"MOVE.L (A0),D1, user", 0x2210, 0x8000, 0x3000, CODE, 0x01010020},
        {"MOVE.L (A0),D1, supervisor", 0x2210, 0x2000, 0x3000, CODE, 0x01050020},
        {"MOVE.L D1,(A0), user", 0x2081, 0x1000, 0x3000, CODE, 0x00810010},
        {"MOVE.L D1,(A0), supervisor", 0x2081, 0xb700, 0x3000, CODE, 0x00850010},
        {"TAS (A0), user", 0x4ad0, 0x0000, 0x3000, CODE, 0x01010020},
        {"JMP (A0), user", 0x4ed0, 0x0000, 0x3000, 0, 0x01028020},
        {"JMP (A0), supervisor", 0x4ed0, 0x2000, 0x3000, 0, 0x01068020},
    };
    for (const auto& k : kCases)
        for (int twice = 0; twice < 2; twice++) {
            program(mem, k.op, NOP);
            start(cpu, mem, k.sr);
            mem.failAt = k.at;
            mem.failToo = twice ? SSP - 16 : 0;
            mem.locks = mem.unlocks = 0;
            cpu.step();
            const int locks = k.op == 0x4ad0; // the locked sequence ends with the bus error
            expect(k.name, "bus not unlocked", mem.locks == locks && mem.unlocks == locks);
            // The fetch may fail in the step of the JMP or in the next one
            if (cpu.pc() == k.at && !cpu.halted()) cpu.step();
            if (twice) {
                expect(k.name, "not halted after a bus error at the frame", cpu.halted());
            } else if (checkFrame(k.name, cpu, mem, SSP - 16, 4, 2, k.sr, k.pc ? k.pc : mem.get(SSP - 14, 4))) {
                checkHandlerSr(k.name, cpu, k.sr);
                check(k.name, "fault address", mem.get(SSP - 8, 4), k.at);
                if (!locks) check(k.name, "FSLW", mem.get(SSP - 4, 4) & FSLW, k.fslw); // TAS: RW may be 11 (8-23)
                expect(k.name, "an interrupt can come before the handler's first instruction", held(cpu));
            }
            mem.failAt = mem.failToo = 0;
            mem.undo();
        }
    cpu.reset();
    mem.cpu = nullptr;
}

} // namespace

int main() {
    if (!has(Model::M68060)) {
        printf("FAILED: this build has no 68060\n");
        return 1;
    }
    if (!cpu.set68060(&storage.unit, &storage.fpu) || !cpu.setModel(Model::M68060)) {
        printf("FAILED: set68060() or setModel()\n");
        return 1;
    }
    cpu.reset();
    testTraps();
    testVectorBase();
    testAddressErrors();
    testAccessErrors();
    testBreakpoint();
    testTimes();
    testRte();
    testTrace();
    testInterrupts();
    testFirstInstruction();
    testPriorities();
    testOpcodeMap();
    testOperands();
    testLocked();
    testMoves();
    return summary();
}
