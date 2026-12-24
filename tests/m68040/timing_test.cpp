// The clocks of the MC68040, compared with the tables of the M68040 User's Manual, Rev. 1 (UM), section 10. The tables
// are in timing_tables.h, typed from the pages by itself, not copied from the core.
//
// The manual gives each instruction a time in the <ea> calculate stage and one in the execute stage, with a lead ("2L +
// 1"), and shows in Figures 10-1 to 10-3 how instructions overlap. What this test expects of a row c / aL + b:
// - Nothing before it: a + b clocks, or c if that is more. After a DIVU, which fills the stages: b clocks; a + b, or c,
//   if the instruction synchronizes.
// - What it leaves to the next one, seen in the time of a LEA d16(PC),A1 (4 / 3L + 1): whether it interlocks
//   the stages.
//
// Everything is in the caches there. Then the bus: 2 clocks for a cycle and 1 for each further long word of a line,
// which the execute stage waits for only if it is the first cycle of a read. Then the FPU (UM 10.7.3).
//
// Choices of yac68k (README, "MC68040"), which the manual does not have; a check of one says "(choice)".
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <initializer_list>
#include <string>
#include <vector>

#include "timing_tables.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

using namespace timing040;

namespace {

int failures = 0, runs = 0;

bool check(const std::string& name, const char* what, long got, long want) {
    runs++;
    if (got != want && ++failures <= 60) printf("  %s: %s: got %ld, want %ld\n", name.c_str(), what, got, want);
    return got == want;
}

// ---- The machine ----

const uint32_t CODE = 0x1000, HANDLER = 0x2000, DATA = 0x4000, POINTERS = 0x5000, STACK = 0x7000, TABLES = 0x8000;
const uint16_t MOVEQ = 0x7e00, NOP = 0x4e71; // MOVEQ #0,D7: 1 / 1

class Memory : public m68k::Bus {
public:
    uint8_t mem[0x10000];
    int calls = 0;
    uint32_t failAt = 1; // a bus error at this address
    m68k::Cpu* cpu = nullptr;

    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | mem[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) mem[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    uint32_t in(uint32_t a, int n, int fc) {
        calls++;
        if (a == failAt) cpu->busError(a, false, fc);
        return get(a, n);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int) override { calls++, put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { calls++, put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { calls++, put(a, 4, v); }
};

Memory mem;
m68k::M68040Unit unit;
m68k::M68040Fpu fpu;
m68k::Cpu cpu(&mem);
m68k::Registers regs; // for the start of a program
bool caches = true;
m68k::Model model = m68k::Model::M68040; // or the 68LC040 or 68EC040, for fresh()

using Words = std::vector<uint16_t>;

void append(Words& to, const Words& w) { to.insert(to.end(), w.begin(), w.end()); }

// Data is copyback here, so that a write that hits needs no bus cycle
void fresh(bool on = true) {
    caches = on;
    if (!cpu.setModel(m68k::Model::M68000)) failures++;
    if (!cpu.setModel(model)) {
        printf("  the 68040 is not in this build\n");
        failures++;
    }
    m68k::Mmu040Registers m;
    m.dtt0 = 0x00ffc020;
    if (!cpu.setMmu040Registers(m)) failures++;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = on ? 0x80008000 : 0;
    c.sfc = c.dfc = 5; // MOVES of the usual spaces goes through the caches
    if (!cpu.setControlRegisters(c)) failures++;
}

void prepare() {
    m68k::M68040FpuRegisters f;
    f.fpcr = f.fpsr = f.fpiar = 0;
    for (auto& x : f.fp) x.signExp = 0x3fff, x.mant = (uint64_t)1 << 63; // 1.0
    if (!fpu.setRegisters(f)) failures++;
    regs = m68k::Registers();
    regs.sr = 0x2700;
    regs.ssp = STACK;
    regs.a[0] = DATA;
    regs.a[2] = DATA + 0x100;
    regs.d[0] = regs.d[2] = 3;
    for (uint32_t i = 0; i < 0x400; i += 4) mem.put(i, 4, HANDLER);
    for (uint32_t i = 0; i < 0x100; i += 2) mem.put(HANDLER + i, 2, MOVEQ);
    for (uint32_t i = 0; i < 0x400; i += 4) mem.put(DATA - 0x200 + i, 4, 0x00020002);
    for (uint32_t i = 0; i < 0x200; i += 4) mem.put(POINTERS - 0x100 + i, 4, DATA);
}

// Writes a program to memory. The caches, which can have the last one, are emptied by loadState()
void enter(const Words& program) {
    m68k::CpuState s;
    cpu.saveState(s);
    if (!cpu.loadState(s)) failures++;
    for (uint32_t i = 0; i < 0x100; i += 2) mem.put(CODE + i, 2, MOVEQ);
    for (size_t i = 0; i < program.size(); i++) mem.put(CODE + 2 * (uint32_t)i, 2, program[i]);
}

void start() {
    cpu.addCycles(1000); // the FPU and the bus are idle then
    m68k::Registers r = regs;
    r.pc = CODE;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
}

long step() {
    const uint64_t before = cpu.cycles();
    cpu.step();
    return (long)(cpu.cycles() - before);
}

// The clocks of each instruction of a program, after a first pass that loads the caches
std::vector<long> times(const Words& program, int steps) {
    std::vector<long> t;
    const std::vector<uint8_t> before(mem.mem, mem.mem + sizeof mem.mem);
    enter(program);
    for (int pass = caches ? 0 : 1; pass < 2; pass++) {
        start();
        mem.calls = 0; // those of the pass that is measured
        t.clear();
        for (int i = 0; i < steps; i++) t.push_back(step());
    }
    std::copy(before.begin(), before.end(), mem.mem);
    return t;
}

// ---- One row ----

struct Time {
    int calc, lead, base;
};
Time parse(const std::string& s) {
    Time t = {0, 0, 0};
    if (sscanf(s.c_str(), "%d/%dL%d", &t.calc, &t.lead, &t.base) == 3) return t;
    t.lead = 0;
    if (sscanf(s.c_str(), "%d/%d", &t.calc, &t.base) != 2) failures++;
    return t;
}
std::string cell(const char* times, int column) {
    std::string s(times);
    for (; column > 0; column--) s.erase(0, s.find(' ') + 1);
    return s.substr(0, s.find(' '));
}

const Words FULL = {0x7e00, 0x7e00, 0x7e00, 0x7e00, 0x8ac2}; // the stages are filled by DIVU D2,D5: 8 / 27
const Words EMPTY = {0x7e00, 0x7e00, 0x7e00, 0x7e00, 0x7e00};
const Words LEA = {0x43fa, 0x0010}; // LEA d16(PC),A1: 4 / 3L + 1

int ownCalls = 0; // of TAS and CAS, which use the bus although all is in the caches

// at: where the instruction goes on, for a LEA there (0: after it)
void row(const std::string& name, const Words& w, const Time& t, Interlock lock, uint32_t at = 0) {
    if (at)
        for (uint32_t i = 0; i < 2; i++) mem.put(at + 2 * i, 2, LEA[i]);
    Words p = EMPTY;
    append(p, w);
    if (!at) append(p, LEA);
    std::vector<long> c = times(p, 7);
    const int alone = std::max(t.lead + t.base, t.calc);
    check(name, "clocks after an empty pipe", c[5], alone);
    check(name, "Bus calls, with all in the caches", mem.calls, ownCalls);
    int ahead = std::min(alone - t.calc, alone - 1);
    check(name, "clocks of a LEA after it", c[6], 1 + std::max(0, 3 - ahead));
    p = FULL;
    append(p, w);
    if (!at) append(p, LEA);
    c = times(p, 7);
    const int most = std::max(t.base, t.calc - t.lead); // interlocked, the longer of the stages counts here too
    check(name, "clocks after a DIVU", c[5], lock == SYNCHRONIZES ? alone : lock == LOCKS ? most : t.base);
    if (lock == NO_LOCK) ahead = 15 + t.base - t.calc; // at most 15 are counted: more than the leads that there are
    if (lock == LOCKS) ahead = t.lead + t.base - t.calc;
    ahead = std::max(0, ahead);
    check(name, "clocks of a LEA after both", c[6], 1 + std::max(0, 3 - ahead));
}

// ---- The tables ----

enum { DN = 1, AN = 2, AI = 4, PI = 8, PD = 16, DI = 32, DIPC = 64, ABS = 128, IMM = 256 };
enum { IX = 512, IXPC = 1024, FULLX = 2048 };
const int MEMALT = AI | PI | PD | DI | ABS | IX | FULLX, DATAALT = MEMALT | DN, ALT = DATAALT | AN;
const int DATAMODES = DATAALT | DIPC | IMM | IXPC, ALL = DATAMODES | AN;
const int CONTROL = AI | DI | DIPC | ABS | IX | IXPC | FULLX, CTRLALT = CONTROL & ~(DIPC | IXPC);

int modeBit(int column) { return column < 11 ? 1 << column : (int)FULLX; }

// The bits of a mode by its column, and its extension words. pcOf: the address of the first of them
struct Mode {
    int bits;
    Words ext;
};
Mode mode(int column, uint32_t pcOf, const Words& immediate) {
    const uint16_t toData = (uint16_t)(DATA - pcOf);
    switch (column) {
    case 0: return {0, {}};
    case 1: return {010, {}};
    case 2: return {020, {}};
    case 3: return {030, {}};
    case 4: return {040, {}};
    case 5: return {050, {0}};
    case 6: return {072, {toData}};
    case 7: return {071, {0, (uint16_t)DATA}};
    case 8: return {074, immediate};
    case 9: return {060, {0x4800}};  // (0,A0,D4.L)
    case 10: return {073, {0x4800}}; // D4: the distance
    case 11: return {060, {0x4910}};
    case 12: return {060, {0x4920, 0}};
    case 13: return {060, {0x4921, 0}}; // A0: the pointers
    case 14: return {060, {0x4922, 0, 0}};
    case 15: return {060, {0x4925, 0}};
    default: return {060, {0x4926, 0, 0}};
    }
}

enum DataKind { PLAIN, SR_THERE, CODE_THERE, FP_DATA, NULL_FRAME, UNIMP_FRAME, BUSY_FRAME };

struct Instr {
    const char* table;
    const char* name;
    uint16_t op;
    Words ext; // before those of the mode
    int modes;
    Words immediate;
    DataKind data;
};
const Words W3 = {3}, L3 = {0, 3};
const Instr kInstr[] = {
    {"ADD", "ADD.L <ea>,D1", 0xd280, {}, ALL, L3, PLAIN},
    {"ADD", "SUB.W <ea>,D1", 0x9240, {}, ALL, W3, PLAIN},
    {"ADD", "AND.B <ea>,D1", 0xc200, {}, DATAMODES, W3, PLAIN},
    {"ADD", "OR.L <ea>,D1", 0x8280, {}, DATAMODES, L3, PLAIN},
    {"ADD", "TST.W <ea>", 0x4a40, {}, ALL, W3, PLAIN},
    {"ADD", "TST.B <ea>", 0x4a00, {}, DATAMODES, W3, PLAIN},
    {"ADD", "ADD.L D1,<ea>", 0xd380, {}, MEMALT, {}, PLAIN},
    {"ADD", "OR.W D1,<ea>", 0x8340, {}, MEMALT, {}, PLAIN},
    {"ADD", "AND.L D1,<ea>", 0xc380, {}, MEMALT, {}, PLAIN},
    {"ADD", "SUB.B D1,<ea>", 0x9300, {}, MEMALT, {}, PLAIN},
    {"ADD", "EOR.L D1,<ea>", 0xb380, {}, DATAALT, {}, PLAIN},
    {"ADDA", "ADDA.L <ea>,A3", 0xd7c0, {}, ALL, L3, PLAIN},
    {"ADDA", "ADDA.W <ea>,A3", 0xd6c0, {}, ALL, W3, PLAIN},
    {"ADDI", "ORI.B #,<ea>", 0x0000, {3}, DATAALT, {}, PLAIN},
    {"ADDI", "ANDI.W #,<ea>", 0x0240, {3}, DATAALT, {}, PLAIN},
    {"ADDI", "SUBI.L #,<ea>", 0x0480, {0, 3}, DATAALT, {}, PLAIN},
    {"ADDI", "ADDI.L #,<ea>", 0x0680, {0, 3}, DATAALT, {}, PLAIN},
    {"ADDI", "EORI.L #,<ea>", 0x0a80, {0, 3}, DATAALT, {}, PLAIN},
    {"ADDQ", "ADDQ.L #1,<ea>", 0x5280, {}, ALT, {}, PLAIN},
    {"ADDQ", "SUBQ.W #1,<ea>", 0x5340, {}, ALT, {}, PLAIN},
    {"ASL", "ASL.W <ea>", 0xe1c0, {}, MEMALT, {}, PLAIN},
    {"LSL", "ASR.W <ea>", 0xe0c0, {}, MEMALT, {}, PLAIN},
    {"LSL", "LSR.W <ea>", 0xe2c0, {}, MEMALT, {}, PLAIN},
    {"LSL", "LSL.W <ea>", 0xe3c0, {}, MEMALT, {}, PLAIN},
    {"ROXL", "ROXR.W <ea>", 0xe4c0, {}, MEMALT, {}, PLAIN},
    {"ROXL", "ROXL.W <ea>", 0xe5c0, {}, MEMALT, {}, PLAIN},
    {"ROL", "ROR.W <ea>", 0xe6c0, {}, MEMALT, {}, PLAIN},
    {"ROL", "ROL.W <ea>", 0xe7c0, {}, MEMALT, {}, PLAIN},
    {"ASL", "ASL.L #1,D0", 0xe380, {}, DN, {}, PLAIN},
    {"LSL", "ASR.L #1,D0", 0xe280, {}, DN, {}, PLAIN},
    {"LSL", "LSL.L #1,D0", 0xe388, {}, DN, {}, PLAIN},
    {"LSL", "LSR.L #1,D0", 0xe288, {}, DN, {}, PLAIN},
    {"ROXL", "ROXL.L #1,D0", 0xe390, {}, DN, {}, PLAIN},
    {"ROXL", "ROXR.L #1,D0", 0xe290, {}, DN, {}, PLAIN},
    {"ROL", "ROL.L #1,D0", 0xe398, {}, DN, {}, PLAIN},
    {"ROL", "ROR.L #1,D0", 0xe298, {}, DN, {}, PLAIN},
    {"BCHG_IMM", "BCHG #,<ea>", 0x0840, {3}, DATAALT, {}, PLAIN},
    {"BCHG_IMM", "BCLR #,<ea>", 0x0880, {3}, DATAALT, {}, PLAIN},
    {"BCHG_IMM", "BSET #,<ea>", 0x08c0, {3}, DATAALT, {}, PLAIN},
    {"BCHG_DN", "BCHG D1,<ea>", 0x0340, {}, DATAALT, {}, PLAIN},
    {"BCHG_DN", "BCLR D1,<ea>", 0x0380, {}, DATAALT, {}, PLAIN},
    {"BCHG_DN", "BSET D1,<ea>", 0x03c0, {}, DATAALT, {}, PLAIN},
    {"BTST_IMM", "BTST #,<ea>", 0x0800, {3}, DATAMODES & ~IMM, {}, PLAIN},
    {"BTST_DN", "BTST D1,<ea>", 0x0300, {}, DATAMODES & ~IMM, {}, PLAIN},
    {"BFTST", "BFTST <ea>{1:4}", 0xe8c0, {0x0044}, DN | CONTROL, {}, PLAIN},
    {"BFEXT", "BFEXTU <ea>{1:4},D1", 0xe9c0, {0x1044}, DN | CONTROL, {}, PLAIN},
    {"BFCHG", "BFCHG <ea>{1:4}", 0xeac0, {0x0044}, DN | CTRLALT, {}, PLAIN},
    {"BFEXT", "BFEXTS <ea>{1:4},D1", 0xebc0, {0x1044}, DN | CONTROL, {}, PLAIN},
    {"BFCHG", "BFCLR <ea>{1:4}", 0xecc0, {0x0044}, DN | CTRLALT, {}, PLAIN},
    {"BFFFO", "BFFFO <ea>{1:4},D1", 0xedc0, {0x1044}, DN | CONTROL, {}, PLAIN},
    {"BFCHG", "BFSET <ea>{1:4}", 0xeec0, {0x0044}, DN | CTRLALT, {}, PLAIN},
    {"BFINS", "BFINS D1,<ea>{1:4}", 0xefc0, {0x1044}, DN | CTRLALT, {}, PLAIN},
    {"CAS", "CAS.B D1,D2,<ea>", 0x0ac0, {0x0081}, MEMALT, {}, PLAIN},
    {"CAS", "CAS.W D1,D2,<ea>", 0x0cc0, {0x0081}, MEMALT, {}, PLAIN},
    {"CAS", "CAS.L D1,D2,<ea>", 0x0ec0, {0x0081}, MEMALT, {}, PLAIN},
    {"CHK", "CHK.W <ea>,D1", 0x4380, {}, DATAMODES, W3, PLAIN},
    {"CHK", "CHK.L <ea>,D1", 0x4300, {}, DATAMODES, L3, PLAIN},
    {"CHK2", "CHK2.L <ea>,D3", 0x04c0, {0x3800}, CONTROL, {}, PLAIN},
    {"CHK2", "CHK2.B <ea>,D1", 0x00c0, {0x1800}, CONTROL, {}, PLAIN},
    {"CMP2", "CMP2.L <ea>,D3", 0x04c0, {0x3000}, CONTROL, {}, PLAIN},
    {"CLR", "CLR.L <ea>", 0x4280, {}, DATAALT, {}, PLAIN},
    {"NEG", "NEG.L <ea>", 0x4480, {}, DATAALT, {}, PLAIN},
    {"NEG", "NEGX.B <ea>", 0x4000, {}, DATAALT, {}, PLAIN},
    {"NEG", "NOT.W <ea>", 0x4640, {}, DATAALT, {}, PLAIN},
    {"NBCD", "NBCD <ea>", 0x4800, {}, DATAALT, {}, PLAIN},
    {"CMP", "CMP.L <ea>,D1", 0xb280, {}, ALL, L3, PLAIN},
    {"CMP", "CMP.B <ea>,D1", 0xb200, {}, DATAMODES, W3, PLAIN},
    {"CMPA", "CMPA.L <ea>,A3", 0xb7c0, {}, ALL, L3, PLAIN},
    {"CMPA", "CMPA.W <ea>,A3 (choice)", 0xb6c0, {}, ALL, W3, PLAIN},
    {"CMPI", "CMPI.W #,<ea>", 0x0c40, {3}, DATAMODES & ~IMM, {}, PLAIN},
    {"DIV_W", "DIVU.W <ea>,D1", 0x82c0, {}, DATAMODES, W3, PLAIN},
    {"DIV_W", "DIVS.W <ea>,D1", 0x83c0, {}, DATAMODES, W3, PLAIN},
    {"DIV_L", "DIVS.L <ea>,D1", 0x4c40, {0x1801}, DATAMODES, L3, PLAIN},
    {"DIV_L", "DIVU.L <ea>,D1", 0x4c40, {0x1001}, DATAMODES, L3, PLAIN},
    {"JMP", "JMP <ea>", 0x4ec0, {}, CONTROL, {}, CODE_THERE},
    {"JSR", "JSR <ea>", 0x4e80, {}, CONTROL, {}, CODE_THERE},
    {"LEA", "LEA <ea>,A3", 0x47c0, {}, CONTROL, {}, PLAIN},
    {"PEA", "PEA <ea>", 0x4840, {}, CONTROL, {}, PLAIN},
    {"FROM_CCR", "MOVE CCR,<ea>", 0x42c0, {}, DATAALT, {}, PLAIN},
    {"TO_CCR", "MOVE <ea>,CCR", 0x44c0, {}, DATAMODES, W3, PLAIN},
    {"FROM_SR", "MOVE SR,<ea>", 0x40c0, {}, DATAALT, {}, PLAIN},
    {"TO_SR", "MOVE <ea>,SR", 0x46c0, {}, DATAMODES, {0x2700}, SR_THERE},
    {"MOVEA_L", "MOVEA.L <ea>,A3", 0x2640, {}, ALL, L3, PLAIN},
    {"MOVES_AN", "MOVES.L <ea>,A3", 0x0e80, {0xb000}, MEMALT, {}, PLAIN},
    {"MOVES_DN", "MOVES.L <ea>,D1", 0x0e80, {0x1000}, MEMALT, {}, PLAIN},
    {"MOVES_MEM", "MOVES.L D1,<ea>", 0x0e80, {0x1800}, MEMALT, {}, PLAIN},
    {"MOVES_MEM", "MOVES.L A3,<ea>", 0x0e80, {0xb800}, MEMALT, {}, PLAIN},
    {"MULS_W", "MULS.W <ea>,D1", 0xc3c0, {}, DATAMODES, W3, PLAIN},
    {"MULU_W", "MULU.W <ea>,D1", 0xc2c0, {}, DATAMODES, W3, PLAIN},
    {"MULS_L", "MULS.L <ea>,D1", 0x4c00, {0x1800}, DATAMODES, L3, PLAIN},
    {"MULU_L", "MULU.L <ea>,D1", 0x4c00, {0x1000}, DATAMODES, L3, PLAIN},
    {"SCC", "SEQ <ea>", 0x57c0, {}, DATAALT, {}, PLAIN},
    {"SUBA", "SUBA.L <ea>,A3", 0x97c0, {}, ALL, L3, PLAIN},
    {"SUBA", "SUBA.W <ea>,A3", 0x96c0, {}, ALL, W3, PLAIN},
    {"TAS", "TAS <ea>", 0x4ac0, {}, DATAALT, {}, PLAIN},
    {"FP_BW", "FMOVE.W <ea>,FP0", 0xf200, {0x5000}, DATAMODES, W3, PLAIN},
    {"FP_BW", "FADD.B <ea>,FP0", 0xf200, {0x5822}, DATAMODES, W3, PLAIN},
    {"FP_LS", "FMOVE.L <ea>,FP0", 0xf200, {0x4000}, DATAMODES, L3, PLAIN},
    {"FP_LS", "FMUL.S <ea>,FP0", 0xf200, {0x4423}, DATAMODES, {0x3f80, 0}, FP_DATA},
    {"FP_D", "FMOVE.D <ea>,FP0", 0xf200, {0x5400}, DATAMODES & ~DN, {0x3ff0, 0, 0, 0}, FP_DATA},
    {"FP_X", "FMOVE.X <ea>,FP0", 0xf200, {0x4800}, DATAMODES & ~DN, {0x3fff, 0, 0x8000, 0, 0, 0}, FP_DATA},
    {"FP_X", "FMOVE.X FP1,FP0", 0xf200, {0x0400}, DN, {}, PLAIN},
    {"FP_X", "FCMP.X FP1,FP0", 0xf200, {0x0438}, DN, {}, PLAIN},
    {"FOUT_INT", "FMOVE.L FP0,<ea>", 0xf200, {0x6000}, DATAALT, {}, PLAIN},
    {"FOUT_INT", "FMOVE.W FP0,<ea>", 0xf200, {0x7000}, DATAALT, {}, PLAIN},
    {"FOUT_INT", "FMOVE.B FP0,<ea>", 0xf200, {0x7800}, DATAALT, {}, PLAIN},
    {"FOUT_SD", "FMOVE.S FP0,<ea>", 0xf200, {0x6400}, DATAALT, {}, PLAIN},
    {"FOUT_SD", "FMOVE.D FP0,<ea>", 0xf200, {0x7400}, MEMALT, {}, PLAIN},
    {"FOUT_X", "FMOVE.X FP0,<ea>", 0xf200, {0x6800}, MEMALT, {}, PLAIN},
    {"FCONTROL", "FMOVE.L <ea>,FPSR", 0xf200, {0x8800}, DATAMODES, L3, NULL_FRAME},
    {"FCONTROL", "FMOVE.L <ea>,FPIAR", 0xf200, {0x8400}, ALL, L3, PLAIN},
    {"FCONTROL", "FMOVE.L FPIAR,<ea>", 0xf200, {0xa400}, ALT, {}, PLAIN},
    {"FMOVEM", "FMOVEM.X FP0,<ea>", 0xf200, {0xf080}, CTRLALT, {}, PLAIN},
    {"FMOVEM", "FMOVEM.X FP0,-(A0)", 0xf200, {0xe001}, PD, {}, PLAIN},
    {"FMOVEM", "FMOVEM.X <ea>,FP0", 0xf200, {0xd080}, (CONTROL | PI) & ~DIPC, {}, FP_DATA},
    {"FSCC", "FSEQ <ea>", 0xf240, {0x0001}, DATAALT, {}, PLAIN},
    {"FSAVE_IDLE", "FSAVE <ea>", 0xf300, {}, CTRLALT | PD, {}, PLAIN},
    {"FRESTORE_IDLE", "FRESTORE <ea>", 0xf340, {}, CTRLALT | PI, {}, NULL_FRAME},
    {"FRESTORE_SHORT", "FRESTORE <ea>", 0xf340, {}, CTRLALT | PI, {}, UNIMP_FRAME},
    {"FRESTORE_LONG", "FRESTORE <ea>", 0xf340, {}, CTRLALT | PI, {}, BUSY_FRAME},
};

void fill(DataKind kind) {
    const uint32_t x[3] = {0x3fff0000, 0x80000000, 0};
    for (uint32_t i = 0; i < 0x100; i += 4) switch (kind) {
        case PLAIN: break;
        case SR_THERE: mem.put(DATA - 0x80 + i, 4, 0x27002700); break;
        case CODE_THERE: mem.put(DATA + i, 4, (uint32_t)MOVEQ << 16 | MOVEQ); break;
        case FP_DATA: mem.put(DATA - 12 + i, 4, x[i / 4 % 3]); break;
        default: mem.put(DATA + i, 4, i ? 0 : kind == NULL_FRAME ? 0 : kind == UNIMP_FRAME ? 0x41300000 : 0x41600000);
        }
}

void usual(int column, uint32_t extAt) {
    prepare();
    regs.a[0] = column >= 13 ? POINTERS : DATA;
    if (column == 10) regs.d[4] = DATA - extAt;
    regs.d[3] = 0x20002;
}

const Table& table(const char* name) {
    for (const Table& t : kTables)
        if (!strcmp(t.name, name)) return t;
    printf("  no table %s\n", name);
    failures++;
    return kTables[0];
}

void testTables() {
    std::vector<int> covered(sizeof kTables / sizeof kTables[0], 0);
    for (const Instr& i : kInstr) {
        const Table& t = table(i.table);
        fresh();
        for (int c = 0; c < 17; c++) {
            const std::string text = cell(t.times, c), name = std::string(i.name) + ", column " + std::to_string(c);
            if (!(i.modes & modeBit(c))) continue;
            if (text == "-") {
                // The gaps of the manual: MOVE to SR from (BR,Xn). The others have tests of their own
                check(name, "a mode without a time", !strcmp(i.table, "TO_SR") && c == 11, 1);
                continue;
            }
            covered[(size_t)(&t - kTables)] |= 1 << c;
            const uint32_t extAt = CODE + 2 * (uint32_t)(EMPTY.size() + 1 + i.ext.size());
            const Mode m = mode(c, extAt, i.immediate);
            usual(c, extAt);
            fill(i.data);
            if (i.data == SR_THERE) regs.d[0] = 0x2700;
            if (i.data == FP_DATA) regs.d[0] = 0x3f800000;
            Words w = {(uint16_t)(i.op | m.bits)};
            append(w, i.ext);
            append(w, m.ext);
            Interlock lock = t.lock;
            if (c >= 9 && lock == NO_LOCK) lock = LOCKS; // every indexed mode (UM 10-4)
            ownCalls = c > 0 && (!strcmp(i.table, "TAS") || !strcmp(i.table, "CAS")) ? 2 : 0;
            row(name, w, parse(text), lock, i.data == CODE_THERE ? DATA : 0);
        }
    }
    for (size_t i = 0; i < covered.size(); i++) {
        const std::string name = kTables[i].name;
        if (name.compare(0, 6, "MOVEM_") == 0 || name == "FSAVE_SHORT" || name == "FSAVE_LONG") continue;
        for (int c = 0; c < 17; c++)
            if (cell(kTables[i].times, c) != "-" && !(covered[i] >> c & 1))
                // Not modes of the instructions, although they have a time: # of FMOVEM; BTST has its own test
                check(name + ", column " + std::to_string(c), "a time without a test", name == "FMOVEM" && c == 8, 1);
    }
}

// MOVE, all sources with all destinations. The destination's base is A2
void testMove() {
    static const int kSource[15] = {0, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15, 16};
    static const int kDestination[12] = {0, 2, 3, 4, 5, 7, 9, 12, 13, 14, 15, 16};
    for (int size = 1; size <= 3; size++) { // MOVE.B, .L, .W
        fresh();
        for (int d = 0; d < 12; d++) {
            for (int s = 0; s < 15; s++) {
                const uint32_t extAt = CODE + 2 * (uint32_t)(EMPTY.size() + 1);
                const Mode from = mode(kSource[s], extAt, size == 2 ? L3 : W3), to = mode(kDestination[d], 0, {});
                usual(kSource[s], extAt);
                regs.a[2] = kDestination[d] >= 13 ? POINTERS + 0x40 : DATA + 0x80;
                if (kSource[s] == 10) { // D4 is not 0 then: another index for the destination
                    regs.d[6] = 0;
                }
                const int reg = kDestination[d] == 7 ? 1 : 2, field = to.bits >> 3;
                Words w = {(uint16_t)(size << 12 | reg << 9 | field << 6 | from.bits)};
                append(w, from.ext);
                Words e = to.ext;
                if (kDestination[d] >= 9) e[0] = (uint16_t)((e[0] & 0x0fff) | 0x6000); // D6
                append(w, e);
                const bool indexed = kSource[s] >= 9 || kDestination[d] >= 9;
                row(std::string("MOVE to ") + kMove[d].destination + ", source " + std::to_string(s), w,
                    parse(cell(kMove[d].times, s)), indexed ? LOCKS : NO_LOCK);
            }
        }
    }
}

// ---- Instructions without a table of addressing modes (UM 10-11, 10-12), and those that depend on their operands ----

struct Fixed {
    const char* name;
    Words words;
    const char* time;
    Interlock lock;
};

void testFixed() {
    const Fixed list[] = {
        {"ABCD D1,D0", {0xc101}, "1/3", NO_LOCK},
        {"ABCD -(A1),-(A0)", {0xc109}, "3/1L3", NO_LOCK},
        {"SBCD D1,D0", {0x8101}, "1/3", NO_LOCK},
        {"SBCD -(A1),-(A0)", {0x8109}, "3/1L3", NO_LOCK},
        {"ADDX.L D1,D0", {0xd181}, "1/1", NO_LOCK},
        {"ADDX.L -(A1),-(A0)", {0xd189}, "3/1L2", NO_LOCK},
        {"SUBX.W D1,D0", {0x9141}, "1/1", NO_LOCK},
        {"SUBX.B -(A1),-(A0)", {0x9109}, "3/1L2", NO_LOCK},
        {"ANDI #,CCR", {0x023c, 0x1f}, "1/4", NO_LOCK},
        {"EORI #,CCR", {0x0a3c, 0}, "1/4", NO_LOCK},
        {"ORI #,CCR", {0x003c, 0}, "1/4", NO_LOCK},
        {"ANDI #,SR", {0x027c, 0xffff}, "9/1L8", SYNCHRONIZES},
        {"EORI #,SR", {0x0a7c, 0}, "9/1L8", SYNCHRONIZES},
        {"ORI #,SR", {0x007c, 0}, "9/1L8", SYNCHRONIZES},
        {"BRA.B", {0x6002, 0x7e00}, "2/2", NO_LOCK},
        {"BRA.W", {0x6000, 0x0004, 0x7e00}, "2/2", NO_LOCK},
        {"BEQ taken", {0x6702, 0x7e00}, "2/2", NO_LOCK}, // Z of MOVEQ or of DIVU 0
        {"BNE.B not taken", {0x6602}, "3/3", NO_LOCK},
        {"BNE.W not taken", {0x6600, 0x0002}, "3/3", NO_LOCK},
        {"BNE.L not taken", {0x66ff, 0, 0x0004}, "3/3", NO_LOCK},
        {"BSR.B", {0x6102, 0x7e00}, "2/1L1", NO_LOCK},
        {"CMPM.L (A1)+,(A0)+", {0xb189}, "3/1L2", NO_LOCK},
        {"DBF D0, count left", {0x51c8, 0x0004, 0x7e00}, "3/3", LOCKS},
        {"DBF D1, count -1", {0x51c9, 0x0004}, "4/4", LOCKS},
        {"DBEQ, condition true", {0x57c8, 0x0004}, "4/4", LOCKS},
        {"EXG D1,D0", {0xc141}, "1/1", NO_LOCK},
        {"EXG A2,A3", {0xc54b}, "2/1L1", NO_LOCK},
        {"EXG D0,A3", {0xc18b}, "1/1", NO_LOCK},
        {"EXT.W", {0x4880}, "1/2", NO_LOCK},
        {"EXT.L", {0x48c0}, "1/1", NO_LOCK},
        {"EXTB.L", {0x49c0}, "1/1", NO_LOCK},
        {"LINK.W A3,#-4", {0x4e53, 0xfffc}, "3/2L1", NO_LOCK},
        {"LINK.L A3,#-4 (choice)", {0x480b, 0xffff, 0xfffc}, "3/2L1", NO_LOCK},
        {"MOVE USP,A3", {0x4e6b}, "3/2L1", NO_LOCK},
        {"MOVE A3,USP", {0x4e63}, "7/1L6", SYNCHRONIZES},
        {"MOVEC D0,VBR", {0x4e7b, 0x0801}, "7/1L6", SYNCHRONIZES},
        {"MOVEC VBR,D0", {0x4e7a, 0x0801}, "11/1L10", SYNCHRONIZES},
        {"MOVEP.W D0,0(A0)", {0x0188, 0}, "11/2L9", LOCKS},
        {"MOVEP.L D0,0(A0)", {0x01c8, 0}, "13/2L11", LOCKS},
        {"MOVEP.W 0(A0),D0", {0x0108, 0}, "4/2L5", LOCKS},
        {"MOVEP.L 0(A0),D0", {0x0148, 0}, "8/2L8", LOCKS},
        {"MOVEQ", {0x7001}, "1/1", NO_LOCK},
        {"NOP", {0x4e71}, "8/1L7", SYNCHRONIZES},
        {"PACK D1,D0,#", {0x8141, 0}, "1/3", NO_LOCK},
        {"PACK -(A1),-(A0),#", {0x8149, 0}, "3/2L3", NO_LOCK},
        {"UNPK D1,D0,#", {0x8181, 0}, "1/4", NO_LOCK},
        {"UNPK -(A1),-(A0),#", {0x8189, 0}, "3/2L4", NO_LOCK},
        {"PFLUSHN (A0)", {0xf500}, "11/1L10", SYNCHRONIZES},
        {"PFLUSH (A0)", {0xf508}, "11/1L10", SYNCHRONIZES},
        {"PFLUSHAN", {0xf510}, "27/1L26", SYNCHRONIZES},
        {"PFLUSHA", {0xf518}, "11/1L10", SYNCHRONIZES},
        {"RESET", {0x4e70}, "521/521", SYNCHRONIZES},
        {"SWAP", {0x4840}, "1/2", NO_LOCK},
        {"TRAPNE, not taken", {0x56fc}, "5/5", LOCKS},
        {"TRAPNE.W, not taken", {0x56fa, 0}, "5/5", LOCKS},
        {"TRAPNE.L, not taken", {0x56fb, 0, 0}, "5/5", LOCKS},
        {"TRAPV, not taken", {0x4e76}, "5/5", LOCKS},
        {"UNLK A2", {0x4e5a}, "2/1L1", NO_LOCK},
        // The second number of 10-14 to 10-27 for Dn: the count or the bit field in a register
        {"ASL.L D1,D0", {0xe3a0}, "1/4", NO_LOCK},
        {"ASR.L D1,D0", {0xe2a0}, "1/3", NO_LOCK},
        {"LSL.L D1,D0", {0xe3a8}, "1/3", NO_LOCK},
        {"LSR.L D1,D0", {0xe2a8}, "1/3", NO_LOCK},
        {"ROXL.L D1,D0", {0xe3b0}, "1/6", NO_LOCK},
        {"ROL.L D1,D0", {0xe3b8}, "1/4", NO_LOCK},
        {"BFCHG D0{D1:4}", {0xeac0, 0x0844}, "4/7", LOCKS},
        {"BFCLR D0{1:D1}", {0xecc0, 0x0061}, "4/7", LOCKS},
        {"BFEXTS D0{D1:4},D2", {0xebc0, 0x2844}, "2/5", LOCKS},
        {"BFFFO D0{1:D1},D2", {0xedc0, 0x2061}, "4/7", LOCKS},
        {"BFINS D2,D0{1:D1}", {0xefc0, 0x2061}, "3/6", LOCKS},
        {"BFTST D0{1:D1}", {0xe8c0, 0x0061}, "2/4", LOCKS},
        // A field that crosses a long word boundary
        {"BFCHG (A0){28:8}", {0xead0, 0x0708}, "19/2L17", LOCKS},
        {"BFEXTU (A0){28:8},D1", {0xe9d0, 0x1708}, "9/2L9", LOCKS},
        {"BFFFO (A0){28:8},D1", {0xedd0, 0x1708}, "9/2L11", LOCKS},
        {"BFINS D1,(A0){28:8}", {0xefd0, 0x1708}, "16/2L14", LOCKS},
        {"BFTST (A0){28:8}", {0xe8d0, 0x0708}, "9/2L7", LOCKS},
        {"BFEXTU (A0){24:8},D1", {0xe9d0, 0x1608}, "9/2L7", LOCKS}, // up to the boundary
        {"BTST D1,# (choice)", {0x033c, 0x0001}, "1/2", NO_LOCK},
        // Beyond the tables
        {"MOVEA.W (A0),A3", {0x3650}, "1/2", NO_LOCK}, // note a of 10-23
        {"MOVEA.W A0,A3", {0x3648}, "1/2", NO_LOCK},
        {"MOVEA.W D0,A3", {0x3640}, "1/1", NO_LOCK},
        {"MOVEA.W #,A3", {0x367c, 3}, "1/1", NO_LOCK},
        {"MOVEA.W d16(A0),A3", {0x3668, 0}, "1/2", NO_LOCK},
        {"MOVEA.W (0,A0,D4.L),A3", {0x3670, 0x4800}, "4/5", LOCKS},
        {"CHK2.L (A0),A3", {0x04d0, 0xb800}, "12/2L10", LOCKS}, // the note of 10-18
        {"MOVEM.L D0-D2/A1,(A0)", {0x48d0, 0x0207}, "6/1L5", LOCKS},
        {"MOVEM.L D0-D2/A1-A2,-(A0)", {0x48e0, 0xe060}, "7/1L6", LOCKS},
        {"MOVEM.L A1-A2,(A0)", {0x48d0, 0x0600}, "5/1L4", LOCKS}, // no data register counts as one
        {"MOVEM.L (A0)+,D0-D2/A1", {0x4cd8, 0x0207}, "7/1L6", LOCKS},
        {"MOVEM.L (A0),A1-A2", {0x4cd0, 0x0600}, "6/1L5", LOCKS},
        {"MOVEM.W (A0),D0-D2 (choice)", {0x4c90, 0x0007}, "6/1L5", LOCKS}, // D' = 3, A' = 0, and N - 2 is not added
        {"MOVEM.W (A0),D0/A1-A3", {0x4c90, 0x0e01}, "8/1L9", LOCKS}, // note c of 10-23
        {"MOVEM.W D0/A1-A3,(A0)", {0x4890, 0x0e01}, "6/1L5", LOCKS},
        {"MOVE ((0,A0)) with BR = PC", {0x203b, 0x0920 | 0x4000, 0x3000 - 0x0c}, "8/2L6", LOCKS}, // 10-3
        {"ADD.L (bd,PC,D4.L),D1", {0xd2bb, 0x4920, 0x3000 - 0x0c}, "8/2L6", LOCKS},
        {"ADD.L (bd,ZPC,D4.L),D1", {0xd2bb, 0x49a0, DATA}, "7/1L6", LOCKS}, // the PC is suppressed: no base register
        {"FMOVE.L FPCR/FPSR/FPIAR,(A0) (choice)", {0xf210, 0xbc00}, "6/2L5", NO_LOCK},
        {"FMOVEM.X FP0-FP2,(A0)", {0xf210, 0xf0e0}, "23/2L21", NO_LOCK}, // note b of 10-32
        {"FMOVEM.X D2,(A0), FP0-FP1", {0xf210, 0xf820}, "21/2L19", NO_LOCK},
        {"FBNE taken", {0xf28e, 0x0004, 0x7e00}, "7/7", NO_LOCK}, // 10-29
        {"FBEQ not taken", {0xf281, 0x0004}, "6/6", NO_LOCK},
        {"FNOP", {0xf280, 0}, "6/6", NO_LOCK},
        {"FDBNE, condition true", {0xf248, 0x000e, 0x0004}, "9/1L7", NO_LOCK},
        {"FDBEQ, count left", {0xf248, 0x0001, 0x0004, 0x7e00}, "11/1L9", NO_LOCK},
        {"FDBEQ, count -1", {0xf249, 0x0001, 0x0004}, "11/1L9", NO_LOCK},
        {"FTRAPEQ, not taken", {0xf27c, 0x0001}, "6/1L5", NO_LOCK},
        {"FTRAPEQ.L, not taken", {0xf27b, 0x0001, 0, 0}, "6/1L5", NO_LOCK},
    };
    fresh();
    for (const Fixed& f : list) {
        prepare();
        regs.a[1] = DATA + 0x40;
        regs.d[0] = 5;
        regs.d[2] = 0xc0;
        regs.d[3] = 0x20002;
        regs.a[3] = 0x20002;
        row(f.name, f.words, parse(f.time), f.lock);
    }
    // The MOVEM tables, one register: N is 1
    for (const char* name : {"MOVEM_MEM", "MOVEM_REG"}) {
        const bool out = name[6] == 'M';
        for (int c = 0; c < 17; c++) {
            const std::string text = cell(table(name).times, c);
            if (text == "-") continue;
            Time t = parse(text);
            t.calc++, t.base++;
            const uint32_t extAt = CODE + 2 * (uint32_t)(EMPTY.size() + 2);
            const Mode m = mode(c, extAt, {});
            usual(c, extAt);
            Words w = {(uint16_t)((out ? 0x48c0 : 0x4cc0) | m.bits), (uint16_t)(c == 4 ? 0x4000 : 0x0002)};
            append(w, m.ext);
            row(std::string(name) + ", column " + std::to_string(c), w, t, LOCKS);
        }
    }
    // MOVE to SR from (BR,Xn), and the PC modes of FMOVEM and FRESTORE (choices)
    const struct {
        const char* name;
        Words w;
        int column;
        const char* time;
    } gaps[] = {
        {"MOVE (A0,D4.L),SR (choice)", {0x46f0, 0x4910}, 11, "13/1L12"},
        {"FMOVEM.X d16(PC),FP0 (choice)", {0xf23a, 0xd080}, 6, "19/1L17"},
        {"FRESTORE d16(PC) (choice)", {0xf37a}, 6, "14/2L12"},
        {"FRESTORE (0,PC,D4.L) (choice)", {0xf37b, 0x4800}, 10, "14/1L13"},
    };
    for (const auto& g : gaps) {
        fresh();
        const uint32_t extAt = CODE + 2 * (uint32_t)(EMPTY.size() + g.w.size());
        usual(g.column, g.column == 10 ? extAt - 2 : extAt);
        fill(g.column == 6 || g.column == 10 ? NULL_FRAME : PLAIN);
        if (g.w[0] == 0xf23a) fill(FP_DATA);
        if (g.column == 11)
            for (uint32_t i = 0; i < 4; i += 2) mem.put(DATA + i, 2, 0x2700);
        Words w = g.w;
        if (g.column == 6) w.push_back((uint16_t)(DATA - extAt));
        Time t = parse(g.time);
        if (g.column == 10) t = parse("15/1L14");
        row(g.name, w, t, g.column == 11 ? SYNCHRONIZES : g.column == 10 ? LOCKS : NO_LOCK);
    }
}

// Those that change the flow without a table, whose target is not behind them
void testReturns() {
    fresh();
    prepare();
    fill(CODE_THERE);
    mem.put(STACK, 4, DATA);
    row("RTS", {0x4e75}, parse("5/5"), LOCKS, DATA);
    row("RTD #4", {0x4e74, 4}, parse("6/1L5"), LOCKS, DATA);
    mem.put(STACK, 2, 0);
    mem.put(STACK + 2, 4, DATA);
    row("RTR", {0x4e77}, parse("7/1L6"), LOCKS, DATA);
    static const struct {
        int format;
        const char* time;
    } frames[] = {{0, "2/13"}, {2, "2/14"}, {3, "3/20"}, {7, "4/23"}};
    for (const auto& f : frames) {
        mem.put(STACK, 2, 0x2700);
        mem.put(STACK + 2, 4, DATA);
        mem.put(STACK + 6, 2, (uint32_t)f.format << 12 | 0x80);
        for (uint32_t i = 8; i < 60; i += 4) mem.put(STACK + i, 4, 0);
        row("RTE of format " + std::to_string(f.format), {0x4e73}, parse(f.time), SYNCHRONIZES, DATA);
    }
    // A throwaway frame (4 / 23), whose SR has M = 0, and the frame behind it
    mem.put(STACK, 2, 0x2700);
    mem.put(STACK + 6, 2, 0x1080);
    mem.put(STACK + 8, 2, 0x2700);
    mem.put(STACK + 10, 4, DATA);
    mem.put(STACK + 14, 2, 0x0080);
    row("RTE of formats 1 and 0", {0x4e73}, parse("6/36"), SYNCHRONIZES, DATA);
}

// ---- Exceptions ----

// The time of an exception with its handler in the cache: after an empty pipe and after DIVU, as all synchronize
void trap(const std::string& name, const Words& w, long want, int vector) {
    for (const Words& before : {EMPTY, FULL}) {
        // An exception makes no line for its vector: TST.L does
        Words p = {0x4ab8, (uint16_t)(4 * vector)};
        append(p, before);
        append(p, w);
        mem.put(4 * (uint32_t)vector, 4, HANDLER + 0x40);
        const long got = times(p, 7)[6];
        m68k::Registers r;
        cpu.getRegisters(r);
        check(name, "the handler", (long)r.pc, HANDLER + 0x40);
        check(name, "clocks", got, want);
    }
    mem.put(4 * (uint32_t)vector, 4, HANDLER);
}

// The 68LC040 and 68EC040 have the same times. Without the FPU: vector 11 with frame $4, and RTE of it (UM 10-12)
void testWithoutFpu() {
    for (m68k::Model m : {m68k::Model::M68LC040, m68k::Model::M68EC040}) {
        model = m;
        testReturns();
        mem.put(STACK, 2, 0x2700);
        mem.put(STACK + 2, 4, DATA);
        mem.put(STACK + 6, 2, 0x402c);
        row("RTE of format 4", {0x4e73}, parse("2/15"), SYNCHRONIZES, DATA);
        fresh();
        prepare();
        row("DIVU.W D2,D1", {0x82c2}, parse("8/27"), LOCKS);
        trap("FMOVE.X FP0,FP0 without an FPU", {0xf200, 0x0000}, 16, 11);
    }
    model = m68k::Model::M68040;
}

void testExceptions() {
    fresh();
    prepare();
    regs.d[1] = 5;
    trap("TRAP #1", {0x4e41}, 16, 33);
    trap("ILLEGAL", {0x4afc}, 16, 4);
    trap("line A", {0xa000}, 16, 10);
    trap("line F", {0xffff}, 16, 11);
    trap("FSIN", {0xf200, 0x000e}, 16, 11);
    trap("TRAPEQ", {0x57fc}, 19, 7);
    trap("DIVU.W #0,D1", {0x82fc, 0}, 24, 5); // the example of UM 10-20
    trap("DIVU.L #0,D1", {0x4c7c, 0x1001, 0, 0}, 26, 5);
    mem.put(DATA + 0x22, 2, 0);
    trap("DIVS.W 34(A0),D1", {0x83e8, 0x22}, 24, 5);
    trap("CHK.W #3,D1 (choice)", {0x43bc, 3}, 24, 6);
    trap("CHK2.L (A0),D1 (choice)", {0x04d0, 0x1800}, 16 + 11, 6);
    mem.put(DATA + 4, 4, 0x10000); // below the lower bound
    regs.d[1] = 0x18000;
    trap("CHK2.L, UB < LB (choice)", {0x04d0, 0x1800}, 16 + 14, 6);
    regs.a[1] = 0x18000;
    trap("CHK2.L, UB < LB, An (choice)", {0x04d0, 0x9800}, 16 + 15, 6);
    trap("FTRAPNE (choice)", {0xf27c, 0x000e}, 22, 7);
    mem.put(STACK, 4, 0x27000000);
    mem.put(STACK + 4, 4, HANDLER << 16 | 0xf000);
    trap("RTE, format error (choice)", {0x4e73}, 18, 14);
    regs.sr = 0; // in user mode
    regs.usp = STACK + 0x100;
    trap("privilege violation (choice)", {0x4e72, 0x2700}, 16, 8);
    trap("RTE in user mode (choice)", {0x4e73}, 16, 8);
    // BKPT: its acknowledge cycle in addition
    prepare();
    trap("BKPT (choice)", {0x4848}, 18, 4);

    // With a trace: the instruction, then the exception. Here and below, 2 for the vector, which no line has
    for (int traced = 0; traced < 2; traced++) {
        prepare();
        regs.sr = traced ? 0xa700 : 0x2700;
        check("trace (choice)", "clocks", times({0x7e00}, 1)[0], traced ? 1 + 16 + 2 : 1);
    }
    // Interrupts, with the acknowledge cycle
    prepare();
    regs.sr = 0x2000;
    enter({});
    for (int pass = 0; pass < 2; pass++) {
        start();
        cpu.step();
        cpu.setIPL(3);
        const long got = step();
        cpu.setIPL(0);
        if (pass) check("interrupt (choice)", "clocks", got, 16 + 2 + 2);
    }
    // STOP
    prepare();
    check("STOP (choice)", "clocks", times({0x4e72, 0x2700}, 1)[0], 9);
    check("stopped", "clocks", step(), 4);

    // An odd target. The frame has three long words
    fresh();
    prepare();
    check("address error (choice)", "clocks", times({0x6001}, 1)[0], 16 + 2);
    // An access error: 15 long words of a frame, 30 clocks on the bus, as a frame makes no new lines. 6 of them can
    // stay behind. The vector takes 2, and without the caches the first fetch of the handler too
    for (int cached = 0; cached < 2; cached++) {
        fresh(cached != 0);
        prepare();
        regs.a[0] = 0x9000;
        regs.a[1] = 0x9000;
        mem.failAt = 0x9000;
        mem.cpu = &cpu;
        const long got = times({0x2010}, 1)[0];
        mem.failAt = 1;
        check("access error (choice)", "clocks", got, 30 + 2 + (cached ? 0 : 2) - 6);
    }
    // A second bus error while the frame is written halts the CPU: the exception that did not end
    fresh(false);
    prepare();
    regs.a[0] = 0x9000;
    mem.put(8, 4, 0x9000); // the handler
    mem.failAt = 0x9000;
    enter({0x2010});
    start();
    const uint64_t before = cpu.cycles();
    cpu.step();
    mem.failAt = 1;
    check("double fault (choice)", "halted", cpu.halted(), 1);
    check("double fault (choice)", "clocks", (long)(cpu.cycles() - before), 16);
    check("halted", "clocks", step(), 4);
}

// MOVEM that RTE continues, as CM is set (UM 8-31): the time of its addressing mode, here ([bd,A0],D4.L,od) at the
// address that the frame has
void testContinuedMovem() {
    long got[2];
    for (int mode = 0; mode < 2; mode++) {
        fresh();
        prepare();
        const Words w = mode ? Words{0x4cf0, 0x0002, 0x4926, 0, 0} : Words{0x4cf0, 0x0002, 0x4800};
        for (size_t i = 0; i < w.size(); i++) mem.put(DATA + 2 * (uint32_t)i, 2, w[i]);
        mem.put(STACK, 2, 0x2700);
        mem.put(STACK + 2, 4, DATA);
        mem.put(STACK + 6, 2, 0x7008);
        for (uint32_t i = 8; i < 60; i += 4) mem.put(STACK + i, 4, 0);
        mem.put(STACK + 8, 4, DATA + 0x100);
        mem.put(STACK + 12, 2, 0x1000 | 0x0105);
        enter({0x7e00, 0x4e73});
        for (int pass = 0; pass < 2; pass++) {
            start();
            cpu.step();
            got[mode] = step();
        }
        m68k::Registers r;
        cpu.getRegisters(r);
        check("RTE with CM", "the instruction after MOVEM", (long)r.pc, (long)(DATA + 2 * w.size()));
    }
    // MOVEM_REG: 18 / 5L + 13 and 10 / 2L + 8, and N = 1 for both. RTE leaves enough time for both leads
    check("RTE with CM", "clocks more for the longer mode", got[1] - got[0], 13 - 8);
}

// RTE that goes on with an exception (choices)
void testContinued() {
    for (int kind = 0; kind < 3; kind++) { // CU, CT and a $3 frame with a pending exception
        fresh();
        prepare();
        const int format = kind == 2 ? 3 : 7;
        mem.put(STACK, 2, 0x2700);
        mem.put(STACK + 2, 4, DATA);
        mem.put(STACK + 6, 2, (uint32_t)format << 12 | 0x80);
        for (uint32_t i = 8; i < 60; i += 4) mem.put(STACK + i, 4, 0);
        mem.put(STACK + 12, 2, kind == 0 ? 0x4000 : kind == 1 ? 0x2000 : 0);
        mem.put(4 * 53, 4, HANDLER + 0x60);
        if (kind == 2) {
            // FMOVE.B of 200.0 with OPERR enabled gives a post-instruction exception; FSAVE keeps it in a frame, and
            // FRESTORE makes it pending again
            const Words w = {0xf23c, 0x9000, 0x0000, 0x2000, 0xf23c, 0x5000, 0x00c8, 0xf200, 0x7800};
            enter(w);
            start();
            for (int i = 0; i < 3; i++) cpu.step();
            m68k::Registers r;
            cpu.getRegisters(r);
            check("FMOVE.B of 200", "taken", (long)r.pc >= (long)HANDLER, 1);
            // without FSAVE the exception stays pending
        }
        static const char* const names[3] = {"RTE with CU (choice)", "RTE with CT (choice)",
                                             "RTE of $3 with an exception pending (choice)"};
        const char* name = names[kind];
        long got = 0;
        // The new frame goes below the old one, or over its end: the SSP is above it then
        enter({0x7e00, 0x4e73});
        for (int pass = 0; pass < 2; pass++) {
            start();
            cpu.step();
            got = step();
        }
        m68k::Registers r;
        cpu.getRegisters(r);
        check(name, "a handler", (long)(r.pc & 0xff00), HANDLER);
        check(name, "clocks", got, (kind == 2 ? 20 : 23) + 16 + 2);
    }
}

// ---- The manual's examples ----

// Figures 10-1 to 10-3 print other times for some instructions than the tables. The programs here have instructions
// with the times that the figures print
void testFigures() {
    fresh();
    prepare();
    // 10-1: 1 / 1 each, one instruction per clock
    for (long t : times({0x7e00, 0x2010, 0xd081, 0x2080, 0x7e00}, 5)) check("Figure 10-1", "clocks", t, 1);
    // 10-2: LEA 4 / 3L + 1 (A), ABCD 1 / 3 (B), LEA (C). The figure has A and B in C4 to C10, B and C in C8 to C12
    std::vector<long> t = times({0x7e00, 0x43fa, 0x0010, 0xc300, 0x43fa, 0x0010, 0x7e00, 0x7e00}, 6);
    check("Figure 10-2", "LEA (A) and ABCD (B)", t[1] + t[2], 7);
    check("Figure 10-2", "ABCD (B) and LEA (C)", t[2] + t[3], 5);
    check("Figure 10-2", "the next", t[4], 1);
    // 10-3: ABCD, and an ADD of 5 / 1L + 4 with an extension word: ADD.L (d8,PC,Xn),D2
    t = times({0x7e00, 0xc300, 0xd4bb, 0x4804, 0x7e00, 0x43fa, 0x0010}, 5);
    check("Figure 10-3", "ABCD (A)", t[1], 3);
    check("Figure 10-3", "ADD (B)", t[2], 4);
    check("Figure 10-3", "the next", t[3], 1);
    check("Figure 10-3", "nothing is left for a lead", t[4], 4);
    // Without the interlock 1 clock would be left, and the last LEA would take 3

    // Only one instruction waits before the execute stage: the second LEA after a DIVU has its whole lead to do
    t = times({0x7e00, 0x8afc, 0x0003, 0x43fa, 0x0010, 0x43fa, 0x0010, 0x43fa, 0x0010}, 5);
    check("LEA after DIVU", "clocks", t[2], 1);
    check("the second LEA after DIVU (choice)", "clocks", t[4], 4);
}

// ---- The bus ----

void testBus() {
    // Without the data cache: a read adds its cycle, a write stays behind
    const auto clocks = [](const Words& w, int steps, int which) {
        prepare();
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = 0x8000;
        if (!cpu.setControlRegisters(c)) failures++;
        caches = true;
        return times(w, steps)[(size_t)which];
    };
    fresh();
    check("MOVE.L (A0),D0 on the bus", "clocks", clocks({0x7e00, 0x2010}, 2, 1), 3);
    check("MOVE.L 1(A0),D0 on the bus", "clocks", clocks({0x7e00, 0x2028, 0x0001}, 2, 1), 1 + 3 * 2);
    check("MOVE.L D0,(A0) on the bus", "clocks", clocks({0x7e00, 0x2080}, 2, 1), 1);
    check("NOP after one write", "clocks", clocks({0x7e00, 0x2080, NOP}, 3, 2), 8 + 1);
    check("NOP after a write and 1 clock", "clocks", clocks({0x7e00, 0x2080, 0x7e00, NOP}, 4, 3), 8);
    check("NOP after two writes", "clocks", clocks({0x7e00, 0x2080, 0x2080, NOP}, 4, 3), 8 + 2);
    // Writes: 1 clock for the instruction, 2 for the bus. When three are behind, 2 clocks each (choice)
    {
        Words w(24, 0x2080);
        prepare();
        const std::vector<long> t = times(w, 24);
        for (int i = 0; i < 24; i++) check("a row of writes (choice)", "clocks", t[(size_t)i], i < 6 ? 1 : 2);
    }
    // A read between them comes first, and the writes wait for it
    check("two writes, a read", "clocks", clocks({0x7e00, 0x2080, 0x2080, 0x2210, NOP}, 5, 3), 3);
    check("two writes and a read", "Bus calls", mem.calls, 3);
    check("NOP after two writes and a read", "clocks", clocks({0x7e00, 0x2080, 0x2080, 0x2210, NOP}, 5, 4), 8 + 1);
    // TAS and CAS have their own cycles in their time, a misaligned CAS more of them
    check("TAS (A0)", "clocks", clocks({0x7e00, 0x4ad0}, 2, 1), 26);
    check("CAS.L D0,D1,(A0)", "clocks", clocks({0x7e00, 0x0ed0, 0x0040}, 3, 1), 37);
    check("CAS.L D0,D1,2(A0): one more read", "clocks", clocks({0x7e00, 0x0ee8, 0x0040, 0x0002}, 3, 1), 37 + 2);
    for (int equal = 0; equal < 2; equal++) {
        prepare();
        regs.a[1] = DATA + 0x20;
        regs.d[0] = equal ? 0x20002 : 1;
        regs.d[2] = 0x20002; // the same is written, for the second pass
        check(equal ? "CAS2.L, true" : "CAS2.L, false", "clocks", times({0x7e00, 0x0efc, 0x8080, 0x9080}, 2)[1],
              equal ? 56 : 51);
    }

    // A line: 2 clocks for its first long word, which the instruction waits for; 3 more behind it
    fresh();
    prepare();
    enter({0x7e00, NOP, 0x2010, NOP});
    for (int pass = 0; pass < 2; pass++) {
        start();
        regs.a[0] = pass ? DATA + 0x40 : DATA + 0x80;
        start();
        for (int i = 0; i < 2; i++) cpu.step();
        const long load = step(), nop = step();
        if (!pass) continue;
        check("a line fill", "clocks", load, 3);
        check("NOP after a line fill", "clocks", nop, 8 + 5 - 3);
    }

    // The fetches: everything off. A branch waits for the first long word at its target
    fresh(false);
    prepare();
    std::vector<long> t = times({0x4e71, 0x4e71, 0x6002, 0x7e00, 0x7e00, 0x7e00, 0x7e00, 0x7e00}, 4);
    check("BRA, the target on the bus", "clocks", t[2], 4);
    check("MOVEQ, on the bus", "clocks", t[3], 1);
    // A branch to the last word of a line in the cache does not wait for the next line
    fresh();
    prepare();
    enter({0x7e00, 0x7e00, 0x6008});
    start();
    cpu.step(); // loads the line
    start();
    for (int i = 0; i < 2; i++) cpu.step();
    mem.calls = 0;
    check("BRA, the target in the cache", "clocks", step(), 2);
    check("BRA, the target in the cache", "Bus calls for the next line", mem.calls, 4);
    fresh(false);
    prepare();
    {
        const Words w(40, 0x2028); // MOVE.L 8232(A0),D0: 2 words, 1 / 1
        regs.a[0] = DATA - 0x2028;
        t = times(w, 20);
        long sum = 0;
        for (long x : t) sum += x;
        // 4 clocks of the bus for each: 2 for the operand and 2 for a long word of instructions
        check("two cycles for each instruction (choice)", "clocks", sum >= 4 * 20 - 8 && sum <= 4 * 20, 1);
    }

    // CINV and CPUSH (UM 10-8)
    fresh();
    prepare();
    const struct {
        const char* name;
        uint16_t op;
        int dirty; // lines
        long want;
    } ops[] = {{"CINVL", 0xf448, 0, 9},          {"CINVP", 0xf450, 0, 266},          {"CINVA", 0xf458, 0, 9},
               {"CPUSHL", 0xf468, 0, 6},         {"CPUSHP", 0xf470, 0, 267},         {"CPUSHA", 0xf478, 0, 267},
               {"CPUSHL, a line", 0xf468, 1, 11},
               {"CPUSHP, a line", 0xf470, 1, 271}, {"CPUSHA, 3 lines", 0xf478, 3, 279}};
    for (const auto& o : ops) {
        fresh();
        prepare();
        regs.a[1] = DATA + 0x10;
        regs.a[2] = DATA + 0x20;
        Words w = {0x7e00};
        for (int i = 0; i < o.dirty; i++) append(w, {(uint16_t)(0x4298 | 0), (uint16_t)(0x4298 | 0), 0x4298, 0x4298});
        // CLR.L (A0)+: 4 for a line. Then A0 has to be on the line
        if (o.dirty == 1) w.push_back(0x5188), w.push_back(0x7e00); // SUBQ.L #8,A0
        w.push_back(o.op);
        const size_t n = w.size();
        check(o.name, "clocks", times(w, (int)n)[n - 1], o.want);
    }

    // MOVE16: 8 clocks more after another one (UM 10-12); the row itself with the line in the cache
    fresh();
    prepare();
    const struct {
        const char* name;
        Words w;
        const char* time;
    } moves[] = {{"MOVE16 (A0)+,(A2)+", {0xf620, 0xa000}, "6/1L7"}, {"MOVE16 (A0)+,xxx.L", {0xf600, 0, 0x4100}, "4/7"},
                 {"MOVE16 xxx.L,(A2)+", {0xf60a, 0, 0x4000}, "5/8"}, {"MOVE16 (A0),xxx.L", {0xf610, 0, 0x4100}, "4/7"},
                 {"MOVE16 xxx.L,(A2)", {0xf61a, 0, 0x4000}, "4/7"}};
    for (const auto& m : moves) {
        fresh();
        prepare();
        Words w = {0x4a90, 0x4aa8, 0x0010, 0x7e00, NOP}; // both lines are read before
        append(w, m.w);
        append(w, m.w);
        w.push_back(NOP);
        t = times(w, 8);
        const Time x = parse(m.time);
        check(m.name, "clocks", t[4], x.lead + x.base);
        const int ahead = x.lead + x.base - x.calc;
        check(m.name, "a second one", t[5], x.base + 8 + std::max(0, x.lead - ahead));
        check(m.name, "NOP after them", t[6], 8);
    }

    // A table search: 2 clocks for each cycle. PTEST: 13 and the search (UM 10-12: 25 with three reads of 4 clocks)
    fresh(false);
    prepare();
    mem.put(TABLES, 4, TABLES + 0x202 + 8);           // U and a table
    mem.put(TABLES + 0x200, 4, TABLES + 0x400 + 0xa);
    for (uint32_t i = 0; i < 64; i++) mem.put(TABLES + 0x400 + 4 * i, 4, i << 12 | 0x19); // resident, U, M
    m68k::Mmu040Registers m;
    m.tc = 0x8000;
    m.urp = m.srp = TABLES;
    m.itt0 = 0x00ffc000;
    if (!cpu.setMmu040Registers(m)) failures++;
    regs.a[1] = DATA;
    t = times({0x4e71, 0x4e71, 0x2210, 0x4e71, 0x2210}, 5);
    check("MOVE.L (A0),D1", "clocks with a table search", t[2] - t[4], 6);
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.dfc = 5;
    if (!cpu.setControlRegisters(c)) failures++;
    t = times({0x4e71, 0x4e71, 0x4e71, 0xf568}, 4);
    check("PTESTR", "clocks", t[3], 13 + 6 + 0);
}

// ---- The FPU ----

struct FpCase {
    const char* name;
    uint16_t word;    // the second word; the operand is an immediate if it has one
    uint32_t fp0[3], fp1[3];
    Words immediate;
    uint32_t fpcr;
    double clocks; // the sum of its stages (UM 10-35 to 10-37), with the longer time of the first or last one
};
#define NORMAL {0x3fff0000, 0x80000000, 0}
#define MINUS {0xbfff0000, 0x80000000, 0}
#define ZERO {0, 0, 0}
#define INF {0x7fff0000, 0, 0}
#define NAN_ {0x7fff0000, 0xc0000000, 0}
void testFpu() {
    const Words S1 = {0x3f80, 0}, SZERO = {0, 0}, SINF = {0x7f80, 0}, SNAN_ = {0x7fc0, 0}, D1 = {0x3ff0, 0, 0, 0},
                DZERO = {0, 0, 0, 0}, DNAN = {0x7ff8, 0, 0, 0}, X1 = {0x3fff, 0, 0x8000, 0, 0, 0}, XZERO(6, 0),
                XINF = {0x7fff, 0, 0, 0, 0, 0}, XNAN = {0x7fff, 0, 0xc000, 0, 0, 0};
    const uint32_t SINGLE = 0x40, DOUBLE = 0x80;
    const FpCase list[] = {
        {"FADD Norm,Norm", 0x0422, NORMAL, NORMAL, {}, 0, 2 + 3 + 3},
        {"FSUB Norm,Zero", 0x0428, NORMAL, ZERO, {}, 0, 2 + 3 + 3},
        {"FADD Zero,Norm", 0x0422, ZERO, NORMAL, {}, 0, 2 + 3 + 3},
        {"FADD Zero,Zero", 0x0422, ZERO, ZERO, {}, 0, 4},
        {"FADD Norm,Inf", 0x0422, NORMAL, INF, {}, 0, 4},
        {"FADD NAN,Norm", 0x0422, NAN_, NORMAL, {}, 0, 4},
        {"FADD.S", 0x4422, NORMAL, NORMAL, S1, 0, 2 + 3 + 3},
        {"FADD.S Inf", 0x4422, NORMAL, NORMAL, SINF, 0, 4},
        {"FADD.D", 0x5422, NORMAL, NORMAL, D1, 0, 2 + 3 + 3},
        {"FADD.X", 0x4822, NORMAL, NORMAL, X1, 0, 3 + 3 + 3},
        {"FADD.X Zero,Zero", 0x4822, ZERO, NORMAL, XZERO, 0, 5},
        {"FADD.X NAN", 0x4822, NORMAL, NORMAL, XNAN, 0, 5},
        {"FSADD Norm,Norm", 0x0462, NORMAL, NORMAL, {}, 0, 2 + 3 + 3},
        {"FMUL Norm,Norm", 0x0423, NORMAL, NORMAL, {}, 0, 2 + 5 + 3},
        {"FMUL Norm,Zero", 0x0423, NORMAL, ZERO, {}, 0, 4},
        {"FMUL Zero,Norm", 0x0423, ZERO, NORMAL, {}, 0, 4},
        {"FMUL.X", 0x4823, NORMAL, NORMAL, X1, 0, 3 + 5 + 3},
        {"FMUL.X Inf", 0x4823, NORMAL, NORMAL, XINF, 0, 5},
        {"FSGLMUL (choice)", 0x0427, NORMAL, NORMAL, {}, 0, 2 + 5 + 3},
        {"FDIV Norm,Norm", 0x0420, NORMAL, NORMAL, {}, 0, 2 + 37.5 + 3},
        {"FDIV Norm,Zero", 0x0420, NORMAL, ZERO, {}, 0, 4},
        {"FDIV.D", 0x5420, NORMAL, NORMAL, D1, 0, 2 + 37.5 + 3},
        {"FDIV.X", 0x4820, NORMAL, NORMAL, X1, 0, 3 + 37.5 + 3},
        {"FSGLDIV (choice)", 0x0424, NORMAL, NORMAL, {}, 0, 2 + 37.5 + 3},
        {"FSQRT Norm", 0x0404, ZERO, NORMAL, {}, 0, 2 + 103 + 3},
        {"FSQRT Zero", 0x0404, NORMAL, ZERO, {}, 0, 4},
        {"FSQRT.X", 0x4804, ZERO, NORMAL, X1, 0, 3 + 103 + 3},
        {"FSQRT.X Zero", 0x4804, ZERO, NORMAL, XZERO, 0, 5},
        {"FCMP Norm,Norm", 0x0438, NORMAL, NORMAL, {}, 0, 2 + 3 + 1},
        {"FCMP Zero,Zero", 0x0438, ZERO, ZERO, {}, 0, 4},
        {"FCMP Norm,Zero", 0x0438, NORMAL, ZERO, {}, 0, 2 + 3 + 1},
        {"FCMP.X", 0x4838, NORMAL, NORMAL, X1, 0, 3 + 3 + 1},
        {"FMOVE", 0x0400, ZERO, NORMAL, {}, 0, 2},
        {"FMOVE Inf", 0x0400, ZERO, INF, {}, 0, 2},
        {"FABS NAN", 0x0418, ZERO, NAN_, {}, 0, 3},
        {"FNEG, precision S", 0x041a, ZERO, NORMAL, {}, SINGLE, 5},
        {"FMOVE, precision D", 0x0400, ZERO, NORMAL, {}, DOUBLE, 5},
        {"FMOVE Zero, precision D", 0x0400, NORMAL, ZERO, {}, DOUBLE, 3},
        {"FMOVE NAN, precision S", 0x0400, NORMAL, NAN_, {}, SINGLE, 4},
        {"FSMOVE", 0x0440, ZERO, NORMAL, {}, 0, 5},
        {"FMOVE.S", 0x4400, ZERO, NORMAL, S1, SINGLE, 3},
        {"FMOVE.S Zero", 0x4400, ZERO, NORMAL, SZERO, 0, 3},
        {"FMOVE.S NAN", 0x4400, ZERO, NORMAL, SNAN_, 0, 4},
        {"FMOVE.D", 0x5400, ZERO, NORMAL, D1, 0, 3},
        {"FMOVE.D, precision D", 0x5400, ZERO, NORMAL, D1, DOUBLE, 3},
        {"FMOVE.D NAN", 0x5400, ZERO, NORMAL, DNAN, 0, 4},
        {"FMOVE.D, precision S", 0x5400, ZERO, NORMAL, D1, SINGLE, 5},
        {"FMOVE.D Zero, precision S", 0x5400, ZERO, NORMAL, DZERO, SINGLE, 4},
        {"FMOVE.D NAN, precision S", 0x5400, ZERO, NORMAL, DNAN, SINGLE, 5},
        {"FMOVE.X", 0x4800, ZERO, NORMAL, X1, 0, 4},
        {"FMOVE.X NAN", 0x4800, ZERO, NORMAL, XNAN, 0, 5},
        {"FMOVE.X, precision D", 0x4800, ZERO, NORMAL, X1, DOUBLE, 6},
        {"FMOVE.X Inf, precision S", 0x4800, ZERO, NORMAL, XINF, SINGLE, 5},
        {"FMOVE.X NAN, precision S", 0x4800, ZERO, NORMAL, XNAN, SINGLE, 6},
        {"FMOVE.W", 0x5000, ZERO, NORMAL, {3}, 0, 11},
        {"FMOVE.W -3", 0x5000, ZERO, NORMAL, {0xfffd}, SINGLE, 11.5},
        {"FMOVE.B", 0x5800, ZERO, NORMAL, {3}, SINGLE, 11},
        {"FMOVE.L", 0x4000, ZERO, NORMAL, {0, 3}, DOUBLE, 11},
        {"FMOVE.L, precision S", 0x4000, ZERO, NORMAL, {0, 3}, SINGLE, 12.5},
        {"FMOVE.L -3, precision S", 0x4000, ZERO, NORMAL, {0xffff, 0xfffd}, SINGLE, 13},
        {"FTST (choice)", 0x043a, ZERO, NORMAL, {}, SINGLE, 2},
        {"FADD.W (choice)", 0x5022, NORMAL, NORMAL, {3}, 0, 11 + 2 + 3 + 3},
        {"FDIV.L (choice)", 0x4020, NORMAL, NORMAL, {0, 3}, 0, 11 + 2 + 37.5 + 3},
        {"FMOVE.S to D0", 0x6400, NORMAL, NORMAL, {}, 0, 0}, // the integer unit has waited for it already
        {"FMOVE.L to D0", 0x6000, NORMAL, NORMAL, {}, 0, 0},
    };
    for (const FpCase& f : list) {
        fresh();
        prepare();
        m68k::M68040FpuRegisters r;
        fpu.getRegisters(r);
        r.fpcr = f.fpcr;
        r.fpsr = r.fpiar = 0;
        const uint32_t* values[2] = {f.fp0, f.fp1};
        for (int i = 0; i < 2; i++) {
            r.fp[i].signExp = (uint16_t)(values[i][0] >> 16);
            r.fp[i].mant = (uint64_t)values[i][1] << 32 | values[i][2];
        }
        Words w = EMPTY;
        w.push_back(f.immediate.empty() ? 0xf200 : 0xf23c);
        w.push_back(f.word);
        append(w, f.immediate);
        const size_t at = EMPTY.size();
        const auto run = [&](const Words& more, int steps) {
            Words p = w;
            append(p, more);
            enter(p);
            long last = 0;
            for (int pass = 0; pass < 2; pass++) {
                if (!fpu.setRegisters(r)) failures++;
                start();
                for (size_t i = 0; i < at + 1 + (size_t)steps; i++) last = step();
            }
            return last;
        };
        const long clocks = (long)(f.clocks + 0.5);
        const Words FNOP = {0xf280, 0};
        check(f.name, "FNOP waits for it", run(FNOP, 1), 6 + clocks);
        // Integer instructions do not wait, and their time is not added
        Words p = {0x7e00, 0x7e00, 0x7e00};
        check(f.name, "an integer instruction does not wait", run(p, 3), 1);
        append(p, FNOP);
        check(f.name, "FNOP after three of them", run(p, 4), 6 + std::max(0L, clocks - 3));
    }
    // The exception of FSQRT.P (A0),FP0 waits for the next FP instruction. An FSAVE there waits for the FPU, one behind
    // MOVEQs does not: 5 clocks, as for FSQRT.X of a NAN (choice). FSAVE also ends the exception for the second pass
    long fsave[2];
    for (int waits = 0; waits < 2; waits++) {
        fresh();
        prepare();
        Words w = {0x7e00, 0xf210, 0x4c04};
        if (!waits) w.resize(w.size() + 16, MOVEQ);
        w.push_back(0xf327); // FSAVE -(A7)
        const int steps = waits ? 3 : 19;
        fsave[waits] = times(w, steps)[(size_t)steps - 1];
    }
    check("FSQRT.P (choice)", "clocks that FSAVE waits", fsave[1] - fsave[0], 5);
    // The time goes on through Cpu::setCycles(), and loadState() ends it
    for (int how = 0; how < 3; how++) {
        fresh();
        prepare();
        m68k::M68040FpuRegisters r;
        fpu.getRegisters(r);
        long got = 0;
        for (int pass = 0; pass < 2; pass++) {
            if (!fpu.setRegisters(r)) failures++;
            enter({0x7e00, 0xf200, 0x0420, 0xf280, 0}); // FDIV, FNOP
            start();
            for (int i = 0; i < 2; i++) cpu.step();
            if (how == 0) cpu.setCycles(5);
            if (how == 1) cpu.setCycles(cpu.cycles() + ((uint64_t)1 << 63));
            if (how == 2 && pass) {
                m68k::CpuState s;
                cpu.saveState(s);
                if (!cpu.loadState(s)) failures++;
            }
            got = step();
        }
        // After loadState() the caches are empty: the FNOP waits for the rest of its line at most
        if (how < 2) check("setCycles()", "FNOP after FDIV", got, 6 + 43);
        else check("loadState()", "FNOP does not wait for the FPU", got < 20, 1);
    }
    // A reset ends it too. FSQRT takes 108 clocks, more than the reset
    fresh();
    prepare();
    mem.put(0, 4, STACK);
    mem.put(4, 4, HANDLER);
    mem.put(HANDLER, 4, 0xf2800000);
    enter({0x7e00, 0xf200, 0x0404, 0xf280, 0});
    start();
    for (int i = 0; i < 2; i++) cpu.step();
    cpu.reset();
    check("reset", "FNOP does not wait for the FPU", step() < 20, 1);
    // Writes that the bus has not done yet: loadState() ends them, and they go on through setCycles()
    const uint16_t TRAP = 0x4e41, TRAPT = 0x50fc;
    const auto after = [](bool writes, uint16_t last, int how) {
        fresh();
        prepare();
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = 0x8000;
        if (!cpu.setControlRegisters(c)) failures++;
        const uint16_t op = writes ? 0x2080 : MOVEQ;
        enter({op, op, op, last});
        for (int pass = 0; pass < 2; pass++) {
            start();
            for (int i = 0; i < 3; i++) cpu.step();
        }
        if (how == 1) cpu.setCycles(5);
        if (how == 2) cpu.setCycles(cpu.cycles() + ((uint64_t)1 << 63));
        if (how == 3) {
            m68k::CpuState s;
            cpu.saveState(s);
            if (!cpu.loadState(s)) failures++;
        }
        return step();
    };
    for (m68k::Model m : {m68k::Model::M68040, m68k::Model::M68LC040, m68k::Model::M68EC040}) {
        model = m;
        const long waits = after(true, NOP, 0);
        check("NOP", "waits for writes", waits > after(false, NOP, 0), 1);
        check("setCycles() back", "NOP waits for writes", after(true, NOP, 1), waits);
        check("setCycles() forward", "NOP waits for writes", after(true, NOP, 2), waits);
        check("loadState()", "NOP does not wait for writes", after(true, NOP, 3), after(false, NOP, 3));
    }
    model = m68k::Model::M68040;
    // TRAPcc synchronizes as TRAP does, and takes 3 clocks more
    check("TRAP", "waits for writes", after(true, TRAP, 0) > after(false, TRAP, 0), 1);
    check("TRAPT (choice)", "waits for writes", after(true, TRAPT, 0), after(true, TRAP, 0) + 3);
}

// Exceptions of the FPU: 16 clocks and the calculate time of the instruction that takes it (choice)
void testFpExceptions() {
    const struct {
        const char* name;
        uint32_t fpcr;
        Words w;
        int vector;
        long want;
    } list[] = {
        // {before it, the instruction}. MOVEQ, or an FDIV whose exception the next FP instruction takes
        {"BSUN: FBGT (choice)", 0x8000, {0x7e00, 0xf292, 0x0004}, 48, 16 + 6},
        {"OPERR: FMOVE.B FP1,D0 (choice)", 0x2000, {0x7e00, 0xf200, 0x7880}, 52, 16 + 9},
        // MULS.L leaves another case of its table than MULU.L does
        {"BSUN: FDBGT after MULU.L (choice)", 0x8000, {0x4c01, 0x1000, 0xf248, 0x0012, 0x0004}, 48, 16 + 11},
        {"BSUN: FDBGT after MULS.L (choice)", 0x8000, {0x4c01, 0x1800, 0xf248, 0x0012, 0x0004}, 48, 16 + 11},
        {"DZ of FDIV.X FP4,FP0 (choice)", 0x0400, {0xf200, 0x1020, 0xf200, 0x0d80}, 50, 16 + 2 + 4}, // 4: the FDIV
    };
    for (const auto& f : list) {
        fresh();
        prepare();
        m68k::M68040FpuRegisters r;
        fpu.getRegisters(r);
        r.fpcr = f.fpcr;
        r.fpsr = 0x01000000; // NAN
        r.fp[1].signExp = 0x4007; // 256
        r.fp[4].signExp = 0, r.fp[4].mant = 0;
        // FRESTORE (A3) of an idle frame, as the exception of the first pass stays pending otherwise
        regs.a[3] = DATA + 0x300;
        mem.put(DATA + 0x300, 4, 0x41000000);
        Words w = {0x4ab8, (uint16_t)(4 * f.vector), 0xf353};
        append(w, f.w);
        mem.put(4 * (uint32_t)f.vector, 4, HANDLER + 0x40);
        enter(w);
        long got = 0;
        for (int pass = 0; pass < 2; pass++) {
            if (!fpu.setRegisters(r)) failures++;
            start();
            for (int i = 0; i < 4; i++) got = step();
        }
        m68k::Registers now;
        cpu.getRegisters(now);
        check(f.name, "the handler", (long)now.pc, HANDLER + 0x40);
        check(f.name, "clocks", got, f.want);
    }
}

// FSAVE of the longer frames
void testFsave() {
    for (const char* name : {"FSAVE_SHORT", "FSAVE_LONG"}) {
        const bool busy = name[6] == 'L';
        for (int c = 0; c < 17; c++) {
            const std::string text = cell(table(name).times, c);
            if (text == "-") continue;
            fresh();
            const Mode m = mode(c, 0, {});
            usual(c, 0);
            // FRESTORE of a frame from (A3), then FSAVE of it: the frame comes back
            regs.a[3] = DATA + 0x100;
            for (uint32_t i = 0; i < 0x70; i += 4) mem.put(DATA + 0x100 + i, 4, 0);
            mem.put(DATA + 0x100, 4, busy ? 0x41600000 : 0x41300000);
            Words w = {0xf353, 0x7e00, 0x7e00, (uint16_t)(0xf300 | m.bits)};
            append(w, m.ext);
            const Time t = parse(text);
            check(std::string(name) + ", column " + std::to_string(c), "clocks", times(w, 4)[3],
                  std::max(t.lead + t.base, t.calc));
        }
    }
}

// Every opcode, with several second words: time advances, and by no more than the longest instruction needs
void testAll() {
    static const uint16_t kSecond[] = {0x0000, 0x1234, 0x4822, 0x8180, 0xb800, 0xe0ff, 0x0921};
    for (uint16_t second : kSecond) {
        fresh();
        prepare();
        for (int i = 0; i < 8; i++) regs.d[i] = 0x11 * (uint32_t)i;
        for (int i = 0; i < 7; i++) regs.a[i] = DATA + 0x20 * (uint32_t)i;
        for (int op = 0; op < 0x10000; op++) {
            mem.put(CODE, 2, (uint32_t)op);
            mem.put(CODE + 2, 2, second);
            start();
            const long t = step();
            runs++;
            if ((t < 1 || t > 800) && ++failures <= 60) printf("  %04x %04x: %ld clocks\n", op, second, t);
            if (cpu.halted() || cpu.stopped() || (op & 0xff) == 0xff) {
                m68k::ControlRegisters c;
                fresh();
                cpu.getControlRegisters(c);
                prepare();
                for (int i = 0; i < 8; i++) regs.d[i] = 0x11 * (uint32_t)i;
                for (int i = 0; i < 7; i++) regs.a[i] = DATA + 0x20 * (uint32_t)i;
            }
        }
    }
}

} // namespace

int main() {
    if (!cpu.set68040(&unit, &fpu)) failures++;
    mem.cpu = &cpu;
    testTables();
    testMove();
    testFixed();
    testReturns();
    testExceptions();
    testWithoutFpu();
    testContinued();
    testContinuedMovem();
    testFigures();
    testBus();
    testFpu();
    testFpExceptions();
    testFsave();
    testAll();
    printf("68040 timing: %d checks, %d failures\n", runs, failures);
    return failures != 0;
}
