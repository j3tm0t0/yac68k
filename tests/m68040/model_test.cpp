// The MC68040 as a model (M13.1): its opcode map against the 68030's, MOVEC, reset, setModel(), the MMU registers, the
// exception frames and RTE, trace, the order of exceptions, and the bus cycles of its operands. No FPU, translation,
// caches or access errors yet.
//
// Sources:
// - UM40: M68040 User's Manual, Rev. 1: 3-3 to 3-7 (MMU registers), 3-33, 3-34 (MMU instructions, reset), 4-5 (CACR),
//   7-6 to 7-9 (misaligned operands), 7-26 (CAS, CAS2), 7-35 (breakpoint cycle), 8-8 to 8-23 (exceptions, priorities,
//   frames), 8-28 (format error, MOVES), 9-20 (line F), 5-5, 5-6 (alternate access)
// - PRM: M68000 Family Programmer's Reference Manual: 4-53 (BKPT), 4-126 (MOVE16), 6-3 to 6-9 (CINV, CPUSH), 6-22,
//   6-23 (MOVEC), 6-35, 6-70 (PFLUSH, PTEST)
// - The design on yac68k issue #17, sections 1, 9 and 10, for the choices of yac68k
//
// Choices, where the manuals are silent or say two things:
// - A traced instruction that takes an exception of priority group 3 gets no trace exception (UM40 8-20; 8-10 has the
//   sentence of the older manuals).
// - T1 = T0 = 1 (reserved) traces as T1 = 1 (design).
// - The SR of a throwaway frame has M set (UM40 8-21; 8-15 says clear, but RTE would not find the master stack then).
// - CINV and CPUSH with scope 0 take vector 11 as every other invalid line F word (UM40 9-20; PRM 6-4 calls it an
//   "illegal instruction trap").
// - Reserved bits of the registers that MOVEC reaches read 0 (PRM 6-22; UM40 4-5 calls those of CACR undefined).
// - CAS2 without a match writes the second operand back to its address (UM40 7-26; PRM 4-68 says the first).
// - What an address error leaves (testAddressErrors() and testRte()).
// - FSAVE and FRESTORE in user mode are a privilege violation although they have no function yet (UM40 8-9), with an
//   addressing mode that they don't have a line F word.
// - Reset keeps what the manual does not name: SFC, DFC, MSP, USP, URP, SRP, MMUSR and the other bits of the TTRs.
//
// Written without reading the core. Not compared: clocks, instruction fetches, the order in which a frame is written
// (UM40 8-20), and the instructions of later steps (FPU, PFLUSH, PTEST, CINV, CPUSH, MOVE16) where they don't take an
// exception.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

namespace {

using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Model;
using m68k::Registers;

int failures = 0;

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}
bool expect(const char* name, const char* what, bool ok) {
    if (!ok && ++failures <= 60) printf("  %s: %s\n", name, what);
    return ok;
}

// ---- The interface of the 68040 ----

using Mmu = m68k::Mmu040Registers;
const Model k040 = Model::M68040;

struct Storage {
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
};
bool attach(m68k::Cpu& cpu, Storage& s) { return cpu.set68040(&s.unit, &s.fpu); }
bool setMmu(m68k::Cpu& cpu, const Mmu& m) { return cpu.setMmu040Registers(m); }
void getMmu(const m68k::Cpu& cpu, Mmu& m) { cpu.getMmu040Registers(m); }

// ---- end of the interface ----

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MSP = 0x9000, MASK = 0xfffff;
const uint16_t NOP = 0x4e71;
const uint16_t T1 = 0x8000, T0 = 0x4000, S = 0x2000, M = 0x1000;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }
int vectorOf(uint32_t pc) { // the vector whose handler starts at pc, or 0
    return pc >= handler(2) && pc <= handler(255) && (pc & 15) == 0 ? (int)((pc - handler(0)) >> 4) : 0;
}

// The bits of each register (UM40 Figures 3-3 to 3-6 and 4-4); the others read 0
const uint32_t CACR40 = 0x80008000, TC40 = 0xc000, TTR40 = 0xffffe364, ROOT40 = 0xfffffe00, MMUSR40 = 0xfffffff7;

// ---- The bus: 1 MB, mirrored, with an undo journal. Logs all calls but instruction fetches ----

struct Call {
    char kind;
    int size;
    uint32_t addr, value;
    int fc;
};

class Mem : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    Call log[256];
    int count = 0;
    Call program[64]; // the reads in program space: instructions, and on the 68030 PC-relative operands
    int programCount = 0;
    uint32_t jAddr[4096];
    uint8_t jOld[4096];
    int jN = 0;
    m68k::Cpu* cpu = nullptr;
    int raiseOnWrite = 0; // the interrupt level that the next data write requests
    int port = 32;

    void set8(uint32_t a, uint8_t v) {
        a &= MASK;
        if (jN < 4096) {
            jAddr[jN] = a;
            jOld[jN++] = m[a];
        } else {
            expect("memory", "journal full", false);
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
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) == 2) {
            if (programCount < 64) program[programCount++] = Call{kind, size, a, v, fc};
            return;
        }
        if (count < 256) log[count++] = Call{kind, size, a, v, fc};
        else expect("memory", "log full", false);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        put(a, size, v);
        if (raiseOnWrite && cpu) {
            cpu->setIPL(raiseOnWrite);
            raiseOnWrite = 0;
        }
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    int widthCalls = 0;
    int portWidth(uint32_t, int) override {
        widthCalls++;
        return port;
    }
    int locks = 0, unlocks = 0, callsAtLock = -1, callsAtUnlock = -1;
    void busLock(bool on) override {
        (on ? locks : unlocks)++;
        (on ? callsAtLock : callsAtUnlock) = count;
    }
    // CPU space: counted. Answers with answerValue, or not at all, as with the default
    int cpuCalls = 0, cpuWrites = 0, cpuSize = 0;
    uint32_t cpuAddr = 0, answerValue = 0;
    bool answer = false;
    bool fail = false; // Cpu::busError() in the call
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& value) override {
        cpuCalls++;
        cpuAddr = a;
        cpuSize = size;
        if (fail && cpu) cpu->busError(a, false, 7);
        if (answer) value = answerValue;
        return answer;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t) override {
        cpuCalls++;
        cpuWrites++;
        cpuAddr = a;
        cpuSize = size;
        return answer;
    }
    int interruptAck(int) override {
        if (cpu) cpu->setIPL(0);
        return -1; // autovector
    }
};

// NOPs, also in the handlers; vectors at 0; what returns take from the stacks: SR or CCR $2700, an even PC, format 0;
// reset: SSP and PC
void fill(Mem& mem) {
    for (uint32_t a = 0; a <= MASK; a += 2) {
        mem.m[a] = (uint8_t)(NOP >> 8);
        mem.m[a + 1] = (uint8_t)NOP;
    }
    for (int v = 2; v < 256; v++)
        for (int i = 0; i < 4; i++) mem.m[4 * v + i] = (uint8_t)(handler(v) >> (24 - 8 * i));
    const uint8_t reset[] = {0, 0, SSP >> 8, 0, 0, 0, CODE >> 8, 0};
    memcpy(mem.m, reset, sizeof reset);
    const uint32_t stacks[] = {SSP, USP, MSP};
    for (uint32_t sp : stacks) {
        const uint8_t w[] = {0x27, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        memcpy(mem.m + sp, w, sizeof w);
    }
    mem.jN = 0;
}

bool has(Model m) { return m68k::Cpu::modelAvailable(m); }

// Registers for the program at CODE, whose words must be in memory: D0-D7 and A0-A6 differ, ISP = SSP, MSP, USP. An
// odd An if odd. No interrupt request
void start(m68k::Cpu& cpu, Mem& mem, uint16_t sr, bool odd = false) {
    if (cpu.halted() || cpu.stopped()) cpu.reset();
    cpu.setIPL(0);
    Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = 0x3000 + 0x100 * (uint32_t)i + (odd ? 1 : 0);
    r.usp = USP;
    r.ssp = sr & M ? MSP : SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.sfc = c.dfc = 1;
    c.cacr = c.caar = 0;
    c.isp = SSP;
    c.msp = MSP;
    expect("start", "setControlRegisters() refused", cpu.setControlRegisters(c));
    cpu.setRegisters(r);
    mem.count = mem.programCount = 0;
    mem.cpuCalls = mem.locks = mem.unlocks = 0;
    mem.callsAtLock = mem.callsAtUnlock = -1;
    mem.cpuWrites = 0;
}

// op, then ext in every following word
void program(Mem& mem, uint16_t op, uint16_t ext) {
    mem.put(CODE, 2, op);
    for (int i = 0; i < 8; i++) mem.put(CODE + 2 + 2 * (uint32_t)i, 2, ext);
}
void program(Mem& mem, const uint16_t* words, int n) {
    for (int i = 0; i < n; i++) mem.put(CODE + 2 * (uint32_t)i, 2, words[i]);
}

uint32_t vbrFrame(int format, int v) { return (uint32_t)(format << 12 | 4 * v); }

// ---- What the 68040 does with a first word (and the word after it) ----

bool condition(int cc, uint16_t ccr) {
    const bool c = ccr & 1, v = ccr & 2, z = ccr & 4, n = ccr & 8;
    bool r = true;
    switch (cc >> 1) {
    case 0: r = true; break;
    case 1: r = !c && !z; break;
    case 2: r = !c; break;
    case 3: r = !z; break;
    case 4: r = !v; break;
    case 5: r = !n; break;
    case 6: r = n == v; break;
    case 7: r = n == v && !z; break;
    }
    return (cc & 1) ? !r : r;
}

enum Rule {
    kAs030,        // as the 68030
    kException,    // the exception vector, with frame $0 and the PC of the instruction
    kAddressError, // an odd branch target: vector 3, frame $2
    kLater         // an instruction of a later step (#161, #164, #167): not compared
};
struct Expected {
    Rule rule;
    int vector;
    uint32_t target;
};

Expected rule040(uint16_t op, bool supervisor) {
    const Expected lineF = {kException, 11, 0}, later = {kLater, 0, 0};
    // A new privileged instruction (UM40 8-9)
    const Expected privileged = supervisor ? later : Expected{kException, 8, 0};
    if ((op & 0xf000) == 0x6000 && (op & 1) && (op & 0xff) != 0xff) // Bcc.B, BRA.B, BSR.B to an odd address, also
        return {kAddressError, 3, CODE + 2 + (uint32_t)(int32_t)(int8_t)op}; // if the branch is not taken (UM40 8-8)
    if (op < 0xf000) return {kAs030, 0, 0};
    // No coprocessors but the FPU, ID 1 (PRM 5-1); the 68030's MMU instructions (ID 0) are line F words in both modes
    // (UM40 3-33, 3-34)
    if (op >= 0xf300 && op <= 0xf37f && !supervisor) { // FSAVE, FRESTORE with a mode that they have (PRM 6-16, 6-13)
        const int mode = op >> 3 & 7, reg = op & 7;
        const bool restore = op & 0x40;
        const bool control = mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= (restore ? 3 : 1));
        return control || mode == (restore ? 3 : 4) ? privileged : lineF;
    }
    if (op >= 0xf200 && op <= 0xf3ff) return later;
    if (op >= 0xf400 && op <= 0xf4ff) // CINV, CPUSH (PRM 6-4, 6-9). Scope 0: a choice (above)
        return (op & 0x18) ? privileged : lineF;
    if (op >= 0xf500 && op <= 0xf51f) return privileged;            // PFLUSH (PRM 6-36)
    if ((op & 0xffd8) == 0xf548) return privileged;                 // PTESTW, PTESTR (PRM 6-71)
    if (op >= 0xf600 && op <= 0xf627) return later;                 // MOVE16, for the user too (PRM 4-127)
    return lineF;
}

// The step took exception v with a frame at sp: format, stacked SR and PC, and the address field of a frame $2
void checkFrame(const char* name, m68k::Cpu& cpu, Mem& mem, uint32_t sp, int format, int v, uint16_t sr, uint32_t pc,
                uint32_t address = 0) {
    Registers r;
    cpu.getRegisters(r);
    if (!expect(name, "halted", !cpu.halted())) return;
    if (!check(name, "PC (the handler)", r.pc, handler(v))) return;
    check(name, "SSP (the frame)", r.ssp, sp);
    check(name, "format and vector offset", mem.get(sp + 6, 2), vbrFrame(format, v));
    check(name, "stacked SR", mem.get(sp, 2), sr);
    check(name, "stacked PC", mem.get(sp + 2, 4), pc);
    if (format == 2) check(name, "address field", mem.get(sp + 8, 4), address);
    check(name, "SR: S set, T1 and T0 clear, the rest kept", r.sr, (sr | S) & ~(T1 | T0));
}

// ---- The opcode map: every first word on a 68030 and a 68040, in both modes ----

Mem mem30, mem40;
m68k::Cpu cpu30(&mem30), cpu40(&mem40);
Storage storage40;

// Whether both memories hold the same where one of them was written
bool sameMemory() {
    for (int i = 0; i < mem30.jN; i++)
        if (mem30.m[mem30.jAddr[i]] != mem40.m[mem30.jAddr[i]]) return false;
    for (int i = 0; i < mem40.jN; i++)
        if (mem30.m[mem40.jAddr[i]] != mem40.m[mem40.jAddr[i]]) return false;
    return true;
}
// Whether each byte that a read (in data space) of a touched is also touched by one of b. relative: b is the 68030 and
// the operand is relative to the PC, which is a program reference there and a data reference on the 68040 (UM40 8-28)
bool readsWithin(const Mem& a, const Mem& b, bool relative) {
    for (int i = 0; i < a.count && i < 256; i++) {
        if (a.log[i].kind != 'r') continue;
        for (int n = 0; n < a.log[i].size; n++) {
            const uint32_t at = a.log[i].addr + (uint32_t)n;
            bool found = false;
            for (int j = 0; j < b.count && j < 256 && !found; j++)
                found = b.log[j].kind == 'r' && b.log[j].fc == a.log[i].fc &&
                        at - b.log[j].addr < (uint32_t)b.log[j].size;
            for (int j = 0; relative && j < b.programCount && !found; j++)
                found = b.program[j].fc == a.log[i].fc + 1 && at - b.program[j].addr < (uint32_t)b.program[j].size;
            if (!found) return false;
        }
    }
    return true;
}

// CMP2 (or CHK2) with an addressing mode that it has
bool isCmp2(uint16_t op) {
    const int mode = op >> 3 & 7, reg = op & 7;
    return (op & 0xf9c0) == 0x00c0 && op < 0x0600 && (mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 3));
}

void testOpcodeMap() {
    const bool with30 = has(Model::M68030); // without it, only the exceptions that rule040() names
    if (with30 && !expect("opcode map", "setModel(68030)", cpu30.setModel(Model::M68030))) return;
    fill(mem30);
    fill(mem40);
    const uint16_t kSr[] = {0x2700, 0x0700};
    const uint16_t kExt[] = {0x3000, 0x0000};
    long compared = 0, own = 0, later = 0, addressErrors = 0;
    for (uint16_t sr : kSr)
        for (uint16_t ext : kExt)
            for (int odd = 0; odd < 2; odd++)
                for (unsigned o = 0; o <= 0xffff; o++) {
                    const uint16_t op = (uint16_t)o;
                    const Expected e = rule040(op, (sr & S) != 0);
                    if (e.rule == kLater) {
                        later++;
                        continue;
                    }
                    if (e.rule == kAs030 && !with30) continue;
                    char name[96];
                    snprintf(name, sizeof name, "opcode %04x, ext %04x, SR %04x%s", op, ext, sr, odd ? ", odd An" : "");
                    program(mem40, op, ext);
                    start(cpu40, mem40, sr, odd != 0);
                    cpu40.step();
                    Registers b;
                    cpu40.getRegisters(b);
                    if (e.rule == kException) {
                        own++;
                        checkFrame(name, cpu40, mem40, SSP - 8, 0, e.vector, sr, CODE);
                        check(name, "CPU space calls", (unsigned long long)mem40.cpuCalls, 0);
                    } else if (e.rule == kAddressError) {
                        own++;
                        const uint32_t sp = SSP - 12 - ((op & 0xff00) == 0x6100 && (sr & S) ? 4 : 0); // BSR pushes
                        checkFrame(name, cpu40, mem40, sp, 2, 3, sr, CODE, e.target & ~1u);
                    } else {
                        program(mem30, op, ext);
                        start(cpu30, mem30, sr, odd != 0);
                        cpu30.step();
                        Registers a;
                        cpu30.getRegisters(a);
                        if (a.pc == handler(3)) { // an address error has its own frame: JMP and JSR with an odd An
                            addressErrors++;
                            const int mode = op >> 3 & 7;
                            const bool jump = (op & 0xffc0) == 0x4ec0, jsr = (op & 0xffc0) == 0x4e80;
                            expect(name, "an address error on the 68030",
                                   odd && (jump || jsr) && (mode == 2 || mode == 5 || mode == 6));
                            uint32_t target = 0x3001 + 0x100 * (uint32_t)(op & 7);
                            if (mode == 5) target += ext;
                            if (mode == 6) target += ext ? 0x46 : 0x40; // D3.W or D0.W, no displacement
                            checkFrame(name, cpu40, mem40, SSP - 12 - (jsr && (sr & S) ? 4 : 0), 2, 3, sr, CODE,
                                       target & ~1u);
                        } else {
                            compared++;
                            ControlRegisters c30, c40;
                            cpu30.getControlRegisters(c30);
                            cpu40.getControlRegisters(c40);
                            // CMP2: N and V are the 68030's own (tests/m68030/cmp2_test.cpp)
                            const bool cmp2 = isCmp2(op);
                            expect(name, "the 68040 differs from the 68030 (registers)",
                                   memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 &&
                                       a.usp == b.usp && a.ssp == b.ssp &&
                                       ((a.sr ^ b.sr) & (cmp2 ? ~0xa : ~0)) == 0 && a.pc == b.pc &&
                                       cpu30.halted() == cpu40.halted() && cpu30.stopped() == cpu40.stopped() &&
                                       c30.vbr == c40.vbr && c30.sfc == c40.sfc && c30.dfc == c40.dfc &&
                                       c30.msp == c40.msp && c30.isp == c40.isp && c40.caar == 0);
                            expect(name, "the 68040 differs from the 68030 (memory)", sameMemory());
                            // The bytes read, but for bit fields and frames, whose access sizes are the chip's own
                            const bool bitField = op >= 0xe8c0 && op < 0xf000 && (op & 0xc0) == 0xc0;
                            if (!bitField && op != 0x4e73 && !vectorOf(a.pc))
                                expect(name, "the 68040 differs from the 68030 (bytes read)",
                                       readsWithin(mem30, mem40, false) &&
                                           readsWithin(mem40, mem30, (op & 0x3e) == 0x3a));
                        }
                        mem30.undo();
                    }
                    mem40.undo();
                }
    printf("  opcode map: %ld as the 68030, %ld exceptions of the 68040, %ld address errors, %ld of a later step\n",
           compared, own, addressErrors, later);
}

// ---- MOVEC (PRM 6-22, 6-23) ----

// All registers that MOVEC reaches, by code, with their bits and a value for "before"
struct ControlRegister {
    const char* name;
    uint16_t code;
    uint32_t bits, before;
};
const ControlRegister kRegisters[] = {
    {"SFC", 0x000, 7, 3},
    {"DFC", 0x001, 7, 6},
    {"CACR", 0x002, CACR40, 0x8000},
    {"TC", 0x003, TC40, 0x4000},
    {"ITT0", 0x004, TTR40, 0x11000204},
    {"ITT1", 0x005, TTR40, 0x22000100},
    {"DTT0", 0x006, TTR40, 0x33000040},
    {"DTT1", 0x007, TTR40, 0x44000020},
    {"USP", 0x800, 0xffffffff, 0x00045670},
    {"VBR", 0x801, 0xffffffff, 0x00012340},
    {"MSP", 0x803, 0xffffffff, 0x00066660},
    {"ISP", 0x804, 0xffffffff, SSP},
    {"MMUSR", 0x805, MMUSR40, 0x12345671},
    {"URP", 0x806, ROOT40, 0x00077600},
    {"SRP", 0x807, ROOT40, 0x00088800},
};
const int kRegisterCount = (int)(sizeof kRegisters / sizeof kRegisters[0]);

void readAll(const m68k::Cpu& cpu, uint32_t* v) {
    ControlRegisters c;
    cpu.getControlRegisters(c);
    Registers r;
    cpu.getRegisters(r);
    Mmu m;
    getMmu(cpu, m);
    const uint32_t now[] = {c.sfc, c.dfc, c.cacr, m.tc,    m.itt0, m.itt1,  m.dtt0, m.dtt1,
                            r.usp, c.vbr, c.msp,  c.isp, m.mmusr, m.urp, m.srp};
    memcpy(v, now, sizeof now);
}

void setAll(const char* name, m68k::Cpu& cpu, const uint32_t* v) {
    Registers r;
    cpu.getRegisters(r);
    ControlRegisters c;
    c.sfc = v[0], c.dfc = v[1], c.cacr = v[2], c.vbr = v[9], c.msp = v[10], c.isp = v[11];
    expect(name, "setControlRegisters() refused", cpu.setControlRegisters(c));
    Mmu m;
    m.tc = v[3], m.itt0 = v[4], m.itt1 = v[5], m.dtt0 = v[6], m.dtt1 = v[7];
    m.mmusr = v[12], m.urp = v[13], m.srp = v[14];
    expect(name, "setting the MMU registers refused", setMmu(cpu, m));
    r.usp = v[8];
    r.ssp = r.sr & M ? v[10] : v[11];
    cpu.setRegisters(r);
}

bool same(const Mmu& a, const Mmu& b) {
    return a.tc == b.tc && a.urp == b.urp && a.srp == b.srp && a.itt0 == b.itt0 && a.itt1 == b.itt1 &&
           a.dtt0 == b.dtt0 && a.dtt1 == b.dtt1 && a.mmusr == b.mmusr;
}
bool zero(const Mmu& m) { return same(m, Mmu()); }
void clearMmu(m68k::Cpu& cpu) { expect("MMU registers", "0 refused", setMmu(cpu, Mmu())); }

void testMovec() {
    fill(mem40);
    uint32_t before[kRegisterCount], now[kRegisterCount];
    for (int i = 0; i < kRegisterCount; i++) before[i] = kRegisters[i].before;
    for (int address = 0; address < 2; address++) // D1, A1
        for (int dir = 0; dir < 2; dir++)
            for (uint16_t code = 0; code < 0x1000; code++) {
                char name[64];
                snprintf(name, sizeof name, "MOVEC %s, register %s, code %03x", dir ? "to Rc" : "from Rc",
                         address ? "A1" : "D1", code);
                int k = -1;
                for (int i = 0; i < kRegisterCount; i++)
                    if (kRegisters[i].code == code) k = i;
                program(mem40, dir ? 0x4e7b : 0x4e7a, (uint16_t)((address ? 0x9000 : 0x1000) | code));
                start(cpu40, mem40, 0x2700);
                if (k < 0) { // CAAR ($802) among them
                    cpu40.step();
                    checkFrame(name, cpu40, mem40, SSP - 8, 0, 4, 0x2700, CODE);
                    mem40.undo();
                    continue;
                }
                setAll(name, cpu40, before);
                // Every bit set but E of TC and of the TTRs, so that nothing is translated
                uint32_t value = 0xffffffff;
                if (code == 0x003 || (code >= 0x004 && code <= 0x007)) value = 0xffff7fff;
                Registers r;
                cpu40.getRegisters(r);
                uint32_t& general = address ? r.a[1] : r.d[1];
                general = dir ? value : 0x5a5a5a5a;
                cpu40.setRegisters(r);
                Registers old = r;
                cpu40.step();
                cpu40.getRegisters(r);
                check(name, "PC (the next instruction)", r.pc, CODE + 4);
                check(name, "general register", general, dir ? value : before[k]);
                general = address ? old.a[1] : old.d[1];
                expect(name, "another general register or the SR changed",
                       memcmp(r.d, old.d, sizeof r.d) == 0 && memcmp(r.a, old.a, sizeof r.a) == 0 && r.sr == old.sr);
                readAll(cpu40, now);
                for (int i = 0; i < kRegisterCount; i++)
                    check(name, kRegisters[i].name, now[i],
                          dir && i == k ? (value & kRegisters[i].bits) : before[i]);
                if (code == 0x804) check(name, "A7 (the ISP, M clear)", r.ssp, now[11]);
                clearMmu(cpu40);
                mem40.undo();
            }
    // Each bit on its own, written and read back with MOVEC. The TTRs that are not tested cover every address, so that
    // nothing is translated by tables (UM40 3-5: base ignored, S field 1x, E)
    const uint16_t code[] = {0x4e7b, 0, 0x4e7a, 0};
    for (int i = 0; i < kRegisterCount; i++)
        for (int b = 0; b < 32; b++) {
            char name[64];
            snprintf(name, sizeof name, "MOVEC %s, bit %d alone", kRegisters[i].name, b);
            program(mem40, code, 4);
            mem40.put(CODE + 2, 2, 0x1000u | kRegisters[i].code);
            mem40.put(CODE + 6, 2, 0x2000u | kRegisters[i].code);
            start(cpu40, mem40, 0x2700);
            Mmu m;
            if (kRegisters[i].code != 0x004) m.itt0 = 0x00ffc000;
            if (kRegisters[i].code != 0x006) m.dtt0 = 0x00ffc000;
            expect(name, "setting the TTRs refused", setMmu(cpu40, m));
            Registers r;
            cpu40.getRegisters(r);
            r.d[1] = 1u << b;
            r.d[2] = 0x5555aaaa;
            cpu40.setRegisters(r);
            cpu40.step();
            cpu40.step();
            cpu40.getRegisters(r);
            check(name, "PC", r.pc, CODE + 8);
            check(name, "read back", r.d[2], kRegisters[i].bits & 1u << b);
            clearMmu(cpu40);
            mem40.undo();
        }
    // With M set, A7 is the MSP
    for (int i = 0; i < 4; i++) {
        const char* const name = i & 1 ? "MOVEC to the ISP, M set" : "MOVEC to the MSP, M set";
        const uint16_t w[] = {(uint16_t)(i < 2 ? 0x4e7b : 0x4e7a), (uint16_t)(0x1803 + (i & 1))};
        program(mem40, w, 2);
        start(cpu40, mem40, 0x3700);
        Registers r;
        cpu40.getRegisters(r);
        r.d[1] = 0x6600;
        cpu40.setRegisters(r);
        cpu40.step();
        cpu40.getRegisters(r);
        ControlRegisters c;
        cpu40.getControlRegisters(c);
        if (i >= 2) check(i & 1 ? "MOVEC from the ISP, M set" : "MOVEC from the MSP, M set", "D1", r.d[1],
                          i & 1 ? SSP : MSP);
        check(name, "MSP", c.msp, i == 0 ? 0x6600 : MSP);
        check(name, "ISP", c.isp, i == 1 ? 0x6600 : SSP);
        check(name, "A7", r.ssp, i == 0 ? 0x6600 : MSP);
        mem40.undo();
    }
    // User mode: a privilege violation, whatever the code, before anything is moved (UM40 8-9). D0 has a value that
    // would change each register, and that no register has
    uint16_t kCodes[kRegisterCount + 2] = {0x802, 0xfff};
    for (int i = 0; i < kRegisterCount; i++) kCodes[i + 2] = (uint16_t)kRegisters[i].code;
    for (uint16_t c : kCodes)
        for (uint16_t op = 0x4e7a; op <= 0x4e7b; op++) {
            const char* const name = op & 1 ? "MOVEC to a register, user mode" : "MOVEC from a register, user mode";
            program(mem40, op, c);
            start(cpu40, mem40, 0x0000);
            Registers r, old;
            cpu40.getRegisters(old);
            old.d[0] = 0xfffffffe;
            cpu40.setRegisters(old);
            readAll(cpu40, before);
            cpu40.step();
            checkFrame(name, cpu40, mem40, SSP - 8, 0, 8, 0x0000, CODE);
            cpu40.getRegisters(r);
            expect(name, "a general register changed",
                   memcmp(r.d, old.d, sizeof r.d) == 0 && memcmp(r.a, old.a, sizeof r.a) == 0);
            readAll(cpu40, now);
            before[11] -= 8; // the ISP, for the frame
            expect(name, "a register changed", memcmp(before, now, sizeof now) == 0);
            mem40.undo();
        }
    // setMmu040Registers() refuses each bit that a register does not have, and changes nothing then
    {
        static uint32_t Mmu::*const kFields[] = {&Mmu::tc,   &Mmu::itt0, &Mmu::itt1, &Mmu::dtt0,
                                                 &Mmu::dtt1, &Mmu::urp,  &Mmu::srp,  &Mmu::mmusr};
        const uint32_t kBits[] = {TC40, TTR40, TTR40, TTR40, TTR40, ROOT40, ROOT40, MMUSR40};
        start(cpu40, mem40, 0x2700);
        Mmu old;
        old.tc = 0x4000, old.urp = 0x1200, old.srp = 0x5600, old.mmusr = 0x5001;
        old.itt0 = 0x01000000, old.itt1 = 0x02000000, old.dtt0 = 0x03000000, old.dtt1 = 0x04000000;
        expect("MMU registers", "refused", setMmu(cpu40, old));
        for (int f = 0; f < 8; f++)
            for (int b = 0; b < 32; b++) {
                char name[64];
                snprintf(name, sizeof name, "MMU registers, field %d, bit %d", f, b);
                Mmu m, now;
                m.srp = 0x3400;
                m.*kFields[f] = 1u << b;
                const bool ok = setMmu(cpu40, m), exists = kBits[f] >> b & 1;
                expect(name, exists ? "refused" : "accepted", ok == exists);
                getMmu(cpu40, now);
                expect(name, exists ? "other values" : "a register changed", same(now, exists ? m : old));
                expect(name, "refused", setMmu(cpu40, old));
            }
        clearMmu(cpu40);
    }
    // setControlRegisters(): no CAAR, and SFC and DFC up to 7. It changes nothing when it refuses (m68k.h)
    for (int i = 0; i < 3; i++) {
        const char* const name = i == 0 ? "setControlRegisters(), CAAR" : i == 1 ? "setControlRegisters(), SFC 8"
                                                                               : "setControlRegisters(), DFC 8";
        start(cpu40, mem40, 0x2700);
        readAll(cpu40, before);
        ControlRegisters c; // every field another value than the register has
        c.vbr = 0x12340000;
        c.sfc = i == 1 ? 8 : 2;
        c.dfc = i == 2 ? 8 : 3;
        c.cacr = CACR40;
        c.caar = i == 0 ? 4 : 0;
        c.msp = 0x6600;
        c.isp = 0x6700;
        expect(name, "accepted", !cpu40.setControlRegisters(c));
        readAll(cpu40, now);
        expect(name, "a register changed", memcmp(before, now, sizeof now) == 0);
        cpu40.getControlRegisters(c);
        check(name, "CAAR", c.caar, 0);
    }
}

// ---- Reset (UM40 8-17, 8-18, 3-34) ----

void testReset() {
    const char* name = "reset";
    fill(mem40);
    start(cpu40, mem40, 0x2700);
    Registers r;
    cpu40.getRegisters(r);
    r.pc = 0x5550;
    r.sr = 0xd21f; // T1 T0 M clear S, mask 2
    cpu40.setRegisters(r);
    // Every bit of the MMU registers, CACR with both enable bits
    uint32_t v[kRegisterCount], now[kRegisterCount];
    for (int i = 0; i < kRegisterCount; i++) v[i] = kRegisters[i].bits;
    v[0] = 3, v[1] = 6;
    v[8] = 0x1234, v[9] = 0x5000, v[10] = 0x6000, v[11] = 0x6800;
    setAll(name, cpu40, v);
    cpu40.reset();
    cpu40.getRegisters(r);
    readAll(cpu40, now);
    check(name, "SR: T1 T0 M clear, S set, mask 7", r.sr & 0xf700, 0x2700);
    check(name, "PC (vector 1)", r.pc, CODE);
    check(name, "A7 = ISP (vector 0)", r.ssp, SSP);
    for (int i = 0; i < kRegisterCount; i++) {
        uint32_t want = v[i];
        switch (kRegisters[i].code) {
        case 0x002: want = 0; break;                                                // CACR
        case 0x801: want = 0; break;                                                // VBR
        case 0x804: want = SSP; break;                                              // ISP
        case 0x003: case 0x004: case 0x005: case 0x006: case 0x007: want &= ~0x8000u; break; // E only
        }
        check(name, kRegisters[i].name, now[i], want);
    }
    clearMmu(cpu40);
}

// ---- setModel(), the storage objects and the MMU registers (design section 9, decision 1) ----

void testSetModel() {
    static Mem mem;
    fill(mem);
    {
        const char* name = "setModel() without the storage objects";
        m68k::Cpu cpu(&mem);
        cpu.reset();
        expect(name, "accepted", !cpu.setModel(k040));
        check(name, "model()", (unsigned long long)cpu.model(), (unsigned long long)Model::M68000);
        Registers r;
        cpu.getRegisters(r);
        check(name, "PC", r.pc, CODE);
        Mmu m;
        m.tc = 0x5a5a;
        getMmu(cpu, m);
        expect(name, "MMU registers not 0", zero(m));
        expect(name, "MMU registers set on a 68000", !setMmu(cpu, m));
    }
    {
        // Both objects are needed, and a Cpu that is a 68040 keeps them. A refusal changes nothing
        const char* name = "set68040()";
        static Storage a, b;
        m68k::Cpu cpu(&mem);
        expect(name, "refused with the unit alone", cpu.set68040(&a.unit, nullptr));
        expect(name, "setModel() without the FPU accepted", !cpu.setModel(k040));
        expect(name, "refused with the FPU alone", cpu.set68040(nullptr, &a.fpu));
        expect(name, "setModel() without the unit accepted", !cpu.setModel(k040));
        expect(name, "refused with both", attach(cpu, a));
        expect(name, "setModel() refused", cpu.setModel(k040));
        Mmu m, now;
        m.urp = 0x1200;
        expect(name, "MMU registers refused", setMmu(cpu, m));
        expect(name, "accepted on a 68040", !attach(cpu, b) && !cpu.set68040(nullptr, nullptr));
        getMmu(cpu, now);
        check(name, "URP after the refusal", now.urp, 0x1200);
        expect(name, "setModel(68000)", cpu.setModel(Model::M68000));
        expect(name, "not detached", cpu.set68040(nullptr, nullptr));
        expect(name, "setModel() after detaching accepted", !cpu.setModel(k040));
    }
    const struct {
        const char* name;
        Model model;
        int rank; // 0: 68000, 1: 68010, 2: with M, MSP, CACR
        uint32_t cacr;
        uint16_t sr;
    } kModels[] = {{"68000", Model::M68000, 0, 0, 0x2713},          {"68010", Model::M68010, 1, 0, 0x2713},
                   {"68020", Model::M68020, 2, 3, 0x7713},          {"68EC020", Model::M68EC020, 2, 3, 0x7713},
                   {"68030", Model::M68030, 2, 0x3313, 0x7713},     {"68040", k040, 2, CACR40, 0x7713}};
    for (const auto& from : kModels)
        for (const auto& to : kModels) {
            if (from.model != k040 && to.model != k040) continue; // tests/m68030/model_test.cpp has these
            if (!has(from.model) || !has(to.model)) continue;
            char name[64];
            snprintf(name, sizeof name, "setModel() %s to %s", from.name, to.name);
            static Storage storage;
            m68k::Cpu cpu(&mem);
            expect(name, "set68040()", attach(cpu, storage));
            if (!expect(name, "setModel(from)", cpu.setModel(from.model))) continue;
            Registers r;
            cpu.getRegisters(r);
            for (int n = 0; n < 8; n++) r.d[n] = 0x11111111u * (uint32_t)n;
            for (int n = 0; n < 7; n++) r.a[n] = 0x01000100u * (uint32_t)n;
            r.usp = 0x7700;
            r.ssp = 0x8800;
            r.pc = 0x123456;
            r.sr = from.sr;
            cpu.setRegisters(r);
            ControlRegisters c;
            if (from.rank >= 1) {
                c.vbr = 0x4400;
                c.sfc = 2;
                c.dfc = 5;
                if (from.rank == 2) {
                    c.cacr = from.cacr;
                    c.caar = from.model == k040 ? 0 : 0x5500;
                    c.msp = 0x8800; // M is set: the active SSP
                    c.isp = 0x6600;
                }
                expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
            }
            Mmu m;
            if (from.model == k040) {
                m.tc = 0x4000, m.urp = 0x1200, m.srp = 0x3400, m.itt0 = 0x01000000, m.itt1 = 0x02000000;
                m.dtt0 = 0x03000000, m.dtt1 = 0x04000000, m.mmusr = 0x5001;
                expect(name, "setting the MMU registers", setMmu(cpu, m));
            }
            cpu.setCycles(12345);
            if (!expect(name, "setModel(to) refused", cpu.setModel(to.model))) continue;
            check(name, "model()", (unsigned long long)cpu.model(), (unsigned long long)to.model);
            Registers t;
            cpu.getRegisters(t);
            expect(name, "D0-D7, A0-A6 kept", memcmp(r.d, t.d, sizeof r.d) == 0 && memcmp(r.a, t.a, sizeof r.a) == 0);
            check(name, "USP kept", t.usp, r.usp);
            check(name, "A7 (the active SSP) kept", t.ssp, r.ssp);
            check(name, "PC kept", t.pc, r.pc);
            check(name, "cycle counter kept", cpu.cycles(), 12345);
            const bool both = from.rank == 2 && to.rank == 2;
            check(name, "SR: T0 and M kept between models that have them, else cleared", t.sr,
                  both ? r.sr : (uint16_t)(r.sr & 0x2713));
            ControlRegisters u;
            cpu.getControlRegisters(u);
            const bool vbr = from.rank >= 1 && to.rank >= 1;
            check(name, "VBR", u.vbr, vbr ? 0x4400 : 0);
            check(name, "SFC", u.sfc, vbr ? 2 : 0);
            check(name, "DFC", u.dfc, vbr ? 5 : 0);
            check(name, "CACR (the bits that both have)", u.cacr, both ? from.cacr & to.cacr : 0);
            check(name, "CAAR (none on the 68040)", u.caar, 0);
            if (both) {
                check(name, "ISP", u.isp, 0x6600);
                check(name, "MSP", u.msp, 0x8800);
            } else if (to.rank == 2) {
                check(name, "ISP (M clear: A7)", u.isp, r.ssp);
            }
            Mmu now;
            now.tc = 0x5a5a;
            getMmu(cpu, now);
            if (from.model == to.model) { // no change
                expect(name, "MMU registers changed", same(now, m));
            } else {
                expect(name, "MMU registers not 0", zero(now));
            }
            if (from.model == k040 && to.model != k040) {
                expect(name, "MMU registers set on another model", !setMmu(cpu, m));
                expect(name, "setModel() back", cpu.setModel(k040));
                getMmu(cpu, now);
                expect(name, "MMU registers not 0 back on the 68040", zero(now));
                expect(name, "setModel() again", cpu.setModel(to.model));
            }
            static CpuState st;
            cpu.saveState(st);
            static Mem mem2;
            static Storage storage2;
            m68k::Cpu other(&mem2);
            expect(name, "set68040()", attach(other, storage2));
            expect(name, "loadState() of the state saved after setModel()", other.loadState(st));
            check(name, "model after loadState()", (unsigned long long)other.model(), (unsigned long long)to.model);
        }
    // A saved state of a 68040: refused without the storage objects, and with bits that its CACR does not have
    {
        const char* name = "loadState() of a 68040";
        program(mem40, NOP, NOP);
        start(cpu40, mem40, 0x2700);
        static CpuState st;
        cpu40.saveState(st);
        m68k::Cpu bare(&mem);
        expect(name, "accepted without the storage objects", !bare.loadState(st));
        check(name, "model after the refusal", (unsigned long long)bare.model(), (unsigned long long)Model::M68000);
        static Storage storage;
        m68k::Cpu cpu(&mem);
        expect(name, "set68040()", attach(cpu, storage));
        st.cacr = CACR40;
        expect(name, "refused with DE and IE", cpu.loadState(st));
        // A refusal changes nothing, though the state refused has other registers too
        Registers before, after;
        ControlRegisters control, now;
        Mmu mmu, mmuNow;
        mmu.urp = 0x1200;
        expect(name, "MMU registers refused", setMmu(cpu, mmu));
        cpu.getRegisters(before);
        cpu.getControlRegisters(control);
        check(name, "CACR", control.cacr, CACR40);
        const uint64_t cycles = cpu.cycles();
        for (int i = 0; i < 8; i++) st.d[i] ^= 0x55555555, st.a[i] ^= 0x5554;
        st.pc ^= 0x5554, st.vbr ^= 0x4400, st.sfc ^= 1, st.otherSsp ^= 0x5554, st.cycles += 1000;
        const auto unchanged = [&](const char* what) {
            cpu.getRegisters(after);
            cpu.getControlRegisters(now);
            getMmu(cpu, mmuNow);
            const bool same1 = memcmp(before.d, after.d, sizeof before.d) == 0 &&
                               memcmp(before.a, after.a, sizeof before.a) == 0 && before.usp == after.usp &&
                               before.ssp == after.ssp && before.pc == after.pc && before.sr == after.sr;
            const bool same2 = control.vbr == now.vbr && control.sfc == now.sfc && control.dfc == now.dfc &&
                               control.cacr == now.cacr && control.caar == now.caar && control.msp == now.msp &&
                               control.isp == now.isp;
            expect(name, what, same1 && same2 && same(mmu, mmuNow) && cpu.cycles() == cycles && cpu.model() == k040);
        };
        for (int b = 0; b < 32; b++) {
            if (CACR40 >> b & 1) continue;
            st.cacr = 1u << b;
            expect(name, "a reserved bit of CACR accepted", !cpu.loadState(st));
            unchanged("a reserved bit of CACR: the Cpu changed");
        }
        st.cacr = 0;
        st.caar = 4;
        expect(name, "CAAR accepted", !cpu.loadState(st));
        unchanged("CAAR: the Cpu changed");
        st.caar = 0;
        st.version = 5; // 1.1.0, which had no 68040
        expect(name, "a version 5 state accepted", !cpu.loadState(st));
        unchanged("version 5: the Cpu changed");
        st.version = m68k::CpuState::VERSION;
        st.failedFetchAtc = true; // without a failed fetch
        expect(name, "failedFetchAtc alone accepted", !cpu.loadState(st));
        unchanged("failedFetchAtc: the Cpu changed");
        st.failedFetchAtc = false;
        st.cacheDisabled = true; // Cpu::setCacheDisabled() is for the 68040 too
        expect(name, "cacheDisabled refused", cpu.loadState(st));
        m68k::CpuState disabled;
        cpu.saveState(disabled);
        expect(name, "cacheDisabled lost", disabled.cacheDisabled);
        st.cacheDisabled = false;
        expect(name, "refused after all that", cpu.loadState(st));
        mem40.undo();
    }
}

// ---- The exceptions of instructions, their frames, and no trace after them (UM40 8-8 to 8-12, 8-19 to 8-22) ----

struct Trap {
    const char* name;
    uint16_t sr; // S and the CCR
    int vector, format;
    int pc;        // the stacked PC, from CODE
    int address;   // frame $2: the address field, from CODE; -1: not compared
    bool exactSp;  // whether the frame is right below the stack pointer of before
    int n;
    uint16_t words[5];
};
const Trap kTraps[] = {
    // Illegal instructions, line A and line F: the PC of the instruction
    {"ILLEGAL", 0x2000, 4, 0, 0, 0, true, 1, {0x4afc}},
    {"$4AFA", 0x2000, 4, 0, 0, 0, true, 1, {0x4afa}},
    {"CALLM #0,(A0)", 0x2000, 4, 0, 0, 0, true, 2, {0x06d0, 0x0000}},
    {"RTM D0", 0x2000, 4, 0, 0, 0, true, 1, {0x06c0}},
    {"BKPT #3", 0x2000, 4, 0, 0, 0, true, 1, {0x484b}},
    {"MOVEC CAAR,D0", 0x2000, 4, 0, 0, 0, true, 2, {0x4e7a, 0x0802}},
    {"line A", 0x2000, 10, 0, 0, 0, true, 1, {0xa123}},
    {"line A, user", 0x0000, 10, 0, 0, 0, true, 1, {0xa123}},
    {"68030 PMOVE (A0),TC", 0x2000, 11, 0, 0, 0, true, 2, {0xf010, 0x4000}},
    {"68030 PMOVE (A0),TC, user", 0x0000, 11, 0, 0, 0, true, 2, {0xf010, 0x4000}},
    {"68030 PFLUSHA", 0x2000, 11, 0, 0, 0, true, 2, {0xf000, 0x2400}},
    {"cpBcc of coprocessor 2", 0x2000, 11, 0, 0, 0, true, 1, {0xf580}},
    {"cpGEN of coprocessor 4", 0x2000, 11, 0, 0, 0, true, 2, {0xf800, 0x01c0}},
    {"cpSAVE of coprocessor 7, user", 0x0000, 11, 0, 0, 0, true, 1, {0xff10}},
    // Privileged instructions in user mode (UM40 8-9)
    {"RESET, user", 0x0000, 8, 0, 0, 0, true, 1, {0x4e70}},
    {"STOP, user", 0x0000, 8, 0, 0, 0, true, 2, {0x4e72, 0x2700}},
    {"RTE, user", 0x0000, 8, 0, 0, 0, true, 1, {0x4e73}},
    {"MOVE to SR, user", 0x0000, 8, 0, 0, 0, true, 2, {0x46fc, 0x2700}},
    {"MOVE from SR, user", 0x0000, 8, 0, 0, 0, true, 1, {0x40c0}},
    {"ORI to SR, user", 0x0000, 8, 0, 0, 0, true, 2, {0x007c, 0x0000}},
    {"ANDI to SR, user", 0x0000, 8, 0, 0, 0, true, 2, {0x027c, 0xffff}},
    {"EORI to SR, user", 0x0000, 8, 0, 0, 0, true, 2, {0x0a7c, 0x0000}},
    {"MOVE USP, user", 0x0000, 8, 0, 0, 0, true, 1, {0x4e60}},
    {"MOVES, user", 0x0000, 8, 0, 0, 0, true, 2, {0x0e10, 0x1000}},
    {"PFLUSHA, user", 0x0000, 8, 0, 0, 0, true, 1, {0xf518}},
    {"PTESTR (A0), user", 0x0000, 8, 0, 0, 0, true, 1, {0xf568}},
    {"CINVA DC, user", 0x0000, 8, 0, 0, 0, true, 1, {0xf458}},
    {"CPUSHA BC, user", 0x0000, 8, 0, 0, 0, true, 1, {0xf4f8}},
    // Traps: the PC of the next instruction
    {"TRAP #0", 0x2000, 32, 0, 2, 0, true, 1, {0x4e40}},
    {"TRAP #15, user", 0x001f, 47, 0, 2, 0, true, 1, {0x4e4f}},
    {"TRAPV", 0x2002, 7, 2, 2, 0, true, 1, {0x4e76}},
    {"TRAPT", 0x2000, 7, 2, 2, 0, true, 1, {0x50fc}},
    {"TRAPT.W, user", 0x0000, 7, 2, 4, 0, true, 2, {0x50fa, 0x1234}},
    {"TRAPNE.L", 0x2000, 7, 2, 6, 0, true, 3, {0x56fb, 0x1234, 0x5678}},
    {"CHK.W #1,D1", 0x2000, 6, 2, 4, 0, true, 2, {0x43bc, 0x0001}},
    {"CHK.L #1,D1", 0x2000, 6, 2, 6, 0, true, 3, {0x433c, 0x0000, 0x0001}},
    {"CHK2.W (A0),D1", 0x2000, 6, 2, 4, 0, true, 2, {0x02d0, 0x1800}},
    {"DIVU.W #0,D1", 0x2000, 5, 2, 4, 0, true, 2, {0x82fc, 0x0000}},
    {"DIVS.W #0,D1, user", 0x0000, 5, 2, 4, 0, true, 2, {0x83fc, 0x0000}},
    {"DIVU.L #0,D1", 0x2000, 5, 2, 8, 0, true, 4, {0x4c7c, 0x1001, 0x0000, 0x0000}},
    {"DIVS.L #0,D1", 0x2000, 5, 2, 8, 0, true, 4, {0x4c7c, 0x1801, 0x0000, 0x0000}},
    // Address errors: the PC of the instruction, the address with bit 0 cleared (UM40 8-8, 8-22, 8-28). A0 = $3001,
    // D1 = $20042. testAddressErrors() has what the instruction did before
    {"BRA.B, odd", 0x2000, 3, 2, 0, 2, true, 1, {0x6001}},
    {"BRA.W, odd, user", 0x0000, 3, 2, 0, 0x104, true, 2, {0x6000, 0x0103}},
    {"BRA.L, odd", 0x2000, 3, 2, 0, 0x104, true, 3, {0x60ff, 0x0000, 0x0103}},
    {"BNE.B, odd, taken", 0x2000, 3, 2, 0, 0x20, true, 1, {0x661f}},
    {"BEQ.B, odd, not taken", 0x2000, 3, 2, 0, 0x20, true, 1, {0x671f}},
    {"BEQ.W, odd, not taken", 0x2000, 3, 2, 0, 0x104, true, 2, {0x6700, 0x0103}},
    {"BEQ.L, odd, not taken, user", 0x0000, 3, 2, 0, 0x104, true, 3, {0x67ff, 0x0000, 0x0103}},
    {"DBF, odd, taken", 0x2000, 3, 2, 0, 0x104, true, 2, {0x51c9, 0x0103}},
    {"JMP (A0), odd", 0x2000, 3, 2, 0, 0x2000, true, 1, {0x4ed0}},
    {"BSR.W, odd", 0x2000, 3, 2, 0, 0x104, false, 2, {0x6100, 0x0103}},
    {"JSR (A0), odd", 0x2000, 3, 2, 0, 0x2000, false, 1, {0x4e90}},
};

// The step after an exception runs the handler's first NOP: no trace exception is pending
void checkHandlerRuns(const char* name, m68k::Cpu& cpu, int v, uint32_t sp) {
    cpu.step();
    Registers r;
    cpu.getRegisters(r);
    check(name, "PC after the first instruction of the handler", r.pc, handler(v) + 2);
    check(name, "SSP after the first instruction of the handler", r.ssp, sp);
}

// Address errors, as far as UM40 8-8 leaves them open. Choices: the instruction completes first ("after the currently
// executing instructions have completed"), so BSR and JSR have pushed the return address and DBcc has counted; a DBcc
// that does not branch takes it too, as a "conditional branch"; and after an odd vector the PC is that of the
// instruction that caused the first exception, for an interrupt that of the next instruction
void testAddressErrors() {
    const struct {
        const char* name;
        uint16_t sr;
        int pushed;    // the length of the instruction if it pushes the return address
        uint32_t d1, d1After;
        uint32_t target;
        uint16_t words[2];
    } kCases[] = {
        {"BSR.W, odd, pushed", 0x2000, 4, 5, 5, 0x104, {0x6100, 0x0103}},
        {"BSR.W, odd, pushed, user", 0x0000, 4, 5, 5, 0x104, {0x6100, 0x0103}},
        {"JSR (A0), odd, pushed", 0x2000, 2, 5, 5, 0x2000, {0x4e90, NOP}},
        {"DBF, odd, taken", 0x2000, 0, 5, 4, 0x104, {0x51c9, 0x0103}},
        {"DBF, odd, count expired", 0x2000, 0, 0, 0xffff, 0x104, {0x51c9, 0x0103}},
        {"DBT, odd", 0x2000, 0, 5, 5, 0x104, {0x50c9, 0x0103}},
        {"DBEQ, odd, true", 0x2004, 0, 5, 5, 0x104, {0x57c9, 0x0103}},
    };
    for (const auto& k : kCases)
        for (int trace = 0; trace < 2; trace++) {
            const uint16_t sr = (uint16_t)(k.sr | (trace ? T1 : 0));
            program(mem40, k.words, 2);
            start(cpu40, mem40, sr, true);
            Registers r;
            cpu40.getRegisters(r);
            r.d[1] = k.d1;
            cpu40.setRegisters(r);
            cpu40.step();
            cpu40.getRegisters(r);
            const uint32_t push = k.pushed ? 4 : 0, sp = SSP - 12 - (sr & S ? push : 0);
            checkFrame(k.name, cpu40, mem40, sp, 2, 3, sr, CODE, CODE + k.target);
            check(k.name, "D1", r.d[1], k.d1After);
            if (push) {
                check(k.name, "return address", mem40.get((sr & S ? SSP : USP) - 4, 4), CODE + (uint32_t)k.pushed);
                check(k.name, "USP", r.usp, sr & S ? USP : USP - 4);
            }
            checkHandlerRuns(k.name, cpu40, 3, sp);
            mem40.undo();
        }
    // An odd vector: the first frame, then the address error
    for (int interrupt = 0; interrupt < 2; interrupt++) {
        const char* name = interrupt ? "odd vector of an interrupt" : "odd vector of TRAP #0";
        const int v = interrupt ? 27 : 32;
        program(mem40, interrupt ? NOP : 0x4e40, NOP);
        mem40.put(4 * (uint32_t)v, 4, 0x41235);
        start(cpu40, mem40, 0x2000);
        mem40.cpu = &cpu40;
        if (interrupt) cpu40.setIPL(3);
        cpu40.step();
        mem40.cpu = nullptr;
        checkFrame(name, cpu40, mem40, SSP - 20, 2, 3, interrupt ? 0x2300 : 0x2000, CODE, 0x41234);
        check(name, "first frame: SR", mem40.get(SSP - 8, 2), 0x2000);
        check(name, "first frame: PC", mem40.get(SSP - 6, 4), interrupt ? CODE : CODE + 2);
        check(name, "first frame: format and vector offset", mem40.get(SSP - 2, 2), vbrFrame(0, v));
        mem40.undo();
    }
    // The vector of the address error itself is odd: a double bus fault
    {
        const char* name = "odd vector of the address error";
        program(mem40, 0x6001, NOP);
        mem40.put(4 * 3, 4, 0x41235);
        start(cpu40, mem40, 0x2000);
        cpu40.step();
        expect(name, "not halted", cpu40.halted());
        mem40.undo();
    }
}

void testTraps() {
    fill(mem40);
    const uint16_t kModes[] = {0, T1, T0, T1 | T0, M, M | T1, 0x0700, 0x001f};
    for (const Trap& t : kTraps)
        for (uint16_t mode : kModes) {
            const bool arithmetic = t.vector == 5 || t.vector == 6;
            if (mode == 0x001f && !arithmetic) continue; // the condition codes decide others
            char name[96];
            const uint16_t sr = (uint16_t)(t.sr | mode);
            snprintf(name, sizeof name, "%s, SR %04x", t.name, sr);
            program(mem40, t.words, t.n);
            start(cpu40, mem40, sr, t.vector == 3);
            cpu40.step();
            Registers r;
            cpu40.getRegisters(r);
            const uint32_t before = sr & M ? MSP : SSP;
            const uint32_t sp = t.exactSp ? before - (t.format == 2 ? 12u : 8u) : r.ssp;
            // The condition codes that are defined, X among them: CHK above the bound N = 0 (PRM 4-69), CHK2 out of
            // bounds Z = 0 and C = 1 (4-71), a division by zero C = 0 (4-92, 4-96)
            uint16_t ccr = sr & 0x1f;
            if (arithmetic) {
                const bool chk2 = t.words[0] == 0x02d0;
                const uint16_t defined = t.vector == 5 ? 0x11 : chk2 ? 0x15 : 0x18;
                const uint16_t want = (uint16_t)((sr & 0x10) | (chk2 ? 1 : 0));
                ccr = (uint16_t)((mem40.get(sp, 2) & 0x1f & ~defined) | want);
            }
            checkFrame(name, cpu40, mem40, sp, t.format, t.vector, (uint16_t)((sr & 0xffe0) | ccr),
                       CODE + (uint32_t)t.pc, CODE + (uint32_t)t.address);
            checkHandlerRuns(name, cpu40, t.vector, sp);
            mem40.undo();
        }
    testAddressErrors();
    // RTS, RTR and RTD to an odd address
    const uint16_t kReturns[][2] = {{0x4e75, NOP}, {0x4e77, NOP}, {0x4e74, 0x0010}};
    for (const auto& w : kReturns) {
        const char* name = "return to an odd address";
        program(mem40, w, 2);
        mem40.put(SSP + (w[0] == 0x4e77 ? 2 : 0), 4, 0x00002345);
        start(cpu40, mem40, 0x2000);
        cpu40.step();
        Registers r;
        cpu40.getRegisters(r);
        const uint32_t popped = w[0] == 0x4e77 ? 6 : w[0] == 0x4e74 ? 4 + 0x10 : 4; // a choice, as above
        checkFrame(name, cpu40, mem40, SSP + popped - 12, 2, 3, 0x2000, CODE, 0x2344);
        mem40.undo();
    }
}

// BKPT: one read cycle at address 0 whatever the number, size byte, then always the illegal instruction exception
// (UM40 7-35, 8-12; PRM 4-53). On the 68030 the word of the answer is executed
void testBreakpoint() {
    fill(mem40);
    for (int n = 0; n < 8; n++)
        for (int answered = 0; answered < 3; answered++) { // 2: a bus error
            char name[64];
            snprintf(name, sizeof name, "BKPT #%d%s", n, answered == 2 ? ", bus error" : answered ? ", answered" : "");
            program(mem40, (uint16_t)(0x4848 + n), NOP);
            start(cpu40, mem40, 0x2000);
            mem40.answer = answered == 1;
            mem40.fail = answered == 2;
            mem40.cpu = &cpu40;
            mem40.answerValue = 0x7055; // MOVEQ #$55,D0
            mem40.cpuAddr = 0xffffffff;
            cpu40.step();
            mem40.answer = mem40.fail = false;
            mem40.cpu = nullptr;
            checkFrame(name, cpu40, mem40, SSP - 8, 0, 4, 0x2000, CODE);
            check(name, "breakpoint cycles", (unsigned long long)mem40.cpuCalls, 1);
            check(name, "writes in CPU space", (unsigned long long)mem40.cpuWrites, 0);
            check(name, "address", mem40.cpuAddr, 0);
            check(name, "size", (unsigned long long)mem40.cpuSize, 1);
            Registers r;
            cpu40.getRegisters(r);
            check(name, "D0", r.d[0], 0x40);
            mem40.undo();
        }
}

// ---- RTE (UM40 8-20 to 8-23, 8-28) ----

void putFrame(Mem& mem, uint32_t sp, uint16_t sr, uint32_t pc, int format, int v) {
    mem.put(sp, 2, sr);
    mem.put(sp + 2, 4, pc);
    mem.put(sp + 6, 2, vbrFrame(format, v));
    for (uint32_t i = 8; i < 0x5c; i += 2) mem.put(sp + i, 2, 0xa5a5);
}

void testRte() {
    fill(mem40);
    const uint16_t kSr[] = {0x2000, 0x2000 | T1, 0x2000 | T0, 0x3000, 0x3000 | T1};
    const uint16_t kNew[] = {0x2015, 0x001f, 0x3304, 0x0700};
    for (uint16_t sr : kSr)
        for (uint16_t next : kNew)
            for (int format = 0; format < 16; format++) {
                if (format == 1 || format == 7) continue; // format $1 below, $7 with the access errors (#165)
                char name[80];
                snprintf(name, sizeof name, "RTE, format $%x, SR %04x to %04x", format, sr, next);
                program(mem40, 0x4e73, NOP);
                const uint32_t sp = sr & M ? MSP : SSP;
                putFrame(mem40, sp, next, 0x2000, format, 33);
                start(cpu40, mem40, sr);
                cpu40.step();
                Registers r;
                cpu40.getRegisters(r);
                ControlRegisters c;
                const int size = format == 0 ? 8 : format == 2 || format == 3 ? 12 : 0;
                if (!size) { // the frame goes below the bad one, which stays (UM40 8-28); no trace (8-20)
                    checkFrame(name, cpu40, mem40, sp - 8, 0, 14, sr, CODE);
                    check(name, "the bad frame: SR", mem40.get(sp, 2), next);
                    check(name, "the bad frame: PC", mem40.get(sp + 2, 4), 0x2000);
                    check(name, "the bad frame: format", mem40.get(sp + 6, 2), vbrFrame(format, 33));
                    checkHandlerRuns(name, cpu40, 14, sp - 8);
                    mem40.undo();
                    continue;
                }
                uint32_t isp = SSP, msp = MSP;
                (sr & M ? msp : isp) += (uint32_t)size;
                if (sr & (T1 | T0)) { // traced: RTE is in the list of UM40 8-10
                    uint32_t& active = next & M ? msp : isp;
                    active -= 12;
                    checkFrame(name, cpu40, mem40, active, 2, 9, next, 0x2000, CODE);
                } else {
                    check(name, "PC", r.pc, 0x2000);
                    check(name, "SR", r.sr, next);
                }
                cpu40.getControlRegisters(c);
                check(name, "ISP", c.isp, isp);
                check(name, "MSP", c.msp, msp);
                check(name, "USP", r.usp, USP);
                mem40.undo();
            }
    // A throwaway frame on the ISP whose SR selects the MSP: RTE goes on with the frame there
    for (int format = 0; format < 4; format++) {
        if (format == 1) continue;
        char name[64];
        snprintf(name, sizeof name, "RTE, format $1, then $%x on the master stack", format);
        program(mem40, 0x4e73, NOP);
        putFrame(mem40, SSP, 0x3700, 0x2222, 1, 27);
        putFrame(mem40, MSP, 0x1204, 0x2000, format, 27);
        start(cpu40, mem40, 0x2700);
        cpu40.step();
        Registers r;
        ControlRegisters c;
        cpu40.getRegisters(r);
        cpu40.getControlRegisters(c);
        check(name, "PC (of the second frame)", r.pc, 0x2000);
        check(name, "SR (of the second frame)", r.sr, 0x1204);
        check(name, "ISP", c.isp, SSP + 8);
        check(name, "MSP", c.msp, MSP + (format ? 12 : 8));
        mem40.undo();
    }
    // Throwaway frames in a row, all on the ISP
    {
        const char* name = "RTE, two frames $1, then $0, on the interrupt stack";
        program(mem40, 0x4e73, NOP);
        putFrame(mem40, SSP, 0x2700, 0x2222, 1, 27);
        putFrame(mem40, SSP + 8, 0x2600, 0x2222, 1, 27);
        putFrame(mem40, SSP + 16, 0x0011, 0x2000, 0, 27);
        start(cpu40, mem40, 0x2700);
        cpu40.step();
        Registers r;
        cpu40.getRegisters(r);
        check(name, "PC", r.pc, 0x2000);
        check(name, "SR", r.sr, 0x0011);
        check(name, "SSP", r.ssp, SSP + 24);
        mem40.undo();
    }
    // An odd PC: the address error exception. If the SR read has S clear and tracing on, S is set in the SR that the
    // address error stacks (UM40 8-20). Otherwise the SR that RTE loaded, and the frame is popped: a choice, as above
    const uint16_t kOdd[] = {0x2000, 0x0000, T1, T0, 0x2000 | T1};
    for (uint16_t next : kOdd)
        for (int format = 0; format <= 3; format++) {
            if (format == 1) continue;
            char name[64];
            snprintf(name, sizeof name, "RTE to an odd address, format $%x, SR %04x", format, next);
            program(mem40, 0x4e73, NOP);
            putFrame(mem40, SSP, next, 0x2345, format, 33);
            start(cpu40, mem40, 0x2000);
            cpu40.step();
            const bool sSet = !(next & S) && (next & (T1 | T0));
            checkFrame(name, cpu40, mem40, SSP + (format ? 12 : 8) - 12, 2, 3, (uint16_t)(next | (sSet ? S : 0)), CODE,
                       0x2344);
            mem40.undo();
        }
}

// ---- Trace: every first word, with T1, with T0 and with both (UM40 8-10, 8-11, 8-20) ----

// Whether an instruction that completed is in the list of UM40 8-10. pc: where it went on without tracing
bool changesFlow(uint16_t op, uint16_t ccr, uint16_t d) {
    if (op == 0x027c || op == 0x0a7c || op == 0x007c) return true;   // ANDI, EORI, ORI to SR
    if ((op & 0xf000) == 0x6000) return op < 0x6200 || condition(op >> 8 & 15, ccr); // BRA, BSR, Bcc taken
    if ((op & 0xf0f8) == 0x50c8) return !condition(op >> 8 & 15, ccr) && d != 0;     // DBcc taken
    if ((op & 0xf9c0) == 0x08c0 && (op & 0x0600) != 0) return true;  // CAS, CAS2
    if ((op & 0xff00) == 0x0e00 && (op & 0xc0) != 0xc0) return true; // MOVES
    if ((op & 0xff80) == 0x4e80) return true;                        // JSR, JMP
    if ((op & 0xffc0) == 0x46c0) return true;                        // MOVE to SR
    if ((op & 0xfff0) == 0x4e60) return true;                        // MOVE USP
    // NOP, STOP, RTE, RTD, RTS, RTR, MOVEC
    return op == 0x4e71 || (op >= 0x4e72 && op <= 0x4e75) || op == 0x4e77 || op == 0x4e7a || op == 0x4e7b;
}

// The memory that an instruction wrote without tracing, to compare it with the traced run
struct Written {
    uint32_t mark[MASK + 1]; // the run that wrote the byte
    uint8_t value[MASK + 1];
    uint32_t addr[256];
    int n;
    uint32_t run;
    void set(uint32_t a, uint8_t v) {
        if (mark[a] != run) {
            mark[a] = run;
            if (n < 256) addr[n] = a;
            n++;
        }
        value[a] = v;
    }
    void take(const Mem& mem) {
        run++;
        n = 0;
        for (int i = 0; i < mem.jN; i++) set(mem.jAddr[i], mem.m[mem.jAddr[i]]);
    }
    // extra: bits that tracing sets in the byte at `at`. The trace exception's frame, `size` bytes at sp, is left out
    bool same(const Mem& mem, uint32_t at, uint8_t extra, uint32_t sp, uint32_t size) const {
        if (n > 256) return false;
        for (int i = 0; i < n; i++) {
            const uint32_t a = addr[i];
            if (((a - sp) & MASK) >= size && mem.m[a] != (uint8_t)(value[a] | (a == at ? extra : 0))) return false;
        }
        // Each byte is written again, also with the value that it has (CAS without a match)
        for (int i = 0; i < n; i++) {
            bool found = ((addr[i] - sp) & MASK) < size;
            for (int k = 0; k < mem.jN && !found; k++) found = mem.jAddr[k] == addr[i];
            if (!found) return false;
        }
        for (int i = 0; i < mem.jN; i++)
            if (((mem.jAddr[i] - sp) & MASK) >= size && mark[mem.jAddr[i]] != run) return false;
        return true;
    }
};
Written written;

void testTraceMap() {
    fill(mem40);
    const uint16_t kMode[] = {T1, T0, T1 | T0};
    const uint16_t kSr[] = {0x2000, 0x0000, 0x2005};
    const uint16_t kExt[] = {0x3000, 0x0000};
    long traced = 0, untraced = 0, trapped = 0;
    for (uint16_t sr : kSr)
        for (uint16_t ext : kExt)
            for (unsigned o = 0; o <= 0xffff; o++) {
                const uint16_t op = (uint16_t)o;
                if (rule040(op, (sr & S) != 0).rule == kLater) continue;
                program(mem40, op, ext);
                start(cpu40, mem40, sr);
                Registers old, a;
                cpu40.getRegisters(old);
                cpu40.step(); // without tracing
                cpu40.getRegisters(a);
                const bool stopped = cpu40.stopped();
                written.take(mem40);
                const int v = vectorOf(a.pc);
                // MOVE from SR shows T: in Dn, or in the first byte that it writes. So does the SR in a frame
                const bool fromSr = (op & 0xffc0) == 0x40c0 && !v;
                const uint32_t last = mem40.count ? mem40.log[mem40.count - 1].addr & MASK : ~0u;
                const uint32_t srAt = v ? a.ssp & MASK : fromSr ? last : ~0u;
                mem40.undo();
                for (uint16_t mode : kMode) {
                    char name[80];
                    snprintf(name, sizeof name, "opcode %04x, ext %04x, SR %04x, trace", op, ext, sr | mode);
                    program(mem40, op, ext);
                    start(cpu40, mem40, (uint16_t)(sr | mode));
                    cpu40.step();
                    Registers b;
                    cpu40.getRegisters(b);
                    uint32_t d[8];
                    memcpy(d, a.d, sizeof d);
                    if (fromSr && op < 0x40c8) d[op & 7] |= mode;
                    const bool sameRegisters = memcmp(d, b.d, sizeof d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 &&
                                      a.usp == b.usp;
                    const bool trace = !v && ((mode & T1) || changesFlow(op, sr, (uint16_t)old.d[op & 7]));
                    expect(name, "memory differs from the run without tracing",
                           written.same(mem40, srAt, (uint8_t)(mode >> 8), a.ssp - 12, trace ? 12 : 0));
                    if (v) { // the instruction took an exception: only that one, and T stays in the stacked SR
                        trapped++;
                        check(name, "PC (the exception, no trace after it)", b.pc, a.pc);
                        check(name, "SSP", b.ssp, a.ssp);
                        check(name, "T1 and T0 in the stacked SR", mem40.get(b.ssp, 2) & (T1 | T0), mode);
                        check(name, "SR", b.sr, a.sr);
                        expect(name, "a register differs from the run without tracing", sameRegisters);
                    } else if (trace) {
                        traced++;
                        // The SR after the instruction: T as before, but for an instruction that writes the SR
                        uint16_t after = (uint16_t)(a.sr | mode);
                        if (op == 0x027c) after = (uint16_t)(a.sr | (mode & ext));                  // ANDI to SR
                        if (op == 0x0a7c) after = (uint16_t)(a.sr ^ mode);                          // EORI to SR
                        if ((op & 0xffc0) == 0x46c0 || op == 0x4e72 || op == 0x4e73) after = a.sr; // MOVE, STOP, RTE
                        checkFrame(name, cpu40, mem40, a.ssp - 12, 2, 9, after, stopped ? CODE + 4 : a.pc, CODE);
                        expect(name, "a register differs from the run without tracing", sameRegisters);
                        expect(name, "stopped", !cpu40.stopped());
                    } else {
                        untraced++;
                        expect(name, "a register differs from the run without tracing", sameRegisters);
                        check(name, "PC (no trace exception)", b.pc, a.pc);
                        check(name, "SR", b.sr, a.sr | mode);
                        check(name, "SSP", b.ssp, a.ssp);
                    }
                    mem40.undo();
                }
            }
    printf("  trace: %ld traced, %ld not, %ld took another exception\n", traced, untraced, trapped);
}

// The trace handler returns to the next instruction, with tracing on again. Also after a traced STOP
void testTraceReturn() {
    fill(mem40);
    const char* name = "trace, RTE, trace";
    const uint16_t code[] = {0x4e72, 0xa300, 0x7201, NOP}; // STOP #$A300; MOVEQ #1,D1
    program(mem40, code, 4);
    mem40.put(handler(9), 2, 0x4e73);
    start(cpu40, mem40, 0x2000 | T1);
    cpu40.step(); // STOP
    checkFrame(name, cpu40, mem40, SSP - 12, 2, 9, 0xa300, CODE + 4, CODE);
    cpu40.step(); // RTE, not traced itself (T1 is clear)
    Registers r;
    cpu40.getRegisters(r);
    check(name, "PC after RTE", r.pc, CODE + 4);
    check(name, "SR after RTE", r.sr, 0xa300);
    expect(name, "stopped after RTE", !cpu40.stopped());
    cpu40.step(); // MOVEQ
    cpu40.getRegisters(r);
    check(name, "D1", r.d[1], 1);
    checkFrame(name, cpu40, mem40, SSP - 12, 2, 9, 0xa300, CODE + 6, CODE + 4);
    mem40.undo();
}

// T0 and a DBF whose count has expired: it does not branch, so there is no trace (UM40 8-10). In the map above no count
// is 0
void testTraceExpired() {
    fill(mem40);
    const uint16_t w[] = {0x51c9, 0x0010}; // DBF D1,CODE + $12
    for (uint32_t count = 0; count < 2; count++) {
        const char* const name = count ? "DBF, T0, branches" : "DBF, T0, count expired";
        program(mem40, w, 2);
        start(cpu40, mem40, 0x2000 | T0);
        Registers r;
        cpu40.getRegisters(r);
        r.d[1] = count;
        cpu40.setRegisters(r);
        cpu40.step();
        cpu40.getRegisters(r);
        check(name, "D1", r.d[1], count ? 0 : 0xffff);
        if (count) {
            checkFrame(name, cpu40, mem40, SSP - 12, 2, 9, 0x2000 | T0, CODE + 0x12, CODE);
        } else {
            check(name, "PC", r.pc, CODE + 4);
            check(name, "SR", r.sr, 0x2000 | T0);
            check(name, "SSP", r.ssp, SSP);
        }
        mem40.undo();
    }
}

// ---- Interrupts and the order of exceptions (UM40 8-15, 8-19, 8-20) ----

void checkInterrupt(const char* name, uint32_t sp, uint16_t sr, uint32_t pc, int level) {
    Registers r;
    cpu40.getRegisters(r);
    if (!check(name, "PC (the interrupt handler)", r.pc, handler(24 + level))) return;
    check(name, "SSP", r.ssp, sp);
    check(name, "frame $0", mem40.get(sp + 6, 2), vbrFrame(0, 24 + level));
    check(name, "stacked SR", mem40.get(sp, 2), sr);
    check(name, "stacked PC", mem40.get(sp + 2, 4), pc);
    check(name, "SR: the mask is the level", r.sr, (uint16_t)(((sr | S) & ~(T1 | T0 | 0x0700)) | level << 8));
}

void testInterrupts() {
    fill(mem40);
    // An interrupt that becomes pending in the exception processing of a trap: before the handler's first instruction
    const struct {
        const char* name;
        int n;
        uint16_t words[2];
        int vector, size;
    } kCases[] = {{"TRAP #0, then an interrupt", 1, {0x4e40}, 32, 8},
                  {"division by zero, then an interrupt", 2, {0x82fc, 0x0000}, 5, 12},
                  {"line F, then an interrupt", 1, {0xf800}, 11, 8},
                  {"trace, then an interrupt", 1, {0x1080}, 9, 12}}; // MOVE.B D0,(A0): its write raises the level
    for (const auto& k : kCases)
        for (int level = 1; level <= 7; level++) {
            program(mem40, k.words, k.n);
            start(cpu40, mem40, (uint16_t)(0x2000 | (k.vector == 9 ? T1 : 0)));
            mem40.cpu = &cpu40;
            mem40.raiseOnWrite = level;
            cpu40.step();
            Registers r;
            cpu40.getRegisters(r);
            check(k.name, "PC after the first step (the first exception)", r.pc, handler(k.vector));
            cpu40.step();
            checkInterrupt(k.name, SSP - (uint32_t)k.size - 8, 0x2000 | (r.sr & 0x1f), handler(k.vector), level);
            mem40.cpu = nullptr;
            mem40.undo();
        }
    // The mask (UM40 Table 8-3)
    for (int mask = 0; mask < 8; mask++)
        for (int level = 1; level < 8; level++) {
            char name[64];
            snprintf(name, sizeof name, "interrupt level %d, mask %d", level, mask);
            program(mem40, NOP, NOP);
            const uint16_t sr = (uint16_t)(0x2000 | mask << 8);
            start(cpu40, mem40, sr);
            mem40.cpu = &cpu40;
            cpu40.setIPL(level);
            cpu40.step();
            Registers r;
            cpu40.getRegisters(r);
            if (level > mask || level == 7) checkInterrupt(name, SSP - 8, sr, CODE, level);
            else check(name, "PC (no interrupt)", r.pc, CODE + 2);
            mem40.cpu = nullptr;
            mem40.undo();
        }
    // M set: frame $0 on the master stack, frame $1 on the interrupt stack, and RTE brings both back
    const uint16_t kSr[] = {0x3000, 0x1000, 0x3204};
    for (uint16_t sr : kSr) {
        char name[64];
        snprintf(name, sizeof name, "interrupt with SR %04x", sr);
        program(mem40, NOP, NOP);
        mem40.put(handler(27), 2, 0x4e73);
        start(cpu40, mem40, sr);
        mem40.cpu = &cpu40;
        cpu40.setIPL(3);
        cpu40.step();
        Registers r;
        ControlRegisters c;
        cpu40.getRegisters(r);
        cpu40.getControlRegisters(c);
        check(name, "PC (the interrupt handler)", r.pc, handler(27));
        check(name, "SR: S set, M clear, mask 3", r.sr, (uint16_t)(0x2300 | (sr & 0x1f)));
        check(name, "ISP", c.isp, SSP - 8);
        check(name, "MSP", c.msp, MSP - 8);
        check(name, "master stack: format $0", mem40.get(MSP - 2, 2), vbrFrame(0, 27));
        const uint32_t saved = mem40.get(MSP - 8, 2);
        expect(name, "master stack: SR, S may be set (UM40 8-15)", saved == sr || saved == (sr | S));
        check(name, "master stack: PC", mem40.get(MSP - 6, 4), CODE);
        check(name, "interrupt stack: format $1", mem40.get(SSP - 2, 2), vbrFrame(1, 27));
        // UM40 8-15: S set and the mask of the interrupt; M: a choice
        check(name, "interrupt stack: SR", mem40.get(SSP - 8, 2), (uint16_t)((sr & ~0x0700) | S | M | 0x0300));
        check(name, "interrupt stack: PC", mem40.get(SSP - 6, 4), CODE);
        cpu40.step(); // RTE
        cpu40.getRegisters(r);
        cpu40.getControlRegisters(c);
        check(name, "PC after RTE", r.pc, CODE);
        check(name, "SR after RTE", r.sr, saved);
        check(name, "ISP after RTE", c.isp, SSP);
        check(name, "MSP after RTE", c.msp, MSP);
        mem40.cpu = nullptr;
        mem40.undo();
    }
}

// ---- Bus cycles (UM40 7-6 to 7-9, 7-26, 3-22, 5-6, 8-28) ----

// How an operand is split: aligned bytes, words and long words in ascending order (UM40 7-6, 7-7, Table 7-3)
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

void checkCalls(const char* name, char kind, uint32_t addr, int size, int fc, int first, int total) {
    Call want[4];
    const int n = split(addr, size, want);
    if (total >= 0) check(name, "calls", (unsigned long long)mem40.count, (unsigned long long)total);
    for (int i = 0; i < n && first + i < mem40.count; i++) {
        const Call& c = mem40.log[first + i];
        expect(name, "read or write", c.kind == kind);
        check(name, "address", c.addr, want[i].addr);
        check(name, "size", (unsigned long long)c.size, (unsigned long long)want[i].size);
        check(name, "function code", (unsigned long long)c.fc, (unsigned long long)fc);
    }
}

void testOperands() {
    fill(mem40);
    Call want[4];
    const int kSize[] = {1, 2, 4};
    const uint16_t kRead[] = {0x1210, 0x3210, 0x2210}, kWrite[] = {0x1081, 0x3081, 0x2081}; // MOVE (A0),D1; D1,(A0)
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(0)];
    for (int narrow = 0; narrow < 3; narrow++) { // the port width: 32; from the Bus; from a bus class. Ignored
        mem40.port = narrow == 1 ? 8 : 32;
        if (narrow == 2) {
            m68k::BusClass b;
            b.portWidth = 16;
            expect("bus class", "refused",
                   cpu40.setExtension(ext, sizeof ext) && cpu40.setBusClass(1, b) && cpu40.setPageClass(0, 1, 1));
        }
        for (int s = 0; s < 3; s++)
            for (uint32_t offset = 0; offset < 4; offset++)
                for (int write = 0; write < 2; write++) {
                    char name[64];
                    snprintf(name, sizeof name, "%s of %d bytes at offset %d%s", write ? "write" : "read", kSize[s],
                             (int)offset, narrow ? ", narrow port" : "");
                    mem40.put(0x3000, 4, 0x81828384);
                    mem40.put(0x3004, 4, 0x85868788);
                    program(mem40, write ? kWrite[s] : kRead[s], NOP);
                    start(cpu40, mem40, 0x2000);
                    Registers r;
                    cpu40.getRegisters(r);
                    r.a[0] = 0x3000 + offset;
                    r.d[1] = write ? 0x11223344 : 0;
                    cpu40.setRegisters(r);
                    const uint32_t before = mem40.get(0x3000 + offset, kSize[s]);
                    cpu40.step();
                    cpu40.getRegisters(r);
                    checkCalls(name, write ? 'w' : 'r', 0x3000 + offset, kSize[s], 5, 0,
                               split(0x3000 + offset, kSize[s], want));
                    if (write)
                        check(name, "memory", mem40.get(0x3000 + offset, kSize[s]),
                              0x11223344u & (0xffffffffu >> (32 - 8 * kSize[s])));
                    else
                        check(name, "D1", r.d[1], before);
                    mem40.undo();
                }
    }
    mem40.port = 32;
    // The wait states of a class count, for each access by its size
    {
        m68k::BusClass b;
        b.waits.read8 = 3, b.waits.read16 = 5, b.waits.read32 = 7;
        expect("bus class", "refused", cpu40.setBusClass(2, b) && cpu40.setBusClass(3, m68k::BusClass()));
        program(mem40, NOP, NOP); // no overlap is left from a write of an earlier test
        start(cpu40, mem40, 0x2000);
        cpu40.step();
        mem40.undo();
        for (uint32_t offset = 0; offset < 4; offset++) {
            int cycles[2];
            for (int slow = 0; slow < 2; slow++) {
                expect("bus class", "setPageClass()", cpu40.setPageClass(1, 1, slow ? 2 : 3));
                program(mem40, kRead[2], NOP); // MOVE.L (A0),D1
                start(cpu40, mem40, 0x2000);
                Registers r;
                cpu40.getRegisters(r);
                r.a[0] = 0x10000 + offset;
                cpu40.setRegisters(r);
                cycles[slow] = cpu40.step();
                mem40.undo();
            }
            int waits = 0;
            const int n = split(0x10000 + offset, 4, want);
            for (int i = 0; i < n; i++) waits += want[i].size == 1 ? 3 : want[i].size == 2 ? 5 : 7;
            check("wait states of a read", "clocks", (unsigned long long)(cycles[1] - cycles[0]),
                  (unsigned long long)waits);
        }
    }
    expect("extension", "not removed", cpu40.setExtension(nullptr, 0));
}

// The condition codes of a comparison, destination - Dc: N Z V C (X is not affected, PRM 4-66)
uint16_t compareCodes(uint32_t destination, uint32_t compare, int size) {
    const uint32_t sign = 0x80000000u >> (32 - 8 * size), mask = 0xffffffffu >> (32 - 8 * size);
    const uint32_t d = destination & mask, c = compare & mask, r = (d - c) & mask;
    return (uint16_t)((r & sign ? 8 : 0) | (r == 0 ? 4 : 0) | ((d ^ c) & (d ^ r) & sign ? 2 : 0) | (d < c ? 1 : 0));
}

// CAS and CAS2 without a match write the value read, for CAS2 the second one (UM40 7-26), as the last locked access
void testCas() {
    fill(mem40);
    const uint16_t kCas[] = {0x0ad0, 0x0cd0, 0x0ed0}; // CAS.B, .W, .L D1,D2,(A0)
    const int kSize[] = {1, 2, 4};
    for (int s = 0; s < 3; s++)
        for (int kind = 0; kind < 3; kind++) { // no match, a match, no match with an overflow
            const bool match = kind == 1;
            char name[64];
            snprintf(name, sizeof name, "CAS of %d bytes%s", kSize[s], match ? "" : " without a match");
            const uint16_t w[] = {kCas[s], 0x0081}; // Du = D2, Dc = D1
            program(mem40, w, 2);
            mem40.put(0x3000, 4, 0x81828384);
            const uint32_t value = mem40.get(0x3000, kSize[s]), mask = 0xffffffffu >> (32 - 8 * kSize[s]);
            start(cpu40, mem40, 0x2010); // X set
            Registers r;
            cpu40.getRegisters(r);
            const uint32_t upper = 0x5a5a5a5a & ~mask; // stays in D1
            r.d[1] = upper | (match ? value : kind == 2 ? mask >> 1 : value ^ 1); // the operand is negative
            r.d[2] = 0x11223344;
            const uint16_t codes = compareCodes(value, r.d[1], kSize[s]);
            cpu40.setRegisters(r);
            cpu40.step();
            cpu40.getRegisters(r);
            const uint32_t written = match ? 0x11223344 & mask : value;
            if (check(name, "calls", (unsigned long long)mem40.count, 2)) {
                expect(name, "a read, then a write", mem40.log[0].kind == 'r' && mem40.log[1].kind == 'w');
                for (int i = 0; i < 2; i++) {
                    check(name, "address", mem40.log[i].addr, 0x3000);
                    check(name, "size", (unsigned long long)mem40.log[i].size, (unsigned long long)kSize[s]);
                    check(name, "function code", (unsigned long long)mem40.log[i].fc, 5);
                }
                check(name, "value written", mem40.log[1].value, written);
            }
            check(name, "busLock(true)", (unsigned long long)mem40.locks, 1);
            check(name, "busLock(false)", (unsigned long long)mem40.unlocks, 1);
            check(name, "calls before busLock(true)", (unsigned long long)mem40.callsAtLock, 0);
            check(name, "calls before busLock(false)", (unsigned long long)mem40.callsAtUnlock, 2);
            check(name, "SR", r.sr, 0x2010u | codes);
            check(name, "D1 (the value read)", r.d[1], upper | value);
            mem40.undo();
        }
    for (int which = 0; which < 4; which++) { // which operands match: bit 0 the first, bit 1 the second
        for (int size = 2; size <= 4; size += 2) {
            char name[64];
            snprintf(name, sizeof name, "CAS2 of %d bytes, first %s, second %s", size,
                     which & 1 ? "matches" : "differs", which & 2 ? "matches" : "differs");
            // CAS2 D1:D2,D3:D4,(A0):(A1)
            const uint16_t w[] = {(uint16_t)(size == 2 ? 0x0cfc : 0x0efc), 0x80c1, 0x9102};
            program(mem40, w, 3);
            mem40.put(0x3000, 4, 0x81828384);
            mem40.put(0x3100, 4, 0x91929394);
            const uint32_t v1 = mem40.get(0x3000, size), v2 = mem40.get(0x3100, size);
            start(cpu40, mem40, 0x2010); // X set
            Registers r;
            cpu40.getRegisters(r);
            const uint32_t mask = 0xffffffffu >> (32 - 8 * size);
            const uint32_t upper1 = 0x5a5a5a5a & ~mask, upper2 = 0x3c3c3c3c & ~mask;
            r.d[1] = upper1 | (which & 1 ? v1 : which == 0 ? mask >> 1 : (v1 - 1) & mask);
            // v2 - (v2 + 1) sets N and C, v1 - (v1 - 1) neither, v1 - $7F.. sets V: they tell which comparison counted
            r.d[2] = upper2 | (which & 2 ? v2 : (v2 + 1) & mask);
            const uint16_t codes = which & 1 ? compareCodes(v2, r.d[2], size) : compareCodes(v1, r.d[1], size);
            r.d[3] = 0x33343536;
            r.d[4] = 0x44454647;
            cpu40.setRegisters(r);
            cpu40.step();
            cpu40.getRegisters(r);
            for (int i = 0; i < mem40.count && i < 4; i++) { // both operands read, and written: the first, the second
                const bool second = which == 3 || i < 2 ? (i & 1) != 0 : true;
                expect(name, "two reads, then the writes", mem40.log[i].kind == (i < 2 ? 'r' : 'w'));
                check(name, "address", mem40.log[i].addr, second ? 0x3100 : 0x3000);
                check(name, "size", (unsigned long long)mem40.log[i].size, (unsigned long long)size);
                check(name, "function code", (unsigned long long)mem40.log[i].fc, 5);
            }
            check(name, "D1 (the first value read)", r.d[1], upper1 | v1);
            check(name, "D2 (the second value read)", r.d[2], upper2 | v2);
            check(name, "SR", r.sr, 0x2010u | codes);
            check(name, "busLock(true)", (unsigned long long)mem40.locks, 1);
            check(name, "calls before busLock(true)", (unsigned long long)mem40.callsAtLock, 0);
            if (which == 3) {
                check(name, "calls", (unsigned long long)mem40.count, 4);
                check(name, "first operand", mem40.get(0x3000, size), 0x33343536 & mask);
                check(name, "second operand", mem40.get(0x3100, size), 0x44454647 & mask);
            } else if (check(name, "calls", (unsigned long long)mem40.count, 3)) {
                expect(name, "two reads, then a write",
                       mem40.log[0].kind == 'r' && mem40.log[1].kind == 'r' && mem40.log[2].kind == 'w');
                check(name, "address written (the second operand)", mem40.log[2].addr, 0x3100);
                check(name, "value written (the one read)", mem40.log[2].value, v2);
            }
            check(name, "busLock(false)", (unsigned long long)mem40.unlocks, 1);
            check(name, "calls before busLock(false)", (unsigned long long)mem40.callsAtUnlock,
                  (unsigned long long)mem40.count);
            mem40.undo();
        }
    }
}

// MOVES: the instruction spaces (2, 6) become data spaces (1, 5); 0, 3, 4 and 7 stay, and 7 is no CPU space cycle
// (UM40 3-22, 8-28, Table 5-4; design section 1)
void testMoves() {
    fill(mem40);
    const int kFc[] = {0, 1, 1, 3, 4, 5, 5, 7};
    for (int fc = 0; fc < 8; fc++)
        for (int write = 0; write < 2; write++) {
            char name[64];
            snprintf(name, sizeof name, "MOVES.L %s function code %d", write ? "to" : "from", fc);
            const uint16_t w[] = {0x0e90, (uint16_t)(write ? 0x1800 : 0x1000)}; // (A0), D1
            program(mem40, w, 2);
            mem40.put(0x3000, 4, 0x81828384);
            start(cpu40, mem40, 0x2000);
            ControlRegisters c;
            cpu40.getControlRegisters(c);
            c.sfc = (uint32_t)(write ? 1 : fc);
            c.dfc = (uint32_t)(write ? fc : 1);
            expect(name, "setControlRegisters()", cpu40.setControlRegisters(c));
            cpu40.step();
            Registers r;
            cpu40.getRegisters(r);
            check(name, "PC", r.pc, CODE + 4);
            check(name, "CPU space calls", (unsigned long long)mem40.cpuCalls, 0);
            checkCalls(name, write ? 'w' : 'r', 0x3000, 4, kFc[fc], 0, 1);
            if (write) check(name, "memory", mem40.get(0x3000, 4), 0x20042);
            else check(name, "D1", r.d[1], 0x81828384);
            mem40.undo();
        }
}

// 32 address bits, and run()
void testRunning() {
    fill(mem40);
    const uint16_t w[] = {0x2039, 0x0100, 0x0010}; // MOVE.L $01000010,D0
    program(mem40, w, 3);
    start(cpu40, mem40, 0x2700);
    cpu40.step();
    if (check("an address above 16 MB", "data calls", (unsigned long long)mem40.count, 1))
        check("an address above 16 MB", "address", mem40.log[0].addr, 0x01000010);
    mem40.undo();
    program(mem40, NOP, NOP);
    start(cpu40, mem40, 0x2700);
    expect("run()", "cycles used", cpu40.run(40) >= 40);
    Registers r;
    cpu40.getRegisters(r);
    expect("run()", "PC did not advance", r.pc > CODE && r.pc < CODE + 0x100);
    mem40.undo();
}

// ---- Time: some cases; the tables of the manual are in timing_test.cpp ----

// The clocks of the step at CODE
unsigned long long clocks(m68k::Cpu& cpu, Mem& mem, bool odd = false) {
    start(cpu, mem, 0x2000, odd);
    const unsigned long long before = (unsigned long long)cpu.cycles();
    cpu.step();
    return (unsigned long long)cpu.cycles() - before;
}

void testTime() {
    fill(mem40);
    // RTE of the frames $2 and $3 in the caches (UM 10-12): 2 / 14 and 3 / 20. The words of the frames are read here, as
    // many of each
    unsigned long long rte[4] = {0, 0, 0, 0};
    for (int format = 0; format < 4; format++) {
        if (format == 1) continue;
        program(mem40, 0x4e73, NOP);
        putFrame(mem40, SSP, 0x2000, 0x2000, format, 33);
        rte[format] = clocks(cpu40, mem40);
        mem40.undo();
    }
    check("time", "RTE of a frame $3: 6 clocks more than $2", rte[3], rte[2] + 6);
    // An address error takes its own time in place of the instruction's: the same after BRA and after RTS
    program(mem40, 0x6001, NOP);
    const unsigned long long bra = clocks(cpu40, mem40);
    mem40.undo();
    program(mem40, 0x4e75, NOP);
    mem40.put(SSP, 4, 0x00002345);
    check("time", "address error: RTS as BRA", clocks(cpu40, mem40), bra);
    mem40.undo();
    // BKPT: the illegal instruction exception and its acknowledge cycle
    program(mem40, 0x4afc, NOP);
    const unsigned long long illegal = clocks(cpu40, mem40);
    mem40.undo();
    program(mem40, 0x4848, NOP);
    const unsigned long long bkpt = clocks(cpu40, mem40);
    mem40.undo();
    expect("time", "BKPT takes no longer than ILLEGAL", bkpt > illegal);
}

} // namespace

int main() {
    if (!has(k040)) {
        printf("FAIL: the library was built without the MC68040\n");
        return 1;
    }
    if (!attach(cpu40, storage40) || !cpu40.setModel(k040)) {
        printf("FAIL: setModel() refused the MC68040\n");
        return 1;
    }
    mem40.widthCalls = 0;
    testOpcodeMap();
    check("opcode map", "calls of Bus::portWidth()", (unsigned)mem40.widthCalls, 0); // never (README)
    testMovec();
    testReset();
    testSetModel();
    testTraps();
    testBreakpoint();
    testRte();
    testTraceMap();
    testTraceReturn();
    testTraceExpired();
    testInterrupts();
    mem40.widthCalls = 0;
    testOperands();
    testCas();
    testMoves();
    check("operands", "calls of Bus::portWidth()", (unsigned)mem40.widthCalls, 0);
    testRunning();
    testTime();
    printf(failures ? "FAIL: m68040 model (%d failures)\n" : "PASS: m68040 model (%d failures)\n", failures);
    return failures ? 1 : 0;
}
