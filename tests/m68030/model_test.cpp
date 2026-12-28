// The MC68030 as a model (M12.1): its opcode map against the 68020's, MOVEC, CACR, reset, setModel() between all
// models, and the MMU registers (MmuRegisters). No translation, caches or PMMU instructions yet.
//
// Sources:
// - UM30: MC68030 User's Manual, third edition: 6-20, 6-21 (CACR, cache reset), 8-5 (reset), 8-9 to 8-11 (illegal
//   and unimplemented instructions, coprocessor ID 0), 8-11 (privilege violation), 9-52 to 9-59 (the MMU registers,
//   Figures 9-35 to 9-38, the consistency check of TC), 9-61 (reset and the MMU), 9-64, 9-65 (unsupported F-line
//   instructions with CpID 0), 12-4 (CALLM, RTM)
// - PRM: M68000 Family Programmer's Reference Manual, 6-23 (MOVEC codes)
// - The design on yac68k issue #16, sections 1 and 8, and the public header and README, for the choices of yac68k:
//   what reset keeps, what setModel() clears, which values setMmuRegisters() refuses, that the MMU registers are not in
//   CpuState
//
// Written without reading the core. Not compared: clocks, instruction fetches (the 68030 will fetch through its own
// caches), PMMU instructions in supervisor mode (M12.3).
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Model;
using m68k::MmuRegisters;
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

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MSP = 0x9000, MASK = 0xfffff;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }

// The CACR bits that each model keeps: EI, FI (68020, UM 4-3); also IBE, ED, FD, DBE, WA (68030, UM30 6-21). The clear
// bits CEI, CI, CED and CD read 0
const uint32_t CACR20 = 0x0003, CACR30 = 0x3313, CACR30_CLEAR = 0x0c0c;

// ---- The bus: 1 MB, mirrored, with an undo journal. Logs the data calls (function codes 1 and 5) ----

struct Call {
    char kind;
    int size;
    uint32_t addr, value;
    int fc;
    bool operator==(const Call& o) const {
        return kind == o.kind && size == o.size && addr == o.addr && value == o.value && fc == o.fc;
    }
};

class Mem : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    Call log[256];
    int count = 0;
    uint32_t jAddr[4096];
    uint8_t jOld[4096];
    int jN = 0;
    bool overflow = false;

    void set8(uint32_t a, uint8_t v) {
        a &= MASK;
        if (jN < 4096) {
            jAddr[jN] = a;
            jOld[jN++] = m[a];
        } else {
            overflow = true;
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
        overflow = false;
    }
    m68k::Cpu* cpu = nullptr;
    uint32_t failAddr = 1; // a data call at this address ends with a bus error (odd: none of the tests)
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) != 1) return;
        if (count < 256) log[count] = Call{kind, size, a, v, fc};
        count++;
        if (a == failAddr && cpu) cpu->busError(a, kind == 'w', fc);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    // CPU space (coprocessor cycles among them): counted, and nothing answers, as with the default
    int cpuCalls = 0;
    bool cpuSpaceRead(uint32_t, int, uint32_t&) override {
        cpuCalls++;
        return false;
    }
    bool cpuSpaceWrite(uint32_t, int, uint32_t) override {
        cpuCalls++;
        return false;
    }
};

// NOPs; vectors at 0 to handlers of one RTE each; what returns take from both stacks: SR or CCR $2700, an even PC,
// format 0; reset: SSP and PC
void fill(Mem& mem) {
    for (uint32_t a = 0; a <= MASK; a += 2) {
        mem.m[a] = (uint8_t)(NOP >> 8);
        mem.m[a + 1] = (uint8_t)NOP;
    }
    for (int v = 2; v < 256; v++) {
        const uint32_t h = handler(v);
        for (int i = 0; i < 4; i++) mem.m[4 * v + i] = (uint8_t)(h >> (24 - 8 * i));
        mem.m[h] = (uint8_t)(RTE >> 8);
        mem.m[h + 1] = (uint8_t)RTE;
    }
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

// The program at CODE: op, then ext (or exts) in every following word. Registers as in the 68020 tests; ISP = SSP
void start(m68k::Cpu& cpu, Mem& mem, uint16_t op, uint16_t ext, uint16_t sr, bool odd) {
    for (int i = 0; i < 8; i++) mem.put(CODE + 2 + 2 * (uint32_t)i, 2, ext);
    mem.put(CODE, 2, op);
    Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = 0x3000 + 0x100 * (uint32_t)i + (odd ? 1 : 0);
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = op;
    r.prefetch[1] = ext;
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
    mem.count = 0;
    mem.cpuCalls = 0;
}

// The step took exception v from the instruction at CODE with a format $0 frame (UM30 8-9 to 8-11): the handler, the
// frame at the ISP with the SR, the PC of the instruction and the vector offset
void checkException(const char* name, m68k::Cpu& cpu, Mem& mem, uint16_t sr, int v) {
    Registers r;
    cpu.getRegisters(r);
    if (!check(name, "PC (the handler)", r.pc, handler(v))) return;
    check(name, "SSP (8 bytes below the ISP)", r.ssp, SSP - 8);
    check(name, "stacked SR", mem.get(SSP - 8, 2), sr);
    check(name, "stacked PC (the instruction)", mem.get(SSP - 6, 4), CODE);
    check(name, "format and vector offset", mem.get(SSP - 2, 2), (unsigned long long)(4 * v));
}

// ---- The opcode map: every first word on a 68020 and a 68030, in both modes ----

Mem mem20, mem30;
m68k::Cpu cpu20(&mem20), cpu30(&mem30);

// The 68030's own rule for op, or 0 where it runs as the 68020; -1: not compared here (PMMU instructions, M12.3)
int rule030(uint16_t op, bool supervisor) {
    if (op >= 0x06c0 && op <= 0x06ff) return 4; // CALLM, RTM and the rest of the group: illegal (UM30 12-4, 8-9)
    if ((op & 0xfe00) == 0xf000) {              // coprocessor ID 0 (UM30 8-10, 9-64, 9-65)
        if (!supervisor) return 8; // the PMMU instructions are privileged, the others too in user mode
        return op >= 0xf040 ? 11 : -1; // not a 68030 MMU instruction (their first words are $F000 + EA): line F
    }
    return 0;
}

// CMP2 (or CHK2) with an addressing mode that it has
bool isCmp2(uint16_t op) {
    const int mode = op >> 3 & 7, reg = op & 7;
    return (op & 0xf9c0) == 0x00c0 && op < 0x0600 && (mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 3));
}

void testOpcodeMap() {
    if (!has(Model::M68020)) {
        printf("  (the opcode map against the 68020: not in this build)\n");
        return;
    }
    if (!cpu20.setModel(Model::M68020) || !cpu30.setModel(Model::M68030)) {
        expect("opcode map", "setModel() refused", false);
        return;
    }
    fill(mem20);
    fill(mem30);
    const uint16_t kSr[] = {0x2700, 0x0700};
    const uint16_t kExt[] = {0x3000, 0x0000};
    long compared = 0, own = 0;
    for (uint16_t sr : kSr)
        for (uint16_t ext : kExt)
            for (int odd = 0; odd < 2; odd++)
                for (unsigned o = 0; o <= 0xffff; o++) {
                    const uint16_t op = (uint16_t)o;
                    const int rule = rule030(op, (sr & 0x2000) != 0);
                    char name[96];
                    snprintf(name, sizeof name, "opcode %04x, ext %04x, SR %04x%s", op, ext, sr, odd ? ", odd An" : "");
                    start(cpu30, mem30, op, ext, sr, odd != 0);
                    cpu30.step();
                    if (rule < 0) { // PMMU instructions: only that they make no coprocessor cycle (UM30 10-4, README)
                        check(name, "CPU space calls", (unsigned long long)mem30.cpuCalls, 0);
                        if (cpu30.halted() || cpu30.stopped()) cpu30.reset();
                        mem30.undo();
                        continue;
                    }
                    if (rule) {
                        own++;
                        if (expect(name, "the 68030 halted", !cpu30.halted()))
                            checkException(name, cpu30, mem30, sr, rule);
                        // Decoded as such: no coprocessor cycle with ID 0 (UM30 8-10, 9-64; README)
                        check(name, "CPU space calls", (unsigned long long)mem30.cpuCalls, 0);
                    } else {
                        compared++;
                        start(cpu20, mem20, op, ext, sr, odd != 0);
                        cpu20.step();
                        Registers a, b;
                        cpu20.getRegisters(a);
                        cpu30.getRegisters(b);
                        // CMP2: N and V are the 68030's own (cmp2_test)
                        const bool cmp2 = isCmp2(op);
                        bool same = memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0 &&
                                    a.usp == b.usp && a.ssp == b.ssp && ((a.sr ^ b.sr) & (cmp2 ? ~0xa : ~0)) == 0 &&
                                    a.pc == b.pc &&
                                    cpu20.halted() == cpu30.halted() && cpu20.stopped() == cpu30.stopped() &&
                                    mem20.count == mem30.count;
                        for (int i = 0; same && i < mem20.count && i < 256; i++) same = mem20.log[i] == mem30.log[i];
                        ControlRegisters c20, c30;
                        cpu20.getControlRegisters(c20);
                        cpu30.getControlRegisters(c30);
                        same = same && c20.vbr == c30.vbr && c20.sfc == c30.sfc && c20.dfc == c30.dfc &&
                               c20.cacr == c30.cacr && c20.caar == c30.caar && c20.msp == c30.msp && c20.isp == c30.isp;
                        expect(name, "the 68030 differs from the 68020 (registers or data bus calls)", same);
                        if (cpu20.halted() || cpu20.stopped()) cpu20.reset();
                        mem20.undo();
                    }
                    if (cpu30.halted() || cpu30.stopped()) cpu30.reset();
                    mem30.undo();
                }
    printf("  opcode map: %ld runs as the 68020, %ld with the 68030's own exception\n", compared, own);
}

// ---- MOVEC: the codes of the 68020 (PRM 6-23, design #16 section 1), others illegal (UM30 8-9) ----

bool movecCode(uint16_t code) { return code <= 0x002 || (code >= 0x800 && code <= 0x804); }

// The eight registers of MOVEC in the order of their codes, with a value to write into each
const struct {
    const char* name;
    uint32_t write;
} kMovec[] = {{"SFC", 5}, {"DFC", 2}, {"CACR", 0x2201}, {"USP", 0x00056780}, {"VBR", 0x00023450},
              {"CAAR", 0x00fedc80}, {"MSP", 0x00067770}, {"ISP", 0x00078880}};

void testMovec() {
    if (!cpu30.setModel(Model::M68030)) return;
    fill(mem30);
    for (int dir = 0; dir < 2; dir++)
        for (uint16_t code = 0; code < 0x1000; code++) {
            char name[64];
            snprintf(name, sizeof name, "MOVEC %s code %03x", dir ? "D1,Rc" : "Rc,D1", code);
            const uint16_t op = dir ? 0x4e7b : 0x4e7a;
            start(cpu30, mem30, op, (uint16_t)(0x1000 | code), 0x2700, false);
            const int k = code < 0x800 ? code : code - 0x800 + 3; // the index in kMovec
            if (movecCode(code)) {
                // Distinct values in every control register, and in D1 one for the register written
                ControlRegisters c;
                cpu30.getControlRegisters(c);
                c.sfc = 3;
                c.dfc = 6;
                c.cacr = 0x0101; // EI, ED
                c.vbr = 0x00012340;
                c.caar = 0x00abcde0;
                c.msp = 0x00066660;
                c.isp = SSP; // M clear: the active SSP
                expect(name, "setControlRegisters()", cpu30.setControlRegisters(c));
                Registers r;
                cpu30.getRegisters(r);
                r.usp = 0x00045670;
                if (dir) r.d[1] = kMovec[k].write;
                cpu30.setRegisters(r);
            }
            cpu30.step();
            if (movecCode(code)) {
                Registers r;
                cpu30.getRegisters(r);
                check(name, "PC (the next instruction)", r.pc, CODE + 4);
                ControlRegisters c;
                cpu30.getControlRegisters(c);
                const uint32_t now[] = {c.sfc, c.dfc, c.cacr, r.usp, c.vbr, c.caar, c.msp, c.isp};
                const uint32_t before[] = {3, 6, 0x0101, 0x00045670, 0x00012340, 0x00abcde0, 0x00066660, SSP};
                if (!dir) check(name, "D1 (the register read)", r.d[1], before[k]);
                for (int i = 0; i < 8; i++)
                    check(name, kMovec[i].name, now[i], dir && i == k ? kMovec[k].write : before[i]);
                if (dir && code == 0x804) check(name, "A7 (the ISP, M clear)", r.ssp, kMovec[k].write);
            } else {
                checkException(name, cpu30, mem30, 0x2700, 4);
            }
            if (cpu30.halted()) cpu30.reset();
            mem30.undo();
        }
}

// ---- CACR: the bits each model keeps (UM30 6-20, 6-21; UM 4-3) ----

void testCacr() {
    const struct {
        Model model;
        uint32_t bits;
    } kModels[] = {{Model::M68030, CACR30}, {Model::M68020, CACR20}, {Model::M68EC020, CACR20}};
    for (const auto& k : kModels) {
        if (!has(k.model)) continue;
        m68k::Cpu& cpu = cpu30;
        if (!cpu.setModel(k.model)) continue;
        fill(mem30);
        const char* name = k.model == Model::M68030 ? "CACR, 68030" : "CACR, 68020";
        // MOVEC D1,CACR with all bits set, then MOVEC CACR,D2: the reserved and clear bits read 0
        const uint16_t code[] = {0x4e7b, 0x1002, 0x4e7a, 0x2002};
        for (int i = 0; i < 4; i++) mem30.put(CODE + 2 * (uint32_t)i, 2, code[i]);
        start(cpu, mem30, code[0], code[1], 0x2700, false);
        for (int i = 0; i < 4; i++) mem30.put(CODE + 2 * (uint32_t)i, 2, code[i]);
        Registers r;
        cpu.getRegisters(r);
        r.d[1] = 0xffffffff;
        r.d[2] = 0x5555aaaa;
        cpu.setRegisters(r);
        cpu.step();
        cpu.step();
        cpu.getRegisters(r);
        check(name, "PC", r.pc, CODE + 8);
        check(name, "MOVEC CACR,D2 after all bits written", r.d[2], k.bits);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        check(name, "getControlRegisters() CACR", c.cacr, k.bits);
        // Each bit on its own through MOVEC: a kept bit reads back, a clear or reserved bit reads 0
        for (int b = 0; b < 16; b++) {
            start(cpu, mem30, code[0], code[1], 0x2700, false);
            for (int i = 0; i < 4; i++) mem30.put(CODE + 2 * (uint32_t)i, 2, code[i]);
            cpu.getRegisters(r);
            r.d[1] = 1u << b;
            r.d[2] = 0x5555aaaa;
            cpu.setRegisters(r);
            cpu.step();
            cpu.step();
            cpu.getRegisters(r);
            check(name, "MOVEC CACR,D2 after one bit written", r.d[2], k.bits & (1u << b));
        }
        mem30.undo();
        // setControlRegisters(): the bits are kept, the clear bits read 0 (m68k.h ControlRegisters)
        c.cacr = 0;
        expect(name, "setControlRegisters() CACR 0", cpu.setControlRegisters(c));
        cpu.getControlRegisters(c);
        check(name, "CACR 0 read back", c.cacr, 0);
        c.cacr = k.bits | (k.model == Model::M68030 ? CACR30_CLEAR : 0x000c);
        expect(name, "setControlRegisters() with the clear bits", cpu.setControlRegisters(c));
        cpu.getControlRegisters(c);
        check(name, "CACR read back", c.cacr, k.bits);
        // Each kept bit on its own
        for (int b = 0; b < 32; b++) {
            if (!(k.bits >> b & 1)) continue;
            c.cacr = 1u << b;
            expect(name, "setControlRegisters() refused a kept bit", cpu.setControlRegisters(c));
            cpu.getControlRegisters(c);
            check(name, "one kept bit read back", c.cacr, 1u << b);
        }
    }
}

// ---- Reset (UM30 8-5, 6-20, 9-61; design #16 section 1 for what is kept) ----

// Values that setMmuRegisters() accepts: TC with E, SRE, FCL, PS 12, IS 0, TIA 10, TIB 10 (32 bits, UM30 9-54); root
// pointers with DT 2 (UM30 9-53); TT0, TT1 enabled with every field used; MMUSR with all its bits
MmuRegisters validMmu() {
    MmuRegisters m;
    m.tc = 0x83c0aa00;
    m.crp = (0x7fffULL << 48) | (2ULL << 32) | 0x00012340;
    m.srp = (0x8000ULL << 48) | (3ULL << 32) | 0x00045670;
    m.tt0 = 0x40ff8752;
    m.tt1 = 0x12038361;
    m.mmusr = 0xee47;
    return m;
}

// Other values that it accepts, each register different from validMmu(): TC PS 12 IS 8 TIA 8 TIB 4; CRP DT 3; SRP
// DT 1 (a page descriptor); TT0 without CI, R/W, RWM; TT1 with base $7F; MMUSR N 1
MmuRegisters otherMmu() {
    MmuRegisters m;
    m.tc = 0x80c88400;
    m.crp = (0x0123ULL << 48) | (3ULL << 32) | 0x00abc000;
    m.srp = (0x7fffULL << 48) | (1ULL << 32) | 0x00100000;
    m.tt0 = 0x01ff8000;
    m.tt1 = 0x7f008107;
    m.mmusr = 0x0001;
    return m;
}

bool sameMmu(const MmuRegisters& a, const MmuRegisters& b) {
    return a.tc == b.tc && a.crp == b.crp && a.srp == b.srp && a.tt0 == b.tt0 && a.tt1 == b.tt1 && a.mmusr == b.mmusr;
}

bool zeroMmu(const MmuRegisters& a) { return sameMmu(a, MmuRegisters()); }

MmuRegisters mmuOf(const m68k::Cpu& cpu) {
    MmuRegisters m;
    m.tc = m.tt0 = m.tt1 = 0x5a5a5a5a; // overwritten
    m.crp = m.srp = 0x5a5a5a5a5a5a5a5aULL;
    m.mmusr = 0x5a5a;
    cpu.getMmuRegisters(m);
    return m;
}

void testReset() {
    const char* name = "reset, 68030";
    m68k::Cpu& cpu = cpu30;
    if (!cpu.setModel(Model::M68030)) return;
    fill(mem30);
    Registers r;
    cpu.getRegisters(r);
    r.sr = 0xd21f; // T1 T0 M, mask 2
    r.usp = 0x1234;
    cpu.setRegisters(r);
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0x5000;
    c.sfc = 3;
    c.dfc = 6;
    c.cacr = CACR30;
    c.caar = 0xabcd;
    c.msp = 0x6000;
    c.isp = 0x6800;
    expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
    const MmuRegisters v = validMmu();
    expect(name, "setMmuRegisters()", cpu.setMmuRegisters(v));
    cpu.reset();
    cpu.getRegisters(r);
    cpu.getControlRegisters(c);
    check(name, "SR T1 T0 S M I2-I0", r.sr & 0xf700, 0x2700);
    check(name, "PC (vector 1)", r.pc, CODE);
    check(name, "ISP (vector 0)", r.ssp, SSP);
    check(name, "VBR", c.vbr, 0);
    check(name, "CACR: E, F, burst enable and WA cleared", c.cacr, 0);
    // Kept, as on the 68020 (design #16 section 1, the choice of #33): SFC, DFC, CAAR, MSP, USP
    check(name, "SFC kept", c.sfc, 3);
    check(name, "DFC kept", c.dfc, 6);
    check(name, "CAAR kept", c.caar, 0xabcd);
    check(name, "MSP kept", c.msp, 0x6000);
    check(name, "USP kept", r.usp, 0x1234);
    // The MMU: E of TC, TT0 and TT1 cleared (UM30 8-5, 9-55, 9-57); the rest kept (README)
    const MmuRegisters m = mmuOf(cpu);
    check(name, "TC: E cleared, the rest kept", m.tc, v.tc & 0x7fffffff);
    check(name, "TT0: E cleared, the rest kept", m.tt0, v.tt0 & ~0x8000u);
    check(name, "TT1: E cleared, the rest kept", m.tt1, v.tt1 & ~0x8000u);
    check(name, "CRP kept", m.crp, v.crp);
    check(name, "SRP kept", m.srp, v.srp);
    check(name, "MMUSR kept", m.mmusr, v.mmusr);
}

// ---- setModel() between all pairs (m68k.h setModel(); design #16 section 8) ----

int rank(Model m) { // 0: 68000, 1: 68010, 2: 68020 family and 68030
    return m == Model::M68000 ? 0 : m == Model::M68010 ? 1 : 2;
}
uint32_t cacrBits(Model m) { return m == Model::M68030 ? CACR30 : rank(m) == 2 ? CACR20 : 0; }

void testSetModel() {
    const Model kModels[] = {Model::M68000, Model::M68010, Model::M68020, Model::M68EC020, Model::M68030};
    const char* kNames[] = {"68000", "68010", "68020", "68EC020", "68030"};
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++) {
            const Model from = kModels[i], to = kModels[j];
            if (!has(from) || !has(to)) continue;
            char name[64];
            snprintf(name, sizeof name, "setModel() %s to %s", kNames[i], kNames[j]);
            static Mem mem;
            m68k::Cpu cpu(&mem);
            if (!expect(name, "setModel(from)", cpu.setModel(from))) continue;
            Registers r;
            cpu.getRegisters(r);
            for (int n = 0; n < 8; n++) r.d[n] = 0x11111111u * (uint32_t)n;
            for (int n = 0; n < 7; n++) r.a[n] = 0x01000100u * (uint32_t)n;
            r.usp = 0x7700;
            r.ssp = 0x8800;
            r.pc = 0x123456;
            r.sr = (uint16_t)(rank(from) == 2 ? 0x7713 : 0x2713); // T0 and M where the model has them
            cpu.setRegisters(r);
            ControlRegisters c;
            cpu.getControlRegisters(c);
            if (rank(from) >= 1) {
                c.vbr = 0x4400;
                c.sfc = 2;
                c.dfc = 5;
            }
            if (rank(from) == 2) {
                c.cacr = cacrBits(from);
                c.caar = 0x5500;
                c.msp = 0x8800; // M is set: the active SSP
                c.isp = 0x6600;
            }
            if (rank(from) >= 1) expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
            if (from == Model::M68030) expect(name, "setMmuRegisters()", cpu.setMmuRegisters(validMmu()));
            cpu.setCycles(12345);
            if (!expect(name, "setModel(to) refused", cpu.setModel(to))) continue;
            check(name, "model()", (unsigned long long)cpu.model(), (unsigned long long)to);
            Registers t;
            cpu.getRegisters(t);
            expect(name, "D0-D7, A0-A6 kept", memcmp(r.d, t.d, sizeof r.d) == 0 && memcmp(r.a, t.a, sizeof r.a) == 0);
            check(name, "USP kept", t.usp, r.usp);
            check(name, "A7 (the active SSP) kept", t.ssp, r.ssp);
            check(name, "PC kept", t.pc, r.pc);
            check(name, "cycle counter kept", cpu.cycles(), 12345);
            const bool both020 = rank(from) == 2 && rank(to) == 2;
            check(name, "SR: T0 and M kept between models that have them, else cleared", t.sr,
                  both020 ? r.sr : (uint16_t)(r.sr & 0x2713));
            ControlRegisters u;
            cpu.getControlRegisters(u);
            const bool vbrBoth = rank(from) >= 1 && rank(to) >= 1;
            check(name, "VBR", u.vbr, vbrBoth ? 0x4400 : 0);
            check(name, "SFC", u.sfc, vbrBoth ? 2 : 0);
            check(name, "DFC", u.dfc, vbrBoth ? 5 : 0);
            // CACR: only the bits of the new model, those it shares with the old one kept
            check(name, "CACR", u.cacr, both020 ? (cacrBits(from) & cacrBits(to)) : 0);
            check(name, "CAAR", u.caar, both020 ? 0x5500 : 0);
            if (both020) {
                check(name, "ISP (not selected by M)", u.isp, 0x6600);
                check(name, "MSP (selected by M)", u.msp, 0x8800);
            } else if (rank(to) == 2) {
                check(name, "ISP (M clear: A7)", u.isp, r.ssp);
            } else {
                check(name, "ISP (a model without it)", u.isp, 0);
                check(name, "MSP (a model without it)", u.msp, 0);
            }
            // The MMU registers: cleared by a change of model (m68k.h); 0 on a model without them
            if (from != to) expect(name, "MMU registers not 0 after the change", zeroMmu(mmuOf(cpu)));
            // Not a change: the 68030 keeps them
            if (from == to && to == Model::M68030)
                expect(name, "MMU registers not kept", sameMmu(mmuOf(cpu), validMmu()));
            // Back to the 68030: still 0 (not kept out of sight)
            if (from == Model::M68030 && to != from) {
                expect(name, "setModel() back to the 68030", cpu.setModel(Model::M68030));
                expect(name, "MMU registers not 0 back on the 68030", zeroMmu(mmuOf(cpu)));
                expect(name, "setModel() to again", cpu.setModel(to));
            }
            // The state is one that loadState() takes again
            static CpuState st;
            cpu.saveState(st);
            static Mem mem2;
            m68k::Cpu other(&mem2);
            expect(name, "loadState() of the state saved after setModel()", other.loadState(st));
        }
}

// ---- setMmuRegisters() (m68k.h; UM30 9-52 to 9-59) ----

// One value to refuse: one register of validMmu() changed to a value to refuse, every other register changed to the
// valid one of otherMmu(), which must not be kept either
struct Refusal {
    char what[64];
    MmuRegisters m;
};

int refusals(Refusal* out) {
    const MmuRegisters v = validMmu();
    int n = 0;
    auto add = [&](const char* what, int bit) -> MmuRegisters& {
        if (bit >= 0) snprintf(out[n].what, sizeof out[n].what, "%s %d", what, bit);
        else snprintf(out[n].what, sizeof out[n].what, "%s", what);
        out[n].m = v;
        return out[n++].m;
    };
    // Bits that the manual shows as 0 (UM30 Figures 9-35 to 9-38)
    for (int b = 26; b <= 30; b++) add("TC bit", b).tc |= 1u << b;
    for (int b = 34; b <= 47; b++) add("CRP bit", b).crp |= 1ULL << b;
    for (int b = 34; b <= 47; b++) add("SRP bit", b).srp |= 1ULL << b;
    const int ttZero[] = {3, 7, 11, 12, 13, 14};
    for (int b : ttZero) add("TT0 bit", b).tt0 |= 1u << b;
    for (int b : ttZero) {
        MmuRegisters& m = add("TT1 bit", b);
        m.tt1 = v.tt1 | 1u << b;
    }
    const int srZero[] = {3, 4, 5, 7, 8, 12};
    for (int b : srZero) add("MMUSR bit", b).mmusr |= (uint16_t)(1u << b);
    // TC with E set that fails the consistency check (UM30 9-54, 9-56)
    add("TC: PS 7, sum 32", -1).tc = 0x8071cc00;    // PS 7 IS 1 TIA 12 TIB 12
    add("TC: sum 31", -1).tc = 0x80c0a900;          // PS 12 TIA 10 TIB 9
    add("TC: sum 33", -1).tc = 0x80c0ab00;          // PS 12 TIA 10 TIB 11
    add("TC: sum 22 to the first 0", -1).tc = 0x80c0a0a0; // PS 12 TIA 10 TIB 0 TIC 10 (32 with TIC)
    // Root pointers with DT 0 (UM30 9-53)
    add("CRP: DT 0", -1).crp = v.crp & ~(3ULL << 32);
    add("SRP: DT 0", -1).srp = v.srp & ~(3ULL << 32);
    // The other registers: valid changes
    const MmuRegisters o = otherMmu();
    for (int i = 0; i < n; i++) {
        MmuRegisters& m = out[i].m;
        if (m.tc == v.tc) m.tc = o.tc;
        if (m.crp == v.crp) m.crp = o.crp;
        if (m.srp == v.srp) m.srp = o.srp;
        if (m.tt0 == v.tt0) m.tt0 = o.tt0;
        if (m.tt1 == v.tt1) m.tt1 = o.tt1;
        if (m.mmusr == v.mmusr) m.mmusr = o.mmusr;
    }
    return n;
}

void testMmuRegisters() {
    // Models without a PMMU: refused, and 0
    const Model kOthers[] = {Model::M68000, Model::M68010, Model::M68020, Model::M68EC020};
    for (Model mo : kOthers) {
        if (!has(mo)) continue;
        static Mem mem;
        m68k::Cpu cpu(&mem);
        if (!cpu.setModel(mo)) continue;
        const char* name = "setMmuRegisters() on a model without a PMMU";
        expect(name, "accepted 0", !cpu.setMmuRegisters(MmuRegisters()));
        expect(name, "accepted valid values", !cpu.setMmuRegisters(validMmu()));
        expect(name, "getMmuRegisters() not 0", zeroMmu(mmuOf(cpu)));
    }
    static Mem mem;
    m68k::Cpu cpu(&mem);
    if (!cpu.setModel(Model::M68030)) return;
    {
        const char* name = "MMU registers after setModel()";
        expect(name, "not 0", zeroMmu(mmuOf(cpu)));
        // The values after the change (DT 0) written back: a register that keeps its value is not checked
        expect(name, "the values read refused", cpu.setMmuRegisters(mmuOf(cpu)));
        MmuRegisters m = mmuOf(cpu);
        m.tt0 = 0x40ff8752;
        expect(name, "TT0 changed alone (CRP and SRP with DT 0) refused", cpu.setMmuRegisters(m));
        check(name, "TT0", mmuOf(cpu).tt0, 0x40ff8752);
        m.crp = (0x7fffULL << 48) | (1ULL << 32) | 0x10000; // DT 1: a page descriptor (UM30 9-53)
        expect(name, "CRP with DT 1 refused", cpu.setMmuRegisters(m));
        check(name, "CRP", mmuOf(cpu).crp, m.crp);
        // TC with E clear: no consistency check (UM30 9-54)
        m.tc = 0x00c0a900;
        expect(name, "TC with E clear and sum 31 refused", cpu.setMmuRegisters(m));
        check(name, "TC", mmuOf(cpu).tc, m.tc);
    }
    {
        const char* name = "MMU registers, valid values";
        const MmuRegisters v = validMmu();
        if (expect(name, "refused", cpu.setMmuRegisters(v)))
            expect(name, "not read back", sameMmu(mmuOf(cpu), v));
        // Bits 3-0 of the root pointers are ignored (UM30 9-53)
        MmuRegisters m = v;
        m.crp |= 0xf;
        m.srp |= 0x5;
        expect(name, "root pointers with bits 3-0 set refused", cpu.setMmuRegisters(m));
        expect(name, "root pointers with bits 3-0 set: not read back without them", sameMmu(mmuOf(cpu), v));
        // TIx after the first 0 field do not count (UM30 9-54)
        m = v;
        m.tc = 0x80c0aa07; // PS 12 TIA 10 TIB 10 TIC 0 TID 7
        expect(name, "TC with TID after TIC = 0 refused", cpu.setMmuRegisters(m));
        check(name, "TC", mmuOf(cpu).tc, m.tc);
        m.tc = 0x80c88400; // PS 12 IS 8 TIA 8 TIB 4 (IS counts)
        expect(name, "TC with IS refused", cpu.setMmuRegisters(m));
        expect(name, "the other valid values", cpu.setMmuRegisters(otherMmu()));
        expect(name, "the other valid values: not read back", sameMmu(mmuOf(cpu), otherMmu()));
        expect(name, "back to the valid values", cpu.setMmuRegisters(v));
    }
    // Each refusal on its own: false, and nothing changed (also the valid change of TT1 in the same call)
    static Refusal list[128];
    const int n = refusals(list);
    for (int i = 0; i < n; i++) {
        char name[96];
        snprintf(name, sizeof name, "setMmuRegisters(), %s", list[i].what);
        const MmuRegisters before = mmuOf(cpu);
        expect(name, "accepted", !cpu.setMmuRegisters(list[i].m));
        expect(name, "a refused call changed the registers", sameMmu(mmuOf(cpu), before));
    }
}

// ---- The MMU registers and the saved state (README: not part of CpuState) ----

void testMmuState() {
    static Mem memA, memB, memC;
    m68k::Cpu a(&memA), b(&memB), c(&memC);
    if (!a.setModel(Model::M68030) || !b.setModel(Model::M68030)) return;
    const char* name = "MMU registers and loadState()";
    const MmuRegisters v = validMmu();
    const MmuRegisters w = otherMmu(); // all six registers differ
    expect(name, "setMmuRegisters() a", a.setMmuRegisters(v));
    expect(name, "setMmuRegisters() b", b.setMmuRegisters(w));
    static CpuState st;
    a.saveState(st);
    expect(name, "loadState() into a 68030", b.loadState(st));
    expect(name, "a 68030 keeps its own MMU registers", sameMmu(mmuOf(b), w));
    expect(name, "loadState() into itself", a.loadState(st));
    st.version = 5; // 1.1.0, which had no 68030
    expect(name, "a version 5 state of a 68030 is refused", !a.loadState(st));
    st.version = m68k::CpuState::VERSION;
    expect(name, "into itself: kept", sameMmu(mmuOf(a), v));
    if (expect(name, "loadState() into a 68000", c.loadState(st))) {
        check(name, "model after loadState()", (unsigned long long)c.model(), (unsigned long long)Model::M68030);
        expect(name, "another model's Cpu: MMU registers not 0", zeroMmu(mmuOf(c)));
    }
}

// ---- Running a 68030: run(), a bus error, 32 address bits (README: as the 68020) ----

void testRunning() {
    static Mem mem;
    m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    if (!cpu.setModel(Model::M68030)) return;
    fill(mem);
    // MOVE.L $01000010,D0: the address is not cut to 24 bits (the bus mask is 1 MB here, the call has all bits)
    {
        const char* name = "68030: an address above 16 MB";
        start(cpu, mem, 0x2039, 0x0100, 0x2700, false);
        mem.put(CODE + 4, 2, 0x0010);
        cpu.step();
        if (check(name, "data calls", (unsigned long long)mem.count, 1))
            check(name, "address", mem.log[0].addr, 0x01000010);
        mem.undo();
    }
    // A bus error on a data read: the bus error exception (vector 2)
    {
        const char* name = "68030: a bus error";
        start(cpu, mem, 0x2010, NOP, 0x2700, false); // MOVE.L (A0),D0, A0 = $3000
        mem.failAddr = 0x3000;
        cpu.step();
        mem.failAddr = 1;
        Registers r;
        cpu.getRegisters(r);
        expect(name, "halted", !cpu.halted());
        check(name, "PC (the bus error handler)", r.pc, handler(2));
        if (cpu.halted()) cpu.reset();
        mem.undo();
    }
    // run(): NOPs until the cycles have passed
    {
        const char* name = "68030: run()";
        start(cpu, mem, NOP, NOP, 0x2700, false);
        const int64_t used = cpu.run(40);
        expect(name, "cycles used", used >= 40);
        Registers r;
        cpu.getRegisters(r);
        expect(name, "PC did not advance", r.pc > CODE && r.pc < CODE + 0x100);
        mem.undo();
    }
    // loadState() checks CACR by model (m68k.h CpuState): the 68030's bits on the 68030 only, no clear bit
    {
        const char* name = "68030: loadState() and CACR";
        start(cpu, mem, NOP, NOP, 0x2700, false);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = CACR30;
        expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
        static CpuState st;
        cpu.saveState(st);
        static Mem m2;
        m68k::Cpu other(&m2);
        expect(name, "the 68030's state refused", other.loadState(st));
        CpuState bad = st;
        bad.cacr = CACR30 | 0x0008; // CI, which reads 0
        expect(name, "a clear bit accepted", !other.loadState(bad));
        bad.cacr = CACR30 | 0x4000; // reserved
        expect(name, "a reserved bit accepted", !other.loadState(bad));
        if (has(Model::M68020)) {
            bad = st;
            bad.model = Model::M68020;
            expect(name, "the 68030's CACR bits accepted on a 68020", !other.loadState(bad));
            bad.cacr = CACR20;
            expect(name, "a 68020 state with its CACR bits refused", other.loadState(bad));
        }
        mem.undo();
    }
}

// ---- setModel() while a coprocessor instruction waits (README: a change of model runs it again from its start; the
// 68030 has no coprocessor 0) ----

void testModelChangeInDialog();

// ---- The 68030 and the 68020's cache functions (README: CDIS works) ----

void testNoCache() {
    static Mem mem;
    m68k::Cpu cpu(&mem);
    if (!cpu.setModel(Model::M68030)) return;
    const char* name = "68030 cache functions";
    // CDIS disables the on-chip caches of the 68030 too (UM30 5-10, 6-3)
    expect(name, "setCacheDisabled() refused", cpu.setCacheDisabled(true));
    expect(name, "setCacheDisabled(false) refused", cpu.setCacheDisabled(false));
    static m68k::CacheState cs;
    memset(&cs, 0, sizeof cs);
    expect(name, "saveCacheState() accepted", !cpu.saveCacheState(cs));
    cs.version = m68k::CacheState::VERSION;
    cs.model = Model::M68030;
    expect(name, "loadCacheState() accepted", !cpu.loadCacheState(cs));
}

// ---- A coprocessor dialog of ID 0 is refused: frame $9 in RTE, copState in loadState() (README, the 68030) ----

// Memory and coprocessor 1, which answers each read of its response register with the next queued primitive. An
// interrupt acknowledge drops the request
class CopBus : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    m68k::Cpu* cpu = nullptr;
    uint16_t responses[8];
    int nResponses = 0, nextResponse = 0;
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) m[(a + (uint32_t)i) & MASK] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    uint8_t read8(uint32_t a, int) override { return (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)get(a, 2); }
    uint32_t read32(uint32_t a, int) override { return get(a, 4); }
    void write8(uint32_t a, uint8_t v, int) override { put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { put(a, 4, v); }
    int interruptAck(int) override {
        cpu->setIPL(0);
        return -1;
    }
    // CPU space type 2, coprocessor 1 (UM30 10-4: A19-A16 = 2, A15-A13 the ID, A4-A0 the register)
    int present = 1 << 1; // the coprocessor IDs that answer
    int calls = 0;        // CPU space calls
    bool mine(uint32_t a) const { return a >> 16 == 2 && (present >> (a >> 13 & 7) & 1); }
    bool cpuSpaceRead(uint32_t a, int, uint32_t& value) override {
        calls++;
        if (!mine(a)) return false;
        value = (a & 0x1f) == 0 && nextResponse < nResponses ? responses[nextResponse++] : 0;
        return true;
    }
    int commands = 0;      // writes of the command register ($0A, UM30 10-4)
    uint32_t lastCommand = 0;
    bool cpuSpaceWrite(uint32_t a, int, uint32_t v) override {
        calls++;
        if (mine(a) && (a & 0x1f) == 0x0a) {
            commands++;
            lastCommand = v;
        }
        return mine(a);
    }
};

void testCpId0Dialog() {
    static CopBus bus;
    m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    if (!cpu.setModel(Model::M68030)) return;
    // cpGEN of coprocessor 1 ($F200, command $1234); the response "busy, interrupts allowed" ($8900: null, CA, IA)
    // makes it wait between two steps (README "MC68020")
    bus.present = 1 << 1;
    for (int variant = 0; variant < 3; variant++) {
        const char* name = variant == 0   ? "frame $9 of coprocessor 1, RTE"
                           : variant == 1 ? "frame $9 with the operation word of coprocessor 0, RTE"
                                          : "saved state of a dialog, coprocessor 1 and 0";
        for (uint32_t a = 0; a <= MASK; a += 2) bus.put(a, 2, NOP);
        for (int v = 2; v < 256; v++) {
            bus.put(4 * (uint32_t)v, 4, handler(v));
            bus.put(handler(v), 2, RTE);
        }
        bus.put(CODE, 2, 0xf200);
        bus.put(CODE + 2, 2, 0x1234);
        bus.responses[0] = 0x8900; // busy
        bus.responses[1] = 0x0802; // done (null, PF)
        bus.nResponses = 2;
        bus.nextResponse = 0;
        bus.commands = 0;
        Registers r;
        memset(&r, 0, sizeof r);
        r.ssp = SSP;
        r.usp = USP;
        r.sr = 0x2000;
        r.pc = CODE;
        r.prefetch[0] = 0xf200;
        r.prefetch[1] = 0x1234;
        cpu.setRegisters(r);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        c.vbr = 0;
        c.isp = SSP;
        expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
        cpu.setRegisters(r);
        cpu.setIPL(0);
        cpu.step(); // waits
        check(name, "command writes (the command $1234 once)", (unsigned long long)bus.commands, 1);
        check(name, "the command written", bus.lastCommand, 0x1234);
        if (variant == 2) {
            static CpuState st;
            cpu.saveState(st);
            if (!check(name, "copState (waiting)", st.copState, 1)) continue;
            static Mem m2;
            m68k::Cpu other(&m2);
            expect(name, "loadState() of coprocessor 1's dialog refused", other.loadState(st));
            // The same state with the operation word of coprocessor 0. The saved IRD is the operation word here as
            // well, and both change, so that only the coprocessor ID differs from a state that is accepted
            if (!check(name, "IRD (the operation word)", st.ird, st.copOp)) continue;
            st.copOp = (uint16_t)(st.copOp & ~0x0e00); // coprocessor 0
            st.ird = st.copOp;
            expect(name, "loadState() of coprocessor 0's dialog accepted", !other.loadState(st));
            st.copOp = st.ird = (uint16_t)(st.copOp | 0x0200); // coprocessor 1 again: accepted
            expect(name, "loadState() of coprocessor 1's dialog refused after the change", other.loadState(st));
            continue;
        }
        cpu.setIPL(3);
        cpu.step(); // the interrupt, with frame $9 (UM30 8-27: mid-instruction)
        cpu.getRegisters(r);
        if (!check(name, "PC (the interrupt handler)", r.pc, handler(27))) continue;
        const uint32_t f = r.ssp;
        check(name, "format $9", bus.get(f + 6, 2), 0x9000 | 27 * 4);
        check(name, "operation word in the frame", bus.get(f + 0x0e, 2), 0xf200);
        if (variant == 1) bus.put(f + 0x0e, 2, 0xf000);
        bus.calls = 0;
        cpu.step(); // RTE
        cpu.getRegisters(r);
        if (variant == 0) {
            // Back in the dialog: the response is read again (UM30 10.4: the dialog goes on, the command is not
            // written again), in the RTE or in the next step (not compared)
            for (int i = 0; i < 2 && r.pc == CODE; i++) {
                cpu.step();
                cpu.getRegisters(r);
            }
            check(name, "responses read", (unsigned long long)bus.nextResponse, 2);
            check(name, "command writes (not written again after RTE)", (unsigned long long)bus.commands, 1);
            check(name, "PC (the instruction done)", r.pc, CODE + 4);
            check(name, "SSP", r.ssp, SSP);
        } else {
            check(name, "PC (the format error)", r.pc, handler(14));
            check(name, "CPU space calls in the RTE (issue #16, 1)", (unsigned long long)bus.calls, 0);
            check(name, "format error: vector offset", bus.get(r.ssp + 6, 2), 14 * 4);
        }
    }
}

// A 68020 whose cpGEN waits for coprocessor 1 or 0, changed to a 68030
void testModelChangeInDialog() {
    if (!has(Model::M68020)) return;
    static CopBus bus;
    m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    for (int id = 1; id >= 0; id--) {
        const char* name = id ? "setModel() to the 68030 while coprocessor 1 is busy"
                              : "setModel() to the 68030 while coprocessor 0 is busy";
        if (!cpu.setModel(Model::M68020)) return;
        bus.present = 1 << id;
        for (uint32_t a = 0; a <= MASK; a += 2) bus.put(a, 2, NOP);
        for (int v = 2; v < 256; v++) {
            bus.put(4 * (uint32_t)v, 4, handler(v));
            bus.put(handler(v), 2, RTE);
        }
        const uint16_t op = (uint16_t)(0xf000 | id << 9);
        bus.put(CODE, 2, op);
        bus.put(CODE + 2, 2, 0x1234);
        bus.responses[0] = 0x8900; // busy
        bus.responses[1] = 0x0802; // done
        bus.nResponses = 2;
        bus.nextResponse = 0;
        bus.commands = 0;
        Registers r;
        memset(&r, 0, sizeof r);
        r.ssp = SSP;
        r.usp = USP;
        r.sr = 0x2700;
        r.pc = CODE;
        r.prefetch[0] = op;
        r.prefetch[1] = 0x1234;
        cpu.setRegisters(r);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        c.vbr = 0;
        c.isp = SSP;
        expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
        cpu.setRegisters(r);
        cpu.step();
        static CpuState st;
        cpu.saveState(st);
        if (!check(name, "copState on the 68020 (waiting)", st.copState, 1)) continue;
        check(name, "command writes on the 68020", (unsigned long long)bus.commands, 1);
        bus.calls = 0;
        if (!expect(name, "setModel() refused", cpu.setModel(Model::M68030))) continue;
        if (!id) check(name, "CPU space calls in setModel() (issue #16, 1)", (unsigned long long)bus.calls, 0);
        bus.calls = 0;
        cpu.saveState(st);
        if (id) {
            // Run again from its start (README, coprocessor interface): the command written again, then "done"
            cpu.step();
            cpu.getRegisters(r);
            check(name, "command writes (written again after the change)", (unsigned long long)bus.commands, 2);
            check(name, "the command written again", bus.lastCommand, 0x1234);
            check(name, "PC (done)", r.pc, CODE + 4);
        } else {
            check(name, "copState (given up)", st.copState, 0);
            cpu.step();
            check(name, "CPU space calls after the change", (unsigned long long)bus.calls, 0);
        }
        if (cpu.halted()) cpu.reset();
    }
}

} // namespace

// The overlap after a write (CpuState::overlap) is part of a 68030 state. On the 68020 it is 1 clock after a write; on
// the 68030 it is the tail of the instruction: MOVE Rn,(An) has tail 1 (UM30 11-37), and its write, asynchronous (the
// default bus class: 3 clocks, UM30 7-28), adds its wait state to it (UM30 11-19 rule 3a). A change of model ends it
void testTime() {
    const char* name = "68030: the overlap";
    // MOVEQ #5,D0; MOVE.L D0,(A1); ADD.L D1,D0; SWAP D0; NOP; BRA to the start
    static const uint16_t loop[] = {0x7005, 0x2280, 0xd081, 0x4840, NOP, 0x60f4};
    static Mem mem;
    for (int k = 0; k < 2; k++) {
        const Model model = k ? Model::M68030 : Model::M68020;
        if (!has(model)) continue;
        fill(mem);
        m68k::Cpu cpu(&mem), other(&mem);
        if (!expect(name, "setModel()", cpu.setModel(model))) return;
        start(cpu, mem, loop[0], loop[1], 0x2700, false);
        for (int i = 0; i < 6; i++) mem.put(CODE + 2 * (uint32_t)i, 2, loop[i]);
        for (int i = 0; i < 6 * 20 + 2; i++) cpu.step(); // the last one is the write
        CpuState st, again;
        cpu.saveState(st);
        const unsigned overlap = k ? 2 : 1;
        check(name, "overlap after the write", st.overlap, overlap);
        if (expect(name, "loadState() with an overlap", other.loadState(st))) {
            other.saveState(again);
            check(name, "overlap after loadState()", again.overlap, overlap);
            other.step();
            cpu.step();
            check(name, "clocks after loadState()", (unsigned long long)other.cycles(),
                  (unsigned long long)cpu.cycles());
            expect(name, "loadState()", cpu.loadState(st));
        }
        if (has(Model::M68020) && has(Model::M68030)) {
            expect(name, "setModel()", cpu.setModel(k ? Model::M68020 : Model::M68030));
            cpu.saveState(again);
            check(name, "overlap after a change of model", again.overlap, 0);
        }
    }
}

// The loop of testTime() from the instruction cache (UM30 11-37 to 11-49; equation 11-2 with the tail of the
// instruction before): MOVEQ 2; MOVE.L D0,(A1) 3, with the wait state of its asynchronous write (UM30 7-28, 11-19);
// ADD.L D1,D0 2 - min(head 2, tail 1 + 1); SWAP 4; NOP 2; BRA 6. 18 clocks
void testLoopClocks() {
    const char* name = "68030: a loop from the instruction cache";
    static const uint16_t loop[] = {0x7005, 0x2280, 0xd081, 0x4840, NOP, 0x60f4};
    static Mem mem;
    fill(mem);
    m68k::Cpu cpu(&mem);
    if (!expect(name, "setModel()", cpu.setModel(Model::M68030))) return;
    start(cpu, mem, loop[0], loop[1], 0x2700, false);
    for (int i = 0; i < 6; i++) mem.put(CODE + 2 * (uint32_t)i, 2, loop[i]);
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = 1; // EI
    expect(name, "setControlRegisters()", cpu.setControlRegisters(c));
    for (int i = 0; i < 12; i++) cpu.step(); // two passes: the second from the cache
    const unsigned long long before = (unsigned long long)cpu.cycles();
    for (int i = 0; i < 6; i++) cpu.step();
    check(name, "clocks of a pass", (unsigned long long)cpu.cycles() - before, 18);
}

int main() {
    if (!m68k::Cpu::modelAvailable(Model::M68030)) {
        printf("FAIL: the library was built without the MC68030\n");
        return 1;
    }
    mem20.count = mem30.count = 0;
    testOpcodeMap();
    testMovec();
    testCacr();
    testReset();
    testSetModel();
    testMmuRegisters();
    testMmuState();
    testNoCache();
    testCpId0Dialog();
    testRunning();
    testTime();
    testLoopClocks();
    testModelChangeInDialog();
    printf(failures ? "FAIL: m68030 model (%d failures)\n" : "PASS: m68030 model (%d failures)\n", failures);
    return failures ? 1 : 0;
}
