// (An)+ and -(An) at the 16 MB and 0 boundaries of a 24-bit address bus: the MC68000, MC68010 and MC68EC020 have 32-bit
// address registers and put A23-A0 on the bus (68000 UM 2-1 / 3-1, MC68020 UM 1-1 for the 68EC020). An instruction
// whose operand starts or ends across $00FFFFFF / $01000000 or $FFFFFFFF / $00000000 has to leave the address register
// with its full 32-bit value, and its bytes have to be those at A23-A0 of each byte's 32-bit address.
//
// Each case: MOVE.B / .W / .L with (An)+ or -(An), read and write, and MOVEM.W / .L of four data registers, with A0
// and with A7 (supervisor mode, so the SSP), at addresses around the boundaries. The expectations are computed here
// from the address arithmetic, not taken from another run. On the 68010 and the 68EC020 each data bus cycle is also
// made to fail once in turn (Cpu::busError()): the handler is RTE, and the instruction, run again or continued, has to
// end the same (68010 UM 5-11 frame $8; MC68020 UM 6-26). The 68000 cannot continue after a bus error and is only run
// without faults. The 68EC020 pass comes with its bus fault frames (M10.8).
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include "yac68k/m68k.h"

namespace {

int failures = 0;
const uint32_t CODE = 0x1000, HANDLER = 0x2000, VBR = 0x4000;

class Bus24 : public m68k::Bus {
public:
    std::vector<uint8_t> m = std::vector<uint8_t>(1u << 24);
    m68k::Cpu* cpu = nullptr;
    long above = 0;      // calls with an address above A23
    int dataCalls = 0;   // data calls (FC 1 or 5) since the counter was cleared
    int failAt = -1;     // the data call with this number ends with Cpu::busError()
    bool failed = false;
    std::vector<std::pair<uint32_t, uint8_t> > journal; // (A23-A0, old byte) of each byte written by the CPU
    uint8_t get(uint32_t a) const { return m[a & 0xffffff]; }
    uint32_t in(uint32_t a, int n, int fc) {
        note(a, n, false, fc);
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | get(a + (uint32_t)i);
        return v;
    }
    void out(uint32_t a, int n, uint32_t v, int fc) {
        note(a, n, true, fc);
        for (int i = 0; i < n; i++) {
            const uint32_t at = (a + (uint32_t)i) & 0xffffff;
            journal.push_back(std::make_pair(at, m[at]));
            m[at] = (uint8_t)(v >> (8 * (n - 1 - i)));
        }
    }
    void note(uint32_t a, int n, bool write, int fc) {
        if (a + (uint32_t)n - 1 > 0xffffff || a > 0xffffff) above++;
        if ((fc & 3) != 1) return;
        if (dataCalls++ == failAt) {
            failAt = -1;
            failed = true;
            cpu->busError(a, write, fc);
        }
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

Bus24 bus;

uint8_t pattern(uint32_t a) { return (uint8_t)(a * 7 + (a >> 8) * 13 + (a >> 16) * 29 + 1); }

struct Case {
    const char* name;
    uint16_t op, ext;
    int reg;       // 0: A0, 7: A7
    int size;      // operand size: 1, 2, 4
    int count;     // operands: 1, or 4 for MOVEM
    bool write;    // to memory
    bool predec;   // -(An), else (An)+
};

int failuresInCase = 0;
void check(const char* what, const char* name, const char* model, uint32_t an, int fault, unsigned long got,
           unsigned long want) {
    if (got == want) return;
    failures++;
    if ((failuresInCase++ < 3 && getenv("ALL")) || failures <= 40)
        printf("  %s, %s, An = $%08lx, fault at data call %d: %s: got $%08lx, want $%08lx\n", model, name,
               (unsigned long)an, fault, what, got, want);
}

// One case on a model at the address an; fault: the data call that fails, -1 none. Returns whether that call existed
bool run(m68k::Cpu& cpu, const char* model, const Case& c, uint32_t an, int fault) {
    // Memory: the pattern around the addresses, the code, the vector (at VBR + 8 on the 68010 and 68EC020; the 68000,
    // run without faults, needs none)
    const uint32_t spots[] = {0x01000000, 0x00000000, 0x00fff000};
    for (uint32_t s : spots)
        for (uint32_t a = s - 0x100; a != s + 0x100; a++) bus.m[a & 0xffffff] = pattern(a);
    for (uint32_t a = CODE; a < CODE + 16; a += 2) {
        bus.m[a] = 0x4e;
        bus.m[a + 1] = 0x71;
    }
    bus.m[CODE] = (uint8_t)(c.op >> 8);
    bus.m[CODE + 1] = (uint8_t)c.op;
    bus.m[CODE + 2] = (uint8_t)(c.ext >> 8);
    bus.m[CODE + 3] = (uint8_t)c.ext;
    bus.m[HANDLER] = 0x4e;
    bus.m[HANDLER + 1] = 0x73; // RTE
    const bool vbr = cpu.model() != m68k::Model::M68000;
    for (int b = 0; b < 4 && vbr; b++) bus.m[VBR + 8 + (uint32_t)b] = (uint8_t)(HANDLER >> (24 - 8 * b));

    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x10203040u * (uint32_t)(i + 1);
    for (int i = 0; i < 7; i++) r.a[i] = 0x00005000;
    r.a[c.reg == 7 ? 0 : c.reg] = c.reg == 7 ? 0x00005000 : an;
    r.usp = 0x00006000;
    r.ssp = c.reg == 7 ? an : 0x00008000;
    r.sr = 0x2700;
    r.pc = CODE;
    r.prefetch[0] = c.op;
    r.prefetch[1] = c.ext;
    cpu.setRegisters(r);
    if (vbr) {
        m68k::ControlRegisters cr;
        cpu.getControlRegisters(cr);
        cr.vbr = VBR;
        if (cpu.model() == m68k::Model::M68EC020) cr.isp = r.ssp;
        if (!cpu.setControlRegisters(cr)) check("setControlRegisters()", c.name, model, an, fault, 0, 1);
        cpu.setRegisters(r);
    }

    // The expectation
    const int step = c.reg == 7 && c.size == 1 ? 2 : c.size; // A7 stays even (68000 UM 2-5)
    const uint32_t total = (uint32_t)(step * c.count);
    const uint32_t first = c.predec ? an - total : an; // the address of the lowest operand
    const uint32_t anAfter = c.predec ? an - total : an + total;
    m68k::Registers want = r;
    if (c.reg == 7) want.ssp = anAfter;
    else want.a[0] = anAfter;
    std::vector<std::pair<uint32_t, uint8_t> > writes;
    for (int k = 0; k < c.count; k++) {
        // MOVEM: D2-D5 at ascending addresses (to memory with -(An) as well, PRM 4-128); MOVE: D1 / D0
        const int dreg = c.count == 4 ? 2 + k : (c.write ? 1 : 0);
        const uint32_t at = first + (uint32_t)(step * k);
        if (c.write) {
            for (int b = 0; b < c.size; b++)
                writes.push_back(std::make_pair((at + (uint32_t)b) & 0xffffff,
                                                (uint8_t)(r.d[dreg] >> (8 * (c.size - 1 - b)))));
        } else {
            uint32_t v = 0;
            for (int b = 0; b < c.size; b++) v = v << 8 | pattern(at + (uint32_t)b);
            if (c.count == 4) want.d[dreg] = c.size == 2 ? (uint32_t)(int32_t)(int16_t)v : v; // MOVEM.W sign-extends
            else want.d[dreg] = c.size == 4 ? v : (r.d[dreg] & ~((1u << (8 * c.size)) - 1)) | v;
        }
    }
    want.pc = CODE + (c.count == 4 ? 4u : 2u);
    if (!c.write && c.count == 1) { // MOVE sets N and Z, clears V and C, keeps X
        const uint32_t v = want.d[0] & (c.size == 4 ? 0xffffffffu : (1u << (8 * c.size)) - 1);
        const bool neg = v >> (8 * c.size - 1) & 1;
        want.sr = (uint16_t)((r.sr & 0xfff0) | (neg ? 8 : 0) | (v == 0 ? 4 : 0));
    }
    if (c.write && c.count == 1) {
        const uint32_t v = r.d[1] & (c.size == 4 ? 0xffffffffu : (1u << (8 * c.size)) - 1);
        const bool neg = v >> (8 * c.size - 1) & 1;
        want.sr = (uint16_t)((r.sr & 0xfff0) | (neg ? 8 : 0) | (v == 0 ? 4 : 0));
    }

    // The run: steps until the PC is after the instruction (the handler's RTE in between)
    bus.journal.clear();
    bus.dataCalls = 0;
    bus.failAt = fault;
    bus.failed = false;
    m68k::Registers g;
    for (int i = 0; i < 4; i++) {
        cpu.step();
        cpu.getRegisters(g);
        if (cpu.halted() || g.pc == want.pc) break;
    }
    const bool existed = fault < 0 || bus.failed;
    bus.failAt = -1;
    if (!existed) return false;
    if (cpu.halted()) {
        check("halted", c.name, model, an, fault, 1, 0);
        cpu.reset();
        return true;
    }
    check("PC", c.name, model, an, fault, g.pc, want.pc);
    check(c.reg == 7 ? "SSP (A7)" : "A0", c.name, model, an, fault, c.reg == 7 ? g.ssp : g.a[0],
          c.reg == 7 ? want.ssp : want.a[0]);
    for (int i = 0; i < 8; i++) check("Dn", c.name, model, an, fault, g.d[i], want.d[i]);
    check("CCR", c.name, model, an, fault, g.sr & 0xff1f, want.sr & 0xff1f);
    // Memory: the operand bytes written; nothing else written apart from the frame below the SSP
    for (const std::pair<uint32_t, uint8_t>& w : writes) check("memory", c.name, model, an, fault, bus.m[w.first],
                                                               w.second);
    const uint32_t frameTop = (c.reg == 7 ? (c.predec ? anAfter : an) : 0x8000) & 0xffffff;
    for (const std::pair<uint32_t, uint8_t>& j : bus.journal) {
        const uint32_t a = j.first;
        bool operand = false;
        for (const std::pair<uint32_t, uint8_t>& w : writes) operand = operand || w.first == a;
        const bool frame = fault >= 0 && ((frameTop - a) & 0xffffff) <= 0x60;
        if (!operand && !frame) {
            check("a byte written that is not the operand's", c.name, model, an, fault, a, 0xffffffff);
            break;
        }
    }
    for (size_t i = bus.journal.size(); i-- > 0;) bus.m[bus.journal[i].first] = bus.journal[i].second;
    return true;
}

} // namespace

int main() {
    const Case cases[] = {
        {"MOVE.B (A0)+,D0", 0x1018, 0x4e71, 0, 1, 1, false, false},
        {"MOVE.W (A0)+,D0", 0x3018, 0x4e71, 0, 2, 1, false, false},
        {"MOVE.L (A0)+,D0", 0x2018, 0x4e71, 0, 4, 1, false, false},
        {"MOVE.B -(A0),D0", 0x1020, 0x4e71, 0, 1, 1, false, true},
        {"MOVE.W -(A0),D0", 0x3020, 0x4e71, 0, 2, 1, false, true},
        {"MOVE.L -(A0),D0", 0x2020, 0x4e71, 0, 4, 1, false, true},
        {"MOVE.B D1,(A0)+", 0x10c1, 0x4e71, 0, 1, 1, true, false},
        {"MOVE.W D1,(A0)+", 0x30c1, 0x4e71, 0, 2, 1, true, false},
        {"MOVE.L D1,(A0)+", 0x20c1, 0x4e71, 0, 4, 1, true, false},
        {"MOVE.B D1,-(A0)", 0x1101, 0x4e71, 0, 1, 1, true, true},
        {"MOVE.W D1,-(A0)", 0x3101, 0x4e71, 0, 2, 1, true, true},
        {"MOVE.L D1,-(A0)", 0x2101, 0x4e71, 0, 4, 1, true, true},
        {"MOVEM.W (A0)+,D2-D5", 0x4c98, 0x003c, 0, 2, 4, false, false},
        {"MOVEM.L (A0)+,D2-D5", 0x4cd8, 0x003c, 0, 4, 4, false, false},
        {"MOVEM.W D2-D5,-(A0)", 0x48a0, 0x3c00, 0, 2, 4, true, true},
        {"MOVEM.L D2-D5,-(A0)", 0x48e0, 0x3c00, 0, 4, 4, true, true},
        {"MOVE.B (A7)+,D0", 0x101f, 0x4e71, 7, 1, 1, false, false},
        {"MOVE.L (A7)+,D0", 0x201f, 0x4e71, 7, 4, 1, false, false},
        {"MOVE.B D1,-(A7)", 0x1f01, 0x4e71, 7, 1, 1, true, true},
        {"MOVE.W D1,-(A7)", 0x3f01, 0x4e71, 7, 2, 1, true, true},
        {"MOVE.L D1,-(A7)", 0x2f01, 0x4e71, 7, 4, 1, true, true},
        {"MOVEM.L (A7)+,D2-D5", 0x4cdf, 0x003c, 7, 4, 4, false, false},
        {"MOVEM.W D2-D5,-(A7)", 0x48a7, 0x3c00, 7, 2, 4, true, true},
        {"MOVEM.L D2-D5,-(A7)", 0x48e7, 0x3c00, 7, 4, 4, true, true},
    };
    // Even addresses around the boundaries (the 68000 and 68010 take an address error on an odd word)
    const uint32_t bases[] = {0x01000000, 0x00000000, 0x00fff000};
    const struct {
        m68k::Model model;
        const char* name;
        bool faults;
    } models[] = {{m68k::Model::M68000, "68000", false},
                  {m68k::Model::M68010, "68010", true}};
    long runs = 0;
    for (const auto& mo : models) {
        if (!m68k::Cpu::modelAvailable(mo.model)) {
            printf("%s: not in the build\n", mo.name);
            continue;
        }
        static m68k::Cpu cpu(&bus);
        bus.cpu = &cpu;
        if (!cpu.setModel(mo.model)) continue;
        cpu.reset();
        for (const Case& c : cases) {
            for (uint32_t base : bases) {
                for (int d = -20; d <= 20; d += 2) {
                    // the base, and also with other top bytes: $01000000 + d, $FF000000 + d (0 boundary), ...
                    const uint32_t tops[] = {0x00000000, 0x7f000000, 0xff000000};
                    for (uint32_t top : tops) {
                        const uint32_t an = base + top + (uint32_t)d;
                        failuresInCase = 0;
                        for (int fault = -1; fault < 8 && (fault < 0 || mo.faults); fault++) {
                            if (!run(cpu, mo.name, c, an, fault)) break;
                            runs++;
                        }
                    }
                }
            }
        }
    }
    if (bus.above) {
        printf("  %ld bus calls with an address above A23\n", bus.above);
        failures++;
    }
    printf("%ld runs\n", runs);
    printf(failures ? "FAIL: address boundaries (%d failures)\n" : "PASS: address boundaries (%d failures)\n",
           failures);
    return failures ? 1 : 0;
}
