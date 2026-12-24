// The MC68LC060 and MC68EC060 against an MC68060 with the FPU disabled (PCR.DFP = 1): UM60 1-3 and 8-9 give the
// three the same exception for an FP instruction. Every first word from $F000 to $FFFF, the FP instructions with a set
// of second words and the other line F words with a few, in supervisor and user mode, one step each: the registers, the
// frame, the bus cycles and the clocks must be the same.
// The 68060 needs its FPU object; the other two have none (lc_ec_test.cpp checks that they link without it).
#include <stdio.h>
#include <string.h>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

using m68k::Control060Registers;
using m68k::Model;
using m68k::Registers;

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, DATA = 0x3000, MASK = 0xffff;

// 64 KB that repeat; every access goes into a log
class Bus : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    uint32_t log[256];
    int count = 0;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) m[(a + (uint32_t)i) & MASK] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void note(uint32_t a, int size, int fc, bool write, uint32_t v) {
        if (count + 3 > 256) return;
        log[count++] = a;
        log[count++] = (uint32_t)size | (uint32_t)fc << 4 | (write ? 0x80u : 0);
        log[count++] = v;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)(note(a, 1, fc, false, 0), get(a, 1)); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)(note(a, 2, fc, false, 0), get(a, 2)); }
    uint32_t read32(uint32_t a, int fc) override { return note(a, 4, fc, false, 0), get(a, 4); }
    void write8(uint32_t a, uint8_t v, int fc) override { note(a, 1, fc, true, v), put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int fc) override { note(a, 2, fc, true, v), put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int fc) override { note(a, 4, fc, true, v), put(a, 4, v); }
};

struct Machine {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    Registers after;
    uint64_t clocks = 0;
    bool ready = false;

    explicit Machine(Model model) : cpu(&bus) {
        for (int v = 0; v < 256; v++) bus.put(4 * (uint32_t)v, 4, v == 0 ? SSP : v == 1 ? CODE : 0x9000 + 0x10u * v);
        if (!cpu.set68060(&unit, model == Model::M68060 ? &fpu : nullptr) || !cpu.setModel(model)) {
            printf("FAIL: setModel(%d)\n", (int)model);
            return;
        }
        cpu.reset();
        Control060Registers k;
        cpu.getControl060Registers(k);
        k.pcr |= 2; // DFP: on the 68060 the FPU is disabled, on the others it has no effect
        ready = cpu.setControl060Registers(k);
        if (!ready) printf("FAIL: DFP\n");
    }
    void run(const uint16_t* words, uint16_t sr) {
        for (int i = 0; i < 8; i++) bus.put(CODE + 2 * (uint32_t)i, 2, words[i]);
        for (uint32_t a = DATA; a < DATA + 0x800; a += 4) bus.put(a, 4, 0x00003100 + a);
        for (uint32_t a = SSP - 32; a < SSP; a += 4) bus.put(a, 4, 0);
        for (uint32_t a = USP - 32; a < USP; a += 4) bus.put(a, 4, 0);
        Registers r;
        memset(&r, 0, sizeof r);
        for (int i = 0; i < 8; i++) r.d[i] = 0x00000101u * (uint32_t)i + 0x10;
        for (int i = 0; i < 7; i++) r.a[i] = DATA + 0x100 * (uint32_t)i;
        r.usp = USP;
        r.ssp = SSP;
        r.sr = sr;
        r.pc = CODE;
        r.prefetch[0] = words[0];
        r.prefetch[1] = words[1];
        if (cpu.halted() || cpu.stopped()) cpu.reset();
        cpu.setRegisters(r);
        bus.count = 0;
        const uint64_t before = cpu.cycles();
        cpu.step();
        clocks = cpu.cycles() - before;
        cpu.getRegisters(after);
    }
};

bool same(const Machine& a, const Machine& b) {
    return memcmp(&a.after, &b.after, sizeof a.after) == 0 && a.clocks == b.clocks && a.bus.count == b.bus.count &&
           memcmp(a.bus.log, b.bus.log, sizeof a.bus.log[0] * (size_t)a.bus.count) == 0 &&
           a.cpu.halted() == b.cpu.halted() && a.cpu.stopped() == b.cpu.stopped();
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(Model::M68060)) {
        printf("PASS: no 68060 in this build\n");
        return 0;
    }
    static Machine m060(Model::M68060), lc(Model::M68LC060), ec(Model::M68EC060);
    if (!m060.ready || !lc.ready || !ec.ready) return 1;
    // Second words: every operation and format of the general type with FP0 and FP1, the control registers and lists,
    // FMOVEM with every mode, the conditions, and some of no instruction. The words after them: an extension word for
    // the indexed modes and immediate data
    static uint16_t seconds[1200];
    int n = 0;
    for (unsigned op = 0; op < 0x80; op++) seconds[n++] = (uint16_t)(0x0080 | op); // FPm,FPn
    for (unsigned f = 0; f < 8; f++)
        for (unsigned op = 0; op < 0x80; op += 3) seconds[n++] = (uint16_t)(0x4000 | f << 10 | op); // <ea>,FPn
    for (unsigned f = 0; f < 8; f++) seconds[n++] = (uint16_t)(0x6000 | f << 10 | 0x0010); // FMOVE FP0,<ea>
    for (unsigned l = 0; l < 8; l++) {
        seconds[n++] = (uint16_t)(0x8000 | l << 10); // FMOVEM of control registers, both ways
        seconds[n++] = (uint16_t)(0xa000 | l << 10);
    }
    for (unsigned mode = 0; mode < 4; mode++) { // FMOVEM of FP registers, both ways, static and dynamic lists
        seconds[n++] = (uint16_t)(0xc000 | mode << 11 | 0x81);
        seconds[n++] = (uint16_t)(0xe000 | mode << 11 | 0x30);
    }
    for (unsigned c = 0; c < 0x40; c += 5) seconds[n++] = (uint16_t)c; // conditions
    const uint16_t extra[] = {0x2000, 0x3c00, 0x5c00, 0x5c32, 0x7c10, 0x01c0, 0x0100, 0x01e1, 0xffff, 0x8000};
    for (uint16_t w : extra) seconds[n++] = w;
    const uint16_t kSr[] = {0x2700, 0x0015};
    unsigned long cases = 0;
    int failures = 0;
    const int nExtra = (int)(sizeof extra / sizeof extra[0]);
    for (unsigned first = 0xf000; first <= 0xffff; first++) {
        // The FP instructions (coprocessor 1) with every second word, the other line F words with a few
        const bool fp = (first & 0xfe00) == 0xf200;
        for (int i = fp ? 0 : n - nExtra; i < n; i++)
            for (uint16_t sr : kSr) {
                const uint16_t words[8] = {(uint16_t)first, seconds[i], 0x2008, 0x0003, 0x4000, 0x0000, 0x0001, 0x4e71};
                m060.run(words, sr);
                lc.run(words, sr);
                ec.run(words, sr);
                cases++;
                const bool l = same(m060, lc), e = same(m060, ec);
                if ((!l || !e) && ++failures <= 30)
                    printf("  %04x %04x, SR %04x: the %s differs from the 68060 (PC %x, %x, %x)\n", first, seconds[i],
                           sr, !l ? "68LC060" : "68EC060", (unsigned)m060.after.pc, (unsigned)lc.after.pc,
                           (unsigned)ec.after.pc);
            }
    }
    printf("%s: %lu cases (%d second words), %d failures\n", failures ? "FAIL" : "PASS", cases, n, failures);
    return failures != 0;
}
