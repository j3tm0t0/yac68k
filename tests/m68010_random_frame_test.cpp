// RTE of format $8 frames that a program has changed, on the 68010: a program can write anything into a frame before
// its RTE. The results do not matter here; what is checked is that the CPU stays within its memory (run it under
// AddressSanitizer and UndefinedBehaviorSanitizer: CI does), that each step() ends, and that nothing crashes. Memory is
// a fast page at $000000-$00ffff, so that an access at the end of the page would leave it, and the Bus for everything
// else: bus errors at $800000 and above, zero below.
// Two kinds of runs:
// - random frames: every word random, or with a version, a kind and a log that RTE accepts;
// - real faults: an instruction (most of them reading, then writing their operand, of every group) with its address
//   registers around the end of the page, odd or even, or in the bus error area. At each fault its handler changes
//   one or two fields of the frame (most often it sets RR, as a handler that did the cycle itself; else the fault
//   address, the input buffer, the count of cycles, the kind, an internal word) and returns with RTE, up to 8 times.
//   Random frames do not find what needs an address register at the very end of the page (2^-24 for a random one).
#include <yac68k/m68k.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef YAC68K_WITH_68010
int main() {
    printf("SKIPPED: the build has no 68010\n");
    return 0;
}
#else

namespace {

// The fast page, exactly one page long, on the heap: AddressSanitizer finds an access past its end there (a global is
// not always instrumented: clang on macOS leaves this one out). Without the sanitizer, guard bytes after it are checked
#if defined(__SANITIZE_ADDRESS__)
#define RF_ASAN 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define RF_ASAN 1
#endif
#endif
#ifdef RF_ASAN
const uint32_t GUARD = 0;
#else
const uint32_t GUARD = 64;
#endif
uint8_t* page = nullptr;

bool guardChanged() {
    for (uint32_t k = 0; k < GUARD; k++)
        if (page[0x10000 + k] != 0xa5) return true;
    return false;
}

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    void check(uint32_t a, bool write, int fc) {
        if ((a & 0xffffff) >= 0x800000) cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        check(a, false, fc);
        return 0;
    }
    uint16_t read16(uint32_t a, int fc) override {
        check(a, false, fc);
        return 0;
    }
    void write8(uint32_t a, uint8_t, int fc) override { check(a, true, fc); }
    void write16(uint32_t a, uint16_t, int fc) override { check(a, true, fc); }
};

uint32_t seed = 12345;
uint32_t rnd() {
    seed = seed * 1103515245u + 12345u;
    return seed >> 8;
}
uint16_t rnd16() { return (uint16_t)(rnd() ^ (rnd() << 8)); }

void w16(uint32_t a, uint16_t v) {
    page[a & 0xffff] = (uint8_t)(v >> 8);
    page[(a + 1) & 0xffff] = (uint8_t)v;
}

// An effective address of memory: (An), (An)+, -(An), (d16, An), (d8, An, Xn), most with A0-A3
uint16_t memEa() {
    static const uint8_t modes[] = {2, 2, 3, 4, 4, 5, 6};
    return (uint16_t)(modes[rnd() % 7] << 3 | (rnd() % 8 < 6 ? rnd() % 4 : rnd() % 7));
}

// An instruction that reads and writes memory (or only writes, or only reads), of every such group
uint16_t rmwOpcode() {
    const uint16_t ea = memEa(), sz = (uint16_t)(rnd() % 3 << 6), dn = (uint16_t)(rnd() % 8 << 9);
    switch (rnd() % 16) {
    case 0: { // ADD SUB AND OR EOR Dn,<ea>
        static const uint16_t base[] = {0xd100, 0x9100, 0xc100, 0x8100, 0xb100};
        return (uint16_t)(base[rnd() % 5] | dn | sz | ea);
    }
    case 1: return (uint16_t)(0x5000 | dn | (rnd() & 1) << 8 | sz | ea);       // ADDQ SUBQ
    case 2: return (uint16_t)(0x4000 | (rnd() % 4) << 9 | sz | ea);            // NEGX CLR NEG NOT
    case 3: {                                                                  // ORI ANDI SUBI ADDI EORI CMPI
        static const uint16_t base[] = {0x0000, 0x0200, 0x0400, 0x0600, 0x0a00, 0x0c00};
        return (uint16_t)(base[rnd() % 6] | sz | ea);
    }
    case 4: return (uint16_t)(0x0100 | dn | (rnd() % 4) << 6 | ea);            // BTST BCHG BCLR BSET Dn
    case 5: return (uint16_t)(0x0800 | (rnd() % 4) << 6 | ea);                 // the same, immediate
    case 6: return (uint16_t)(0xe0c0 | (rnd() % 4) << 9 | (rnd() & 1) << 8 | ea); // shifts of memory
    case 7: return (uint16_t)((rnd() % 3 == 0 ? 0x4800 : 0x4ac0) | ea);       // NBCD TAS
    case 8: return (uint16_t)(0x50c0 | (rnd() % 16) << 8 | ea);                // Scc
    case 9: { // ADDX SUBX ABCD SBCD CMPM with memory
        static const uint16_t base[] = {0xd108, 0x9108, 0xc108, 0x8108, 0xb108};
        const uint16_t b = base[rnd() % 5];
        return (uint16_t)(b | dn | (b == 0xc108 || b == 0x8108 ? 0 : sz) | rnd() % 4);
    }
    case 10: { // MOVE <ea>,<ea>
        static const uint16_t size[] = {0x1000, 0x3000, 0x2000};
        const uint16_t d = memEa();
        return (uint16_t)(size[rnd() % 3] | (d & 7) << 9 | (d >> 3) << 6 | (rnd() & 1 ? memEa() : rnd() % 8));
    }
    case 11: return (uint16_t)(0x4880 | (rnd() & 1) << 10 | (rnd() & 1) << 6 | ea); // MOVEM
    case 12: return (uint16_t)(0x0108 | dn | (4 + rnd() % 4) << 6 | rnd() % 4);   // MOVEP
    case 13: return (uint16_t)(0x0e00 | sz | ea);                                  // MOVES
    case 14: { // ADD SUB AND OR CMP <ea>,Dn: reads only
        static const uint16_t base[] = {0xd000, 0x9000, 0xc000, 0x8000, 0xb000};
        return (uint16_t)(base[rnd() % 5] | dn | sz | ea);
    }
    default: return rnd16(); // anything
    }
}

// An address register: around the end of the page, odd or even, often; else in the page, the bus error area, or with
// the high byte set
uint32_t addrReg() {
    switch (rnd() % 8) {
    case 0:
    case 1:
    case 2:
    case 3: return 0x10000 + rnd() % 24 - 12;
    case 4: return 0x800000 + rnd() % 16 - 8;
    case 5: return 0xff000000u | (0x10000 + rnd() % 16 - 8);
    default: return rnd() & 0xffff;
    }
}

// A small word or a random one: displacements, index registers, immediates, register masks
uint16_t extWord() { return rnd() & 1 ? (uint16_t)(rnd() % 32 - 16) : rnd16(); }

// What a handler changes in a format $8 frame at ssp before its RTE
void change(uint32_t ssp) {
    auto r16 = [](uint32_t a) { return (uint16_t)(page[a & 0xffff] << 8 | page[(a + 1) & 0xffff]); };
    switch (rnd() % 10) {
    case 0:
    case 1:
    case 2:
    case 3: w16(ssp + 8, (uint16_t)(r16(ssp + 8) | 0x8000)); break; // RR: the handler did the cycle
    case 4: {                                                          // the fault address
        static const int32_t moves[] = {1, -1, 2, -2, 0x1000};
        const uint32_t a = (uint32_t)r16(ssp + 10) << 16 | r16(ssp + 12);
        const uint32_t to = rnd() & 1 ? a + (uint32_t)moves[rnd() % 5] : 0xfffe + rnd() % 4;
        w16(ssp + 10, (uint16_t)(to >> 16));
        w16(ssp + 12, (uint16_t)to);
        break;
    }
    case 5: w16(ssp + 20, rnd16()); break;                                       // the data input buffer
    case 6: w16(ssp + 42, (uint16_t)(r16(ssp + 42) + (rnd() & 1 ? 1 : 0xffff))); break; // the count of cycles
    case 7: w16(ssp + 8, (uint16_t)(r16(ssp + 8) ^ 1 << (rnd() % 16))); break;          // a bit of the SSW
    case 8: w16(ssp + 26, (uint16_t)(r16(ssp + 26) ^ 1 << (rnd() % 16))); break;        // a bit of the version word
    default: w16(ssp + 28 + 2 * (rnd() % 15), rnd() & 1 ? rnd16() : extWord()); break;  // an internal word
    }
}

// A real fault: an instruction at the end of the page's code area, with its handlers (every vector) at $1000 (RTE)
void realFault(m68k::Cpu& cpu, long& changed) {
    // The vectors and the handler again: the instruction before may have written over them
    for (uint32_t a = 0; a < 0x400; a += 4) {
        w16(a, 0);
        w16(a + 2, 0x1000);
    }
    w16(0x1000, 0x4e73);
    const uint32_t code = 0x2000 + (rnd() % 0x3000) * 2;
    w16(code, rmwOpcode());
    for (uint32_t k = 2; k < 12; k += 2) w16(code + k, extWord());
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int k = 0; k < 8; k++) r.d[k] = rnd() & 1 ? rnd() % 64 : rnd() ^ rnd() << 16;
    for (int k = 0; k < 7; k++) r.a[k] = addrReg();
    r.usp = rnd() & 1 ? addrReg() : (rnd() & 0xfffe);
    r.ssp = 0x9000 + (rnd() % 0x2000) * 2;
    r.sr = rnd() % 4 ? 0x2700 : 0x0700;
    r.pc = code;
    r.prefetch[0] = (uint16_t)(page[code] << 8 | page[code + 1]);
    r.prefetch[1] = (uint16_t)(page[code + 2] << 8 | page[code + 3]);
    cpu.setRegisters(r);
    for (int k = 0; k < 24 && !cpu.halted(); k++) {
        cpu.step();
        m68k::Registers now;
        cpu.getRegisters(now);
        if (now.pc != 0x1000) {
            if (k > 0 && rnd() % 4 == 0) return; // the instruction is done (or a handler's RTE went elsewhere)
            continue;
        }
        const uint32_t ssp = now.ssp;
        if (ssp > 0xffc0 || (page[(ssp + 6) & 0xffff] >> 4) != 8) continue;
        change(ssp);
        if (rnd() & 1) change(ssp);
        changed++;
    }
}

} // namespace

int main(int argc, char** argv) {
    long runs = argc > 1 ? atol(argv[1]) : 300000, faultRuns = argc > 2 ? atol(argv[2]) : 300000, changed = 0;
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68010)) {
        printf("FAIL: no 68010\n");
        return 1;
    }
    page = static_cast<uint8_t*>(malloc(0x10000 + GUARD));
    memset(page + 0x10000, 0xa5, GUARD);
    for (int s = 0; s < 2; s++) cpu.setFastPage(s != 0, 0, page, page);
    long halted = 0, continued = 0;
    // Random memory; the vectors to even addresses in the page
    for (uint32_t a = 0; a < 0x10000; a += 2) w16(a, rnd16());
    for (uint32_t a = 0; a < 0x400; a += 4) {
        w16(a, 0);
        w16(a + 2, (uint16_t)((0x2000 + rnd()) & 0xfffe));
    }
    for (long i = 0; i < runs; i++) {
        // A random frame at a random SSP in the page, RTE at $1000
        const uint32_t ssp = (0x400 + (rnd() % 0xfb00)) & ~1u;
        for (uint32_t a = 0; a < 58; a += 2) w16(ssp + a, rnd16());
        w16(0x1000, 0x4e73);
        // The frame: a format $8 word, often a valid version word, the rest random. Some fault addresses at the end
        // of the page or in the Bus
        w16(ssp + 6, (uint16_t)(0x8000 | (rnd() & 0x3fc)));
        if (rnd() & 1) w16(ssp + 26, (uint16_t)((1 << 10) | (rnd16() & 0xc3ff)));
        if (rnd() & 1) { // one that RTE accepts: a kind, MOVEM's count and the log within their limits
            w16(ssp + 26, (uint16_t)((1 << 10) | (rnd() % 17) << 4 | (rnd() & 8) | rnd() % 5));
            w16(ssp + 42, (uint16_t)((rnd() % 6) << 8 | rnd() % 40));
            w16(ssp + 38, 0);
            w16(ssp + 40, (uint16_t)(rnd() & 0x3e));
        }
        const uint32_t faults[] = {0xffff, 0xfffe, 0x10000, 0x800000, rnd() & 0xffffff};
        w16(ssp + 10, 0);
        w16(ssp + 12, (uint16_t)faults[rnd() % 5]);
        if (rnd() & 1) w16(ssp + 10, (uint16_t)(faults[rnd() % 5] >> 16));
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        for (int k = 0; k < 8; k++) r.d[k] = rnd();
        for (int k = 0; k < 7; k++) r.a[k] = rnd() & 0xffffff;
        r.usp = rnd() & 0xfffe;
        r.ssp = ssp;
        r.sr = 0x2700;
        r.pc = 0x1000;
        r.prefetch[0] = 0x4e73;
        r.prefetch[1] = rnd16();
        cpu.setRegisters(r);
        m68k::ControlRegisters c;
        if (!cpu.setControlRegisters(c)) {
            printf("FAIL: setControlRegisters\n");
            return 1;
        }
        // The RTE and a few instructions after it; each step() has to end
        cpu.step();
        m68k::Registers after;
        cpu.getRegisters(after);
        if (!cpu.halted() && after.pc != 0x1000) continued++;
        for (int k = 0; k < 4 && !cpu.halted(); k++) cpu.step();
        if (cpu.halted()) halted++;
        if (guardChanged()) {
            printf("FAIL: a write past the end of the page (frame %ld)\n", i);
            return 1;
        }
    }
    // Real faults, their frames changed by the handlers
    long faultHalted = 0;
    for (long i = 0; i < faultRuns; i++) {
        realFault(cpu, changed);
        if (cpu.halted()) faultHalted++;
        if (guardChanged()) {
            printf("FAIL: a write past the end of the page (run %ld)\n", i);
            return 1;
        }
    }
    printf("%ld frames (%ld halted, %ld left the RTE)\n", runs, halted, continued);
    printf("%ld runs of real faults (%ld frames changed, %ld halted)\n", faultRuns, changed, faultHalted);
    printf("PASS: m68010 random frames\n");
    return 0;
}

#endif
