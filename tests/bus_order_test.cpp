// Order and timing of the bus accesses for the combinations of instruction, size and addressing modes that
// SingleStepTests/m68000 does not have, or has only with an address error: 43 of 1,406, mostly MOVEs from or to absolute
// addresses, some immediate operations on absolute addresses, and some Bcc with a 16-bit displacement. The SST runner
// compares all the others.
// A combination is an instruction with its operation, size and addressing mode ((xxx).W, (xxx).L, the PC relative modes
// and #<data> count separately), for MOVE both modes, for Bcc the condition and the kind of displacement (word, even
// byte, odd byte), for a register shift the kind of count. The register numbers do not count. "Not run" was read from
// the opcodes that the SST runner executed (tests/coverage/combinations.py lists them).
//
// The expected sequences are inferred: they join the parts that SingleStepTests shows for the same source mode with
// another destination, and for the same destination mode with another source. The totals are those of the timing
// tables of the MC68000 User's Manual (8-1, 8-2, 8-3, 8-5, 8-9).
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

const uint32_t PC = 0x1000, SRC_PC = 0x1080, SRC = 0x2000, DST = 0x3000, TARGET = 0x1100;

struct Access {
    char kind; // r or w
    int size, fc;
    uint32_t addr;
    uint64_t cycle; // start
    bool operator!=(const Access& o) const {
        return kind != o.kind || size != o.size || fc != o.fc || addr != o.addr || cycle != o.cycle;
    }
};

struct Log {
    Access a[32];
    int n = 0;
    void add(char kind, int size, int fc, uint32_t addr, uint64_t cycle) {
        if (n < 32) a[n++] = Access{kind, size, fc, addr, cycle};
    }
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x10000];
    Log log;
    uint8_t read8(uint32_t a, int fc) override {
        log.add('r', 1, fc, a, cpu->cycles() - 4);
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        log.add('r', 2, fc, a, cpu->cycles() - 4);
        return r16(a);
    }
    void write8(uint32_t a, uint8_t, int fc) override { log.add('w', 1, fc, a, cpu->cycles() - 4); }
    void write16(uint32_t a, uint16_t, int fc) override { log.add('w', 2, fc, a, cpu->cycles() - 4); }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
};

// Sequence, in the order of time:
//   n    2 idle cycles
//   p    the next word of the program (the first one is PC + 4: two words are prefetched)
//   r w  read of the source / write of the destination; for a long, the low word
//   R W  the high word of a long
//   M m  read of the destination
//   t T  the first / second word at the branch target
struct Case {
    const char* name;
    uint16_t code[5];
    uint32_t a0;
    int size;
    const char* sequence;
    int cycles;
};

const Case kCases[] = {
    {"ADDI.W #1,(xxx).W", {0x0678, 0x0001, 0x3000}, 0, 2, "p p m p w", 20},
    {"ADDI.W #1,(xxx).L", {0x0679, 0x0001, 0x0000, 0x3000}, 0, 2, "p p p m p w", 24},
    {"ADDI.L #1,(xxx).W", {0x06b8, 0x0000, 0x0001, 0x3000}, 0, 4, "p p p M m p w W", 32},
    {"SUBI.L #1,(xxx).L", {0x04b9, 0x0000, 0x0001, 0x0000, 0x3000}, 0, 4, "p p p p M m p w W", 36},
    {"CMPI.L #1,(xxx).L", {0x0cb9, 0x0000, 0x0001, 0x0000, 0x3000}, 0, 4, "p p p p M m p", 28},
    {"MOVE.B (xxx).W,(xxx).W", {0x11f8, 0x2000, 0x3000}, 0, 1, "p r p w p", 20},
    {"MOVE.B (d16,PC),(xxx).W", {0x11fa, 0x007e, 0x3000}, 0, 1, "p r p w p", 20},
    {"MOVE.B (d8,PC,D0.W),(xxx).W", {0x11fb, 0x007e, 0x3000}, 0, 1, "n p r p w p", 22},
    {"MOVE.B (xxx).W,(xxx).L", {0x13f8, 0x2000, 0x0000, 0x3000}, 0, 1, "p r p w p p", 24},
    {"MOVE.B (xxx).L,(xxx).L", {0x13f9, 0x0000, 0x2000, 0x0000, 0x3000}, 0, 1, "p p r p w p p", 28},
    {"MOVE.L #<data>,(A0)", {0x20bc, 0x1234, 0x5678}, DST, 4, "p p W w p", 20},
    {"MOVE.L (d8,PC,D0.W),(d16,A0)", {0x217b, 0x007e, 0x0000}, DST, 4, "n p R r p W w p", 30},
    {"MOVE.L (xxx).W,(d8,A0,D0.W)", {0x21b8, 0x2000, 0x0000}, DST, 4, "p R r n p W w p", 30},
    {"MOVE.L (A0)+,(xxx).W", {0x21d8, 0x3000}, SRC, 4, "R r p W w p", 24},
    {"MOVE.L (d8,A0,D0.W),(xxx).W", {0x21f0, 0x0000, 0x3000}, SRC, 4, "n p R r p W w p", 30},
    {"MOVE.L (xxx).W,(xxx).W", {0x21f8, 0x2000, 0x3000}, 0, 4, "p R r p W w p", 28},
    {"MOVE.L (xxx).L,(xxx).W", {0x21f9, 0x0000, 0x2000, 0x3000}, 0, 4, "p p R r p W w p", 32},
    {"MOVE.L (d16,PC),(xxx).W", {0x21fa, 0x007e, 0x3000}, 0, 4, "p R r p W w p", 28},
    {"MOVE.L #<data>,(xxx).W", {0x21fc, 0x1234, 0x5678, 0x3000}, 0, 4, "p p p W w p", 24},
    {"MOVE.L (d8,A0,D0.W),(xxx).L", {0x23f0, 0x0000, 0x0000, 0x3000}, SRC, 4, "n p R r p W w p p", 34},
    {"MOVE.L (xxx).W,(xxx).L", {0x23f8, 0x2000, 0x0000, 0x3000}, 0, 4, "p R r p W w p p", 32},
    {"MOVE.L (xxx).L,(xxx).L", {0x23f9, 0x0000, 0x2000, 0x0000, 0x3000}, 0, 4, "p p R r p W w p p", 36},
    {"MOVE.L (d16,PC),(xxx).L", {0x23fa, 0x007e, 0x0000, 0x3000}, 0, 4, "p R r p W w p p", 32},
    {"MOVE.L (d8,PC,D0.W),(xxx).L", {0x23fb, 0x007e, 0x0000, 0x3000}, 0, 4, "n p R r p W w p p", 34},
    {"MOVE.W (d16,PC),(A0)", {0x30ba, 0x007e}, DST, 2, "p r w p", 16},
    {"MOVE.W (A0),(xxx).W", {0x31d0, 0x3000}, SRC, 2, "r p w p", 16},
    {"MOVE.W (xxx).W,(xxx).W", {0x31f8, 0x2000, 0x3000}, 0, 2, "p r p w p", 20},
    {"MOVE.W (xxx).L,(xxx).W", {0x31f9, 0x0000, 0x2000, 0x3000}, 0, 2, "p p r p w p", 24},
    {"MOVE.W (d16,PC),(xxx).W", {0x31fa, 0x007e, 0x3000}, 0, 2, "p r p w p", 20},
    {"MOVE.W (d8,PC,D0.W),(xxx).W", {0x31fb, 0x007e, 0x3000}, 0, 2, "n p r p w p", 22},
    {"MOVE.W #<data>,(xxx).W", {0x31fc, 0x1234, 0x3000}, 0, 2, "p p w p", 16},
    {"MOVE.W (xxx).W,D1", {0x3238, 0x2000}, 0, 2, "p r p", 12},
    {"MOVE.W (xxx).W,(xxx).L", {0x33f8, 0x2000, 0x0000, 0x3000}, 0, 2, "p r p w p p", 24},
    {"MOVE.W (xxx).L,(xxx).L", {0x33f9, 0x0000, 0x2000, 0x0000, 0x3000}, 0, 2, "p p r p w p p", 28},
    {"MOVE.W (d16,PC),(xxx).L", {0x33fa, 0x007e, 0x0000, 0x3000}, 0, 2, "p r p w p p", 24},
    {"MOVE.W (d8,PC,D0.W),(xxx).L", {0x33fb, 0x007e, 0x0000, 0x3000}, 0, 2, "n p r p w p p", 26},
    {"MOVE.W #<data>,(xxx).L", {0x33fc, 0x1234, 0x0000, 0x3000}, 0, 2, "p p p w p", 20},
    // SR = $2700: C, Z, V and N are clear
    {"BRA.W", {0x6000, 0x00fe}, 0, 0, "n t T", 10},
    {"BCS.W, not taken", {0x6500, 0x00fe}, 0, 0, "n n p p", 12},
    {"BNE.W, taken", {0x6600, 0x00fe}, 0, 0, "n t T", 10},
    {"BEQ.W, not taken", {0x6700, 0x00fe}, 0, 0, "n n p p", 12},
    {"BVS.W, not taken", {0x6900, 0x00fe}, 0, 0, "n n p p", 12},
    {"BPL.W, taken", {0x6a00, 0x00fe}, 0, 0, "n t T", 10},
};

Mem mem;
m68k::Cpu cpu(&mem);

void expected(const Case& c, uint64_t cycle, Log& want) {
    const bool pcRelative = (c.code[0] & 0x3f) == 0x3a || (c.code[0] & 0x3f) == 0x3b;
    const uint32_t src = pcRelative ? SRC_PC : SRC;
    const int srcFc = pcRelative ? m68k::FC_SUPER_PROG : m68k::FC_SUPER_DATA;
    const int size = c.size == 1 ? 1 : 2;
    const uint32_t low = c.size == 4 ? 2 : 0;
    uint32_t next = PC + 4;
    for (const char* s = c.sequence; *s; s++) {
        switch (*s) {
        case ' ': continue;
        case 'n': cycle += 2; continue;
        case 'p': want.add('r', 2, m68k::FC_SUPER_PROG, next, cycle); next += 2; break;
        case 'R': want.add('r', 2, srcFc, src, cycle); break;
        case 'r': want.add('r', size, srcFc, src + low, cycle); break;
        case 'M': want.add('r', 2, m68k::FC_SUPER_DATA, DST, cycle); break;
        case 'm': want.add('r', size, m68k::FC_SUPER_DATA, DST + low, cycle); break;
        case 'W': want.add('w', 2, m68k::FC_SUPER_DATA, DST, cycle); break;
        case 'w': want.add('w', size, m68k::FC_SUPER_DATA, DST + low, cycle); break;
        case 't': want.add('r', 2, m68k::FC_SUPER_PROG, TARGET, cycle); break;
        case 'T': want.add('r', 2, m68k::FC_SUPER_PROG, TARGET + 2, cycle); break;
        }
        cycle += 4;
    }
}

void print(const char* title, const Log& l, uint64_t start) {
    printf("    %s:", title);
    for (int i = 0; i < l.n; i++)
        printf(" %c%d.%d:%04x@%d", l.a[i].kind, l.a[i].size, l.a[i].fc, (unsigned)l.a[i].addr, (int)(l.a[i].cycle - start));
    printf("\n");
}

void run(const Case& c) {
    for (uint32_t a = 0; a < sizeof mem.m; a += 2) mem.w16(a, 0x4e71);
    for (int i = 0; i < 5; i++) mem.w16(PC + 2 * (uint32_t)i, c.code[i]);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.a[0] = c.a0;
    r.ssp = 0x8000;
    r.sr = 0x2700;
    r.pc = PC;
    r.prefetch[0] = c.code[0];
    r.prefetch[1] = c.code[1];
    cpu.setRegisters(r);
    mem.log.n = 0;
    const uint64_t start = cpu.cycles();
    const int cycles = cpu.step();
    Log want;
    expected(c, start, want);
    bool same = cycles == c.cycles && mem.log.n == want.n;
    for (int i = 0; same && i < want.n; i++) same = !(mem.log.a[i] != want.a[i]);
    if (same) return;
    failures++;
    printf("  %04x %s: %d cycles, want %d\n", c.code[0], c.name, cycles, c.cycles);
    print("got ", mem.log, start);
    print("want", want, start);
}

} // namespace

int main() {
    mem.cpu = &cpu;
    for (const Case& c : kCases) run(c);
    printf("%d instructions\n%s (%d failures)\n", (int)(sizeof kCases / sizeof kCases[0]), failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
