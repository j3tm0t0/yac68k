// Checks, for all 65,536 opcodes, whether the core treats each one as a 68000 instruction or not, and the same for the
// 68010 in builds with YAC68K_WITH_68010 and the 68020 in builds with YAC68K_WITH_68020.
//
// - The expected table is opcode_map.h (written from the M68000 Family Programmer's Reference Manual, independently
//   of the core's decoder).
// - Each opcode that is not an instruction is executed, and the result of the illegal instruction / line A / line F
//   exception (vector, frame, SR, registers, cycles) is checked.
// - For opcodes that are instructions, the test only checks that they are not mapped to the illegal instruction,
//   line A or line F handlers, and does not execute them (so that tests/coverage counts an opcode as executed only
//   from tests that check its result, and from SingleStepTests).
//
// Usage: yac68k_opcode_test [--list [MODEL]]   --list prints "opcode ea name" for every instruction of MODEL (68000,
//        the default, 68010 or 68020, from opcode_map.h, whether the build has the model or not); ea is - if the opcode
//        has no effective address in its low 6 bits. On the 68020 the coprocessor instructions are the line F opcodes
#include <stdio.h>
#include <string.h>

#include <set>

#include "m68k_core.h" // src/: the opcode table
#include "opcode_map.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

// The number of instruction opcodes of each model (without ILLEGAL, 4AFC, the instruction that takes the illegal
// instruction exception), from the counts in opcode_map.h. Also in tests/coverage/report.py and docs/testing.md
struct ModelInfo {
    const char* name;
    int model;        // the argument of findForm()
    int instructions; // all of them, the coprocessor instructions included
    int lineF;        // line F opcodes that are not an instruction
};
const ModelInfo kModels[] = {
    {"68000", 0, kCount68000, 4096},
    {"68010", 1, kCount68000 + kCount68010, 4096},
    {"68020", 2, kCount68000 + kCount68010 + kCount68020 + kCountCoprocessor, 4096 - kCountCoprocessor},
};

#define CHECK_OP(op, a, b)                                                                                \
    do {                                                                                                  \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);                 \
        if (va_ != vb_) {                                                                                 \
            if (failures < 50)                                                                            \
                printf("  %s:%d: opcode %04x: %s: got %llx, want %llx\n", __FILE__, __LINE__, op, #a, va_, vb_); \
            failures++;                                                                                   \
        }                                                                                                 \
    } while (0)

class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    int cpuSpace = 0; // CPU space cycles (68010: MOVES, BKPT; 68020: also the coprocessor interface)
    bool cpuSpaceRead(uint32_t, int, uint32_t&) override {
        cpuSpace++;
        return false; // nothing answers
    }
    bool cpuSpaceWrite(uint32_t, int, uint32_t) override {
        cpuSpace++;
        return false;
    }
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        write16(a, (uint16_t)(v >> 16), 0);
        write16(a + 2, (uint16_t)v, 0);
    }
};

Mem mem;

// Executes an opcode that is not an instruction. From chapter 6 (exception processing) and Table 8-14 (34 cycles for
// an illegal instruction) of the MC68000 User's Manual: the frame is 3 words, the SR and the PC of the opcode itself.
// S = 1, T = 0. The instruction is not executed, so no trace exception follows even with T = 1 (one would change the
// cycles and the SSP)
// On the 68010 (model 1): the 4-word frame with the format / vector offset word ($0, UM 6.3.10) and 38 cycles (UM
// Table 9-19 gives 38 for an illegal instruction; it has no line A or line F entry, and they take 38 here too).
// On the 68020 (model 2): the same frame (MC68020 UM Table 6-5, format $0), and no CPU space cycle: an opcode that is
// not an instruction does not ask a coprocessor. Its clocks are checked by m68020/timing_test.
void checkTrap(m68k::Cpu& cpu, int op, int vector, uint16_t sr, int model) {
    const bool m68010 = model >= 1; // the frame with the format word
    const uint32_t kPc = 0x1000, kSsp = 0x8000, kUsp = 0x7000;
    mem.write16(kPc, (uint16_t)op, 0);
    mem.write16(kPc + 2, 0x1234, 0);
    mem.w32(kSsp - 8, 0xffffffff);
    mem.w32(kSsp - 4, 0xffffffff);
    m68k::Registers r;
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111110u + (uint32_t)i;
    for (int i = 0; i < 7; i++) r.a[i] = 0x6000u + 0x10u * (uint32_t)i;
    r.usp = kUsp;
    r.ssp = kSsp;
    r.sr = sr;
    r.pc = kPc;
    r.prefetch[0] = (uint16_t)op;
    r.prefetch[1] = 0x1234;
    cpu.setRegisters(r);
    mem.cpuSpace = 0;
    int cycles = cpu.step();
    m68k::Registers a;
    cpu.getRegisters(a);
    CHECK_OP(op, a.pc, 0x4000u + 0x10u * (uint32_t)vector);
    const uint32_t frame = m68010 ? kSsp - 8 : kSsp - 6;
    CHECK_OP(op, a.ssp, frame);
    CHECK_OP(op, a.usp, kUsp);
    CHECK_OP(op, a.sr, (sr & 0x5fff) | 0x2000);
    CHECK_OP(op, mem.read16(frame, 0), sr);
    CHECK_OP(op, mem.read16(frame + 2, 0), 0);
    CHECK_OP(op, mem.read16(frame + 4, 0), kPc);
    if (m68010)
        CHECK_OP(op, mem.read16(kSsp - 2, 0), (uint32_t)vector * 4); // the format / vector offset word
    else
        CHECK_OP(op, mem.read16(kSsp - 8, 0), 0xffff); // below the 3-word frame: untouched
    if (model < 2) CHECK_OP(op, cycles, m68010 ? 38 : 34);
    CHECK_OP(op, mem.cpuSpace, 0);
    CHECK_OP(op, memcmp(a.d, r.d, sizeof r.d), 0);
    CHECK_OP(op, memcmp(a.a, r.a, sizeof r.a), 0);
}

// The checks for one model's table: T is Table68000, Table68010 or Table68020
template <typename T> void checkModel(const ModelInfo& info) {
    typedef typename T::Handler Handler;
    static m68k::Cpu cpu(&mem);
    static const m68k::Model kModel[] = {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020};
    if (!cpu.setModel(kModel[info.model])) failures++; // also builds its table
    for (int v = 2; v < 64; v++) {
        mem.w32((uint32_t)v * 4, 0x4000u + 0x10u * (uint32_t)v);
        mem.write16(0x4000u + 0x10u * (uint32_t)v, 0x4e71, 0);
    }
    const Handler illegal = T::illegal();
    const Handler lineA = T::lineA();
    const Handler lineF = T::lineF();
    // The opcode table holds each distinct handler once (on the 68020 once per row of the timing tables, so it may
    // hold a handler more than once). buildTable() relies on there being at most MAX_HANDLERS entries: count the
    // handlers from decode() here, and check that the table gives the handler decode() gives for every opcode.
    std::set<Handler> distinct;
    for (int op = 0; op < 65536; op++) distinct.insert(T::decode((uint16_t)op));
    const size_t count = (size_t)T::count();
    const bool countOk = info.model >= 2 ? count >= distinct.size() : count == distinct.size();
    if (T::count() > T::maxHandlers() || !countOk) {
        printf("  %d distinct handlers from decode(), %d in the table, MAX_HANDLERS is %d\n", (int)distinct.size(),
               T::count(), T::maxHandlers());
        failures++;
    }
    for (int op = 0; op < 65536; op++) {
        if (T::index()[op] >= T::count() || T::handlers()[T::index()[op]] != T::decode((uint16_t)op)) {
            printf("  opcode %04x: the table does not give the handler that decode() gives\n", op);
            failures++;
        }
    }
    int valid = 0, invalid[3] = {0, 0, 0};
    for (int op = 0; op < 65536; op++) {
        const Form* f = findForm(op, info.model);
        Handler h = T::handlers()[T::index()[op]];
        if (f == &kAmbiguous) {
            printf("  opcode %04x: more than one entry in opcode_map.h\n", op);
            failures++;
        }
        if (f) {
            valid++;
            if (h == illegal || h == lineA || h == lineF) {
                printf("  opcode %04x: %s is not implemented\n", op, f->name);
                failures++;
            }
            continue;
        }
        // ILLEGAL (4AFC) is here too (vector 4)
        int line = op >> 12;
        int vector = line == 10 ? 10 : line == 15 ? 11 : 4;
        invalid[line == 10 ? 1 : line == 15 ? 2 : 0]++;
        static const uint16_t kSr[4] = {0x2700, 0x0000, 0xa71f, 0x8015};
        for (uint16_t sr : kSr) checkTrap(cpu, op, vector, sr, info.model);
    }
    // The numbers in docs/testing.md and in the coverage denominators. Line A has 4,096 opcodes; line F as many, less
    // the coprocessor instructions of the 68020
    CHECK_OP(0, valid, info.instructions);
    CHECK_OP(0xa000, invalid[1], 4096);
    CHECK_OP(0xf000, invalid[2], info.lineF);
    printf("%s: instructions: %d, illegal: %d, line A: %d, line F: %d\n", info.name, valid, invalid[0], invalid[1],
           invalid[2]);
}

} // namespace

int main(int argc, char** argv) {
    if ((argc == 2 || argc == 3) && strcmp(argv[1], "--list") == 0) {
        const ModelInfo* info = nullptr;
        for (const ModelInfo& m : kModels)
            if (strcmp(argc == 3 ? argv[2] : "68000", m.name) == 0) info = &m;
        if (!info) {
            fprintf(stderr, "--list: the model is 68000, 68010 or 68020\n");
            return 2;
        }
        int listed = 0;
        for (int op = 0; op < 65536; op++) {
            const Form* f = findForm(op, info->model);
            if (!f) continue;
            printf("%04x %s %s\n", op, f->ea ? "ea" : "-", f->name);
            listed++;
        }
        return failures || listed != info->instructions ? 1 : 0;
    }

    checkModel<m68k::detail::Table68000>(kModels[0]);
#ifdef YAC68K_WITH_68010
    checkModel<m68k::detail::Table68010>(kModels[1]);
#endif
#ifdef YAC68K_WITH_68020
    checkModel<m68k::detail::Table68020>(kModels[2]);
#endif
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
