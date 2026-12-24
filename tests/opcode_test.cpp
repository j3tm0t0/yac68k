// Checks, for all 65,536 opcodes, whether the core treats each one as a 68000 instruction or not, and the same for the
// 68010, 68020, 68030 and 68040 in builds with them.
//
// - The expected table is opcode_map.h (written from the M68000 Family Programmer's Reference Manual, independently
//   of the core's decoder).
// - Each opcode that is not an instruction is executed, and the result of the illegal instruction / line A / line F
//   exception (vector, frame, SR, registers, cycles) is checked.
// - For opcodes that are instructions, the test only checks that they are not mapped to the illegal instruction,
//   line A or line F handlers, and does not execute them (so that tests/coverage counts an opcode as executed only
//   from tests that check its result, and from SingleStepTests).
//
// - For the 68020, 68030 and 68040 (kLaterForms in opcode_map.h): an instruction must not have the illegal
//   instruction, line A or line F handler, and every other opcode must have the one of its line; a PENDING form (an
//   instruction the core does not have yet) has line F, a PRIVILEGED word a handler of its own. The exceptions of
//   these models are checked by their own tests.
//
// Usage: yac68k_opcode_test [--list [MODEL]]   --list prints "opcode ea group name" for every instruction of the
//        68000, or of MODEL (68000, 68010, 68020, 68030, 68040); ea is - if the opcode has no effective address in its
//        low 6 bits. group is the opcode that stands for it in the coverage: itself, or for a coprocessor form the
//        same word with ID 1, as each form counts once whatever the ID (tests/coverage)
#include <stdio.h>
#include <string.h>

#include <set>

#include "m68k_core.h" // src/: the opcode table
#include "opcode_map.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#endif

namespace {

int failures = 0;

// The number of instruction opcodes (without ILLEGAL, 4AFC, the instruction that takes the illegal instruction
// exception). Also in tests/coverage/report.py and docs/testing.md
const int kInstructions = 45815;
// The 68010 adds MOVE from CCR (50 opcodes: the data alterable modes), RTD, the two MOVEC opcodes, MOVES (42
// memory alterable modes in 3 sizes) and BKPT (8)
const int kInstructions68010 = kInstructions + 50 + 1 + 2 + 3 * 42 + 8;
// The instructions of the later models, counted by hand from kLaterForms (opcode_map.h), so that a change of the map
// shows here too. The 68020 adds to the 68010's: CMPI (PC) 6, TST 25, CHK2/CMP2 84, RTM 16, CALLM 28, CAS 126, CAS2 2,
// CHK.L 424, LINK.L 8, EXTB.L 8, MULU.L/MULS.L 53, DIVU.L/DIVS.L 53, TRAPcc 48, PACK 128, UNPK 128, the bit fields
// 280 and the 323 coprocessor words for each of the 8 IDs
const int kInstructions68020 = kInstructions68010 + 6 + 25 + 84 + 16 + 28 + 126 + 2 + 424 + 8 + 8 + 53 + 53 + 48 +
                               128 + 128 + 280 + 8 * 323;
// The 68030: without RTM and CALLM, and ID 0 is the PMMU's (27 words), not a coprocessor's
const int kInstructions68030 = kInstructions68020 - 16 - 28 - 323 + 27;
// The 68040: without RTM, CALLM and the coprocessors; the FPU's 323 words, CINV and CPUSH 192, PFLUSH 32, PTEST 16, and
// MOVE16 40
const int kInstructions68040 = kInstructions68020 - 16 - 28 - 8 * 323 + 323 + 192 + 32 + 16 + 40;
// The 68060 so far: as the 68040, but no MOVE16 (40) yet, of the FPU only FSAVE (34) and FRESTORE (36), PLPA (16) for
// PTEST (16), and LPSTOP (1)
const int kInstructions68060 = kInstructions68040 - 40 - 323 + 34 + 36 - 16 + 16 + 1;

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
// On the 68010 (m68010): the 4-word frame with the format / vector offset word ($0, UM 6.3.10) and 38 cycles (UM
// Table 9-19 gives 38 for an illegal instruction; it has no line A or line F entry, and they take 38 here too)
void checkTrap(m68k::Cpu& cpu, int op, int vector, uint16_t sr, bool m68010) {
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
    CHECK_OP(op, cycles, m68010 ? 38 : 34);
    CHECK_OP(op, memcmp(a.d, r.d, sizeof r.d), 0);
    CHECK_OP(op, memcmp(a.a, r.a, sizeof r.a), 0);
}

// The checks for one model's table: T is Table68000 or Table68010
template <typename T> void checkModel(bool m68010, int instructions) {
    typedef typename T::Handler Handler;
    static m68k::Cpu cpu(&mem);
    if (m68010 && !cpu.setModel(m68k::Model::M68010)) failures++; // also builds its table
    for (int v = 2; v < 64; v++) {
        mem.w32((uint32_t)v * 4, 0x4000u + 0x10u * (uint32_t)v);
        mem.write16(0x4000u + 0x10u * (uint32_t)v, 0x4e71, 0);
    }
    const Handler illegal = T::illegal();
    const Handler lineA = T::lineA();
    const Handler lineF = T::lineF();
    // The opcode table holds each distinct handler once. buildTable() relies on there being at most MAX_HANDLERS of
    // them: count them from decode() here, and check that the table gives the handler decode() gives for every opcode.
    std::set<Handler> distinct;
    for (int op = 0; op < 65536; op++) distinct.insert(T::decode((uint16_t)op));
    if (distinct.size() > (size_t)T::maxHandlers() || (size_t)T::count() != distinct.size()) {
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
        const Form* f = findForm(op, m68010);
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
        for (uint16_t sr : kSr) checkTrap(cpu, op, vector, sr, m68010);
    }
    // The numbers in docs/testing.md and in the coverage denominators. Line A and line F have 4,096 opcodes each
    CHECK_OP(0, valid, instructions);
    CHECK_OP(0xa000, invalid[1], 4096);
    CHECK_OP(0xf000, invalid[2], 4096);
    printf("%s: instructions: %d, illegal: %d, line A: %d, line F: %d\n", m68010 ? "68010" : "68000", valid,
           invalid[0], invalid[1], invalid[2]);
}

// The 68020 and later: the map against the table (kLaterForms in opcode_map.h)
template <typename T> void checkLater(unsigned model, const char* name, int instructions) {
    typedef typename T::Handler Handler;
    const Handler illegal = T::illegal(), lineA = T::lineA(), lineF = T::lineF();
    int valid = 0, pending = 0, privileged = 0, traps = 0;
    for (int op = 0; op < 65536; op++) {
        const Match m = findModelForm(op, model);
        const Handler h = T::handlers()[T::index()[op]];
        if (m.ambiguous) {
            printf("  %s: opcode %04x: more than one entry in opcode_map.h\n", name, op);
            failures++;
        }
        const bool trap = h == illegal || h == lineA || h == lineF;
        const int line = op >> 12;
        const Handler own = line == 10 ? lineA : line == 15 ? lineF : illegal;
        if (m.name && m.kind == INSTRUCTION) {
            valid++;
            if (trap) {
                printf("  %s: opcode %04x: %s is not implemented\n", name, op, m.name);
                failures++;
            }
        } else if (m.name && m.kind == PENDING) {
            pending++;
            if (h != lineF) {
                printf("  %s: opcode %04x: %s is implemented: it is no longer PENDING in opcode_map.h\n", name, op,
                       m.name);
                failures++;
            }
        } else if (m.name) {
            privileged++;
            if (trap) {
                printf("  %s: opcode %04x: %s should be privileged\n", name, op, m.name);
                failures++;
            }
        } else {
            traps++;
            if (h != own) {
                printf("  %s: opcode %04x: not an instruction, but not the %s handler\n", name, op,
                       line == 10 ? "line A" : line == 15 ? "line F" : "illegal instruction");
                failures++;
            }
        }
    }
    CHECK_OP(0, valid, instructions);
    printf("%s: instructions: %d, pending: %d, privileged: %d, others: %d\n", name, valid, pending, privileged, traps);
}

const struct {
    const char* name;
    unsigned model;
    int instructions;
} kModels[] = {{"68000", M68000, kInstructions},
               {"68010", M68010, kInstructions68010},
               {"68020", M68020, kInstructions68020},
               {"68030", M68030, kInstructions68030},
               {"68040", M68040, kInstructions68040},
               {"68060", M68060, kInstructions68060}};

} // namespace

int main(int argc, char** argv) {
    if ((argc == 2 || argc == 3) && strcmp(argv[1], "--list") == 0) {
        unsigned model = argc == 2 ? (unsigned)M68000 : 0u;
        int instructions = kInstructions;
        for (const auto& k : kModels)
            if (argc == 3 && strcmp(argv[2], k.name) == 0) model = k.model, instructions = k.instructions;
        if (!model) {
            fprintf(stderr, "unknown model %s\n", argv[2]);
            return 2;
        }
        int listed = 0;
        for (int op = 0; op < 65536; op++) {
            const Match m = findModelForm(op, model);
            if (!m.name || m.kind != INSTRUCTION || m.ambiguous) continue;
            const int group = m.coprocessor ? (op & 0xf1ff) | 0x0200 : op;
            printf("%04x %s %04x %s\n", op, m.ea ? "ea" : "-", group, m.name);
            listed++;
        }
        if (listed != instructions) fprintf(stderr, "%d instructions listed, expected %d\n", listed, instructions);
        return failures || listed != instructions ? 1 : 0;
    }

    checkModel<m68k::detail::Table68000>(false, kInstructions);
#ifdef YAC68K_WITH_68010
    checkModel<m68k::detail::Table68010>(true, kInstructions68010);
#endif
#ifdef YAC68K_WITH_68020
    {
        static m68k::Cpu cpu(&mem);
        if (!cpu.setModel(m68k::Model::M68020)) failures++; // builds its table
        checkLater<m68k::detail::Table68020>(M68020, "68020", kInstructions68020);
    }
#endif
#ifdef YAC68K_WITH_68030
    {
        static m68k::Cpu cpu(&mem);
        if (!cpu.setModel(m68k::Model::M68030)) failures++;
        checkLater<m68k::detail::Table68030>(M68030, "68030", kInstructions68030);
    }
#endif
#ifdef YAC68K_WITH_68040
    {
        static m68k::Cpu cpu(&mem);
        static m68k::M68040Unit unit;
        static m68k::M68040Fpu fpu;
        if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) failures++;
        checkLater<m68k::detail::Table68040>(M68040, "68040", kInstructions68040);
    }
#endif
#ifdef YAC68K_WITH_68060
    {
        static m68k::Cpu cpu(&mem);
        static m68k::M68060Unit unit;
        static m68k::M68060Fpu fpu;
        if (!cpu.set68060(&unit, &fpu) || !cpu.setModel(m68k::Model::M68060)) failures++;
        checkLater<m68k::detail::Table68060>(M68060, "68060", kInstructions68060);
    }
#endif
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
