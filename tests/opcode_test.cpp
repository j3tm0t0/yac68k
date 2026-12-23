// Checks, for all 65,536 opcodes, whether the core treats each one as a 68000 instruction or not.
//
// - The expected table is opcode_map.h (written from the M68000 Family Programmer's Reference Manual, independently
//   of the core's decoder).
// - Each opcode that is not an instruction is executed, and the result of the illegal instruction / line A / line F
//   exception (vector, frame, SR, registers, cycles) is checked.
// - For opcodes that are instructions, the test only checks that they are not mapped to the illegal instruction,
//   line A or line F handlers, and does not execute them (so that tests/coverage counts an opcode as executed only
//   from tests that check its result, and from SingleStepTests).
//
// Usage: yac68k_opcode_test [--list]    --list prints "opcode name" for every instruction
#include <stdio.h>
#include <string.h>

#include <set>

#include "opcode_map.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

// The number of instruction opcodes (without ILLEGAL, 4AFC, the instruction that takes the illegal instruction
// exception). Also in tests/coverage/report.py and docs/testing.md
const int kInstructions = 45815;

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
void checkTrap(m68k::Cpu& cpu, int op, int vector, uint16_t sr) {
    const uint32_t kPc = 0x1000, kSsp = 0x8000, kUsp = 0x7000;
    mem.write16(kPc, (uint16_t)op, 0);
    mem.write16(kPc + 2, 0x1234, 0);
    mem.w32(kSsp - 6, 0xffffffff);
    mem.write16(kSsp - 2, 0xffff, 0);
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
    CHECK_OP(op, a.ssp, kSsp - 6);
    CHECK_OP(op, a.usp, kUsp);
    CHECK_OP(op, a.sr, (sr & 0x5fff) | 0x2000);
    CHECK_OP(op, mem.read16(kSsp - 6, 0), sr);
    CHECK_OP(op, mem.read16(kSsp - 4, 0), 0);
    CHECK_OP(op, mem.read16(kSsp - 2, 0), kPc);
    CHECK_OP(op, cycles, 34);
    CHECK_OP(op, memcmp(a.d, r.d, sizeof r.d), 0);
    CHECK_OP(op, memcmp(a.a, r.a, sizeof r.a), 0);
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && strcmp(argv[1], "--list") == 0) {
        int listed = 0;
        for (int op = 0; op < 65536; op++) {
            const Form* f = findForm(op);
            if (!f) continue;
            printf("%04x %s\n", op, f->name);
            listed++;
        }
        return failures || listed != kInstructions ? 1 : 0;
    }

    static m68k::Cpu cpu(&mem);
    for (int v = 2; v < 64; v++) {
        mem.w32((uint32_t)v * 4, 0x4000u + 0x10u * (uint32_t)v);
        mem.write16(0x4000u + 0x10u * (uint32_t)v, 0x4e71, 0);
    }
    const m68k::Cpu::Handler illegal = &m68k::Cpu::thunk<&m68k::Cpu::opIllegal>;
    const m68k::Cpu::Handler lineA = &m68k::Cpu::thunk<&m68k::Cpu::opLineA>;
    const m68k::Cpu::Handler lineF = &m68k::Cpu::thunk<&m68k::Cpu::opLineF>;
    // The opcode table holds each distinct handler once. buildTable() relies on there being at most MAX_HANDLERS of
    // them: count them from decode() here, and check that the table gives the handler decode() gives for every opcode.
    std::set<m68k::Cpu::Handler> distinct;
    for (int op = 0; op < 65536; op++) distinct.insert(m68k::Cpu::decode((uint16_t)op));
    if (distinct.size() > (size_t)m68k::Cpu::MAX_HANDLERS || (size_t)m68k::Cpu::handlerCount_ != distinct.size()) {
        printf("  %d distinct handlers from decode(), %d in the table, MAX_HANDLERS is %d\n", (int)distinct.size(),
               m68k::Cpu::handlerCount_, m68k::Cpu::MAX_HANDLERS);
        failures++;
    }
    for (int op = 0; op < 65536; op++) {
        if (m68k::Cpu::index_[op] >= m68k::Cpu::handlerCount_ ||
            m68k::Cpu::handlers_[m68k::Cpu::index_[op]] != m68k::Cpu::decode((uint16_t)op)) {
            printf("  opcode %04x: the table does not give the handler that decode() gives\n", op);
            failures++;
        }
    }
    int valid = 0, invalid[3] = {0, 0, 0};
    for (int op = 0; op < 65536; op++) {
        const Form* f = findForm(op);
        m68k::Cpu::Handler h = m68k::Cpu::handlers_[m68k::Cpu::index_[op]];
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
        for (uint16_t sr : kSr) checkTrap(cpu, op, vector, sr);
    }
    // The numbers in docs/testing.md and in the coverage denominators. Line A and line F have 4,096 opcodes each
    CHECK_OP(0, valid, kInstructions);
    CHECK_OP(0xa000, invalid[1], 4096);
    CHECK_OP(0xf000, invalid[2], 4096);
    printf("instructions: %d, illegal: %d, line A: %d, line F: %d\n", valid, invalid[0], invalid[1], invalid[2]);
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
