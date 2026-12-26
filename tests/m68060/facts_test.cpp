// What the core of the MC68060 keeps about each opcode (Fact060 in src/m68k_core.h, through the hook Facts68060): the
// table against the function that fills it, and the length of an instruction from its opcode and first extension word
// against the PC after it has run. Also that no branch has a flag that would need endVaries060(). The times themselves
// are checked by timing_test and timing_rules_test.
#include <stdio.h>
#include <string.h>

#include "m68k_core.h" // src/: the table
#include "model_bus.h"

using namespace m68060_test;
using m68k::detail::Fact060;
using m68k::detail::Facts68060;

static Mem mem;
static Storage storage;

// The opcodes that no run here can follow to the next instruction: they always branch, trap or stop
static bool leaves(int op) {
    return op == 0x4e72 || op == 0xf800 ||                                              // STOP, LPSTOP
           (op & 0xfe00) == 0x6000 || (op & 0xff80) == 0x4e80 ||                        // BRA, BSR, JMP, JSR
           (op >= 0x4e73 && op <= 0x4e77 && op != 0x4e76) || (op & 0xfff0) == 0x4e40 || // RTE, RTD, RTS, RTR, TRAP
           (op & 0xfff8) == 0x4848 || op == 0x4ac8 || op == 0x4afc ||                   // BKPT, HALT, ILLEGAL
           op == 0x50fa || op == 0x50fb || op == 0x50fc ||                              // TRAPT
           (op & 0xf000) == 0xa000;
}

int main() {
    if (!has(Model::M68060)) {
        printf("PASSED (no MC68060 in this build)\n");
        return 0;
    }
    static m68k::Cpu cpu(&mem);
    fill(mem);
    expect("start", "setModel()", cpu.set68060(&storage.unit, &storage.fpu) && cpu.setModel(Model::M68060));
    mem.cpu = &cpu;
    cpu.reset();
    // An opcode without room for its record would have record 0
    expect("table", "MAX_FACTS060 is too small", Facts68060::count() < Facts68060::maxFacts() - 1);

    // The first extension word and the next ones. The formats of the FPU's operands in memory; FMOVE and FMOVEM of its
    // control registers; its registers; STOP and LPSTOP with S set
    static const uint16_t words[][2] = {
        {0x0010, 0x0010}, {0x0000, 0x0010}, {0x2700, 0x2700}, {0x01c0, 0x2700}, {0x4000, 0x4000},
        {0x4400, 0x4000}, {0x4800, 0x4000}, {0x5000, 0x4000}, {0x5400, 0x4000}, {0x5800, 0x4000},
        {0x6000, 0x0010}, {0x6400, 0x0010}, {0x6800, 0x0010}, {0x7000, 0x0010}, {0x7400, 0x0010},
        {0x7800, 0x0010}, {0x8000, 0x0010}, {0x8400, 0x0010}, {0x8800, 0x0000}, {0x9000, 0x0000},
        {0x9800, 0x0000}, {0xa400, 0x0010}, {0xb000, 0x0010}, {0xd001, 0x0010}, {0xf001, 0x0010},
        {0xe001, 0x0010}};
    int checked = 0, unseen = 0;
    for (int op = 0; op < 65536; op++) {
        // endBranch060() looks at neither the extension word nor TIME, and endVaries060() does not know branches
        const unsigned varies = Facts68060::known((uint16_t)op).varies;
        expect("branch", "has another flag in varies",
               !(varies & Fact060::BRANCH) || varies == Fact060::BRANCH);
        bool ran = false;
        for (const uint16_t* w : words) {
            const bool fpu = (op & 0xffc0) == 0xf200;
            if (ran && !fpu) break;
            // Conditions both ways: the flags all clear, all set, and N alone
            for (int ccr = 0; ccr < 3 && !leaves(op); ccr++) {
                program(mem, (uint16_t)op, w[1]);
                if ((op & 0xffc0) == 0xf340) // FRESTORE: a NULL frame at (An)
                    for (uint32_t a = 0x2ff0; a < 0x3700; a += 4) mem.put(a, 4, 0);
                mem.put(CODE + 2, 2, w[0]);
                if ((op & 0xf000) == 0xf000) cpu.reset(); // no FP exception of the opcode before
                start(cpu, mem, (uint16_t)(S | (ccr == 0 ? 0 : ccr == 1 ? 31 : 8)));
                Registers r;
                cpu.getRegisters(r);
                // No division by 0, no trap of CHK, an even index; the counter of DBcc expires
                for (uint32_t& d : r.d) d = (op & 0xf0f8) == 0x50c8 ? 0 : 2;
                cpu.setRegisters(r);
                cpu.step();
                cpu.getRegisters(r);
                mem.undo();
                if (r.pc < CODE || r.pc > CODE + 2 * 11) continue; // an exception
                const bool branch = (op & 0xf000) == 0x6000 || (op & 0xff80) == 0xf280;
                char name[40];
                snprintf(name, sizeof name, "%04x %04x", op, w[0]);
                const uint32_t length = 2 * (uint32_t)Facts68060::words((uint16_t)op, w[0]);
                if (branch) {
                    const bool fbcc = (op & 0xf000) == 0xf000;
                    const int size = fbcc ? (op & 0x40 ? 4 : 2) : (op & 0xff) == 0 ? 2 : (op & 0xff) == 0xff ? 4 : 1;
                    const uint32_t to = size == 1   ? (uint32_t)(int8_t)op
                                        : size == 2 ? (uint32_t)(int16_t)w[0]
                                                    : (uint32_t)w[0] << 16 | w[1];
                    if (r.pc == CODE + 2 + to) continue; // it branched; it falls through with other flags
                }
                check(name, "length", r.pc - CODE, length);
                ran = true;
                break;
            }
        }
        if (!ran) {
            unseen++;
            continue;
        }
        checked++;
        char name[40];
        snprintf(name, sizeof name, "%04x", op);
        const Fact060 of = Facts68060::of((uint16_t)op, 0);
        expect(name, "not its record in the table", memcmp(&of, &Facts68060::known((uint16_t)op), sizeof of) == 0);
    }
    // Those of leaves(), and conditions of the FPU that hold after a reset
    static const uint16_t others[][3] = {
        {0x4e72, 0x2700, 2}, {0xf800, 0x01c0, 3}, {0x4e73, 0x4e71, 1}, {0x4e74, 0x0010, 2}, {0x4e75, 0x4e71, 1},
        {0x4e77, 0x4e71, 1}, {0x4e40, 0x4e71, 1}, {0x4848, 0x4e71, 1}, {0x6000, 0x0010, 2}, {0x60ff, 0x0010, 3},
        {0x6010, 0x4e71, 1}, {0x6100, 0x0010, 2}, {0x61ff, 0x0010, 3}, {0x6110, 0x4e71, 1}, {0x4ed0, 0x4e71, 1},
        {0x4eb8, 0x0010, 2}, {0x4ef9, 0x0010, 3}, {0x4efa, 0x0010, 2}, {0x4eb0, 0x0010, 2}, {0x50fa, 0x0010, 2},
        {0x50fb, 0x0010, 3}, {0x50fc, 0x4e71, 1}, {0xf28f, 0x0010, 2}, {0xf2cf, 0x0010, 3}};
    for (const uint16_t* o : others) {
        char name[40];
        snprintf(name, sizeof name, "%04x %04x", o[0], o[1]);
        check(name, "length", (unsigned long long)Facts68060::words(o[0], o[1]), o[2]);
    }
    expect("all", "fewer opcodes checked than before", checked >= 45100);
    printf("%d opcodes checked, %d not\n", checked, unseen);
    return summary();
}
