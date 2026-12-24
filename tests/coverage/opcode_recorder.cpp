// Records which opcodes were executed (linked into the tests only in the coverage build, YAC68K_COVERAGE).
// Without changing the core or the tests, it replaces every entry of the opcode table of each model in the build
// (Core<0>::handlers_ through detail::Table68000, and Table68010 / Table68020 with YAC68K_WITH_68010 /
// YAC68K_WITH_68020) with a recording function. At exit it writes <pid>.<model>.ops (model 68000, 68010 or 68020; the
// 68EC020 shares the 68020's table) into the directory in the environment variable YAC68K_OPCODE_DIR: 65,536
// characters,
//   0: not executed
//   1: started, but not completed: a bus error, an address error, a reserved extension word (the handler leaves with
//      longjmp), or an exception in place of the instruction (privilege violation, illegal instruction, line A /
//      line F, also a coprocessor instruction without an answer and BKPT without one: the handler returns with
//      noTrace_ set)
//   2: executed to the end. BRA and BSR with an odd 8-bit displacement always end in an address error, so they count
//      as 2 if A7 was even at the start (the push of BSR does not take an address error and it reaches the branch);
//      on the 68020, $60FF and $61FF are BRA.L and BSR.L and follow the rule of every instruction.
// Limits: a coprocessor instruction that waits for a busy coprocessor returns with noTrace_ set and is finished by a
// later step without the table, so it counts 1 unless a run without waiting completes it. An instruction that ends in
// an exception that is traced (TRAP, a taken TRAPcc or CHK, the format error of CALLM / RTM) counts 2.
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "m68k_core.h" // src/: the opcode tables
#include "yac68k/m68k.h"

namespace {

class NoBus : public m68k::Bus {
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t, int) override { return 0; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t, uint16_t, int) override {}
};

NoBus bus;

// One model: T is its table (detail::Table68000 ...), MODEL the template argument of its core, NAME its file name part
template <typename T, int MODEL> struct Model {
    static typename T::Handler original[65536];
    static char seen[65536];

    static void record(m68k::detail::Core<MODEL>* cpu, uint16_t op) {
        if (seen[op] == '0') seen[op] = '1';
        const bool shortBranch = MODEL < 2 || (op & 0xff) != 0xff;
        if ((op & 0xfe01) == 0x6001 && shortBranch && !(cpu->a_[7] & 1)) seen[op] = '2';
        original[op](cpu, op); // a group 0 exception leaves with longjmp and does not return here
        if (!cpu->noTrace_) seen[op] = '2'; // an exception in place of the instruction returns with noTrace_ set
    }

    // Replaces the handlers of the table; the table is built by the first Cpu of the model
    static void install(m68k::Cpu& cpu, m68k::Model model) {
        if (!cpu.setModel(model)) {
            fprintf(stderr, "opcode_recorder: the build does not have model %d\n", (int)model);
            _exit(1);
        }
        for (int op = 0; op < 65536; op++) {
            original[op] = T::handlers()[T::index()[op]];
            seen[op] = '0';
        }
        // record() gets the opcode, so every handler of the table can be replaced by it
        for (int i = 0; i < T::count(); i++) T::handlers()[i] = record;
    }

    static void dump(const char* dir, const char* name) {
        char path[1024];
        snprintf(path, sizeof path, "%s/%ld.%s.ops", dir, (long)getpid(), name);
        FILE* f = fopen(path, "wb");
        if (!f || fwrite(seen, 1, sizeof seen, f) != sizeof seen || fclose(f) != 0) {
            fprintf(stderr, "%s: cannot write\n", path);
            _exit(1);
        }
    }
};
template <typename T, int MODEL> typename T::Handler Model<T, MODEL>::original[65536];
template <typename T, int MODEL> char Model<T, MODEL>::seen[65536];

typedef Model<m68k::detail::Table68000, 0> M68000;
#ifdef YAC68K_WITH_68010
typedef Model<m68k::detail::Table68010, 1> M68010;
#endif
#ifdef YAC68K_WITH_68020
typedef Model<m68k::detail::Table68020, 2> M68020;
#endif

void dump() {
    const char* dir = getenv("YAC68K_OPCODE_DIR");
    if (!dir) return;
    M68000::dump(dir, "68000");
#ifdef YAC68K_WITH_68010
    M68010::dump(dir, "68010");
#endif
#ifdef YAC68K_WITH_68020
    M68020::dump(dir, "68020");
#endif
}

struct Recorder {
    Recorder() {
        static m68k::Cpu cpu(&bus); // the first Cpu builds the 68000's table
        M68000::install(cpu, m68k::Model::M68000);
#ifdef YAC68K_WITH_68010
        M68010::install(cpu, m68k::Model::M68010);
#endif
#ifdef YAC68K_WITH_68020
        M68020::install(cpu, m68k::Model::M68020);
#endif
        atexit(dump);
    }
} recorder;

} // namespace
