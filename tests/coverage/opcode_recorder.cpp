// Records which opcodes were executed (linked into the tests only in the coverage build, YAC68K_COVERAGE). Without
// changing the core or the tests, it replaces every entry of the opcode table of each model in the build
// (Core<M>::handlers_, through detail::Table68000 to Table68060) with a recording function. At exit it writes
// <pid>.<model>.ops for each model (68000, 68010, 68020, 68030, 68040, 68060; the 68EC020 shares the 68020's table)
// into the directory in the environment variable YAC68K_OPCODE_DIR: 65,536 characters,
//   0: not executed
//   1: started, but not completed because of a bus error, an address error or a privilege violation
//   2: executed to the end. BRA and BSR with an odd 8-bit displacement always end in an address error, so they count
//      as 2 if A7 was even at the start (the push of BSR does not take an address error and it reaches the branch). On
//      the 68020 and later, $FF is the 32-bit displacement, not an odd one. The same for all Bcc on the 68040 and
//      68060, which take the address error also when they do not branch (UM40 8-8). The instructions whose purpose is
//      an exception count as 2 when their handler returns: BKPT (the illegal instruction exception when no instruction
//      is given), on the 68060 MOVEP, CHK2, CMP2 and CAS2 (vector 61), and on the 68040 and 68060 TRAP, TRAPcc and
//      CHK, as there every exception but trace sets noTrace_ (no trace after it), which otherwise marks an instruction
//      that did not end.
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "m68k_core.h" // src/: the opcode tables
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#endif

#if defined(YAC68K_WITH_68010) || defined(YAC68K_WITH_68020) || defined(YAC68K_WITH_68030) || \
    defined(YAC68K_WITH_68040) || defined(YAC68K_WITH_68060)
#define YAC68K_OTHER_MODELS_IN_TEST 1
#endif

namespace {

template <typename T, int M> struct Recorder {
    static typename T::Handler original[65536];
    static char seen[65536];

    // BKPT, and on the 68040 and 68060 TRAP, TRAPcc and CHK (only the forms of these instructions: the opcodes of this
    // mask that are no instruction are not in the lists of opcode_test, and do not count)
    static bool trapping(uint16_t op) {
        if (M >= 1 && (op & 0xfff8) == 0x4848) return true;
        if (M < 4) return false;
        // 68060: MOVEP, CHK2 / CMP2 and CAS2 always take vector 61, FScc, FDBcc and FTRAPcc vector 11
        if (M == 6 && ((op & 0xf138) == 0x0108 || (op & 0xf9c0) == 0x00c0 || (op & 0xfdff) == 0x0cfc)) return true;
        if (M == 6 && (op & 0xffc0) == 0xf240) return true;
        const int cc = op & 0xf0ff;
        return (op & 0xfff0) == 0x4e40 || cc == 0x50fa || cc == 0x50fb || cc == 0x50fc || (op & 0xf1c0) == 0x4180 ||
               (op & 0xf1c0) == 0x4100;
    }

    static void record(m68k::detail::Core<M>* cpu, uint16_t op) {
        if (M == 4 && cpu->model_ != m68k::Model::M68040) return original[op](cpu, op); // the 68LC040 or 68EC040
        if (M == 6 && cpu->model_ != m68k::Model::M68060) return original[op](cpu, op); // the 68LC060 or 68EC060
        if (seen[op] == '0') seen[op] = '1';
        if ((op & (M < 4 ? 0xfe01 : 0xf001)) == 0x6001 && (M < 2 || (op & 0xff) != 0xff) && !(cpu->a_[7] & 1))
            seen[op] = '2';
        original[op](cpu, op); // a group 0 exception leaves with longjmp and does not return here
        // A privilege violation or an illegal instruction (on the 68040 and 68060 every exception but trace) sets
        // noTrace_
        if (!cpu->noTrace_ || trapping(op)) seen[op] = '2';
    }

    // Call when the model's table is built
    static void hook() {
        for (int op = 0; op < 65536; op++) {
            original[op] = T::handlers()[T::index()[op]];
            seen[op] = '0';
        }
        // record() gets the opcode, so every handler of the table can be replaced by it
        for (int i = 0; i < T::count(); i++) T::handlers()[i] = record;
    }

    static void dump(const char* model) {
        const char* dir = getenv("YAC68K_OPCODE_DIR");
        if (!dir) return;
        char path[1024];
        snprintf(path, sizeof path, "%s/%ld.%s.ops", dir, (long)getpid(), model);
        FILE* f = fopen(path, "wb");
        if (!f || fwrite(seen, 1, sizeof seen, f) != sizeof seen || fclose(f) != 0) {
            fprintf(stderr, "%s: cannot write\n", path);
            _exit(1);
        }
    }
};
template <typename T, int M> typename T::Handler Recorder<T, M>::original[65536];
template <typename T, int M> char Recorder<T, M>::seen[65536];

typedef Recorder<m68k::detail::Table68000, 0> R68000;
#ifdef YAC68K_WITH_68010
typedef Recorder<m68k::detail::Table68010, 1> R68010;
#endif
#ifdef YAC68K_WITH_68020
typedef Recorder<m68k::detail::Table68020, 2> R68020;
#endif
#ifdef YAC68K_WITH_68030
typedef Recorder<m68k::detail::Table68030, 3> R68030;
#endif
#ifdef YAC68K_WITH_68040
typedef Recorder<m68k::detail::Table68040, 4> R68040;
#endif
#ifdef YAC68K_WITH_68060
typedef Recorder<m68k::detail::Table68060, 6> R68060;
#endif

void dumpAll() {
    R68000::dump("68000");
#ifdef YAC68K_WITH_68010
    R68010::dump("68010");
#endif
#ifdef YAC68K_WITH_68020
    R68020::dump("68020");
#endif
#ifdef YAC68K_WITH_68030
    R68030::dump("68030");
#endif
#ifdef YAC68K_WITH_68040
    R68040::dump("68040");
#endif
#ifdef YAC68K_WITH_68060
    R68060::dump("68060");
#endif
}

class NoBus : public m68k::Bus {
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t, int) override { return 0; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t, uint16_t, int) override {}
};

#ifdef YAC68K_OTHER_MODELS_IN_TEST
// A model's table is built when a Cpu first becomes that model: this Cpu becomes each of them once, before main()
void become(m68k::Cpu& cpu, m68k::Model model) {
    if (!cpu.setModel(model)) {
        fprintf(stderr, "opcode_recorder: setModel() failed\n");
        _exit(1);
    }
}
#endif

struct Start {
    Start() {
        static NoBus bus;
        static m68k::Cpu cpu(&bus); // the first Cpu builds the 68000's table
        R68000::hook();
#ifdef YAC68K_WITH_68010
        become(cpu, m68k::Model::M68010);
        R68010::hook();
#endif
#ifdef YAC68K_WITH_68020
        become(cpu, m68k::Model::M68020);
        R68020::hook();
#endif
#ifdef YAC68K_WITH_68030
        become(cpu, m68k::Model::M68030);
        R68030::hook();
#endif
#ifdef YAC68K_WITH_68040
        static m68k::M68040Unit unit;
        static m68k::M68040Fpu fpu;
        if (!cpu.set68040(&unit, &fpu)) {
            fprintf(stderr, "opcode_recorder: set68040() failed\n");
            _exit(1);
        }
        become(cpu, m68k::Model::M68040);
        R68040::hook();
#endif
#ifdef YAC68K_WITH_68060
        static m68k::M68060Unit unit060;
        static m68k::M68060Fpu fpu060;
        if (!cpu.set68060(&unit060, &fpu060)) {
            fprintf(stderr, "opcode_recorder: set68060() failed\n");
            _exit(1);
        }
        become(cpu, m68k::Model::M68060);
        R68060::hook();
#endif
        atexit(dumpAll);
    }
} start;

} // namespace
