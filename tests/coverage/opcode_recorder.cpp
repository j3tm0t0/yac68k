// Records which opcodes were executed (linked into the tests only in the coverage build, YAC68K_COVERAGE).
// Without changing the core or the tests, it replaces every entry of the opcode table (Core<0>::handlers_, through
// detail::Table68000) with a recording function. At exit it writes <pid>.ops into the directory in the environment
// variable YAC68K_OPCODE_DIR:
// 65,536 characters,
//   0: not executed
//   1: started, but not completed because of a bus error, an address error or a privilege violation
//   2: executed to the end. BRA and BSR with an odd 8-bit displacement always end in an address error, so they count
//      as 2 if A7 was even at the start (the push of BSR does not take an address error and it reaches the branch)
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "m68k_core.h" // src/: the opcode table
#include "yac68k/m68k.h"

namespace {

typedef m68k::detail::Table68000 T;
T::Handler original[65536];
char seen[65536];

void record(m68k::detail::Core<0>* cpu, uint16_t op) {
    if (seen[op] == '0') seen[op] = '1';
    if ((op & 0xfe01) == 0x6001 && !(cpu->a_[7] & 1)) seen[op] = '2';
    original[op](cpu, op); // a group 0 exception leaves with longjmp and does not return here
    if (!cpu->noTrace_) seen[op] = '2'; // a privilege violation (or illegal instruction) returns with noTrace_ set
}

void dump() {
    const char* dir = getenv("YAC68K_OPCODE_DIR");
    if (!dir) return;
    char path[1024];
    snprintf(path, sizeof path, "%s/%ld.ops", dir, (long)getpid());
    FILE* f = fopen(path, "wb");
    if (!f || fwrite(seen, 1, sizeof seen, f) != sizeof seen || fclose(f) != 0) {
        fprintf(stderr, "%s: cannot write\n", path);
        _exit(1);
    }
}

class NoBus : public m68k::Bus {
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t, int) override { return 0; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t, uint16_t, int) override {}
};

struct Recorder {
    Recorder() {
        static NoBus bus;
        static m68k::Cpu cpu(&bus); // the first Cpu builds the table
        for (int op = 0; op < 65536; op++) {
            original[op] = T::handlers()[T::index()[op]];
            seen[op] = '0';
        }
        // record() gets the opcode, so every handler of the table can be replaced by it
        for (int i = 0; i < T::count(); i++) T::handlers()[i] = record;
        atexit(dump);
    }
} recorder;

} // namespace
