// What the MC68010 tests share: the names of the public API they use, and a bus that logs each access and can fail one.
#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pending.h"
#include "yac68k/m68k.h"

namespace m68010 {

// ---- The API of the 68010. Only this block and Mem's overrides name it ----

struct Cpu : m68k::Cpu {
    explicit Cpu(m68k::Bus* bus) : m68k::Cpu(bus) {
        if (setModel(m68k::Model::M68010)) return;
        printf("FAIL: the library was built without the MC68010\n");
        exit(1);
    }
};
// The registers, with the control registers of the 68010
struct Registers : m68k::Registers {
    uint32_t vbr, sfc, dfc;
};
inline void setRegisters(m68k::Cpu& cpu, const Registers& r) {
    cpu.setRegisters(r);
    if (cpu.model() != m68k::Model::M68010) return;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = r.vbr;
    c.sfc = r.sfc;
    c.dfc = r.dfc;
    if (cpu.setControlRegisters(c)) return;
    printf("FAIL: setControlRegisters() refused VBR %lx, SFC %lx, DFC %lx\n", (unsigned long)c.vbr, (unsigned long)c.sfc,
           (unsigned long)c.dfc);
    exit(1);
}
inline Registers registers(const m68k::Cpu& cpu) {
    Registers r;
    memset(&r, 0, sizeof r);
    cpu.getRegisters(r);
    if (cpu.model() != m68k::Model::M68010) return r;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    r.vbr = c.vbr;
    r.sfc = c.sfc;
    r.dfc = c.dfc;
    return r;
}

// ---- Checks ----

inline int& failures() {
    static int n = 0;
    return n;
}
inline bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures() <= 200) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}
inline bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures() <= 200) printf("  %s: %s\n", name, what);
    return false;
}
// Clocks are separate, so that a core that still has the timing of the MC68000 can pass the rest
inline bool& withClocks() {
    static bool on = true;
    return on;
}
inline bool checkClocks(const char* name, const char* what, unsigned long got, unsigned long want) {
    return !withClocks() || check(name, what, got, want);
}

struct Group {
    const char* name;
    void (*run)();
};

inline bool pending(const char* test, const char* group) {
    char name[96];
    snprintf(name, sizeof name, "%s/%s", test, group);
    for (int i = 0; kPending[i]; i++)
        if (!strcmp(kPending[i], test) || !strcmp(kPending[i], name) || !strcmp(kPending[i], group)) return true;
    return false;
}

// The main() of a test: [--all | GROUP ...] [--no-clocks]. Without names, all groups but those in pending.h; with
// names, those, pending or not; --all, everything. Names and --all include the clocks unless --no-clocks is given
template <int N> int runGroups(const char* test, const Group (&groups)[N], int argc, char** argv) {
    bool all = false, clocks = true, wanted[N] = {}, named = false;
    for (int i = 1; i < argc; i++) {
        bool known = true;
        if (!strcmp(argv[i], "--all")) {
            all = true;
        } else if (!strcmp(argv[i], "--no-clocks")) {
            clocks = false;
        } else {
            known = false;
            for (int g = 0; g < N; g++) {
                if (strcmp(argv[i], groups[g].name)) continue;
                known = named = wanted[g] = true;
            }
        }
        if (known) continue;
        printf("%s: unknown argument %s. [--all | GROUP ...] [--no-clocks], with the groups\n", test, argv[i]);
        for (const Group& g : groups) printf("  %s%s\n", g.name, pending(test, g.name) ? " (pending)" : "");
        return 2;
    }
    if (!all && !named && pending(test, "clocks")) clocks = false;
    withClocks() = clocks;
    int run = 0;
    for (int g = 0; g < N; g++) {
        if (!(all || (named ? wanted[g] : !pending(test, groups[g].name)))) {
            if (!named) printf("  pending, not run: %s\n", groups[g].name);
            continue;
        }
        groups[g].run();
        run++;
    }
    if (!clocks) printf("  clocks not compared\n");
    printf("%s: m68010 %s (%d of %d groups, %d failures)\n", failures() ? "FAIL" : run ? "PASS" : "PENDING", test, run, N,
           failures());
    return failures() ? 1 : 0;
}

// ---- Memory layout and bus ----

const uint32_t CODE = 0x1000, DATA = 0x2000, USER_STACK = 0x7000, SUPER_STACK = 0x8000, VECTORS = 0x5400;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const int BUS_ERROR = 2, ADDRESS_ERROR = 3, ILLEGAL = 4, PRIVILEGE = 8, TRACE = 9, FORMAT_ERROR = 14;

inline uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

struct Access {
    uint32_t addr;
    uint16_t value;
    uint8_t fc, size;
    bool write, rmw, failed;
    // the same bus cycle (whether it failed doesn't count)
    bool operator==(const Access& o) const {
        return addr == o.addr && value == o.value && fc == o.fc && size == o.size && write == o.write && rmw == o.rmw;
    }
};

class Mem : public m68k::Bus {
public:
    static const int LOG = 4096;
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x10000];
    Access log[LOG];
    int count = 0;
    int failAt = -1;              // fail the access with this index in the log ...
    uint32_t failAddr = 0xffffffff; // ... or each access to this address, until the caller clears it
    int acks = 0;                 // calls of the interrupt acknowledge
    bool cpuSpaceFails = false;   // cpuSpaceRead() and cpuSpaceWrite() report a bus error
    int ackResult = -1;
    bool ackFails = false;

    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }

    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)access(a, m[a & 0xffff], 1, false, false, fc); }
    uint16_t read16(uint32_t a, int fc) override { return access(a, r16(a), 2, false, false, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override {
        access(a, v, 1, true, false, fc);
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        access(a, v, 2, true, false, fc);
        w16(a, v);
    }
    uint8_t tasRead(uint32_t a, int fc) override { return (uint8_t)access(a, m[a & 0xffff], 1, false, true, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        access(a, v, 1, true, true, fc);
        m[a & 0xffff] = v;
    }
    int interruptAck(int) override {
        acks++;
        if (ackFails) cpu->busError(0xfffff0, false, 7);
        return ackResult;
    }
#ifndef M68010_TEST_NO_CPU_SPACE
    // The breakpoint acknowledge cycle, and MOVES with function code 7. One call is one bus cycle, of 1 or 2 bytes
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& value) override {
        value = size == 1 ? m[a & 0xffff] : r16(a);
        note(a, (uint16_t)value, size, false, false, 7, cpuSpaceFails);
        return !cpuSpaceFails;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t value) override {
        note(a, (uint16_t)value, size, true, false, 7, cpuSpaceFails);
        if (cpuSpaceFails) return false;
        if (size == 1) m[a & 0xffff] = (uint8_t)value;
        else w16(a, (uint16_t)value);
        return true;
    }
#endif

    int reads(int from, int to) const { return tally(from, to, false); }
    int writes(int from, int to) const { return tally(from, to, true); }
    // Reads of instruction words in [lo, hi)
    int fetches(int from, int to, uint32_t lo, uint32_t hi) const {
        int n = 0;
        for (int i = from; i < to; i++) n += !log[i].write && log[i].addr >= lo && log[i].addr < hi;
        return n;
    }

private:
    int tally(int from, int to, bool write) const {
        int n = 0;
        for (int i = from; i < to; i++) n += log[i].write == write;
        return n;
    }
    void note(uint32_t a, uint16_t v, int size, bool write, bool rmw, int fc, bool fail) {
        if (count == LOG) return;
        const Access x = {a, v, (uint8_t)fc, (uint8_t)size, write, rmw, fail};
        log[count++] = x;
    }
    uint16_t access(uint32_t a, uint16_t v, int size, bool write, bool rmw, int fc) {
        const bool fail = count == failAt || a == failAddr;
        // CPU space has its own functions: a cycle that comes here with function code 7 gets one that no test expects
        note(a, v, size, write, rmw, fc == 7 ? 8 : fc, fail);
        if (fail) cpu->busError(a, write, fc);
        return v;
    }
};

// Fills the memory: NOPs, data that is no two words alike in DATA..DATA+0xfff, and at each vector (from the VBR used by
// the tests) the address of its own handler. The vectors at 0 lead to 0x4000, where no test expects to be
inline void fill(Mem& mem) {
    for (uint32_t a = 0; a < 0x10000; a += 2) mem.w16(a, NOP);
    for (uint32_t a = DATA; a < DATA + 0x1000; a += 2) mem.w16(a, (uint16_t)(0x1235 + a * 0x2b67));
    for (uint32_t v = 0; v < 256; v++) {
        mem.w32(v * 4, 0x4000);
        mem.w32(VECTORS + v * 4, handler((int)v));
    }
    mem.count = 0;
    mem.failAt = -1;
    mem.failAddr = 0xffffffff;
    mem.acks = 0;
    mem.cpuSpaceFails = mem.ackFails = false;
    mem.ackResult = -1;
}

// Registers for a program at CODE that is already in memory
inline Registers initial(const Mem& mem, uint16_t sr) {
    Registers r;
    memset(&r, 0, sizeof r);
    for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01020304 * (i + 1);
    for (uint32_t i = 0; i < 7; i++) r.a[i] = DATA + 0x100 + 0x100 * i;
    r.usp = USER_STACK;
    r.ssp = SUPER_STACK;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = mem.r16(CODE);
    r.prefetch[1] = mem.r16(CODE + 2);
    r.vbr = VECTORS;
    return r;
}

inline bool sameRegisters(const char* name, const Registers& got, const Registers& want) {
    bool ok = true;
    char what[16];
    for (int i = 0; i < 8; i++) {
        snprintf(what, sizeof what, "D%d", i);
        ok &= check(name, what, got.d[i], want.d[i]);
    }
    for (int i = 0; i < 7; i++) {
        snprintf(what, sizeof what, "A%d", i);
        ok &= check(name, what, got.a[i], want.a[i]);
    }
    ok &= check(name, "USP", got.usp, want.usp);
    ok &= check(name, "SSP", got.ssp, want.ssp);
    ok &= check(name, "SR", got.sr, want.sr);
    ok &= check(name, "PC", got.pc, want.pc);
    ok &= check(name, "first prefetched word", got.prefetch[0], want.prefetch[0]);
    ok &= check(name, "second prefetched word", got.prefetch[1], want.prefetch[1]);
    return ok;
}

} // namespace m68010
