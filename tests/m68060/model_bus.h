// What the tests of the MC68060 as a model share (registers_test.cpp, exceptions_test.cpp): a memory that logs the
// calls of the CPU, a CPU with its storage, and the check of an exception frame.
//
// UM: M68060 User's Manual (M68060UM/AD, Rev. 1). Written without reading the core.
#pragma once
#include <stdio.h>
#include <string.h>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace m68060_test {

using m68k::Control060Registers;
using m68k::ControlRegisters;
using m68k::CpuState;
using m68k::Mmu060Registers;
using m68k::Model;
using m68k::Registers;

// ---- Failures: up to 6 for each kind of check, 200 in all ----

struct Failures {
    int count = 0, printed = 0;
    struct Kind {
        const char* what;
        int n;
    } kinds[64];
    int kindCount = 0;
    bool show(const char* what) {
        count++;
        if (printed >= 200) return false;
        for (int i = 0; i < kindCount; i++)
            if (strcmp(kinds[i].what, what) == 0) {
                if (kinds[i].n >= 6) return false;
                kinds[i].n++;
                printed++;
                return true;
            }
        if (kindCount < 64) kinds[kindCount++] = Kind{what, 1};
        printed++;
        return true;
    }
};
inline Failures& failures() {
    static Failures f;
    return f;
}
inline bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (failures().show(what)) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}
inline bool expect(const char* name, const char* what, bool ok) {
    if (!ok && failures().show(what)) printf("  %s: %s\n", name, what);
    return ok;
}
inline int summary() {
    printf("%s (%d failures)\n", failures().count ? "FAILED" : "PASSED", failures().count);
    return failures().count ? 1 : 0;
}

// ---- Addresses and bits ----

const uint32_t CODE = 0x1000, SSP = 0x8000, USP = 0x7000, MASK = 0xfffff;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const uint16_t T = 0x8000, S = 0x2000, M = 0x1000;
const uint16_t BIT14 = 0x4000; // T0 of the 68020 to 68040
// The bits of the SR (UM Figure 3-4): T, S, M, the mask, X N Z V C. The others are 0
const uint16_t SR_BITS = 0xb71f;

inline uint32_t handler(int v) { return 0x40000 + 0x10 * (uint32_t)v; }
// The vector whose handler starts at pc, or 0
inline int vectorOf(uint32_t pc) {
    return pc >= handler(2) && pc <= handler(255) && (pc & 15) == 0 ? (int)((pc - handler(0)) >> 4) : 0;
}

// ---- The bus: 1 MB, mirrored, with an undo journal. Logs the accesses in data space and CPU space ----

struct Call {
    char kind; // 'r' or 'w'
    int size;
    uint32_t addr, value;
    int fc;
};

class Mem : public m68k::Bus {
public:
    uint8_t m[MASK + 1];
    Call log[256];
    int count = 0;
    uint32_t jAddr[4096];
    uint8_t jOld[4096];
    int jN = 0;
    m68k::Cpu* cpu = nullptr;
    int raiseOnWrite = 0; // the interrupt level that the next data write requests
    int raiseOnRead = 0;  // the same for the next data read

    void set8(uint32_t a, uint8_t v) {
        a &= MASK;
        if (jN < 4096) {
            jAddr[jN] = a;
            jOld[jN++] = m[a];
        } else {
            expect("memory", "journal full", false);
        }
        m[a] = v;
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & MASK];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) set8(a + (uint32_t)i, (uint8_t)(v >> (8 * (size - 1 - i))));
    }
    void undo() {
        while (jN > 0) {
            jN--;
            m[jAddr[jN]] = jOld[jN];
        }
    }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if ((fc & 3) == 2) return; // instructions
        if (count < 256) log[count++] = Call{kind, size, a, v, fc};
        else expect("memory", "log full", false);
    }
    // A bus error at every access that touches the long words at failAt and, if set, failToo
    uint32_t failAt = 0, failToo = 0;
    void failing(uint32_t a, bool write, int fc) {
        if (cpu && ((failAt && (a & ~3u) == failAt) || (failToo && (a & ~3u) == failToo))) cpu->busError(a, write, fc);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        failing(a, false, fc);
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        if (raiseOnRead && cpu && (fc & 3) != 2) {
            cpu->setIPL(raiseOnRead);
            raiseOnRead = 0;
        }
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        failing(a, true, fc);
        note('w', size, a, v, fc);
        put(a, size, v);
        if (raiseOnWrite && cpu) {
            cpu->setIPL(raiseOnWrite);
            raiseOnWrite = 0;
        }
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    int port = 32;
    int portWidth(uint32_t, int) override { return port; }
    int locks = 0, unlocks = 0;
    int countAtLock = -1, countAtUnlock = -1; // accesses in the log before the last busLock() calls
    void busLock(bool on) override {
        (on ? locks : unlocks)++;
        (on ? countAtLock : countAtUnlock) = count;
    }
    // CPU space: counted. Answers with answerValue, not at all, or with Cpu::busError()
    int cpuReads = 0, cpuWrites = 0;
    uint32_t cpuAddr = 0, answerValue = 0;
    bool answer = false, fail = false;
    bool cpuSpaceRead(uint32_t a, int, uint32_t& value) override {
        cpuReads++;
        cpuAddr = a;
        if (fail && cpu) cpu->busError(a, false, 7);
        if (answer) value = answerValue;
        return answer;
    }
    Call cpuWrite = Call(); // the last write
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        cpuWrites++;
        cpuWrite = Call{'w', size, a, v, 7};
        if (fail && cpu) cpu->busError(a, true, 7);
        return answer;
    }
    // Interrupt acknowledge: the request ends, or another one follows
    int ackResult = -1, ackLevel = 0, acks = 0, nextLevel = 0;
    bool ackFails = false;
    int interruptAck(int level) override {
        acks++;
        ackLevel = level;
        if (cpu) {
            cpu->setIPL(nextLevel);
            nextLevel = 0;
            if (ackFails) cpu->busError(0xffffffff, false, 7);
        }
        return ackResult;
    }
};

// NOPs, also in the handlers; vectors at 0; what returns take from the stacks: SR or CCR $2700, an even PC, format 0;
// reset: SSP and PC
inline void fill(Mem& mem) {
    for (uint32_t a = 0; a <= MASK; a += 2) {
        mem.m[a] = (uint8_t)(NOP >> 8);
        mem.m[a + 1] = (uint8_t)NOP;
    }
    for (int v = 2; v < 256; v++)
        for (int i = 0; i < 4; i++) mem.m[4 * v + i] = (uint8_t)(handler(v) >> (24 - 8 * i));
    const uint8_t reset[] = {0, 0, SSP >> 8, 0, 0, 0, CODE >> 8, 0};
    memcpy(mem.m, reset, sizeof reset);
    const uint32_t stacks[] = {SSP, USP};
    for (uint32_t sp : stacks) {
        const uint8_t w[] = {0x27, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        memcpy(mem.m + sp, w, sizeof w);
    }
    mem.jN = 0;
}

// op, then ext in every following word
inline void program(Mem& mem, uint16_t op, uint16_t ext) {
    mem.put(CODE, 2, op);
    for (int i = 0; i < 8; i++) mem.put(CODE + 2 + 2 * (uint32_t)i, 2, ext);
}
inline void program(Mem& mem, const uint16_t* words, int n) {
    for (int i = 0; i < n; i++) mem.put(CODE + 2 * (uint32_t)i, 2, words[i]);
}

inline bool has(Model m) { return m68k::Cpu::modelAvailable(m); }

inline bool held(const m68k::Cpu& cpu) {
    static CpuState st;
    cpu.saveState(st);
    return st.interruptHeld;
}
// No handler has started: an interrupt can be taken before the next instruction
inline void releaseInterrupts(m68k::Cpu& cpu) {
    static CpuState st;
    cpu.saveState(st);
    if (!st.interruptHeld) return;
    st.interruptHeld = false;
    expect("start", "loadState() refused", cpu.loadState(st));
}

// Registers for the program at CODE, whose words must be in memory: D0-D7 and A0-A6 differ, SSP, USP. An odd An if
// odd. No interrupt request, and one can be taken at once. Any model of the 68020 and later
inline void start(m68k::Cpu& cpu, Mem& mem, uint16_t sr, bool odd = false) {
    if (cpu.halted() || cpu.stopped()) cpu.reset();
    cpu.setIPL(0);
    Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x00020000u * (uint32_t)i + 2u * (uint32_t)i + 0x40;
    for (int i = 0; i < 7; i++) r.a[i] = 0x3000 + 0x100 * (uint32_t)i + (odd ? 1 : 0);
    r.usp = USP;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.sfc = c.dfc = 1;
    c.cacr = c.caar = c.msp = 0;
    c.isp = SSP;
    expect("start", "setControlRegisters() refused", cpu.setControlRegisters(c));
    cpu.setRegisters(r);
    if (cpu.model() == Model::M68060) releaseInterrupts(cpu);
    mem.count = mem.cpuReads = mem.cpuWrites = mem.acks = mem.ackLevel = 0;
    mem.raiseOnWrite = mem.raiseOnRead = mem.nextLevel = 0;
    mem.failAt = mem.failToo = 0;
}

struct Storage {
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
};

inline uint32_t formatWord(int format, int v) { return (uint32_t)(format << 12 | 4 * v); }
// The length of a frame (UM 8-19 to 8-21), or 0 for a format that the 68060 does not have
inline uint32_t frameSize(int format) {
    return format == 0 ? 8 : format == 2 || format == 3 ? 12 : format == 4 ? 16 : 0;
}

// The step took exception v with a frame at sp: format, stacked SR and PC, and the address field of a frame $2
inline bool checkFrame(const char* name, const m68k::Cpu& cpu, const Mem& mem, uint32_t sp, int format, int v,
                       uint16_t sr, uint32_t pc, uint32_t address = 0) {
    Registers r;
    cpu.getRegisters(r);
    if (!expect(name, "halted", !cpu.halted())) return false;
    if (!check(name, "PC (the handler)", r.pc, handler(v))) return false;
    bool ok = check(name, "SSP (the frame)", r.ssp, sp);
    ok &= check(name, "format and vector offset", mem.get(sp + 6, 2), formatWord(format, v));
    ok &= check(name, "stacked SR", mem.get(sp, 2), sr);
    ok &= check(name, "stacked PC", mem.get(sp + 2, 4), pc);
    if (format == 2) ok &= check(name, "address field", mem.get(sp + 8, 4), address);
    return ok;
}
// Every data access from log entry first on: writes of exactly size bytes from sp up, each byte once, and reads of the
// vector only (at vectorAddress; -1: any reads are allowed)
inline void checkStacking(const Mem& mem, const char* name, uint32_t sp, uint32_t size, int vector, int first = 0) {
    uint32_t seen = 0;
    bool once = true;
    int vectorBytes = 0;
    for (int i = first; i < mem.count; i++) {
        const Call& c = mem.log[i];
        if (c.kind == 'r') {
            vectorBytes += c.size;
            if (vector >= 0)
                check(name, "function code of the vector", (unsigned long long)c.fc, 5); // UM 8-3
            if (vector >= 0)
                expect(name, "a read other than the vector's",
                       c.addr >= 4u * (uint32_t)vector && c.addr + (uint32_t)c.size <= 4u * (uint32_t)vector + 4);
            continue;
        }
        check(name, "function code of the stacking", (unsigned long long)c.fc, 5);
        for (int k = 0; k < c.size; k++) {
            const uint32_t at = c.addr + (uint32_t)k - sp;
            if (at >= size || (seen >> at & 1)) once = false;
            else seen |= 1u << at;
        }
    }
    if (vector >= 0) check(name, "bytes read (the vector)", (unsigned long long)vectorBytes, 4);
    expect(name, "the bytes written are not those of one frame", once && seen == (1u << size) - 1);
}
// The SR in the handler of an exception that is not an interrupt: S set, T clear, the rest kept, M too (UM 8-1, 11-1)
inline void checkHandlerSr(const char* name, const m68k::Cpu& cpu, uint16_t sr) {
    Registers r;
    cpu.getRegisters(r);
    check(name, "SR in the handler", r.sr, (uint16_t)((sr | S) & ~T));
}

} // namespace m68060_test
