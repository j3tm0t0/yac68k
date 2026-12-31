// Cpu::setBlockMemory(): run() on the 68030 with memory for decoded instructions does what it does without it. Two CPUs
// run the same programs, one with the memory and one without it, and everything that can be seen is compared: the calls
// of the Bus with their clocks and registers, the saved state, the caches and the memory after every run(). So this says
// nothing about whether the results are right: that is in the other tests.
//
// The programs are made by chance: routines with loops, calls, branches both ways and writes into the code, on a map of
// fast pages and of pages that call the Bus, with random bus classes and values of CACR. The Bus calls all that it may.
//
// Arguments: the number of random programs, the first one, and the most clocks of a run() (1: one instruction each)
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <memory>
#include <new>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

namespace {

struct Random {
    uint64_t s;
    explicit Random(uint64_t seed) : s(seed * 0x9e3779b97f4a7c15ull + 1) {}
    uint32_t next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return (uint32_t)(s >> 33);
    }
    uint32_t below(uint32_t n) { return next() % n; }
    bool oneIn(uint32_t n) { return below(n) == 0; }
};

const uint32_t RAM = 0x100000; // it repeats in the 16 Mbytes of the fast pages
const uint32_t CODE = 0x1000, CODE_END = 0x4000, DATA = 0x20000, SSP = 0x2c000, USP = 0x28000;

int failures = 0;
void need(const char* what, bool ok) {
    if (ok) return;
    if (++failures <= 20) printf("%s: failed\n", what);
}

#if defined(__GNUC__) || defined(__clang__) // (the address sanitizer can have the variables elsewhere)
#define stackHere() ((uintptr_t)__builtin_frame_address(0))
#else
uintptr_t stackHere() {
    volatile char here = 0;
    return (uintptr_t)&here;
}
#endif
struct Machine : public m68k::Bus {
    uint8_t ram[RAM];
    std::unique_ptr<m68k::Cpu> cpu;
    std::unique_ptr<m68k::Mc68881> fpu;
    alignas(16) unsigned char extension[m68k::Cpu::extensionSize(2)];
    uint64_t hash = 0;
    uint32_t badPage = 0xffffffff; // accesses to these 256 bytes end with a bus error
    uint32_t eventEvery = 0;       // each so many calls the Bus does something else too
    uint32_t calls = 0, eventCount = 0;
    jmp_buf out;
    uint32_t once = 0, onceAt = 0; // what the next call does (operands())
    uint32_t onceTo = 0;           // 6: only in a call with the PC from onceAt to here, after `skip` of them
    uint32_t skip = 0, skipThen = 0;
    bool floating = false;
    uintptr_t deepest = ~(uintptr_t)0; // the lowest address of the stack in a read or write

    void mix(uint64_t v) {
        hash = (hash ^ v) * 0x9fb21c651e98df25ull;
        hash ^= hash >> 32;
    }
    void mixAll(const void* p, size_t n) {
        const uint8_t* const b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; i += 4) {
            uint32_t v = 0;
            memcpy(&v, b + i, n - i < 4 ? n - i : 4);
            mix(v);
        }
    }
    void store(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) % RAM] = (uint8_t)v;
    }
    // split: 1: reads come from the memory of the other page of the pair (page ^ 1), 2: writes go to it
    void map(uint32_t page, bool read, bool write, uint32_t split = 0) {
        uint8_t* const at = ram + ((page << 16) % RAM);
        uint8_t* const other = ram + (((page ^ 1) << 16) % RAM);
        const uint8_t* const p = split == 1 ? other : at;
        if (split) {
            for (int s = 0; s < 2; s++)
                cpu->setFastPage(s != 0, (int)page, read ? p : nullptr, write ? split == 2 ? other : at : nullptr);
            return;
        }
        cpu->setFastPage(false, (int)page, read ? p : nullptr, write ? at : nullptr);
        need("setFastPage32()", cpu->setFastPage32(true, page, read ? p : nullptr, write ? at : nullptr));
    }
    // What a callback may do (README, "Callbacks")
    void event() {
        const uint32_t now = once;
        if (now >= 6) {
            const uint32_t pc = cpu->pc();
            if (pc < onceAt || pc > onceTo || skip-- > 0) return;
        }
        once = 0;
        if (now == 7) map(0, false, false), once = 6, skip = skipThen; // and then in a later one
        if (now == 2) map(9, false, false);
        if (now == 3) store(onceAt, 2, 0x5280 | (ram[onceAt + 1] ^ 7)); // addq.l #1,d2, or d5
        if (now == 6) longjmp(out, 1);
        if (now == 8) cpu->endRun();
        if (now == 9) cpu->setIPL(7);
        if (now == 10) map(9, false, false);
        if (now == 4) cpu->addCycles(9), cpu->endRun();
        if (now == 5) map(0, false, false), badPage = CODE & ~0xffu; // a bus error in the next prefetch
        if (!eventEvery || ++calls % eventEvery) return;
        Random r(++eventCount * 2654435761u + eventEvery);
        const uint32_t page = r.below(16) | r.below(16) << 4;
        switch (r.below(9)) {
        case 0: cpu->addCycles(r.below(30)); break;
        case 1: cpu->setIPL((int)r.below(8)); break;
        case 2: cpu->endRun(); break;
        case 3: map(page, true, r.below(2) != 0); break;
        case 7: // the page of the code: the next instructions come through the Bus, or again from the fast page
            map(cpu->pc() >> 16 & 255, r.below(3) == 0, true);
            break;
        case 4: map(page | 2, r.below(2) != 0, r.below(2) != 0); break;
        case 5: store(CODE + (r.below(CODE_END - CODE) & ~1u), 2, 0x7000 | (r.next() & 0xeff)); break; // a DMA, say
        case 6: // into the words of the block that runs
            store((cpu->pc() + 2 * r.below(12) - 8) & ~1u, 2, 0x5280 | (r.next() & 0xe07));
            break;
        default:
            cpu->clearFastPages();
            for (uint32_t i = 0; i < 256; i++) map(i, (i & 15) != 3, (i & 15) != 3);
        }
    }
    void note(uint32_t a, uint32_t v, int kind, int fc) {
        mix((uint64_t)a << 32 | v);
        mix(cpu->cycles() << 8 ^ (uint64_t)(kind << 4 | fc));
        mix(cpu->pc());
        m68k::Registers r;
        cpu->getRegisters(r);
        mixAll(r.d, sizeof r.d);
        mixAll(r.a, sizeof r.a);
        mix((uint64_t)r.usp << 32 | r.ssp);
        mix((uint64_t)r.pc << 32 | r.sr);
        mix((uint32_t)r.prefetch[0] << 16 | r.prefetch[1]);
    }
    uint32_t get(uint32_t a, int size, int fc) {
        if ((a & 0xfff00) == badPage) {
            note(a, 0, size, fc);
            cpu->busError(a, false, fc);
        }
        look();
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % RAM];
        note(a, v, size, fc);
        event();
        return v;
    }
    void look() { // how deep the stack is
        const uintptr_t here = stackHere();
        if (here < deepest) deepest = here;
    }
    void put(uint32_t a, int size, uint32_t v, int fc) {
        look();
        note(a, v, 8 + size, fc);
        if ((a & 0xfff00) == badPage) cpu->busError(a, true, fc);
        store(a, size, v);
        event();
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)get(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)get(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return get(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { put(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { put(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { put(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override {
        note(a, 0, 14, fc);
        return (uint8_t)get(a, 1, fc);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        note(a, v, 15, fc);
        put(a, 1, v, fc);
    }
    void busLock(bool locked) override { note(locked, 0, 13, 0); }
    void resetDevices() override { note(0, 0, 11, 0); }
    uint64_t fpuAt = 0; // the clock up to which the FPU has worked
    void fpuWorks() {   // (between() sets the clock back too)
        const uint64_t now = cpu->cycles(), passed = now > fpuAt ? now - fpuAt : 0;
        fpu->addCycles((uint32_t)(passed < 100000 ? passed : 100000));
        fpuAt = now;
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        fpuWorks();
        const bool ok = fpu->cpuSpaceRead(a, size, v);
        note(a, v, size, 7);
        return ok;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        note(a, v, 8 + size, 7);
        fpuWorks();
        return fpu->cpuSpaceWrite(a, size, v);
    }
    int portWidth(uint32_t a, int fc) override {
        note(a, 0, 5, fc);
        return (a >> 16 & 3) == 1 ? 16 : (a >> 16 & 3) == 2 ? 8 : 32;
    }
    bool cacheInhibit(uint32_t a, int fc) override {
        note(a, 0, 6, fc);
        return (a >> 17 & 1) != 0;
    }
    int interruptAck(int level) override {
        note((uint32_t)level, 0, 7, 7);
        cpu->setIPL(0);
        return -1;
    }

    void fresh(void* memory, size_t size) {
        cpu.reset(new m68k::Cpu(this));
        fpu.reset(new m68k::Mc68881(m68k::FpuModel::MC68882));
        hash = 0;
        fpuAt = 0;
        calls = eventCount = eventEvery = once = 0;
        badPage = 0xffffffff;
        need("setModel()", cpu->setModel(m68k::Model::M68030));
        if (memory) memset(memory, 0xa5, size < 300000 ? size : 300000); // it need not be cleared
        need("setBlockMemory()", cpu->setBlockMemory(memory, size));
    }
    // Everything that can be seen between two calls of run(). (The structs are cleared for their padding)
    void seen() {
        static m68k::CpuState s;
        static m68k::Cache030State k;
        static m68k::MmuState u;
        static m68k::Mc68881State f;
        memset(static_cast<void*>(&s), 0, sizeof s);
        memset(static_cast<void*>(&k), 0, sizeof k);
        memset(static_cast<void*>(&u), 0, sizeof u);
        cpu->saveState(s);
        need("saveCache030State()", cpu->saveCache030State(k));
        need("saveMmuState()", cpu->saveMmuState(u));
        mixAll(&s, sizeof s);
        mixAll(&k, sizeof k);
        mixAll(&u, sizeof u);
        if (!floating) return; // no program with FP instructions
        memset(static_cast<void*>(&f), 0, sizeof f);
        fpu->saveState(f);
        for (int i = 0; i < 9; i++) { // copied with their padding
            m68k::FpuExtended& x = i < 8 ? f.fpu.fp[i] : f.fpu.exceptional;
            mix(x.mant);
            mix(x.signExp);
            memset(static_cast<void*>(&x), 0, sizeof x);
        }
        mixAll(&f, sizeof f);
    }
    // A long word of the instruction cache is lost. The program cannot do that: the pipeline can hold one then that is not
    // in the cache
    void loseLong(uint32_t n) {
        static m68k::Cache030State k;
        need("saveCache030State()", cpu->saveCache030State(k));
        k.inst.valid &= ~((uint64_t)1 << (n & 63));
        need("loadCache030State()", cpu->loadCache030State(k));
    }
};

Machine machines[2]; // 0 has the memory
alignas(16) unsigned char memory[2 << 20];

// ---------------------------------------------------------------- programs

struct Program {
    Machine& m;
    Random& r;
    uint32_t p = CODE;
    uint32_t entry[256];
    uint32_t entries = 0;

    Program(Machine& machine, Random& random) : m(machine), r(random) {}
    void w(uint32_t v) { m.store(p, 2, v), p += 2; }
    uint32_t dn() { return r.below(8); }
    uint32_t an() { return r.below(7); } // not the stack pointer
    // An instruction with the operand size in bits 7-6 or elsewhere, and an effective address
    void ea(uint32_t base, bool alterable) {
        const uint32_t reg = an();
        switch (r.below(alterable ? 8 : 12)) {
        case 0:
        case 1: w(base | 0x10 | reg); break;
        case 2:
        case 3: w(base | 0x18 | reg); break;
        case 4: w(base | 0x20 | reg); break;
        case 5: w(base | 0x28 | reg), w((r.next() & 0x3e) - 16); break;
        case 6: w(base | 0x30 | reg), w(dn() << 12 | (r.next() & 0x61e) | (r.oneIn(8) ? 0x800 : 0)); break;
        case 7: w(base | 0x39), w(r.below(4)), w(CODE + (r.next() & 0x3ffe)); break;
        case 8: w(base | 0x3a), w((r.next() & 0x3e) - 16); break;
        case 9: w(base | 0x3b), w(dn() << 12 | (r.next() & 0x1e)); break;
        case 10: w(base | 0x38), w(CODE + (r.next() & 0x3ffe)); break;
        default: w(base | dn());
        }
    }
    void instruction() {
        static const uint32_t kMove[3] = {0x1000, 0x3000, 0x2000};
        const uint32_t d = dn(), e = dn(), z = r.below(3), size = z << 6, quick = r.next() & 0xf00, move = kMove[z];
        if (m.floating && r.oneIn(3)) return floatingPoint(d, e);
        switch (r.below(51)) {
        case 0: w(0x7000 | d << 9 | (r.next() & 255)); break; // MOVEQ
        case 1: w(0x5000 | quick | size | e); break;          // ADDQ, SUBQ
        case 2: w(0x5048 | quick | an()); break;
        case 3: w(0xd000 | d << 9 | size | e); break; // ADD, SUB, CMP, AND, OR
        case 4: w(0x9000 | d << 9 | size | e); break;
        case 5: w(0xb000 | d << 9 | size | e); break;
        case 6: w(0xc000 | d << 9 | size | e); break;
        case 7: w(0x8000 | d << 9 | size | e); break;
        case 8: w(0xe000 | quick | size | (r.next() & 0x38) | e); break; // shifts
        case 9: w(0xe000 | quick | size | (r.next() & 0x18) | e); break;
        case 10:
        case 11:
        case 12:
        case 13: ea(move | d << 9, false); break; // MOVE to Dn
        case 14:
        case 15:
        case 16: w(move | an() << 9 | (2 + r.below(3)) << 6 | dn()); break; // to memory
        case 17: w(move | an() << 9 | 0x140 | d), w((r.next() & 0x3e) - 16); break;
        case 18: w(move | an() << 9 | 0x180 | d), w(e << 12 | (r.next() & 0x1e)); break;
        case 19:
        case 20: w(move | an() << 9 | 0xd8 | an()); break; // MOVE (An)+,(An)+
        case 21: w(move | an() << 9 | 0xa8 | an()), w(r.next() & 0x1e); break;
        case 22: ea(0xd000 | d << 9 | size, false); break;
        case 23: ea(0x9000 | d << 9 | size, false); break;
        case 24: ea(0xb000 | d << 9 | size, false); break;
        case 25: ea(0xc000 | d << 9 | size, false); break;
        case 26: ea(0x4a00 | size, true); break; // TST
        case 27: ea(0x5000 | quick | size, true); break;
        case 28: ea(0xd100 | d << 9 | size, true); break;                 // ADD Dn,<ea>
        case 29: ea(0x4200 | size, true); break;                          // CLR
        case 30: w(0x41e8 | an() << 9 | an()), w(r.next() & 0x3e); break; // LEA
        case 31: {
            static const uint32_t kImmediate[6] = {0x0c00, 0x0200, 0x0600, 0x0400, 0, 0x0a00};
            w(kImmediate[r.below(6)] | size | e);
            if (z == 2) w(r.below(3) ? 0 : r.next());
            w(r.next());
            break;
        }
        case 32: w(0x203c | d << 9), w(r.next()), w(r.next()); break;
        case 33: w(0x4840 | e); break;                     // SWAP
        case 34: w(0x4880 | (r.next() & 0x40) | e); break; // EXT
        case 35: w(0x48e7), w(r.next() & r.next()); break; // MOVEM
        case 36: w(0x4cdf), w(r.next() & r.next() & 0x7fff); break;
        case 37:
            if (r.below(2)) w(0x4e7b), w(0x0002); // MOVEC D0,CACR
            else
                w(0x4e71);
            break;
        case 38: w(0x41fa | an() << 9), w((r.next() & 0x7e) - 64); break; // an address in the code: writes to it follow
        case 39:
            w(0x33fc), w((r.next() & 0xeff) | 0x7000), w(0), w(p + (r.next() & 0x3e) - 20);
            break; // MOVEQ, near here
        case 40: w(0x41f9 | an() << 9), w(r.oneIn(8) ? r.next() & 15 : 2), w(r.next() & 0xfffc); break;
        case 41: ea(0xc0c0 | d << 9, false); break;    // MULU
        case 42: ea(0x3040 | an() << 9, false); break; // MOVEA.W
        case 43: w(0xd0c0 | an() << 9 | e); break;     // ADDA.W
        case 44: {
            static const uint32_t kBit[4] = {0x0800, 0x0880, 0x08c0, 0x0840};
            w(kBit[r.below(4)] | e), w(r.next() & 31);
            break;
        }
        case 45: stack(d); break;
        case 46: system(d); break;
        case 47: ea(0x4000 | r.below(4) << 9 | size, true); break;   // NEGX, CLR, NEG, NOT
        case 48: ea(0x0100 | d << 9 | r.below(4) << 6, true); break; // bits in memory
        case 49: w(0x5282); break;
        default:
            if (r.oneIn(6)) w(r.next()); // anything
            else
                w(0x4680 | e); // NOT.L
        }
    }
    void floatingPoint(uint32_t d, uint32_t e) {
        static const uint32_t kFormat[6] = {0, 1, 2, 4, 5, 6}; // not packed decimal
        const uint32_t memory = 0x10 | r.below(3) << 3 | an(), format = kFormat[r.below(6)] << 10;
        switch (r.below(12)) {
        case 0:
        case 1: w(0xf200 | e), w(0x4000 | d << 7 | (r.below(2) ? 0x22 : 0)); break;       // FMOVE.L, FADD.L Dn,FPm
        case 2:
        case 3: w(0xf200), w(d << 10 | e << 7 | (r.below(2) ? 0x20 + r.below(4) : 0)); break; // FMOVE, FDIV, FADD, FMUL
        case 4: w(0xf200 | memory), w(0x4000 | format | d << 7); break;                   // FMOVE to FPn
        case 5: w(0xf200 | memory), w(0x6000 | format | d << 7); break;                   // and to memory
        case 6: w(0xf200 | e), w(0x6000 | d << 7); break;                                 // FMOVE.L FPn,Dn
        case 7: w(0xf23c), w(0x9000), w(0), w(r.below(3) ? 0 : r.next() & 0xfff0); break; // FMOVE.L #,FPCR: exceptions
        case 8: w((r.below(2) ? 0xf320 : 0xf310) | an()); break;                          // FSAVE (An) or -(An)
        case 9: w(0xf350 | r.below(2) << 3 | an()); break;                                // FRESTORE (An) or (An)+
        case 10: w(0xf280 | r.below(32)), w(2); break;                                    // FBcc to the next instruction
        default:
            if (r.below(2)) w(0xf220 | an()), w(0xe000 | (r.next() & 0xff)); // FMOVEM.X
            else
                w(0xf218 | an()), w(0xd000 | (r.next() & 0xff));
        }
    }
    void stack(uint32_t d) {
        switch (r.below(5)) {
        case 0: w(0x4850 | an()); break; // PEA
        case 1: w(0x4868 | an()), w(r.next()); break;
        case 2: w(0x4e50 | an()), w(0u - (r.next() & 30)); break; // LINK
        case 3: w(0x4e58 | an()); break;                          // UNLK
        default: w(0x4870 | an()), w(d << 12 | (r.next() & 0x7e));
        }
    }
    void system(uint32_t d) {
        static const uint32_t kControl[6] = {0x801, 0x802, 0, 1, 0x800, 0x802};
        switch (r.below(6)) {
        case 0: w(0x4e40 | (r.next() & 15)); break; // TRAP
        case 1:
            if (r.below(3)) { // RTE from a frame of its own
                w(0x4267), w(0x4878), w(entry[r.below(entries)]), w(0x3f3c);
                w(r.below(6) ? 0x2000 | (r.next() & 0x71f) : r.next());
            }
            w(0x4e73);
            break;
        case 2: { // MOVEC
            w(0x4e7a), w(d << 12 | 0x801);
            if (r.below(2)) break;
            const uint32_t k = r.below(6);
            w(0x4e7b), w((k ? r.next() & 0x7000 : d << 12) | kControl[k]);
            if (r.below(2)) w(0x4e7a), w((r.next() & 0x7000) | kControl[r.below(6)]);
            break;
        }
        case 3: w(0x4e7a), w(d << 12 | 2); break;
        case 4: w(0x4850 | an()), w(0x4878), w(entry[0] + 4 * (r.next() & 63)), w(0x4e75); break; // RTS to there
        default: w(0x48d0 | an()), w(r.next() & r.next());
        }
    }
    void branchForward() {
        const uint32_t at = p, skip = 1 + r.below(2);
        const bool wide = r.oneIn(4);
        w(0x6000 | (2 + r.below(14)) << 8);
        if (wide) w(0);
        const uint32_t from = p;
        for (uint32_t i = 0; i < skip; i++) instruction();
        if (wide) m.store(at + 2, 2, p - at - 2);
        else if (p != from)
            m.ram[at + 1] = (uint8_t)(p - at - 2);
        else
            m.store(at, 2, 0x4e71);
    }
    void call() {
        const uint32_t to = entry[r.below(entries - 1)], q = dn(), y = an();
        switch (r.below(6)) {
        case 0: w(0x6100), w(to - p); break;
        case 1: w(0x4eb9), w(0), w(to); break;
        case 2: w(0x7000 | q << 9), w(0x41f8 | y << 9), w(to), w(0x4eb0 | y), w(q << 12); break;
        case 3: w(0x303c | q << 9), w(to - p - 4), w(0x4ebb), w(q << 12); break;
        case 4: w(0x41f8 | y << 9), w(to), w(0x4e90 | y); break;
        default: w(0x4eb8), w(to);
        }
    }
    // A little longer than the instruction cache (or a little shorter): its first and last instructions, most of them of the
    // FPU, take each other's places there, so that a block fetches them from the Bus. Few of them leave the loop
    void longLoop() {
        w(0x7000 | 7 << 9 | (2 + r.below(6))); // moveq #n,d7
        const uint32_t top = p, end = p + 244 + 2 * r.below(16);
        while (p < end) {
            const uint32_t d = r.below(7), e = r.below(7);
            if (r.oneIn(60)) floatingPoint(d, e);
            else if (r.below(8))
                w(0xf200), w(d << 10 | e << 7 | (r.below(2) ? 0x22 : 0)); // FMOVE, FADD
            else if (r.below(2))
                w(0xd080 | d << 9 | e); // ADD.L
            else
                w(0x4e71);
        }
        w(0x51cf), w(top - p); // dbf d7
    }
    void part() {
        if (m.floating && r.oneIn(3)) return longLoop();
        const uint32_t count = dn(), n = 1 + r.below(9);
        const bool loop = r.below(3) != 0;
        if (loop) w(0x7000 | count << 9 | r.below(12));
        const uint32_t top = p;
        for (uint32_t i = 0; i < n; i++) {
            if (r.oneIn(5)) branchForward();
            else if (r.oneIn(12) && entries > 1)
                call();
            else
                instruction();
        }
        if (!loop) return;
        if (r.below(3)) w(0x51c8 | (r.oneIn(8) ? r.next() & 0xf00 : 0) | count), w(top - p); // DBcc, mostly DBRA
        else
            w(0x5380 | count), w(0x6600), w(top - p);
    }
    void make() {
        for (uint32_t i = 0; i < RAM; i++) m.ram[i] = (uint8_t)(r.next() & r.next());
        while (p < CODE_END && entries < 200) {
            entry[entries++] = p;
            for (uint32_t i = 1 + r.below(4); i; i--) part();
            if (r.below(5)) w(r.below(4) ? 0x4e75 : 0x4e73);
            else
                w(0x4ef8), w(entry[r.below(entries)]);
        }
        while (p < 0x10000) w(0x4ef8), w(entry[r.below(entries)]);
        for (uint32_t v = 2; v < 256; v++) m.store(4 * v, 4, entry[r.below(entries)]);
        m.store(0, 4, 0x8000);
        m.store(4, 4, CODE);
    }
};

// Words by chance, most of them instructions that read and write memory: many exceptions
void wildProgram(Machine& m, Random& r) {
    static const uint16_t kBase[][2] = {{0x2018, 0xe07}, {0x1010, 0xe07}, {0x3010, 0xe07}, {0x2080, 0xe07},
                                        {0x10c0, 0xe07}, {0x3100, 0xe07}, {0xd090, 0xe07}, {0xd190, 0xe07},
                                        {0x20d8, 0xe07}, {0x1290, 0xe07}, {0x6002, 0xf0c}, {0x51c8, 7},
                                        {0x48e7, 0},     {0x4cdf, 0},     {0x4ad0, 7},     {0x0ed0, 0x207},
                                        {0xe9d0, 0x607}, {0x2028, 0xe07}, {0x7000, 0xeff}};
    for (uint32_t i = 0; i < RAM; i++) m.ram[i] = (uint8_t)r.next();
    for (uint32_t a = CODE; a < 0x10000; a += 2) {
        const uint32_t k = r.below(20);
        m.store(a, 2, k < 19 ? kBase[k][0] | (r.next() & kBase[k][1]) : r.next());
    }
    for (uint32_t v = 2; v < 256; v++) m.store(4 * v, 4, CODE + (r.next() & 0x3ffe));
    m.store(0, 4, 0x8000);
    m.store(4, 4, CODE);
}

void busClasses(Machine& m, Random& r, bool wild) {
    need("setExtension()", m.cpu->setExtension(m.extension, sizeof m.extension));
    for (int i = 0; i < 16; i++) {
        m68k::BusClass c;
        c.portWidth = wild ? (int)(r.below(4) * 8) : r.below(8) ? 32 : 16;
        if (c.portWidth == 24) c.portWidth = 32;
        uint8_t* const w = &c.waits.read8;
        for (int j = 0; j < 6; j++) w[j] = (uint8_t)(r.oneIn(40) ? r.below(120) : r.below(5));
        c.cacheInhibit = wild ? r.below(3) : r.below(4) ? 1 : 2;
        c.termination = c.portWidth == 32 ? r.below(3) : 0;
        if (r.below(2)) c.burstRead = (int16_t)r.below(5);
        need("setBusClass()", m.cpu->setBusClass(i, c));
    }
    for (int i = 0; i < 256; i++) need("setPageClass()", m.cpu->setPageClass(i, 1, r.next() & 15));
}

const uint32_t kCacr[] = {0, 1, 0x101, 0x2101, 0x3111, 0x100, 3, 0x303, 0x3313};

struct Case {
    uint64_t seed;
    uint32_t most; // clocks of a run()
    bool wild, events;
};
uint32_t entryOf(const Program& p, Random& r, bool wild) {
    return wild ? CODE + (r.next() & 0xeffe) : p.entry[r.below(p.entries)];
}

void setUp(Machine& m, Random& r, Program& p, const Case& c) {
    m.floating = r.oneIn(3);
    if (m.floating) m.fpu->setTiming(r.below(2) != 0);
    if (c.wild) wildProgram(m, r);
    else
        p.make();
    m.badPage = r.below(2) ? 0xffffffff : c.wild ? 0x40000 + (r.below(0x400) << 8) : 0x30000 + (r.below(0x100) << 8);
    m.eventEvery = c.events ? 1 + r.below(20) : 0;
    if (r.below(7)) busClasses(m, r, c.wild);
    for (uint32_t i = 0; i < 256; i++) {
        const uint32_t kind = (i & 15) < 3 ? 1 + r.below(9) : r.below(4); // 0: the Bus, 1: ROM
        const bool ram = kind == 1 ? (i & 15) == 0 && r.below(8) != 0 : kind != 0;
        m.map(i, kind != 0, ram);
    }
    m.cpu->reset();
}
// Before a few calls of run(): other registers, caches, interrupts, map
void change(Machine& m, Random& r, Program& p, const Case& c, uint32_t round) {
    m68k::Cpu& cpu = *m.cpu;
    if (round % 2 == 0) {
        m68k::ControlRegisters k;
        cpu.getControlRegisters(k);
        k.cacr = c.wild ? r.next() & 0x3313 : kCacr[r.below(sizeof kCacr / sizeof *kCacr)];
        need("setControlRegisters()", cpu.setControlRegisters(k));
    }
    if (round % 8 == 0) {
        m68k::MmuRegisters k;
        cpu.getMmuRegisters(k);
        if (r.oneIn(6)) { // paged translation: each logical address is the physical one
            for (uint32_t i = 0; i < 256; i++) m.store(0xff000 + 4 * i, 4, i << 24 | 1);
            k.crp = (uint64_t)0x7fff0002 << 32 | 0xff000;
            k.tc = 0x80f08900;
        } else {
            k.tc = 0;
        }
        k.tt0 = r.below(4) ? 0 : (r.next() & 0x3f) << 24 | 0x00ff8707 | (r.next() & 0x700);
        need("setMmuRegisters()", cpu.setMmuRegisters(k));
    }
    if (round % 2 == 0 || cpu.halted()) {
        if (cpu.halted()) cpu.reset();
        m68k::Registers g;
        cpu.getRegisters(g);
        for (int i = 0; i < 8; i++) {
            g.d[i] = r.below(2) ? r.next() & 0x3f : r.next() | r.next() << 16;
            const uint32_t kind = r.below(8);
            if (i < 7)
                g.a[i] = kind < 5    ? DATA + (r.next() & 0xfffe)
                         : kind == 5 ? CODE + (r.next() & 0x3ffe)
                         : kind == 6 ? r.next() & 0xfffff
                                     : 0x30000 + (r.next() & 0xffff);
        }
        g.d[0] = r.next() & 0x3f1f; // for MOVEC D0,CACR
        g.usp = USP + (r.next() & 2);
        g.ssp = r.below(4) ? SSP + (r.next() & 2) : 0x8000 + (r.next() & 0x3fff);
        if (r.oneIn(12)) g.ssp = 0x80 + 2 * r.below(40); // a frame goes over the vectors of TRAP
        g.pc = entryOf(p, r, c.wild);
        g.sr = (uint16_t)(r.below(4) ? 0x2000 : r.below(2) ? 0 : r.next() & 0xa71f);
        const bool same = r.below(4) != 0; // else the first two words are others than those in memory
        for (uint32_t i = 0; i < 2 && same; i++) {
            const uint8_t* const q = m.ram + (g.pc + 2 * i) % RAM;
            g.prefetch[i] = (uint16_t)(q[0] << 8 | q[1]);
        }
        cpu.setRegisters(g);
    }
    if (r.oneIn(4)) cpu.setIPL((int)r.below(8));
    if (r.oneIn(16)) m.map(2, true, r.below(2) != 0);
    if (r.oneIn(16)) need("setCacheDisabled()", cpu.setCacheDisabled(r.below(2) != 0));
    if (r.oneIn(16)) { // the same again, or an older state
        static m68k::CpuState s;
        static m68k::Cache030State k;
        cpu.saveState(s);
        need("saveCache030State()", cpu.saveCache030State(k));
        if (r.below(2)) (void)cpu.run(100);
        if (r.below(2)) need("setModel()", cpu.setModel(m68k::Model::M68000) && cpu.setModel(m68k::Model::M68030));
        need("loadState()", cpu.loadState(s));
        if (r.below(2)) need("loadCache030State()", cpu.loadCache030State(k));
    }
    if (r.oneIn(16))
        for (uint32_t i = r.below(20); i; i--) cpu.step();
}
// Between two runs: calls of the interface in short order
void between(Machine& m, Random& r, uint32_t round) {
    m68k::Cpu& cpu = *m.cpu;
    for (uint32_t i = 1 + r.below(3); i; i--) {
        switch (r.below(9)) {
        case 0:
            for (uint32_t n = 1 + r.below(4); n; n--) m.mix((uint64_t)cpu.step());
            break;
        case 1: { // the clock as before
            const uint64_t now = cpu.cycles();
            m.mix((uint64_t)cpu.step());
            cpu.setCycles(now);
            break;
        }
        case 2: cpu.setCycles(cpu.cycles() + r.below(80) - 40); break;
        case 3: cpu.addCycles(r.below(50)); break;
        case 4: { // a page with other memory for reads than for writes, or as before
            const uint32_t page = r.below(2) ? r.below(4) : cpu.pc() >> 16 & 15;
            m.map(page, r.below(8) != 0, r.below(8) != 0, r.below(3));
            break;
        }
        case 5: // the program outside changes the code
        case 6: m.store((cpu.pc() & ~1u) + 2 * r.below(24) - 6, 2, r.below(2) ? 0x4e71 : 0x5280 | r.below(8)); break;
        case 7: {
            static m68k::CpuState s;
            cpu.saveState(s);
            need("loadState()", cpu.loadState(s));
            break;
        }
        default: cpu.setIPL(round & 1 ? (int)r.below(8) : 0);
        }
    }
}
void compare(const Case& c, size_t size, size_t offset) {
    std::unique_ptr<Program> program[2];
    Random r[2] = {Random(c.seed), Random(c.seed)};
    for (int i = 0; i < 2; i++) {
        Machine& m = machines[i];
        m.fresh(i ? nullptr : memory + offset, i ? 0 : size);
        program[i].reset(new Program(m, r[i]));
        setUp(m, r[i], *program[i], c);
    }
    for (uint32_t round = 0; round < 40; round++) {
        for (int i = 0; i < 2; i++) change(machines[i], r[i], *program[i], c, round);
        const uint32_t most = c.most ? c.most : 1 + r[0].below(r[0].oneIn(8) ? 5000 : 400);
        if (!c.most) (void)r[1].below(r[1].oneIn(8) ? 5000 : 400);
        for (int k = 0; k < 30; k++) {
            const int64_t n = 1 + r[0].below(most);
            (void)r[1].below(most);
            const uint32_t lost = r[0].oneIn(4) ? r[0].below(64) : 64;
            if (r[1].oneIn(4)) (void)r[1].below(64);
            for (int i = 0; i < 2; i++)
                if (r[i].oneIn(10)) between(machines[i], r[i], round);
            for (int i = 0; i < 2; i++) {
                if (lost < 64) machines[i].loseLong(lost);
                machines[i].mix((uint64_t)machines[i].cpu->run(n));
                machines[i].seen();
            }
            if (machines[0].hash == machines[1].hash) continue;
            if (++failures <= 20)
                printf("%s program %llu, most %u, round %u, run %d: differs with the memory\n",
                       c.wild ? "wild" : "random", (unsigned long long)c.seed, c.most, round, k);
            return;
        }
    }
    if (memcmp(machines[0].ram, machines[1].ram, RAM) != 0 && ++failures <= 20)
        printf("program %llu: the memory differs\n", (unsigned long long)c.seed);
}
void randomProgram(uint64_t seed, uint32_t most) {
    static const size_t kSizes[] = {m68k::Cpu::MIN_BLOCK_MEMORY, 500000, sizeof memory - 64};
    const Case c = {seed, most, seed % 4 == 3, seed % 8 >= 4};
    compare(c, kSizes[seed % 3], seed % 61);
}

// ---------------------------------------------------------------- special cases

struct Words { // written one after the other
    Machine& m;
    uint32_t p;
    Words& w(uint32_t v) { return m.store(p, 2, v), p += 2, *this; }
};
void enter(Machine& m, uint32_t pc) {
    m68k::Registers g;
    memset(&g, 0, sizeof g);
    g.pc = pc;
    g.sr = 0x2700;
    g.ssp = SSP;
    g.usp = USP;
    for (uint32_t i = 0; i < 2; i++) g.prefetch[i] = (uint16_t)(m.ram[pc + 2 * i] << 8 | m.ram[pc + 2 * i + 1]);
    m.cpu->setRegisters(g);
}
void plainMap(Machine& m) {
    memset(m.ram, 0, sizeof m.ram);
    for (uint32_t i = 0; i < 16; i++) m.map(i, i != 5, i != 5);
}
// The limit of README, "Speed of the 68030", with what the core and the test's own functions take
void stackUsed(const char* what, uint64_t used, uint32_t n) {
    const uint64_t limit = (sizeof(void*) > 4 ? 64 : 8) * 1024 + 2048;
    if (used > limit || getenv("VERBOSE"))
        printf("%s takes %llu bytes of stack (loop %u)\n", what, (unsigned long long)used, n);
    if (used > limit) failures++;
}
// The functions of the blocks call each other. Where the compiler makes no jumps of that, the stack may only grow to a
// limit, however long run() is
// The stack that a long run() takes (README, "Speed of the 68030"), in loops of many kinds: in blocks, through the core,
// through the Bus
void longRun() {
    static const uint16_t kKinds[][2] = {
        {0x5280, 0xd480}, // addq.l #1,d0; add.l d0,d2
        {0xc501, 0xc501}, // abcd d1,d2: through the core
        {0x2210, 0x2401}, // move.l (a0),d1: from the Bus; move.l d1,d2
        {0x2080, 0x2401}, // move.l d0,(a0): to the Bus; move.l d1,d2
        {0x2290, 0x4a81}, // move.l (a0),(a1): from the Bus; tst.l d1
        {0x2091, 0x5291}, // move.l (a1),(a0): to the Bus; addq.l #1,(a1)
        {0x4a50, 0x50c1}, // tst.w (a0): from the Bus; st d1
        {0x4ed3, 0x4e71}, // jmp (a3): the next instruction
        {0x2612, 0x2682}, // move.l (a2),d3; move.l d2,(a3): at 4n + 2, two cycles each
    };
    // Loops inside one block, through near() and bra() only. What they take is seen here only if a call of the Bus follows
    // at that depth; the bare metal test sees all of it
    static const uint16_t kShort[][4] = {
        {0x5381, 0x66fc, 0x4e71, 0x4e71}, // subq.l #1,d1; bne.b
        {0x51c9, 0xfffe, 0x4e71, 0x4e71}, // dbf d1 to itself
        {0x5381, 0x6702, 0x60fa, 0x4e71}, // subq.l #1,d1; beq.b behind the bra.b; bra.b back to the subq.l
    };
    const uint32_t kinds = 3 * sizeof kKinds / sizeof *kKinds;
    for (uint32_t n = 0; n < kinds + sizeof kShort / sizeof *kShort; n++) {
        const uint32_t kind = n / 3, length = n % 3 == 0 ? 3 : n % 3 == 1 ? 14 : 40;
        Machine& m = machines[0];
        m.fresh(memory, sizeof memory);
        plainMap(m);
        Words c = {m, CODE};
        c.w(0x323c).w(0x3fff); // move.w #$3fff,d1
        const uint32_t top = c.p;
        if (n >= kinds) c.w(0x323c).w(0x0fff); // move.w #$fff,d1
        for (uint32_t i = 0; n >= kinds && i < 4; i++) c.w(kShort[n - kinds][i]);
        for (uint32_t i = 0; n < kinds && i < length; i++) {
            if (kind == 7) c.w(0x47fa).w(4).w(0x4ed3); // lea *+6,a3; jmp (a3)
            else
                c.w(kKinds[kind][i & 1]);
        }
        c.w(0x51cf);
        c.w((top - c.p) & 0xffff); // dbf d7
        c.w(0x23c0).w(5).w(0);     // move.l d0,$50000: calls the Bus
        // moveq #127,d7, or #0: a short loop calls the Bus after each pass, when the block behind it is known; bra
        c.w(n < kinds ? 0x7e7f : 0x7e00).w(0x6000);
        c.w((CODE - c.p) & 0xffff);
        enter(m, CODE);
        m68k::Registers g;
        m.cpu->getRegisters(g);
        g.a[0] = 0x50000;
        g.a[1] = DATA;
        g.a[2] = DATA + 0x102;
        g.a[3] = DATA + 0x202;
        m.cpu->setRegisters(g);
        m.deepest = ~(uintptr_t)0;
        const uintptr_t here = stackHere();
        (void)m.cpu->run(!n ? 20000000 : n < kinds ? 300000 : 3000000);
        need("a write to the Bus in a long run", m.deepest != ~(uintptr_t)0);
        stackUsed("a long run()", here - m.deepest, n);
    }
}
// A long word of the instruction cache is lost at each point of a loop with DBcc: the pipeline can still hold it
void lostLongs() {
    for (int i = 0; i < 2; i++) {
        machines[i].fresh(i ? nullptr : memory, i ? 0 : sizeof memory);
        plainMap(machines[i]);
    }
    uint32_t n = 0;
    for (uint32_t place = 0; place < 8; place++) {
        for (uint32_t cc = 0; cc < 2; cc++) {
            for (uint32_t steps = 0; steps < 14; steps++) {
                for (uint32_t lost = 0; lost < 8; lost++, n++) {
                    for (Machine& m : machines) {
                        const uint32_t at = CODE + 2 * place;
                        Words c = {m, at};
                        c.w(0x7002);                                   // moveq #2,d0
                        c.w(0x5281).w(cc ? 0x57c8 : 0x51c8).w(0xfffc); // addq.l #1,d1; dbeq or dbf d0,*-2
                        c.w(0x5282).w(0x7600).w(0x60f0);               // addq.l #1,d2; moveq #0,d3; bra to the start
                        m68k::ControlRegisters k;
                        m.cpu->getControlRegisters(k);
                        k.cacr = 1;
                        need("setControlRegisters()", m.cpu->setControlRegisters(k));
                        enter(m, at);
                        (void)m.cpu->run(300);
                        for (uint32_t i = 0; i < steps; i++) (void)m.cpu->run(1);
                        m.loseLong((at >> 2) + lost);
                        for (int i = 0; i < 12; i++) m.mix((uint64_t)m.cpu->run(1 + (n + (uint32_t)i) % 23)), m.seen();
                    }
                    if (machines[0].hash == machines[1].hash) continue;
                    printf("lost long word: differs (place %u, condition %u, after %u, long word %u)\n", place, cc,
                           steps, lost);
                    failures++;
                    return;
                }
            }
        }
    }
}
void twoMachines(uint32_t cacr) {
    for (int i = 0; i < 2; i++) {
        machines[i].fresh(i ? nullptr : memory, i ? 0 : sizeof memory);
        plainMap(machines[i]);
        m68k::ControlRegisters k;
        machines[i].cpu->getControlRegisters(k);
        k.cacr = cacr;
        need("setControlRegisters()", machines[i].cpu->setControlRegisters(k));
    }
}
// step() between two calls of run() brings other code into the lines of a loop, and goes back to the loop
void steps() {
    for (uint32_t count = 0; count < 40; count++) {
        twoMachines(1);
        for (Machine& m : machines) {
            Words start = {m, CODE + 64}, loop = {m, CODE}, other = {m, CODE + 256};
            start.w(0x41f8).w((CODE + 256) & 0xffff).w(0x43f8).w(CODE & 0xffff).w(0x4ed1); // lea other,a0; loop,a1; jmp
            loop.w(0x5281).w(0x51c8).w(0xfffc).w(0x4ed0);  // addq.l #1,d1; dbf; jmp (a0)
            other.w(0x700c).w(0x5282).w(0x5283).w(0x4ed1); // moveq #12,d0; addq.l #1,d2; addq.l #1,d3; jmp (a1)
            enter(m, CODE + 64);
            for (uint32_t i = 0; i < 60; i++) {
                // At last a run that begins and ends in the loop when it is in the cache
                for (uint32_t k = 0; k < 2 + i % 4; k++) m.mix((uint64_t)m.cpu->run(1 + i % 13));
                for (uint32_t k = 0; k < count; k++) m.mix((uint64_t)m.cpu->step());
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("step() between two calls of run(): differs (%u steps)\n", count);
        failures++;
        return;
    }
}
// The same, and setCycles() or loadState() set the clock back to that of the last run(): it does not tell of step() then
void stepsAndClock() {
    for (uint32_t n = 0; n < 2 * 16; n++) {
        twoMachines(1);
        for (Machine& m : machines) {
            Words loop = {m, CODE}, other = {m, CODE + 256};
            loop.w(0x5280).w(0x5281).w(0x5282).w(0x60f8); // addq.l #1,d0; addq.l #1,d1; addq.l #1,d2; bra to the start
            other.w(0x4e71).w(0x4ef8).w(CODE & 0xffff);   // nop; jmp loop
            enter(m, CODE);
            (void)m.cpu->run(10000 + (n >> 1));
            const uint64_t clock = m.cpu->cycles();
            enter(m, CODE + 256);
            (void)m.cpu->step();
            (void)m.cpu->step(); // the long word of the third instruction is not in the cache now
            m.store(CODE + 4, 2, 0x5283);
            if (n & 1) {
                static m68k::CpuState s;
                m.cpu->saveState(s);
                s.cycles = clock;
                need("loadState()", m.cpu->loadState(s));
            } else {
                m.cpu->setCycles(clock);
            }
            (void)m.cpu->run(100);
            m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("step() and the clock set back: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// An odd PC, which loadState() takes: an address error, not the block at the word before
void oddPc() {
    for (uint32_t n = 0; n < 4; n++) {
        twoMachines(n & 1);
        for (Machine& m : machines) {
            for (uint32_t a = CODE; a < CODE + 64; a += 2) m.store(a, 2, 0x4e71); // nop
            m.store(12, 4, CODE + 32);                                            // the vector of the address error
            for (int i = 0; i < 8; i++) {
                enter(m, CODE);
                static m68k::CpuState s;
                m.cpu->setCycles(1000);
                (void)m.cpu->step();
                (void)m.cpu->run(n & 2 ? 1 : 0);
                m.cpu->saveState(s);
                if (i > 3) s.pc |= 1;
                need("loadState()", m.cpu->loadState(s));
                (void)m.cpu->run(1);
                m.seen();
                (void)m.cpu->run(20);
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("an odd PC: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// Each instruction word in a loop, with two sets of extension words, and at the end of a page of 64 KB
void everyOpcode() {
    static const uint16_t extensions[2][3] = {{0x0010, 0x2004, 0x0002}, {0x1a08, 0x0000, 0x2010}};
    twoMachines(0);
    bool running = false;
    for (uint32_t n = 0; n < 5 * 0x10000; n++) {
        const uint32_t set = n >> 16;
        for (Machine& m : machines) {
            if (!running) {
                Words v = {m, 0};
                for (uint32_t i = 0; i < 256; i++) v.w(0).w(CODE); // all vectors
            }
            // Not at one place: a block is not made there again and again
            const uint32_t at = set < 2 ? 0x60000 + n % 0x4000 * 32 : ((6 + n % 9) << 16) + 0xfffe - 2 * (set - 2);
            Words h = {m, CODE}, c = {m, at};
            h.w(0x5287).w(0x4ef9).w((at + 8) >> 16).w((at + 8) & 0xffff); // addq.l #1,d7; jmp behind the instruction
            const uint16_t* const e = extensions[set & 1];
            c.w(n & 0xffff).w(e[0]).w(e[1]).w(e[2]).w(0x5281).w(0x5282).w(0x5283).w(0x4ef9).w(at >> 16).w(at & 0xffff);
            m68k::ControlRegisters k;
            m.cpu->getControlRegisters(k);
            k.cacr = (n & 1 ? 0x0809 : 0) | (n & 2 ? 0x0900 : 0); // with the caches cleared
            k.vbr = 0;
            need("setControlRegisters()", m.cpu->setControlRegisters(k));
            m68k::Registers g;
            memset(&g, 0, sizeof g);
            for (uint32_t i = 0; i < 8; i++) g.d[i] = 0x01020304 * i + (set < 2 ? 0 : 32);
            for (uint32_t i = 0; i < 7; i++) g.a[i] = DATA + 0x100 * i + 2 * set;
            g.pc = at;
            g.sr = 0x2700;
            g.ssp = SSP;
            g.usp = USP;
            for (uint32_t i = 0; i < 2; i++) g.prefetch[i] = (uint16_t)(m.ram[at + 2 * i] << 8 | m.ram[at + 2 * i + 1]);
            m.cpu->setRegisters(g);
            m.mix((uint64_t)m.cpu->run(120));
            m.mix((uint64_t)m.cpu->run(1));
            m.note(n, 0, 0, 0);
        }
        running = true;
        if (machines[0].hash != machines[1].hash) {
            printf("instruction word %04x: differs (set %u)\n", n & 0xffff, set);
            failures++;
            return;
        }
        if (machines[0].cpu->stopped() || machines[0].cpu->halted() || (n & 0x7ff) == 0x7ff) {
            need("the memory after each instruction word", !memcmp(machines[0].ram, machines[1].ram, RAM));
            twoMachines(0);
            running = false;
        }
    }
}
// The word behind a branch is in a page that gives a bus error: it is only marked, and the loop goes on
void badWordBehind() {
    const uint32_t end = 0x80000;
    for (uint32_t n = 0; n < 16; n++) {
        twoMachines(n & 1);
        for (Machine& m : machines) {
            m.map(end >> 16, false, false);
            m.badPage = end;
            const uint32_t from = end - 10 - 2 * (n >> 1);
            Words c = {m, from};
            while (c.p < end - 2) c.w(0x5280 | (c.p >> 1 & 3)); // addq.l #1,d0 to d3
            c.w(0x6000 | ((from - end) & 0xff));                // bra
            enter(m, from);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(1 + 3 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a bus error of the word behind a branch: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// PLOAD with TC.E clear leaves an entry with the B bit in the ATC, which takes the place of a cache hit
void badEntry() {
    twoMachines(0x0101);
    for (Machine& m : machines) {
        m68k::MmuRegisters k;
        m.cpu->getMmuRegisters(k);
        for (uint32_t i = 0; i < 256; i++) m.store(0xff000 + 4 * i, 4, 0); // no page is valid
        k.crp = (uint64_t)0x7fff0002 << 32 | 0xff000;
        k.tc = 0x00f08900;
        need("setMmuRegisters()", m.cpu->setMmuRegisters(k));
        Words c = {m, CODE};
        c.w(0x41f9).w(DATA >> 16).w(DATA & 0xffff).w(0x7e3f); // lea DATA,a0; moveq #63,d7
        c.w(0x2010).w(0x5281).w(0x51cf).w(0xfffa);            // move.l (a0),d0; addq.l #1,d1; dbf d7
        c.w(0xf010).w(0x2215).w(0x60f0);                      // ploadr #5,(a0); bra to the moveq
        enter(m, CODE);
        for (uint32_t i = 0; i < 200; i++) m.mix((uint64_t)m.cpu->run(1 + 3 * i)), m.seen();
    }
    if (machines[0].hash == machines[1].hash) return;
    printf("an ATC entry with the B bit: differs\n");
    failures++;
}
// JSR and JMP (d16,An), in loops
void jumps() {
    twoMachines(0);
    for (uint32_t n = 0; n < 16; n++) {
        for (Machine& m : machines) {
            m68k::ControlRegisters k;
            m.cpu->getControlRegisters(k);
            k.cacr = n & 1;
            need("setControlRegisters()", m.cpu->setControlRegisters(k));
            const uint32_t to = CODE + 0x40 + (n & 14);
            Words c = {m, CODE}, t = {m, to};
            c.w(0x41f8).w((to - 8) & 0xffff).w(0x43f8).w((CODE + 4) & 0xffff); // lea to-8,a0; lea *,a1
            c.w(0x4ea8).w(8).w(0x5281).w(0x4ee9).w(0xfffc);                    // jsr 8(a0); addq.l #1,d1; jmp -4(a1)
            t.w(0x5282).w(0x4e75);                                             // addq.l #1,d2; rts
            enter(m, CODE);
            for (uint32_t i = 0; i < 40; i++) m.mix((uint64_t)m.cpu->run(1 + 3 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("JSR and JMP (d16,An): differs (case %u)\n", n);
        failures++;
        return;
    }
}
void clearInstructionCache(Machine& m) {
    m68k::ControlRegisters k;
    m.cpu->getControlRegisters(k);
    m68k::ControlRegisters cleared = k;
    cleared.cacr |= 0x0008;
    need("setControlRegisters()", m.cpu->setControlRegisters(cleared));
    need("setControlRegisters()", m.cpu->setControlRegisters(k));
}
// The same where the page has other memory for reads than for writes, with the data cache on: the vector in the cache is the
// frame's long word then, the one in memory is not. Also RTS, RTE, UNLK and MOVEM from what was just written
void splitMemory() {
    for (uint32_t n = 0; n < 2 * 4 * 2 * 24; n++) {
        const uint32_t cacr = n & 1 ? 0x0101 : n & 2 ? 0x2100 : 0x0100;
        twoMachines(cacr);
        for (Machine& m : machines) {
            m.map(0, true, true, 1 + (n >> 2 & 1)); // page 0: reads from or writes to page 1
            const uint32_t to = CODE + 0x60;
            for (uint32_t at = 0; at < 0x20000; at += 0x10000) {
                Words v = {m, at + 0x40}, c = {m, at + CODE}, t = {m, at + to};
                for (int i = 0; i < 48; i++) v.w(0).w(to);
                c.w(0x2e4d).w(0x2038).w(0x80).w(0x4e40);      // movea.l a5,sp; move.l $80.w,d0: into the cache; trap #0
                c.w(0x487a).w(4).w(0x4e75).w(0x5284);         // pea *+6; rts: to the addq.l, or to what is read there
                c.w(0x48e7).w(0x7000).w(0x4cdf).w(0x0060);    // movem.l d1-d3,-(sp); movem.l (sp)+,d5-d6
                c.w(0x4e56).w(0xfffc).w(0x4e5e);              // link a6,#-4; unlk a6
                c.w(0x2f41).w(4).w(0x5285).w(0x4ef8).w(CODE); // move.l d1,4(sp); addq.l #1,d5; jmp
                t.w(0x5283).w(0x2417); // addq.l #1,d3; move.l (sp),d2; rte, with the frame that is read there, or jmp
                if (n >= 192) t.w(0x4e73);
                else
                    t.w(0x4ef8).w(CODE + 8);
            }
            for (uint32_t i = 0; i < 12; i++) { // the blocks are made with the stack elsewhere
                m68k::ControlRegisters k;
                m.cpu->getControlRegisters(k);
                k.cacr = cacr | 0x0800; // the data cache is cleared
                need("setControlRegisters()", m.cpu->setControlRegisters(k));
                enter(m, CODE);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.a[5] = i < 6 ? 0x6000 : 0x78 + 2 * (n % 192 >> 3);
                m.cpu->setRegisters(g);
                for (int k2 = 0; k2 < 4; k2++) m.mix((uint64_t)m.cpu->run(25 + 40 * k2)), m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a page with other memory for reads than for writes: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// The first TRAP into pages of which the blocks know nothing yet, at any depth of the stack: it begins again for each page,
// then the core does it, and calls the Bus for the word behind the handler
void firstTrap() {
    for (uint32_t n = 0; n < 4 * 128; n++) {
        twoMachines(0);
        for (Machine& m : machines) {
            Words c = {m, CODE}, v = {m, 0x80}, t = {m, 0x4fffe};
            v.w(4).w(0xfffe);
            t.w(0x4e73);                  // rte
            c.w(0x7202 + (n >> 2) % 126); // moveq #n,d1
            for (uint32_t i = 0; i < (n & 3); i++) c.w(0x4e71);
            c.w(0x5381).w(0x66fc - 2 * (n & 3)); // subq.l #1,d1; bne to the first nop
            c.w(0x4e40).w(0x60fe);               // trap #0; bra *
            m.cpu->setCycles(1000);              // (no blocks in the first 256)
            enter(m, CODE);
            m.deepest = ~(uintptr_t)0;
            const uintptr_t here = stackHere();
            m.mix((uint64_t)m.cpu->run(5000));
            m.seen();
            need("a call of the Bus in the first TRAP", m.deepest != ~(uintptr_t)0);
            if (&m == machines) stackUsed("the first TRAP", here - m.deepest, n);
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("the first TRAP: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// Runs of a few clocks: they end before each instruction of a loop
// One operand through the Bus in the ways that the blocks tell apart: the instruction and its mode, the port and the address,
// the caches, where run() ends, and what the callback does: nothing, a bus error (RTE makes the access again), another fast
// page, another word in the block, waits and the end of run(), a bus error in the prefetch
void operands() {
    static const uint16_t kOne[] = {
        0x1010, 0x4a10, 0x3018, 0x4a60, 0x1018, 0x1020, 0x2010, 0xd018, 0xb010, 0xc060,                 // from (a0)
        0x1080, 0x30c0, 0x3100, 0x1100, 0x10c0, 0x4210, 0x4218, 0x4260, 0x2080, 0x42a0, 0x20c0, 0x2100, // to it
        0x1099, 0x10d9, 0x3091, 0x10a1, 0x30e1, 0x2099, 0x1290, 0x12d0, 0x32d8, 0x12a0, 0x32e0, 0x22d8, // and (a1)
        0x1098, 0x10d8 // from (a0) to it
    };
    static const uint16_t kMore[][3] = {
        // MOVE and BTST from the device, MOVE to it, from memory too
        {0x2028, 8, 0},      {0x3028, 2, 0}, {0x0810, 3, 0},      {0x1030, 0x1804, 0}, {0x1039, 5, 0x100},
        {0x3039, 5, 0x102},  {0x1140, 4, 0}, {0x13c0, 5, 0x100},  {0x10b9, 0, 0x2014}, {0x10f8, 0x2014, 0},
        {0x30b1, 0x5804, 0}, {0x30e9, 4, 0}, {0x103b, 0x8800, 0}, {0x303b, 0x8800, 0}};
    static const uint32_t kCaches[] = {0, 1, 0x100, 0x101, 0x2101, 0x300};
    const uint32_t ones = sizeof kOne / sizeof *kOne, kinds = ones + sizeof kMore / sizeof *kMore;
    for (uint32_t n = 0; n < kinds * 9 * 6; n++) {
        const uint32_t kind = n % kinds;
        const uint16_t one[3] = {kind < ones ? kOne[kind] : (uint16_t)0, 0, 0};
        const uint16_t* const code = kind < ones ? one : kMore[kind - ones];
        const uint32_t port = n / kinds % 9, cache = n / (kinds * 9);
        twoMachines(kCaches[cache]);
        for (Machine& m : machines) {
            Words v = {m, 8}, h = {m, 0x3000}, c = {m, CODE};
            v.w(0).w(0x3000);
            h.w(0x5287).w(0x4e73);                                              // addq.l #1,d7; rte
            c.w(0x41f9).w(5).w(0x100 + port / 4).w(0x43f8).w(0x2010).w(0x5280); // lea $50100,a0, or odd; lea $2010,a1
            for (int i = 0; i < 3 && (i == 0 || code[i] || code[2]); i++) c.w(code[i]); // (addq.l #1,d0 before it)
            const uint32_t behind = c.p;
            c.w(0x5282).w(0x40c3).w(0x5284).w(0x6000); // addq.l #1,d2; move sr,d3; addq.l #1,d4; bra
            c.w((CODE - c.p) & 0xffff);
            for (uint32_t i = 0; i < 64; i++) m.store(0x2000 + i, 1, 37 * i), m.store(0x500f0 + i, 1, 91 * i);
            need("setExtension()", m.cpu->setExtension(m.extension, sizeof m.extension));
            m68k::BusClass k;
            k.portWidth = port % 4 == 0 ? 16 : port % 4 == 1 ? 8 : 32;
            k.cacheInhibit = port % 4 == 3 ? 1 : 2;
            k.termination = port % 4 == 2 ? 1 : 0;
            k.waits.read8 = 1, k.waits.read16 = 2, k.waits.read32 = 3;
            k.waits.write8 = 4, k.waits.write16 = 5, k.waits.write32 = 6;
            if (port == 8) { // the most, and a few less
                k.waits.read8 = 248, k.waits.read16 = 254;
                k.waits.write8 = 254, k.waits.write16 = 248;
            }
            need("setBusClass()", m.cpu->setBusClass(3, k));
            need("setPageClass()", m.cpu->setPageClass(5, 1, 3));
            enter(m, CODE);
            (void)m.cpu->run(3000);
            for (uint32_t i = 0; i < 72; i++) {
                m.badPage = i / 12 == 1 ? i % 2 ? 0x50100 : 0x50000 : 0xffffffff;
                m.onceAt = behind;
                m.once = i % 6 == 0 ? i / 12 : 0;
                m.mix((uint64_t)m.cpu->run(1 + (n + i * 7) % 90));
                m.seen();
                m.mixAll(m.ram + 0x2000, 64);
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("operand of %04x, port %u, caches %u: differs\n", (unsigned)code[0], port, cache);
        failures++;
        return;
    }
}
// The callback of such an operand leaves run() with longjmp(). The saved state is the same then, and a bus error of the next
// step(), reset() or run() is that of its own access. Or the block memory is taken away or changed
void leaveCall() {
    struct Code {
        uint16_t word[3], words, calls; // calls: of the Bus for its operands, with a port of 16 bits
    };
    static const Code kCode[] = {
        // reads
        {{0x1018}, 1, 1},
        {{0x3010}, 1, 1},
        {{0x1020}, 1, 1},
        {{0x3028, 2}, 2, 1},
        {{0x4a28, 3}, 2, 1},
        {{0x1030, 0x1804}, 2, 1},
        {{0x0828, 3, 5}, 3, 1},
        {{0x2018}, 1, 2},
        {{0x1039, 5, 0x120}, 3, 1},
        {{0x0c28, 7, 3}, 3, 1},
        {{0x2028, 4}, 2, 2},
        {{0x2020}, 1, 2},
        // writes
        {{0x3100}, 1, 1},
        {{0x1080}, 1, 1},
        {{0x30c0}, 1, 1},
        {{0x1140, 4}, 2, 1},
        {{0x4210}, 1, 1},
        {{0x4220}, 1, 1},
        {{0x4268, 6}, 2, 1},
        {{0x4239, 5, 0x120}, 3, 1},
        {{0x10bc, 9}, 2, 1},
        {{0x2080}, 1, 2},
        {{0x2100}, 1, 2},
        {{0x42a8, 4}, 2, 2},
        {{0x4230, 0x1804}, 2, 1},
        // MOVE from memory; the last three: also from the device
        {{0x10d9}, 1, 1},
        {{0x12d8}, 1, 1},
        {{0x30a9, 4}, 2, 1},
        {{0x32a8, 4}, 2, 1},
        {{0x20d9}, 1, 2},
        {{0x22d8}, 1, 2},
        {{0x12a0}, 1, 1},
        {{0x3090}, 1, 2},
        {{0x10e8, 4}, 2, 2},
        {{0x20a8, 4}, 2, 4},
        // relative to the PC, the first from 0x4fe00
        {{0x103a, 0x0312}, 2, 1},
        {{0x303b, 0x8800}, 2, 1},
        // MOVE.L, then ADD, which goes through the core
        {{0x2028, 4, 0xd110}, 3, 4},
    };
    const uint32_t codes = sizeof kCode / sizeof *kCode, kinds = 47;
    static unsigned char other[m68k::Cpu::MIN_BLOCK_MEMORY];
    for (uint32_t n = 0; n < codes * kinds * 4; n++) {
        const Code& code = kCode[n % codes];
        const uint32_t kind = n / codes % kinds, call = n / (codes * kinds);
        const uint32_t start = code.word[0] == 0x103a ? 0x4fe00 : CODE;
        const bool narrow = call == 3, clear = kind == 30; // the instruction cache, before the call and after it
        if (!narrow && call >= code.calls) continue;
        twoMachines(clear);
        for (Machine& m : machines) {
            Words v = {m, 8}, h = {m, 0x3000}, c = {m, start};
            v.w(0).w(0x3000);
            h.w(0x5287).w(0x60fc); // addq.l #1,d7; bra
            c.w(0x41f9).w(5).w(0x120).w(0x43f8).w(0x2010).w(0x5280);
            m.onceAt = c.p;
            for (uint32_t i = 0; i < code.words; i++) c.w(code.word[i]);
            m.onceTo = c.p;                  // (CLR and MOVE to -(An) write after the last prefetch)
            c.w(0x5281).w(0x4e71).w(0x4e71); // addq.l #1,d1; nop; nop; move.b (a0),d2; bra to the start
            c.w(0x1410).w(0x6000);
            c.w((start - c.p) & 0xffff);
            need("setExtension()", m.cpu->setExtension(m.extension, sizeof m.extension));
            m68k::BusClass k;
            k.portWidth = narrow ? 8 : 16;
            need("setBusClass()", m.cpu->setBusClass(3, k));
            need("setPageClass()", m.cpu->setPageClass(5, 1, 3));
            enter(m, start);
            static m68k::CpuState on20; // the same program on a 68020
            const bool has20 = kind == 46 && m.cpu->setModel(m68k::Model::M68020);
            if (has20) {
                enter(m, start);
                m.cpu->saveState(on20);
                need("setModel()", m.cpu->setModel(m68k::Model::M68030));
                enter(m, start);
            }
            (void)m.cpu->run(2000);
            if (clear) clearInstructionCache(m);
            m.once = kind >= 34 && kind < 45 ? 7 : 6;
            m.skipThen = kind - 34;
            m.skip = narrow ? 0 : call;
            if (setjmp(m.out) == 0) (void)m.cpu->run(2000);
            need("the callback of the operand has left run()", m.once == 0);
            m.once = 0;
            m.seen();
            if (clear) clearInstructionCache(m);
            if (kind == 1) m.cpu->setCycles(~(uint64_t)0 - 50); // run() compares the clocks in another way then
            m68k::Registers g;
            m.cpu->getRegisters(g);
            m.mix(g.pc), m.mix(g.a[0]), m.mix(g.a[1]), m.mix(g.sr), m.mix(m.cpu->cycles());
            if (kind >= 31 && kind <= 33 && &m == machines) { // it is not read after that
                need("setBlockMemory()", kind == 31   ? m.cpu->setBlockMemory(nullptr, 0)
                                         : kind == 32 ? m.cpu->setBlockMemory(other, sizeof other)
                                                      : m.cpu->setBlockMemory(memory, sizeof memory));
                if (kind < 33) memset(memory, 0xee, 300000);
            }
            if (has20) need("loadState()", m.cpu->loadState(on20));
            if (kind >= 45) { // and once more, out of step()
                m.once = 6;
                m.skip = narrow || code.calls < 2 ? 0 : code.calls - 2u; // (of ADD behind MOVE.L: the read)
                for (volatile int i = 0; i < 80 && m.once; i = i + 1)
                    if (setjmp(m.out) == 0) (void)m.cpu->step();
                need("the callback of the operand has left step()", m.once == 0);
                m.once = 0;
            }
            if (kind >= 31 && !has20) m.seen();
            if (has20) {
                static m68k::CpuState left;
                memset(static_cast<void*>(&left), 0, sizeof left);
                m.cpu->saveState(left);
                m.mixAll(&left, sizeof left);
                need("setModel()", m.cpu->setModel(m68k::Model::M68030));
            }
            if (kind == 5) {                                // a 68020 goes on, then the 68030 again
                (void)m.cpu->setModel(m68k::Model::M68020); // (false: a build without it)
                for (int i = 0; i < 3; i++) m.mix((uint64_t)m.cpu->step());
                need("setModel()", m.cpu->setModel(m68k::Model::M68030));
            }
            for (uint32_t i = 6; i <= kind && !clear && kind < 31; i++)
                m.mix((uint64_t)m.cpu->run(1)); // more and more is done after it
            if (kind == 0) m.mix((uint64_t)m.cpu->run(0)), m.seen();
            if (kind == 2) {
                m.badPage = 0;
                m.map(0, false, false);
                m.cpu->reset();
            }
            m.badPage = 0x50100;
            if (kind == 3 || kind == 4 || kind >= 6)
                m.map(start >> 16, false, false), m.badPage = start; // the next prefetch
            for (int i = 0; i < 9; i++) m.mix(kind % 3 == 0 ? (uint64_t)m.cpu->step() : (uint64_t)m.cpu->run(40));
            m.seen();
        }
        // The frame too
        if (machines[0].hash == machines[1].hash && !memcmp(machines[0].ram, machines[1].ram, RAM)) continue;
        printf("a callback that leaves run(): differs (%04x, case %u, call %u)\n", (unsigned)code.word[0], kind, call);
        failures++;
        return;
    }
}
void shortRuns() {
    for (uint32_t cacr = 0; cacr < 2; cacr++) {
        twoMachines(cacr);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            c.w(0xc342).w(0x4841).w(0xc34a).w(0xe389); // exg d1,d2; swap d1; exg a1,a2; lsl.l #1,d1
            c.w(0x5281).w(0xc58b).w(0x4882);           // addq.l #1,d1; exg d2,a3; ext.w d2
            c.w(0x4ef8).w(CODE);                       // jmp
            enter(m, CODE);
            m.mix((uint64_t)m.cpu->run(1000));
            for (uint32_t i = 0; i < 400; i++) m.mix((uint64_t)m.cpu->run(1 + i % 7)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("runs of a few clocks: differs (CACR %u)\n", cacr);
        failures++;
        return;
    }
}
// Trace with T0: each jump of a loop takes the exception
void traceT0() {
    twoMachines(0);
    for (Machine& m : machines) {
        Words v = {m, 0x24}, c = {m, CODE}, t = {m, CODE + 0x40};
        v.w(0).w(CODE + 0x40);
        c.w(0x5281).w(0x5282).w(0x60fa); // addq.l #1,d1; addq.l #1,d2; bra
        t.w(0x5283).w(0x4e73);           // addq.l #1,d3; rte
        for (int i = 0; i < 8; i++) {
            enter(m, CODE);
            m.mix((uint64_t)m.cpu->run(500)); // the blocks are made without it
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.sr |= 0x4000;
            m.cpu->setRegisters(g);
            for (int k = 0; k < 8; k++) m.mix((uint64_t)m.cpu->run(20 + 9 * k)), m.seen();
        }
    }
    if (machines[0].hash == machines[1].hash) return;
    printf("trace with T0: differs\n");
    failures++;
}
// Between two runs one word of a loop changes, near where one block goes on in the next, or (n & 2) behind a DBcc. That
// one reads a long word into the place of the next ones in the instruction cache when its count ends: before, the condition
// is true, and with the cache on the old word is still in use
void changedWords() {
    for (uint32_t n = 0; n < 2 * 2 * 32; n++) {
        const bool dbeq = (n & 2) != 0;
        const uint32_t changed = 2 * (n >> 2) + (dbeq ? 8 : 0), away = 0x100 + (changed & ~15u) + (n & 12);
        twoMachines(n & 1);
        for (Machine& m : machines) {
            for (int i = 0; i < 30; i++) {
                Words c = {m, CODE};
                if (dbeq) c.w(0x7000).w(0x4a86).w(0x57c8).w(away - 6);   // moveq #0,d0; tst.l d6; dbeq d0
                for (uint32_t k = 0; k < 36; k++) c.w(0x5281 + (k & 3)); // addq.l #1,d1 to d4
                c.w(0x4ef8).w(CODE);
                enter(m, CODE);
                m.mix((uint64_t)m.cpu->run(900 + 3 * i));
                m.store(CODE + changed, 2, 0x5285);
                if (dbeq) {
                    enter(m, CODE);
                    m68k::Registers g;
                    m.cpu->getRegisters(g);
                    g.d[6] = 1;
                    m.cpu->setRegisters(g);
                }
                for (int k = 0; k < 4; k++) m.mix((uint64_t)m.cpu->run(60 + 11 * k)), m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a word that changes between two runs: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A block goes on in the next one, and they share a long word. The first pass behind the first block, not in blocks yet,
// writes its last instruction and jumps back: the next block is made with the new word, and is noted as the one behind the
// first. Then the word is as before: the first block is right again, the next one is not
void sharedWord() {
    for (uint32_t n = 0; n < 2 * 2 * 24; n++) {
        const uint32_t start = CODE + (n & 2), next = start + 2 * (4 + (n >> 2));
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words jump = {m, CODE - 8}, c = {m, start};
            jump.w(0x4ef8).w(start); // jmp
            m.cpu->setCycles(1000);
            while (c.p < next) c.w(0x5281); // addq.l #1,d1
            c.w(0x3080).w(0x5282);          // move.w d0,(a0); addq.l #1,d2
            c.w(0x4ef8).w(next);            // jmp
            for (int i = 0; i < 6; i++) {
                for (int k = 0; k < 2; k++) { // the first time only the first instructions
                    clearInstructionCache(m);
                    enter(m, CODE - 8);
                    m68k::Registers g;
                    m.cpu->getRegisters(g);
                    g.d[0] = 0x5283;
                    g.a[0] = next - 2;
                    m.cpu->setRegisters(g);
                    m.mix((uint64_t)m.cpu->run(k ? 400 + 7 * i : 20));
                    m.seen();
                    m.store(next - 2, 2, 0x5281);
                }
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a long word that two blocks share: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// Rows of instructions that go through the core, with nothing in between. Meanwhile it takes lines of the instruction cache
// from a routine whose block was right before, or writes into that routine
void coreAlone() {
    for (uint32_t n = 0; n < 4 * 3 * 2 * 16; n++) {
        static const uint32_t kOn[] = {0, 1, 0x101, 0x3111};
        const uint32_t what = (n >> 2) % 3, place = n / 24;
        const uint32_t row = 24 + 6 * place,
                       routine = CODE + 0x800 + (row & ~3u); // in the lines of the middle of the row
        const bool writes = (n / 12) % 2 != 0;
        twoMachines(kOn[n & 3]);
        for (Machine& m : machines) {
            Words c = {m, CODE}, r = {m, routine};
            for (uint32_t i = 0; i < row; i++) {
                if (writes && i == row / 2) c.w(0xb950); // eor.w d4,(a0)
                if (what == 0) c.w(0xc501);              // abcd d1,d2
                else if (what == 1)
                    c.w(0xd78a); // addx.l -(a2),-(a3)
                else
                    c.w(i % 6 ? 0xd592 : 0x5285); // add.l d2,(a2), and here and there addq.l #1,d5
            }
            c.w(0x4e90).w(0x4e90);                        // jsr (a0), twice: then it is all in the cache
            c.w(0x45f9).w(5).w(0x8000).w(0x4ef8).w(CODE); // lea $58000,a2; jmp
            for (uint32_t i = 0; i < 1 + place % 4; i++) r.w(0x5280 | (i & 1)); // addq.l #1,d0 or d1
            r.w(0x4e75);
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.d[4] = 6; // d0 and d6
            g.a[0] = routine;
            g.a[2] = 0x58000;
            g.a[3] = DATA + 0x8000;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(i % 3 ? 90 * i : 3 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("the core goes on alone: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// The same in loops with other instructions, which end after some turns; behind each the routine is called. run() ends
// anywhere in them, also by endRun(), and a callback leaves it
void coreLoops() {
    static const uint32_t kOn[] = {0, 1, 0x101, 0x3111}, kTurns[] = {2, 9, 300};
    static const uint32_t kRow[] = {1, 2, 3, 5, 9, 15, 16, 17, 24, 33}, kOthers[] = {0, 1, 2, 7};
    for (uint32_t n = 0; n < 4 * 6 * 10 * 4 * 3; n++) {
        const uint32_t cacr = kOn[n & 3], what = (n >> 2) % 6, row = kRow[n / 24 % 10], others = kOthers[n / 240 % 4];
        twoMachines(cacr);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            c.w(0x3e3c).w(kTurns[n / 960]); // move.w #,d7
            const uint32_t top = c.p;
            for (uint32_t i = 0; i < row; i++) {
                if (what == 1 && i % 2 == 0) c.w(0xd592); // add.l d2,(a2)
                else if (what == 2)
                    c.w(0xd592);
                else if (what == 3 && i % 3 == 0)
                    c.w(0x5285); // addq.l #1,d5
                else
                    c.w(0xc501); // abcd d1,d2
            }
            if (what == 4) c.w(0x0846).w(3).w(0x4e7b).w(0x6002); // bchg #3,d6; movec d6,cacr
            const uint32_t behind = c.p + 4;
            if (what == 5) c.w(0xead4).w(0x0381).w(0x5280); // bfchg (a4){14:1}: addq.l #1,d0 or d2
            for (uint32_t i = 0; i < others; i++) c.w(i == 6 ? 0x2012 : i & 1 ? 0xd680 : 0x5280); // move.l (a2),d0; ...
            if (n % 7) {
                c.w(0x51cf); // dbf d7
                c.w((top - c.p) & 0xffff);
            } else { // dbf d7 over a bra behind the loop; abcd d1,d2; bra
                c.w(0x51cf).w(4).w(0x6006).w(0xc501).w(0x6000);
                c.w((top - c.p) & 0xffff);
            }
            // in the line of the words that DBF reads at its end, or anywhere
            const uint32_t routine = CODE + 0x800 + ((n & 4 ? c.p + 2 : n * 14) & 0xfc);
            Words r = {m, routine};
            c.w(0x4e90).w(0x4e90).w(0xb950).w(0xc54b); // jsr (a0), twice; eor.w d4,(a0); exg a2,a3
            c.w(0x4ef8).w(CODE & 0xffff);
            r.w(0x5280).w(0x4e75); // addq.l #1,d0 (or d6); rts
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.d[4] = 6;
            g.d[6] = cacr;
            g.a[0] = routine;
            g.a[2] = 0x58000;
            g.a[3] = DATA + 0x8000;
            g.a[4] = behind;
            m.cpu->setRegisters(g);
            m.onceAt = CODE;
            m.onceTo = routine;
            for (volatile uint32_t i = 0; i < 40; i = i + 1) {
                m.once = i % 8 == 6 ? 6 : i % 8 == 3 ? 4 : 0; // longjmp(); endRun()
                m.skip = i / 8;
                if (setjmp(m.out) == 0) m.mix((uint64_t)m.cpu->run(i % 5 ? 40 + 9 * i : i % 10 ? 4000 : 14000));
                m.once = 0;
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("loops for the core: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A row for the core ends in JMP (A0), which goes to the row a few times, then to the last word that there is
void coreJumpsAway() {
    for (uint32_t n = 0; n < 16; n++) {
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t i = 0; i < 1 + n / 4; i++) c.w(0xc501);       // abcd d1,d2
            c.w(0x2059).w(n & 2 ? 0x4e71 : 0xc501).w(0xc501).w(0x4ed0); // movea.l (a1)+,a0; ...; jmp (a0)
            for (uint32_t i = 0; i < 64; i++) m.store(DATA + 4 * i, 4, i < 40 ? CODE : 0xfffffffe);
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[1] = DATA;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 20; i++) m.mix((uint64_t)m.cpu->run(n & 2 ? 3000 : 100 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a jump from a row for the core to the end of the memory: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// In a warm row for the core, whose instructions call the Bus: endRun(), an interrupt, longjmp(), or a fast page less, in
// each of the calls. What follows are instructions that blocks do, the first one with an operand in that page
void coreEnds() {
    for (uint32_t n = 0; n < 2 * 4 * 5 * 12; n++) {
        const uint32_t what = n / 2 % 4, row = 2 + n / 8 % 5, call = n / 40;
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t i = 0; i < row; i++) c.w(0xead2).w(0x0381); // bfchg (a2){14:1}
            c.w(0x2813);                                              // move.l (a3),d4
            for (uint32_t i = 0; i < 6; i++) c.w(0x5280 | (i & 3)); // addq.l #1,d0 to d3
            c.w(0x6000);
            c.w((CODE - c.p) & 0xffff);
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[2] = 0x50000;
            g.a[3] = 0x90000;
            m.cpu->setRegisters(g);
            m.onceAt = CODE;
            m.onceTo = c.p;
            for (volatile uint32_t i = 0; i < 6; i = i + 1) {
                m.mix((uint64_t)m.cpu->run(3000)); // the block is made, and in the instruction cache
                m.once = what == 0 ? 8 : what == 1 ? 9 : what == 2 ? 6 : 10;
                m.skip = call + i;
                if (setjmp(m.out) == 0) m.mix((uint64_t)m.cpu->run(3000));
                m.once = 0;
                m.map(9, true, true);
                m.seen();
                if (what == 1) m.cpu->setIPL(0), enter(m, CODE), m.cpu->setRegisters(g); // (from the handler)
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("an event in a row for the core: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A row for the core changes the word behind it and changes it back: the pipeline can have the word from between, which
// neither the memory nor the block has
void coreWritesTwice() {
    for (uint32_t n = 0; n < 2 * 2 * 4 * 6; n++) {
        const uint32_t before = n / 2 % 2, writes = 1 + n / 4 % 4, word = n / 16;
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t i = 0; i < 1 + before; i++) c.w(0xc501); // abcd d1,d2
            for (uint32_t i = 0; i < writes; i++) c.w(0xead4).w(0x0381); // bfchg (a4){14:1}
            const uint32_t behind = c.p + 2 * word;
            for (uint32_t i = 0; i < 8; i++) c.w(0x5280); // addq.l #1,d0, or d2 for a while
            c.w(0x6000);
            c.w((CODE - c.p) & 0xffff);
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[4] = behind;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 40; i++) m.mix((uint64_t)m.cpu->run(i % 4 ? 700 + i : 60 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a row for the core that writes behind itself: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A row for the core ends in an exception. Its handler takes the place of a routine in the instruction cache
void coreTraps() {
    for (uint32_t n = 0; n < 4 * 4 * 2; n++) {
        const uint32_t row = n / 4 % 4, routine = CODE + 0x840, handler = n / 16 ? CODE + 0x940 : routine + 0x20;
        twoMachines(n & 3 ? 1 : 0x101);
        for (Machine& m : machines) {
            Words c = {m, CODE + 2 * (n & 3)}, r = {m, routine}, h = {m, handler};
            const uint32_t top = c.p;
            c.w(0x2e4e).w(0x4e90).w(0x4e90);                // movea.l a6,sp; jsr (a0), twice: then it is in the cache
            for (uint32_t i = 0; i < row; i++) c.w(0xc501); // abcd d1,d2
            c.w(0x4c52).w(0x0000);                          // divu.l (a2),d0: by zero (by a register it is no row)
            const uint32_t behind = c.p;
            c.w(0x6000);
            c.w((top - c.p) & 0xffff);
            r.w(0x5280).w(0x4e75); // addq.l #1,d0; rts
            h.w(0x4ed5);           // jmp (a5)
            m.store(4 * 5, 4, handler);
            m.store(DATA, 4, 0);
            enter(m, top);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[0] = routine;
            g.a[2] = DATA;
            g.a[5] = behind;
            g.a[6] = SSP;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 30; i++) m.mix((uint64_t)m.cpu->run(i % 3 ? 900 + i : 70 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("an exception in a row for the core: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A row for the core ends with a MOVE to SR that sets a trace bit: the instructions behind it, which the block executes
// itself, are traced from the next one on. T0 traces only the changes of the flow
void coreSetsTrace() {
    for (uint32_t n = 0; n < 2 * 2 * 4 * 3; n++) {
        const uint32_t row = n / 4 % 4;
        static const int kSlice[] = {1000, 100, 7};
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE}, h = {m, CODE + 0x800};
            auto some = [&c] { c.w(0x2490).w(0xd680).w(0x2010).w(0x5283); }; // move.l (a0),(a2); add; move.l (a0),d0; addq
            some();
            for (uint32_t i = 0; i < row; i++) c.w(0xc501); // abcd d1,d2
            c.w(0x46fc).w(n & 2 ? 0x6700 : 0xa700);         // move #,sr: T0 or T1
            some();
            c.w(0x46fc).w(0x2700).w(0xc501);
            some();
            c.w(0x6000);
            c.w((CODE - c.p) & 0xffff);
            m.store(4 * 9, 4, h.p);
            h.w(0x5287).w(0xdc83).w(0x4e73); // addq.l #1,d7; add.l d3,d6; rte
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[0] = DATA;
            g.a[2] = DATA + 0x100;
            g.d[7] = 0;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(kSlice[n / 16] + (int)(i % 5))), m.seen();
            m.cpu->getRegisters(g);
            need("the trace bit traces", n >= 32 || g.d[7] != 0);
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a row for the core that sets a trace bit: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// A row for the core that ends its block, with a jump: behind the last instruction the block has nothing. What is there is
// memory that was never written, 0xa5 (fresh()): the jump goes to the place that this would mean, and finds there the words
// that the block would seem to have
void coreEndsBlock() {
    for (uint32_t n = 0; n < 2 * 8; n++) {
        const uint32_t row = 1 + n / 2;
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE}, h = {m, CODE + 0x800};
            const uint32_t target = CODE + 2 * 0xa5;
            for (uint32_t i = 0; i < row; i++) c.w(0xc501); // abcd d1,d2
            c.w(0x4ef0).w(0x0160).w(0x0020);                // jmp ($20.w,a0), with the full extension word
            for (uint32_t i = 0; i < 8; i++) m.store(target + 2 * i, 2, 0xa5a5); // line A
            m.store(4 * 10, 4, h.p);
            h.w(0x2e4e).w(0x4ed5); // movea.l a6,sp; jmp (a5)
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[0] = target - 0x20;
            g.a[5] = CODE;
            g.a[6] = SSP;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 20; i++) m.mix((uint64_t)m.cpu->run(700 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a row for the core at the end of a block: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// In a row for the core only an instruction of the FPU fetches from the Bus, before its last access to the FPU: a long word
// that takes the place of a routine in the instruction cache
void coreFloating() {
    for (uint32_t n = 0; n < 4 * 4; n++) {
        const uint32_t row = 1 + n / 4, line = CODE + 0x40, routine = line + 0x800;
        twoMachines(n & 1 ? 1 : 0x101);
        for (Machine& m : machines) {
            m.fpu->setTiming((n & 2) != 0);
            const uint32_t top = line - 8 - 2 * row;
            Words c = {m, top}, r = {m, routine};
            c.w(0x4e90).w(0x4e90);                          // jsr (a0), twice: then it is all in the cache
            for (uint32_t i = 0; i < row; i++) c.w(0xc501); // abcd d1,d2
            c.w(0xf200).w(0x0080);                          // fmove.x fp0,fp1: fetches the first long word of the line
            c.w(0x4e90).w(0x6000);                          // jsr (a0); bra
            c.w((top - c.p) & 0xffff);
            r.w(0x5280).w(0x4e75); // addq.l #1,d0; rts
            enter(m, top);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[0] = routine;
            m.cpu->setRegisters(g);
            for (uint32_t i = 0; i < 30; i++) m.mix((uint64_t)m.cpu->run(i % 3 ? 900 + i : 70 + i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("an FPU instruction in a row for the core: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// Before a row for the core a long word that the pipeline holds is lost from the instruction cache: it does not come back
void coreLostLongs() {
    for (uint32_t n = 0; n < 8 * 4 * 8; n++) {
        const uint32_t place = n % 8, row = 1 + n / 8 % 4, lost = n / 32;
        twoMachines(1);
        for (Machine& m : machines) {
            const uint32_t at = CODE + 2 * place;
            Words c = {m, at};
            for (uint32_t i = 0; i < row; i++) c.w(0xc501);         // abcd d1,d2
            for (uint32_t i = 0; i < 4; i++) c.w(0x5280 | (i & 1)); // addq.l #1,d0 or d1
            c.w(0x6000);
            c.w((at - c.p) & 0xffff);
            enter(m, at);
            for (uint32_t i = 0; i < 40; i++) {
                m.mix((uint64_t)m.cpu->run(500));
                for (uint32_t k = 0; m.cpu->pc() != at && k < 20; k++) m.mix((uint64_t)m.cpu->run(1));
                for (uint32_t k = 0; k < i % 10; k++) m.mix((uint64_t)m.cpu->run(1));
                m.loseLong(lost);
                m.mix((uint64_t)m.cpu->run(8 + i % 23));
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a lost long word before a row for the core: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// ADDX and SUBX of registers: all pairs of bytes, and the edges of words and long words, with X and Z set and clear, and
// what is in the rest of the registers. MOVE from CCR behind each shows the flags, and Z stays as it was with a result of 0
void extendedOperands() {
    static const uint32_t kEdge[] = {0,      1,      0x7f,       0x80,       0xff,       0x7ffe,     0x7fff,     0x8000,
                                     0x8001, 0xfffe, 0xffff,     0x10000,    0x7ffffffe, 0x7fffffff, 0x80000000, 0x80000001,
                                     0xffff0000, 0xfffffffe, 0xffffffff, 0x12345678};
    const uint32_t edges = sizeof kEdge / sizeof *kEdge;
    for (uint32_t kind = 0; kind < 2 * 3 * 2; kind++) {
        const uint32_t size = kind % 3, base = kind / 3 % 2 ? 0x9000 : 0xd000, same = kind / 6;
        const uint32_t count = same ? edges : size ? edges * edges : 0x10000;
        twoMachines(1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t x = 0; x < 4; x++) {
                c.w(0x2401).w(0x44fc).w((x & 1) << 4 | (x & 2) << 1);     // move.l d1,d2; move #,ccr
                c.w(base | 0x500 | size << 6 | (same ? 2 : 0));           // addx or subx d0,d2, or d2,d2
                c.w(0x42c3 + x);                                          // move ccr,d3 to d6
                c.w(0x2042 + (x << 9));                                   // movea.l d2,a0 to a3
            }
            c.w(0x60fe); // bra to itself
            for (uint32_t i = 0; i < count; i++) {
                enter(m, CODE);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.d[0] = same ? 0 : size ? kEdge[i / edges] : 0xa5c3e700 | i >> 8;
                g.d[1] = same ? kEdge[i] : size ? kEdge[i % edges] : 0x5a3c1800 | (i & 255);
                m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(160));
                m.cpu->getRegisters(g);
                if (i % 97 == 0) need("all ADDX and SUBX have run", g.pc == c.p - 2);
                m.mixAll(g.d, sizeof g.d);
                m.mixAll(g.a, sizeof g.a);
                m.mix(g.pc);
            }
            m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("operands of ADDX and SUBX: differs (kind %u)\n", kind);
        failures++;
        return;
    }
}
// The bit field instructions on a data register: all offsets and widths, in the instruction and in registers (there also
// offsets that are negative or above 31, and widths above 32). Each result goes to memory, with the flags
void fieldOperands() {
    static const uint32_t kValue[][2] = {{0, 0xffffffff},          {0xffffffff, 0},          {0x80000001, 0x7ffffffe},
                                         {0x00010000, 0x55555555}, {0x9c3a5f07, 0xe1d2c3b4}, {0x00ffff00, 0x00000001}};
    // The offset and the width in the instruction. One program has all widths
    for (uint32_t n = 0; n < 8 * 32; n++) {
        const uint32_t kind = n / 32, offset = n % 32;
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            c.w(0x2448); // movea.l a0,a2
            for (uint32_t width = 0; width < 32; width++) {
                c.w(0x2400).w(0x2601).w(0x44fc).w(width & 1 ? 0x1f : 0); // move.l d0,d2; d1,d3; move #,ccr
                c.w(0xe8c2 | kind << 8).w(0x3000 | offset << 6 | width); // bf... d2{offset:width}, with d3
                c.w(0x42da).w(0x24c2).w(0x24c3);                         // move ccr,(a2)+; move.l d2,(a2)+; d3,(a2)+
            }
            const uint32_t end = c.p;
            c.w(0x60fe); // bra to itself
            for (uint32_t i = 0; i < 2 * 6; i++) {
                enter(m, CODE);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.d[0] = kValue[i % 6][0];
                g.d[1] = kValue[i % 6][1];
                g.a[0] = DATA;
                m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(4000));
                m.cpu->getRegisters(g);
                need("all bit fields have run", g.pc == end);
                m.mixAll(m.ram + DATA, 32 * 10);
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("bit fields of Dn: differs (kind %u, offset %u)\n", kind, offset);
        failures++;
        return;
    }
    // In registers: the offset (1), the width (2) or both. d2 and d3 are the operands. Then one register for several of them:
    // BFFFO d2{d3:d3},d3 and each instruction as d3{d3:d3},d3
    static const uint32_t kMore[] = {32, 33, 63, 0xffffffff, 0xfffffff9, 0xffffffe0, 0x7fffffff, 0x80000000, 0x80000005};
    for (uint32_t n = 0; n < 8 * 3 + 1 + 8; n++) {
        const uint32_t shared = n < 24 ? 0 : n == 24 ? 1 : 2, kind = !shared ? n / 3 : shared == 1 ? 5 : n - 25, by = 1 + n % 3;
        twoMachines(n & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            const uint32_t ext = (by & 1 ? 0x800 | 4 << 6 : 7 << 6) | (by & 2 ? 0x20 | 5 : 13) |
                                 (kind & 1 ? (by & 1 ? 0x600 : 0) | (by & 2 ? 0x18 : 0) : 0); // bits that do not count
            c.w(0x44fc).w(kind & 1 ? 0 : 0x1f);
            if (!shared) c.w(0xe8c2 | kind << 8).w(0x3000 | ext); // bf... d2{d4 or 7:d5 or 13}, with d3
            else c.w((0xe8c1 + shared) | kind << 8).w(0x3000 | 0x820 | 3 << 6 | 3);
            c.w(0x42c6); // move ccr,d6
            const uint32_t end = c.p;
            c.w(0x60fe);
            for (uint32_t i = 0; i < 41 * 41 * 2; i++) {
                const uint32_t offset = i % 41, width = i / 41 % 41;
                enter(m, CODE);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.d[2] = kValue[(i + i / 41) % 6][0];
                g.d[3] = !shared ? kValue[(i + i / 41) % 6][1] : offset < 32 ? offset : kMore[offset - 32];
                if (shared == 2) g.d[3] ^= kValue[width % 6][1] & 0xffffff00;
                g.d[4] = offset < 32 ? offset : kMore[offset - 32];
                g.d[5] = width < 32 ? width : kMore[width - 32];
                m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(60));
                m.cpu->getRegisters(g);
                if (i % 97 == 0) need("the bit field with registers has run", g.pc == end);
                m.mixAll(g.d, sizeof g.d);
            }
            m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("bit fields of Dn with registers: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// MULU.L, MULS.L, DIVU.L, DIVS.L, DIVUL.L, DIVSL.L with operands at the edges: overflow, division by 0, results of 64 bits.
// The operand is a register, one of the registers of the result, a constant or in memory
void longOperands() {
    static const uint32_t kEdge[] = {0,          1,          2,          3,          7,          0x7fff,     0x8000,
                                     0xffff,     0x10000,    0x10001,    0x12345678, 0x40000000, 0x7fffffff, 0x80000000,
                                     0x80000001, 0xc0000000, 0xffff0000, 0xfffffffd, 0xfffffffe, 0xffffffff};
    const uint32_t edges = sizeof kEdge / sizeof *kEdge;
    static const uint32_t kOn[] = {0, 1, 0x101, 0x3111};
    // The registers of the extension word: Dl or Dq, Dh or Dr; the operand is d2
    static const uint32_t kPair[][2] = {{0, 1}, {0, 0}, {2, 1}, {0, 2}, {2, 2}};
    for (uint32_t n = 0; n < 2 * 4 * 5 * 6; n++) {
        const uint32_t divide = n % 2, type = n / 2 % 4, pair = n / 8 % 5, from = n / 40;
        twoMachines(kOn[n % 7 % 4]);
        for (Machine& m : machines) {
            // d2, (a2), (a2)+, -(a2), 4(a2), a constant: a program for each one
            static const uint32_t kMode[] = {2, 0x12, 0x1a, 0x22, 0x2a, 0x3c};
            const uint32_t handler = CODE + 0x3000;
            m.store(4 * 5, 4, handler); // division by 0
            Words h = {m, handler};
            h.w(0x5287).w(0x4e73); // addq.l #1,d7; rte
            for (uint32_t i = 0; i < edges; i++) {
                Words c = {m, CODE + 0x40 * i};
                c.w(0x44fc).w(i & 1 ? 0x1f : 0); // move #,ccr
                const uint32_t unused = i % 3 == 1 ? 0x83f8 : 0; // bits that do not count
                c.w(0x4c00 | divide << 6 | kMode[from]).w(kPair[pair][0] << 12 | type << 10 | kPair[pair][1] | unused);
                if (from == 4) c.w(4);
                if (from == 5) c.w(kEdge[i] >> 16).w(kEdge[i] & 0xffff);
                c.w(0x42c6).w(0x60fe); // move ccr,d6; bra to itself
                m.store(DATA + 0x100 + 4 * i, 4, kEdge[i]);
            }
            for (uint32_t i = 0; i < edges * edges * edges; i++) {
                const uint32_t by = i % edges, low = i / edges % edges, high = i / edges / edges;
                if (!(type & 1) && high % 5) continue; // (it counts only for 64 bits)
                enter(m, CODE + 0x40 * by);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.d[0] = kEdge[low];
                g.d[1] = kEdge[high];
                g.d[2] = kEdge[by];
                g.a[2] = DATA + 0x100 + 4 * by + (from == 3 ? 4 : 0) - (from == 4 ? 4 : 0);
                m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(200 + (by == 0 ? 100 : 0)));
                m.cpu->getRegisters(g);
                m.mixAll(g.d, sizeof g.d);
                m.mixAll(g.a, sizeof g.a);
                if (i % 31 == 0) m.seen();
            }
            m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("multiplication and division of long words: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// MULx.L of an operand in a page that is not fast, then in one that is, and back: rows of them, in one block all the time
void longsFromTheBus() {
    static const uint32_t kOn[] = {0, 1, 0x101, 0x3111};
    for (uint32_t n = 0; n < 4 * 6 * 2; n++) {
        const uint32_t row = 1 + n / 4 % 6;
        twoMachines(kOn[n % 4]);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t i = 0; i < row; i++) c.w(0x4c10 | (n / 24 ? 8 : 0)).w(0x1c02); // muls.l (a0) or (a0)+,d2:d1
            c.w(0xd681).w(0x4c03).w(0x1802);                                            // add.l d1,d3; muls.l d3,d1
            c.w(0x60fe);
            const uint32_t end = c.p - 2;
            for (uint32_t i = 0; i < 40; i++) {
                enter(m, CODE);
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.a[0] = (i / 10 % 2 ? 0x50000 : DATA) + 0x100 + (i % 10 == 7 ? 2 : 0);
                g.d[1] = 0x12345 + i;
                m.cpu->setRegisters(g);
                for (int k = 0; k < 3; k++) m.mix((uint64_t)m.cpu->run(100 + 61 * k + i)), m.seen();
                m.mix((uint64_t)m.cpu->run(2000));
                m.cpu->getRegisters(g);
                need("all multiplications have run", g.pc == end);
                m.seen();
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("MULx.L from the Bus: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// ADDX and SUBX between other instructions, at each place in the long words, left after each clock: with the tail of a write
// before them, an access of the Bus with an interrupt or a bus error behind them. The same with bit fields of a register,
// MULx.L and DIVx.L
void extendedTimes() {
    static const uint32_t kOn[] = {0, 1, 0x101, 0x3111};
    static const uint32_t kBefore[] = {0x4e71, 0x2481, 0x2612, 0xe58b, 0x2281}; // nop; move.l d1,(a2); (a2),d3; lsl; d1,(a1)
    for (uint32_t n = 0; n < 4 * 2 * 5 * 24 * 3; n++) {
        const uint32_t place = n / 4 % 2, before = kBefore[n / 8 % 5], op = n / 40 % 24, what = n / 960;
        twoMachines(kOn[n & 3]);
        for (Machine& m : machines) {
            const uint32_t at = CODE + 2 * place;
            Words c = {m, at};
            c.w(before);
            if (op < 6) c.w((op & 1 ? 0x9500 : 0xd500) | (op / 2) << 6);              // addx, subx d0,d2
            else if (op == 23) c.w(0x4c2a).w(0x2800).w(4); // muls.l 4(a2),d2
            else if (op == 22) c.w(0x4c22).w(0x2800);      // muls.l -(a2),d2
            else if (op >= 18) c.w(0x4c3c | (op & 1) << 6).w(op & 2 ? 0x2c04 : 0x2004).w(0).w(77); // mul, div #77,d2 or d4:d2
            else if (op >= 14) c.w(0x4c00 | (op & 1) << 6 | (op & 2 ? 0x12 : 0)).w(0x2800);        // d0 or (a2),d2
            else c.w(0xe8c2 | (op - 6) << 8).w(0x0000 | (op & 1 ? 0x800 : 5 << 6) | 9); // bf... d2{d0 or 5:9}, with d0
            c.w(0xd980 | (op & 1)).w(0x4a51);                          // addx.l d0 or d1,d4; tst.w (a1): from the Bus
            c.w(0x9581).w(0x51cf);                                   // subx.l d1,d2; dbf d7
            c.w((at - c.p) & 0xffff).w(0x6000);
            c.w((at - c.p) & 0xffff);
            for (uint32_t v = 2; v < 32; v++) m.store(4 * v, 4, CODE + 0x400);
            Words h = {m, CODE + 0x400};
            h.w(0x40c5).w(0x2e4e).w(0x46fc).w(0x2700).w(0x4ed5); // move sr,d5; movea.l a6,sp; move #$2700,sr; jmp (a5)
            enter(m, at);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.d[0] = 0x80ff7fff;
            g.d[1] = 0x7f0080ff;
            g.d[7] = 5;
            g.a[1] = 0x50000;
            g.a[2] = DATA;
            g.a[5] = at;
            g.a[6] = SSP;
            m.cpu->setRegisters(g);
            m.onceAt = CODE;
            m.onceTo = CODE + 0x100;
            for (uint32_t i = 0; i < 200; i++) {
                if (what == 1 && i % 16 == 15) m.once = 9, m.skip = i / 16 % 4;
                if (what == 2) m.badPage = i % 16 == 15 ? 0x50000 : 0xffffffff;
                m.mix((uint64_t)m.cpu->run(1 + i % 37));
                m.seen();
                m.cpu->setIPL(0);
            }
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("ADDX and SUBX among others: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// TRAP to a handler in a page that nothing else reads, from supervisor and user mode
void trapFar() {
    for (uint32_t n = 0; n < 16; n++) {
        twoMachines(n & 1 ? 0x0101 : 0);
        for (Machine& m : machines) {
            const uint32_t to = 0x70000 + (n & 6);
            Words v = {m, 0x80}, c = {m, CODE}, t = {m, to};
            v.w(to >> 16).w(to & 0xffff);
            c.w(0x5281).w(0x4e40).w(0x60fa); // addq.l #1,d1; trap #0; bra
            t.w(0x5282).w(0x4e73);           // addq.l #1,d2; rte
            enter(m, CODE);
            if (n & 8) {
                m68k::Registers g;
                m.cpu->getRegisters(g);
                g.sr = 0;
                m.cpu->setRegisters(g);
            }
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(50 + 7 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("TRAP to another page: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// Whether one block has all the long words from `from` to `to`: it keeps them in a row in the memory, as numbers
bool inOneBlock(const Machine& m, uint32_t from, uint32_t to) {
    uint32_t want[16];
    size_t k = 0;
    for (uint32_t a = from; a < to; a += 4, k++)
        want[k] = (uint32_t)m.ram[a] << 24 | (uint32_t)m.ram[a + 1] << 16 | (uint32_t)m.ram[a + 2] << 8 | m.ram[a + 3];
    for (size_t i = 0; i + 4 * k <= sizeof memory; i += 4)
        if (!memcmp(memory + i, want, 4 * k)) return true;
    return false;
}
// A loop is one block, wherever run() was when it made the first blocks: a program begins without them, and the first ones
// are for the instructions that come after some time, in the middle of a loop for example. Only the speed depends on it
void oneBlock() {
    for (uint32_t n = 0; n < 2 * 4 * 40; n++) {
        const uint32_t end = n / 2 % 4, loop = CODE + 0x100;
        twoMachines(n & 1);
        Machine& m = machines[0];
        m.cpu->reset(); // the clock begins again
        Words c = {m, loop - 2 * (n / 8)}, l = {m, loop};
        for (uint32_t i = 0; i < n / 8; i++) c.w(0x4e71);                                 // nop
        for (uint32_t i = 0; i < 12; i++) l.w(0x5080 | (i % 6) | (1 + i / 6) << 9);       // addq.l #1 or #2,d0 to d5
        if (end == 0) l.w(0x6000).w(0xffe6);                                              // bra
        if (end == 1) l.w(0x4ef9).w(0).w(loop);                                           // jmp
        if (end == 2) l.w(0x4ef8).w(loop);                                                // jmp with a short address
        if (end == 3) l.w(0x51cf).w(0xffe6).w(0x4e72).w(0x2700);                          // dbf d7; stop
        enter(m, loop - 2 * (n / 8));
        m68k::Registers g;
        m.cpu->getRegisters(g);
        g.d[7] = 0xffff;
        m.cpu->setRegisters(g);
        m.cpu->run(3000);
        if (inOneBlock(m, loop, loop + (end == 1 ? 32 : 28))) continue;
        printf("a loop in more than one block (case %u)\n", n);
        failures++;
        return;
    }
    // But a BRA to other code before it does not make a block longer: what is behind the place where another one begins is
    // not in both
    twoMachines(1);
    Machine& m = machines[0];
    const uint32_t from = CODE + 0x100;
    Words before = {m, CODE + 0xf0}, c = {m, from};
    before.w(0x60fe); // bra to itself
    for (uint32_t i = 0; i < 12; i++) c.w(0x5280 | i % 6);
    c.w(0x6000);
    c.w((CODE + 0xf0 - c.p) & 0xffff);
    for (uint32_t i = 0; i < 8; i++) enter(m, i < 4 ? from + 8 : from), m.cpu->run(300);
    need("the block from the start", inOneBlock(m, from, from + 8));
    need("the block from the middle", inOneBlock(m, from + 8, from + 28));
    need("a BRA back makes no block longer", !inOneBlock(m, from, from + 28));
}
// MOVEM writes over the instructions behind it, and between two calls of run() the PC goes to another place or S changes
void movemOverItself() {
    static const uint16_t kMovem[][2] = {{0x48d0, 0x00ff}, {0x4890, 0x00ff}, {0x48e0, 0xff00}, {0x48a0, 0xff00}};
    for (uint32_t n = 0; n < 4 * 2 * 40; n++) { // .L and .W, to (a0) and -(a0)
        twoMachines(n >> 2 & 1);
        for (Machine& m : machines) {
            for (int turn = 0; turn < 12; turn++) {
                Words c = {m, CODE};
                for (int i = 0; i < 4; i++) c.w(0x5282); // addq.l #1,d2
                c.w(kMovem[n & 3][0]).w(kMovem[n & 3][1]);
                for (int i = 0; i < 20; i++) c.w(0x5282);
                c.w(0x4ef8).w(CODE & 0xffff);
                m68k::Registers g;
                memset(&g, 0, sizeof g);
                for (int i = 0; i < 8; i++) g.d[i] = 0x52805281u + 0x00020002u * (unsigned)i;
                g.d[1] = 0x52835284;
                g.a[0] =
                    turn < 6 ? DATA + 0x100 : CODE + 2 * (n >> 3); // first a block is made, then it is written over
                g.pc = CODE;
                g.sr = turn == 5 ? 0 : 0x2700;
                g.ssp = SSP;
                g.usp = USP;
                for (uint32_t i = 0; i < 2; i++)
                    g.prefetch[i] = (uint16_t)(m.ram[CODE + 2 * i] << 8 | m.ram[CODE + 2 * i + 1]);
                m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(4 + turn));
                m.cpu->getRegisters(g);
                if (turn == 4) g.sr ^= 0x2000, m.cpu->setRegisters(g);
                m.mix((uint64_t)m.cpu->run(100));
                m.seen();
            }
            m.mixAll(m.ram + CODE, 0x200);
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("MOVEM writes over instructions: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// The least memory and much code: all of it is given up from time to time. Also code to the ends of the pages
void fullMemory() {
    const uint32_t first = 0x60000, last = 0xf0000;
    for (int i = 0; i < 2; i++) {
        machines[i].fresh(i ? nullptr : memory, i ? 0 : (size_t)m68k::Cpu::MIN_BLOCK_MEMORY);
        plainMap(machines[i]);
    }
    for (Machine& m : machines) {
        Words c = {m, first};
        for (uint32_t i = 0; c.p < last; i++) {
            c.w(0x5280 | (i & 7));                             // addq.l #1,d0 to d7
            if (i % 12 == 11) c.w(0x4a80).w(0x6702).w(0x4e71); // tst.l d0; beq behind the nop; nop
        }
        c.w(0x4ef9).w(first >> 16).w(first & 0xffff);
        enter(m, first);
        for (int i = 0; i < 200; i++) m.mix((uint64_t)m.cpu->run(100000)), m.note(0, 0, 0, 0);
    }
    if (machines[0].hash == machines[1].hash) return;
    printf("more code than the memory has room for: differs\n");
    failures++;
}
// DBcc to a place near it, with the count run out: the long words that it fetches can be the same
void shortLoops() {
    for (uint32_t n = 0; n < 2 * 2 * 4 * 24; n++) {
        const uint32_t at = CODE + 0x20 + 2 * (n & 1);
        twoMachines(n >> 1 & 1);
        for (Machine& m : machines) {
            static const uint8_t kWaits[] = {0, 1, 3, 252}; // of page 0 (no blocks with so many)
            m68k::BusClass k;
            k.waits.read32 = kWaits[n >> 2 & 3];
            need("setExtension()", m.cpu->setExtension(m.extension, sizeof m.extension));
            need("setBusClass()", m.cpu->setBusClass(1, k));
            need("setPageClass()", m.cpu->setPageClass(0, 1, 1));
            Words c = {m, CODE};
            for (int i = 0; i < 32; i++) c.w(0x5282); // addq.l #1,d2
            c.w(0x4ef8).w(CODE & 0xffff);
            c.p = at - 2;
            c.w(0x7000 | (n & 2)).w(0x51c8).w((2 * (n >> 4) - 24) & 0xffff); // moveq #0 or #2,d0; dbf d0,..
            enter(m, CODE);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(30 + 7 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("DBcc to a place near it: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// TRAP: the frame goes over its own vector, which another page shows too
void trapOverVector() {
    for (uint32_t n = 0; n < 64; n++) {
        twoMachines(n & 1);
        for (Machine& m : machines) {
            const uint32_t vector = 0x80, to = CODE + 0x40;
            Words c = {m, CODE};
            c.w(0x21fc).w(to >> 16).w(to & 0xffff).w(vector);        // move.l #to,$80.w
            c.w(0x2e7c).w(0x0010).w(vector + 2 * (n >> 1 & 15) - 8); // move.l #..,sp: page 16 is page 0 again
            c.w(0x4e40).w(0x4ef8).w(CODE & 0xffff);                  // trap #0; jmp
            Words t = {m, to};
            t.w(0x5283).w(0x4ef8).w(CODE & 0xffff); // addq.l #1,d3; jmp
            m.map(16, true, true);
            enter(m, CODE);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(50 + 7 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("TRAP writes over its vector: differs (case %u)\n", n);
        failures++;
        return;
    }
}
void pushIntoTarget() {
    const uint32_t to = CODE + 0x40;
    for (uint32_t n = 0; n < 2 * 2 * 16; n++) {
        const bool bsr = (n & 1) != 0;
        twoMachines(n >> 1 & 1);
        for (Machine& m : machines) {
            Words c = {m, CODE};
            for (uint32_t a = to; a < to + 12; a += 4) c.w(0x21fc).w(0x5281).w(0x5282).w(a & 0xffff); // move.l #..,a.w
            c.w(0x4ff8).w((to + 2 * (n >> 2) - 8) & 0xffff);                                          // lea ..,sp
            if (bsr) c.w(0x6100), c.w((to - c.p) & 0xffff);
            else
                c.w(0x4eb8).w(to & 0xffff);
            Words t = {m, to};
            for (int i = 0; i < 8; i++) t.w(0x5283);
            t.w(0x4ef8).w(CODE & 0xffff);
            enter(m, CODE);
            for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(50 + 7 * i)), m.seen();
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a push into the words of the subroutine: differs (case %u)\n", n);
        failures++;
        return;
    }
}
// MOVEC from each control register that a block reads, in a loop
void controlRegisters() {
    twoMachines(1);
    m68k::Registers g[2];
    for (int k = 0; k < 2; k++) {
        Machine& m = machines[k];
        Words c = {m, CODE};
        c.w(0x7005).w(0x4e7b).w(0x0001).w(0x7001).w(0x4e7b).w(0x0000); // moveq #5,d0; movec d0,dfc; moveq #1,d0; .. sfc
        c.w(0x4e7a).w(0x2001).w(0x4e7a).w(0x3000).w(0x4e7a).w(0x4002); // movec dfc,d2; sfc,d3; cacr,d4
        c.w(0x4e7a).w(0x5801).w(0x4e7a).w(0x6802).w(0x4e7a).w(0x7800); // vbr,d5; caar,d6; usp,d7
        c.w(0x4ef8).w(CODE & 0xffff);                                  // jmp
        enter(m, CODE);
        for (uint32_t i = 0; i < 60; i++) m.mix((uint64_t)m.cpu->run(50 + 7 * i)), m.seen();
        m.cpu->getRegisters(g[k]);
        need("MOVEC from DFC, SFC and USP", g[k].d[2] == 5 && g[k].d[3] == 1 && g[k].d[7] == USP);
    }
    need("MOVEC from the control registers: the same with the memory", machines[0].hash == machines[1].hash);
}
// Instructions of the FPU that the block fetches from the Bus: a loop 4 bytes larger than the instruction cache, with 16
// groups of 4 FMOVE.X, and of 6 NOP and 2 FSAVE
void floatingLoop() {
    static const uint16_t kGroup[2][8] = {{0xf200, 0x0080, 0xf200, 0x0080, 0xf200, 0x0080, 0xf200, 0x0080},
                                          {0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0xf311, 0xf311}};
    for (int n = 0; n < 8; n++) {
        twoMachines(0x2101);
        uint64_t clocks[2];
        for (int k = 0; k < 2; k++) {
            Machine& m = machines[k];
            m.fpu->setTiming((n & 2) != 0);
            need("setExtension()", m.cpu->setExtension(m.extension, sizeof m.extension));
            m68k::BusClass b;
            b.waits.read8 = b.waits.read16 = b.waits.read32 = b.waits.write8 = b.waits.write16 = b.waits.write32 = (n & 4) != 0;
            b.termination = 1;
            b.portWidth = 32;
            need("setBusClass()", m.cpu->setBusClass(0, b));
            Words c = {m, CODE};
            for (int i = 0; i < 16; i++)
                for (uint32_t v : kGroup[n & 1]) c.w(v);
            c.w(0x51cf).w((CODE - c.p) & 0xffff).w(0x4e72).w(0x2700); // dbf d7; stop #$2700
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.a[1] = DATA;
            g.d[7] = 20;
            m.cpu->setRegisters(g);
            for (int i = 0; i < 100; i++) m.mix((uint64_t)m.cpu->run(1000)), m.seen();
            m.cpu->getRegisters(g);
            clocks[k] = m.fpuAt; // of the last access to the FPU
            need("the loop with FPU instructions ends", g.pc == CODE + 260); // at the STOP
        }
        if (machines[0].hash == machines[1].hash) continue;
        printf("a loop with FPU instructions from the Bus: differs (case %d: the last access at %llu, without the memory %llu)\n",
               n, (unsigned long long)clocks[0], (unsigned long long)clocks[1]);
        failures++;
        return;
    }
}
// An instruction whose answer is a pre-instruction exception, and a handler that is an RTE: it begins again and again
void floatingException() {
    for (uint32_t place = 0; place < 8; place++) {
        for (uint32_t cacr = 0; cacr < 2; cacr++) {
            twoMachines(cacr);
            for (Machine& m : machines) {
                Words v = {m, 4 * 50}, h = {m, 0x610 + 2 * place}, c = {m, CODE + 2 * place};
                v.w(0).w(0x610 + 2 * place); // divide by zero
                h.w(0x4e73);
                c.w(0xf23c).w(0x9000).w(0).w(0x0400);         // fmove.l #$400,fpcr: DZ on
                c.w(0xf23c).w(0x5880).w(1);                   // fmove.b #1,fp1
                c.w(0xf23c).w(0x5800).w(0);                   // fmove.b #0,fp0
                c.w(0xf200).w(0x00a0);                        // fdiv.x fp0,fp1
                c.w(0xf200).w(0x0328).w(0xf200).w(0x0328);    // fsub.x fp0,fp6
                enter(m, CODE + 2 * place);
                for (uint32_t i = 0; i < 80; i++) m.mix((uint64_t)m.cpu->run(1 + 37 * i % 500)), m.seen();
                m68k::Registers g;
                m.cpu->getRegisters(g);
                need("the exception comes again and again", g.pc == 0x610 + 2 * place || g.pc == CODE + 2 * place + 24);
            }
            if (machines[0].hash == machines[1].hash) continue;
            printf("an FPU exception again and again: differs (place %u, CACR %u)\n", place, cacr);
            failures++;
            return;
        }
    }
}
// A loop of blocks jumps to a place of its own for an FMOVE.X, the first time there, so that no block has it. Its long word
// is in the instruction cache, from a jump to its command word, which is MOVE.B D0,D0. The long word behind it takes the
// place of the first one of the loop, the only one in its line. So only the count of the long words tells of the change
void floatingBetween() {
    twoMachines(1);
    for (Machine& m : machines) {
        Words a = {m, CODE}, c = {m, CODE + 16};
        a.w(0x600e);                               // bra.b
        c.w(0x5285).w(0x5286);                     // addq.l #1,d5; d6
        c.w(0x5281).w(0x51c8).w(0xffe8);           // (from the FMOVE) addq.l #1,d1; dbf d0 to the start
        c.w(0x7003).w(0xd3c2).w(0xc543).w(0x4ed1); // moveq #3,d0; adda.l d2,a1; exg d2,d3; jmp (a1)
        for (uint32_t i = 1; i <= 100; i++) {
            Words f = {m, CODE + 256 * i + 252};
            f.w(0xf200).w(0x1000).w(0x4ed2).w(0x4e71); // fmove.x fp4,fp0; jmp (a2)
        }
        enter(m, CODE);
        m68k::Registers g;
        m.cpu->getRegisters(g);
        g.d[0] = 40;
        g.d[2] = 258;
        g.d[3] = 0u - 2;
        g.a[1] = CODE + 252;
        g.a[2] = CODE + 20;
        m.cpu->setRegisters(g);
        for (uint32_t i = 0; i < 100; i++) m.mix((uint64_t)m.cpu->run(80 + i % 50)), m.seen();
        m.cpu->getRegisters(g);
        need("many places with an FMOVE.X", g.a[1] > CODE + 256 * 20 && g.a[1] < CODE + 256 * 100);
    }
    need("FMOVE.X between the blocks of a loop: the same with the memory", machines[0].hash == machines[1].hash);
}
// An interrupt whose frame cannot be written, as the tables of the MMU have no page: the CPU halts, in a unit that is no
// instruction and has no bus cycle that counts. Its time does not depend on the instructions before it: a loop without an
// instruction of the FPU, or with one, left at each of its places
void haltedByInterrupt() {
    int first = -1;
    for (int n = 0; n < 60; n++) {
        uint64_t end[3];
        for (int k = 0; k < 3; k++) { // with the memory, without it, and with step()
            Machine& m = machines[k != 0];
            m.fresh(k ? nullptr : memory, k ? 0 : sizeof memory);
            plainMap(m);
            Words c = {m, CODE};
            c.w(0x5281).w(0x5282);                                         // addq.l #1,d1; d2
            c.w(n & 1 ? 0xf200 : 0x5283).w(n & 1 ? 0x0080 : 0x5284);       // fmove.x fp0,fp1, or two addq
            c.w(0x5285).w(0x5286).w(0x5287).w(0x6000);
            c.w((CODE - c.p) & 0xffff); // three addq; bra
            enter(m, CODE);
            m68k::Registers g;
            m.cpu->getRegisters(g);
            g.sr = 0x2000;
            m.cpu->setRegisters(g);
            const uint64_t until = m.cpu->cycles() + 3000 + (uint64_t)n;
            if (k < 2) (void)m.cpu->run(3000 + n);
            while (k == 2 && m.cpu->cycles() < until) (void)m.cpu->step();
            m68k::MmuRegisters u;
            m.cpu->getMmuRegisters(u);
            u.crp = (uint64_t)0x7fff0002 << 32 | 0xff000; // 256 descriptors that are 0
            u.tc = 0x80f08900;
            need("setMmuRegisters()", m.cpu->setMmuRegisters(u));
            m.cpu->setIPL(3);
            const uint64_t before = m.cpu->cycles();
            (void)(k == 2 ? m.cpu->step() : (int)m.cpu->run(1));
            end[k] = m.cpu->cycles();
            need("the interrupt halts the CPU", m.cpu->halted());
            const int clocks = (int)(end[k] - before);
            if (first < 0) first = clocks;
            if (clocks == first && end[k] == end[0]) continue;
            printf("an interrupt that halts the CPU: %d clocks, not %d (case %d, way %d)\n", clocks, first, n, k);
            failures++;
            return;
        }
    }
}
void interface() {
    Machine& m = machines[0];
    m.fresh(nullptr, 0);
    const size_t least = m68k::Cpu::MIN_BLOCK_MEMORY;
    need("setBlockMemory() with too little", !m.cpu->setBlockMemory(memory, least - 1));
    need("setBlockMemory() with the least", m.cpu->setBlockMemory(memory + 1, least));
    need("setBlockMemory() with nothing", m.cpu->setBlockMemory(nullptr, 0));
    // Set on another model, and kept through setModel()
    m.cpu.reset(new m68k::Cpu(&m));
    need("setBlockMemory() on a 68000", m.cpu->setBlockMemory(memory, sizeof memory));
    memset(memory + 4096, 0x5a, 4096);
    (void)m.cpu->run(100);
    need("a 68000 leaves the memory alone", memory[4096] == 0x5a && memory[8191] == 0x5a);
    // The 68030 uses it then, through setModel() there and back, and it stays inside
    static unsigned char small[m68k::Cpu::MIN_BLOCK_MEMORY + 2];
    small[0] = small[sizeof small - 1] = 0x5a;
    need("setBlockMemory() on a 68000", m.cpu->setBlockMemory(small + 1, sizeof small - 2));
    plainMap(m);
    Words c = {m, CODE};
    c.w(0x5280).w(0x5281).w(0x60fa); // addq.l #1,d0; addq.l #1,d1; bra *-4
    for (int i = 0; i < 2; i++) {
        need("setModel() to the 68030", m.cpu->setModel(m68k::Model::M68030));
        enter(m, CODE);
        (void)m.cpu->run(10000);
        m68k::Registers g;
        m.cpu->getRegisters(g);
        need("a loop with the least memory", g.d[0] > 500 && g.d[0] - g.d[1] <= 1);
        size_t used = 0;
        for (size_t k = 1; k <= 4096; k++) used += small[k] != 0;
        need("the 68030 uses the memory", used > 0);
        need("nothing beside the memory", small[0] == 0x5a && small[sizeof small - 1] == 0x5a);
        need("setModel() to the 68000", m.cpu->setModel(m68k::Model::M68000));
    }
}

} // namespace

int main(int argc, char** argv) {
    const uint64_t count = argc > 1 ? strtoull(argv[1], nullptr, 10) : 300;
    const uint64_t first = argc > 2 ? strtoull(argv[2], nullptr, 10) : 0;
    const uint32_t most = argc > 3 ? (uint32_t)strtoul(argv[3], nullptr, 10) : 0;
    if (argc <= 1)
        interface(), longRun(), lostLongs(), firstTrap(), steps(), stepsAndClock(), oddPc(), everyOpcode(),
            badWordBehind(), badEntry(), jumps(), splitMemory(), shortRuns(), traceT0(), changedWords(), sharedWord(),
            trapFar(), movemOverItself(), fullMemory(), shortLoops(), trapOverVector(), pushIntoTarget(), operands(),
            controlRegisters(), floatingLoop(), floatingException(), floatingBetween(), haltedByInterrupt(),
            leaveCall(), coreAlone(), coreLoops(), coreJumpsAway(), coreEnds(), coreWritesTwice(), coreLostLongs(),
            coreTraps(), coreSetsTrace(), coreEndsBlock(), coreFloating(), extendedOperands(), extendedTimes(),
            fieldOperands(), longOperands(), longsFromTheBus(), oneBlock();
    for (uint64_t i = 0; i < count; i++) randomProgram(first + i, most);
    if (failures) printf("%d differences\n", failures);
    else
        printf("the 68030 with memory for decoded instructions: PASS\n");
    return failures != 0;
}
