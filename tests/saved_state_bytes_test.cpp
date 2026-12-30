// The bytes that the save functions write: every field of the struct, and nothing between the fields or after the last
// one (README, "Saving and restoring state"). C++ does not promise the second: this is what the compilers do that build
// the test. With them two structs that were cleared before each save can be compared by bytes, and nothing from the stack
// gets into a file (issue #362).
//
// Each state is saved into memory full of 0x00 and into memory full of 0xFF. A byte that differs after that was not
// written. The lists of the fields are below. A field that is in no list fails here, even if no save function writes it:
// it leaves a gap that the alignment of what follows does not explain. Only one that is small enough to be in the gap that
// would be there without it is not seen.
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <type_traits>
#include <vector>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#endif

using m68k::Model;

namespace {

int failures = 0, structs = 0;

// The alignment of a T in a struct: on some 32-bit targets alignof(uint64_t) is 8, but this is 4
template <class T> struct Aligned {
    struct Pair {
        char first;
        T second;
    };
    static const size_t value = offsetof(Pair, second);
};

// The bytes of a struct S that are in one of its fields
template <class S> struct Fields {
    std::vector<bool> used;
    std::vector<size_t> starts; // the alignment of a field or struct that starts, or of a struct that ends, here; or 0
    S s;
    Fields() : used(sizeof(S)), starts(sizeof(S) + 1), s() {
        align(s, Aligned<S>::value);
        list();
    }
    void list(); // below, for each struct
    template <class T> size_t offset(const T& f) const {
        return (size_t)(reinterpret_cast<uintptr_t>(&f) - reinterpret_cast<uintptr_t>(&s));
    }
    void start(size_t at, size_t alignment) {
        if (starts[at] < alignment) starts[at] = alignment;
    }
    // A struct in S, or S: its fields are listed one by one
    template <class T> void align(const T& f, size_t alignment) {
        start(offset(f), alignment);
        start(offset(f) + sizeof f, alignment);
    }
    // An array of numbers and a number have no padding. For numbers of type bool, uint8_t, ... and enums
    template <class T> void field(const T& f) {
        static_assert(!std::is_class<typename std::remove_all_extents<T>::type>::value, "list the fields of a struct");
        start(offset(f), Aligned<typename std::remove_all_extents<T>::type>::value);
        for (size_t i = 0; i < sizeof f; i++) used[offset(f) + i] = true;
    }
    void field(const m68k::FpuExtended& x) {
        align(x, Aligned<m68k::FpuExtended>::value);
        field(x.signExp), field(x.mant);
    }
    // The first byte in no field that the alignment of the next field or struct does not explain, or -1
    long missing() const {
        size_t gap = 0; // bytes in no field before i
        for (size_t i = 0; i <= sizeof(S); i++) {
            if (starts[i]) { // (a used byte that starts no field follows one)
                if (gap >= starts[i]) return (long)(i - gap);
                gap = 0;
            }
            if (i < sizeof(S) && !used[i]) gap++;
        }
        return -1;
    }
};
#define F(name) this->field(s.name)
#define STRUCT(name) this->align(s.name, Aligned<decltype(s.name)>::value) // before its fields

template <> void Fields<m68k::CpuState>::list() {
    F(version); F(model); F(d); F(a); F(inactiveSp); F(pc); F(ird); F(irc);
    F(flagX); F(flagN); F(flagZ); F(flagV); F(flagC); F(sflag); F(tflag); F(imask);
    F(cycles); F(ipl); F(lastIpl); F(nmiPending); F(halted); F(stopped); F(inGroup0);
    F(faultPc); F(faultNotInstr); F(noTrace); F(inIack); F(curOp); F(vbr); F(sfc); F(dfc);
    F(t0flag); F(mflag); F(otherSsp); F(cacr); F(caar); F(holdAddr); F(holdData); F(holdValid);
    F(cacheDisabled); F(overlap); F(copState); F(copInterrupts); F(copOp); F(copIrc);
    F(copInternal); F(copFormat); F(copPc); F(copEa); F(loopActive); F(loopOp); F(loopStart);
    F(failedFetch); F(failedFetchNext); F(failedFetchAtc); F(interruptHeld); F(failedFetchLow);
}

template <> void Fields<m68k::Mc68881State>::list() {
    F(version); F(model); F(phase); F(longs); F(registers); F(vector); F(address);
    F(word); F(primitive); F(restore); F(dn); F(data); F(fpsr); F(frameLongs); F(frame);
    F(clocks); F(waitClocks); F(written); F(moved);
    STRUCT(fpu); F(fpu.version); F(fpu.fpcr); F(fpu.fpsr); F(fpu.fpiar); F(fpu.exceptional); F(fpu.pending); F(fpu.used);
    for (int i = 0; i < 8; i++) F(fpu.fp[i]);
}

#ifdef YAC68K_WITH_68020
template <> void Fields<m68k::CacheState>::list() {
    F(version); F(model); F(instTag); F(instData); F(instValid);
}
#endif

#ifdef YAC68K_WITH_68030
template <> void Fields<m68k::MmuState>::list() {
    F(version); F(model); F(atcTag); F(atcData); F(atcUsed); F(atcNext);
    STRUCT(registers); F(registers.tc); F(registers.crp); F(registers.srp); F(registers.tt0); F(registers.tt1); F(registers.mmusr);
}

template <> void Fields<m68k::Cache030State>::list() {
    F(version); F(model);
    STRUCT(inst); F(inst.tag); F(inst.data); F(inst.valid); STRUCT(data); F(data.tag); F(data.data); F(data.valid);
}
#endif

#ifdef YAC68K_WITH_68040
template <> void Fields<m68k::Mmu040State>::list() {
    F(version); F(model);
    STRUCT(registers); F(registers.tc); F(registers.urp); F(registers.srp); F(registers.itt0); F(registers.itt1); F(registers.dtt0); F(registers.dtt1); F(registers.mmusr);
    STRUCT(inst); F(inst.tag); F(inst.data); F(inst.counter); STRUCT(data); F(data.tag); F(data.data); F(data.counter);
}

template <> void Fields<m68k::Cache040State>::list() {
    F(version); F(model); F(busBusy); F(fpuBusy);
    STRUCT(inst); F(inst.tag); F(inst.data); F(inst.counter); STRUCT(data); F(data.tag); F(data.data); F(data.counter);
}

template <> void Fields<m68k::Fpu040State>::list() {
    F(version); F(fpcr); F(fpsr); F(fpiar); F(used); F(pending); F(frame);
    for (int i = 0; i < 8; i++) F(fp[i]);
}
#endif

#ifdef YAC68K_WITH_68060
template <> void Fields<m68k::Mmu060State>::list() {
    F(version); F(model); F(fetchFault); F(lock); STRUCT(control); F(control.buscr); F(control.pcr);
    STRUCT(registers); F(registers.tc); F(registers.urp); F(registers.srp); F(registers.itt0); F(registers.itt1); F(registers.dtt0); F(registers.dtt1);
    STRUCT(inst); F(inst.tag); F(inst.data); F(inst.counter); STRUCT(data); F(data.tag); F(data.data); F(data.counter);
}

template <> void Fields<m68k::Cache060State>::list() {
    F(version); F(model); STRUCT(branches); F(branches.entry); F(branches.counter);
    STRUCT(inst); F(inst.tag); F(inst.data); F(inst.counter); STRUCT(data); F(data.tag); F(data.data); F(data.counter);
    STRUCT(timing); F(timing.busBusy); F(timing.lineBusy); F(timing.fpuBusy); F(timing.changed); F(timing.quick); F(timing.loaded); F(timing.pairable);
    F(timing.prevChanged); F(timing.prevQuick); F(timing.prevLoaded); F(timing.lastExec); F(timing.lastAddr);
    F(timing.lastStall); F(timing.lastMem); F(timing.lastMoveL); F(timing.lastOpL);
}

template <> void Fields<m68k::Fpu060State>::list() {
    F(version); F(fpcr); F(fpsr); F(fpiar); F(operand); F(used); F(pending); F(waits);
    for (int i = 0; i < 8; i++) F(fp[i]);
}
#endif

// save(S&) into both
template <class S, class SAVE> void check(const char* name, SAVE save) {
    static const Fields<S> fields;
    if (fields.missing() >= 0) {
        failures++;
        printf("  %s: byte %ld is in no field of the list, and not between two\n", name, fields.missing());
        return;
    }
    static_assert(std::is_trivially_copyable<S>::value, "a program can copy the bytes of a saved state");
    static S states[2];
    static unsigned char bytes[2][sizeof(S)];
    for (int k = 0; k < 2; k++) {
        memset(static_cast<void*>(&states[k]), k ? 0xff : 0, sizeof(S));
        save(states[k]);
        memcpy(bytes[k], &states[k], sizeof(S));
    }
    structs++;
    for (size_t i = 0; i < sizeof(S); i++) {
        const bool kept = bytes[0][i] == 0 && bytes[1][i] == 0xff, same = bytes[0][i] == bytes[1][i];
        if (fields.used[i] ? same : kept) continue;
        failures++;
        printf("  %s: byte %lu of %lu %s\n", name, (unsigned long)i, (unsigned long)sizeof(S),
               fields.used[i] ? "is in a field and not written" : "is in no field and written");
        return;
    }
}

struct Board : m68k::Bus {
    uint8_t m[0x10000] = {};
    void put(uint32_t a, uint16_t v) { m[a] = (uint8_t)(v >> 8), m[a + 1] = (uint8_t)v; }
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int) override {
        return (uint16_t)(m[a & 0xffff] << 8 | m[(a + 1) & 0xffff]);
    }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override { put(a & 0xfffe, v); }
};

// MC68881: after a reset, and with 1.0 in FP0 and FP1
void coprocessor(m68k::FpuModel model) {
    m68k::Mc68881 fpu(model);
    check<m68k::Mc68881State>("Mc68881State after reset()", [&](m68k::Mc68881State& s) { fpu.saveState(s); });
    fpu.write16(0x0a, 0x5c32); // FMOVECR #$32,FP0: 1.0
    (void)fpu.read16(0);
    fpu.write16(0x0a, 0x0080); // FMOVE.X FP0,FP1
    (void)fpu.read16(0);
    check<m68k::Mc68881State>("Mc68881State", [&](m68k::Mc68881State& s) { fpu.saveState(s); });
}

void processor(Model model) {
    if (!m68k::Cpu::modelAvailable(model)) return;
    static Board board;
    // MOVE.L $100,D0; MOVE.L D0,$2000; with an FPU FMOVE.L #1,FP0; FMOVE.X FP0,$2010; MOVE.L $100,D0; BRA back
    const uint16_t integer[] = {0x2039, 0, 0x100, 0x23c0, 0, 0x2000, 0x60f2};
    const uint16_t fp[] = {0xf23c, 0x4000, 0, 1, 0xf239, 0x6800, 0, 0x2010, 0x2039, 0, 0x100, 0x60e8};
    const bool hasFpu = model == Model::M68040 || model == Model::M68060;
    for (uint32_t i = 0; i < 12; i++) board.put(0x1000 + 2 * i, hasFpu ? fp[i] : i < 7 ? integer[i] : 0x4e71);
    board.put(2, 0x8000);
    board.put(6, 0x1000);
    m68k::Cpu cpu(&board);
#ifdef YAC68K_WITH_68040
    static m68k::M68040Unit unit040;
    static m68k::M68040Fpu fpu040;
    cpu.set68040(&unit040, &fpu040);
#endif
#ifdef YAC68K_WITH_68060
    static m68k::M68060Unit unit060;
    static m68k::M68060Fpu fpu060;
    cpu.set68060(&unit060, &fpu060);
#endif
    if (!cpu.setModel(model)) {
        failures++;
        printf("  setModel(%d)\n", (int)model);
        return;
    }
    cpu.reset();
    for (int round = 0; round < 2; round++) { // after reset() and after some instructions with the caches on
        check<m68k::CpuState>("CpuState", [&](m68k::CpuState& s) { cpu.saveState(s); });
#define SAVE(S, save) check<m68k::S>(#S, [&](m68k::S& s) { if (!cpu.save(s)) failures++, printf("  " #save "()\n"); })
#ifdef YAC68K_WITH_68020
        if (model == Model::M68020 || model == Model::M68EC020) SAVE(CacheState, saveCacheState);
#endif
#ifdef YAC68K_WITH_68030
        if (model == Model::M68030 || model == Model::M68EC030) {
            SAVE(MmuState, saveMmuState);
            SAVE(Cache030State, saveCache030State);
        }
#endif
#ifdef YAC68K_WITH_68040
        if (model >= Model::M68040 && model <= Model::M68EC040) {
            SAVE(Mmu040State, saveMmu040State);
            SAVE(Cache040State, saveCache040State);
            check<m68k::Fpu040State>("Fpu040State", [&](m68k::Fpu040State& s) { fpu040.saveState(s); });
        }
#endif
#ifdef YAC68K_WITH_68060
        if (model >= Model::M68060) {
            SAVE(Mmu060State, saveMmu060State);
            SAVE(Cache060State, saveCache060State);
            check<m68k::Fpu060State>("Fpu060State", [&](m68k::Fpu060State& s) { fpu060.saveState(s); });
        }
#endif
        if (model >= Model::M68020) {
            m68k::ControlRegisters r;
            cpu.getControlRegisters(r);
            r.cacr = model >= Model::M68040 ? 0x80008000 : model >= Model::M68030 ? 0x0101 : 1;
            if (!cpu.setControlRegisters(r)) failures++, printf("  setControlRegisters()\n");
        }
        (void)cpu.run(500);
        if (cpu.halted()) failures++, printf("  model %d has halted\n", (int)model);
        if (hasFpu && board.read16(0x2010, 0) != 0x3fff) failures++, printf("  model %d has not stored 1.0\n", (int)model);
        board.put(0x2010, 0);
    }
}

} // namespace

int main() {
    coprocessor(m68k::FpuModel::MC68881);
    coprocessor(m68k::FpuModel::MC68882);
    for (int n = 0; n <= (int)Model::M68EC060; n++) processor((Model)n);
    printf("saved_state_bytes_test: %d structs, %d failures\n", structs, failures);
    return failures != 0;
}
