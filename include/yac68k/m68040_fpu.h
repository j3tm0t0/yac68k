// yac68k: the floating-point unit of the MC68040, for Cpu::set68040() (see yac68k/m68040.h)
//
// Not part of the core: only programs that use this class need the code of the FPU, the library yac68k::fpu_040 or the
// sources in YAC68K_FPU_040_SOURCES. The Cpu does everything with it that a program can see; what is here is for
// debuggers and the like.
#pragma once
#include <stdint.h>

#include "detail/fpu_040.h"
#include "detail/nodiscard.h"

namespace m68k {

class M68040Fpu;

namespace detail {
template <int MODEL> class Core;

// What the core calls. It goes through pointers, so that the core does not need the FPU to link (docs/fpu.md)
struct Fpu040Calls {
    void (*reset)(M68040Fpu& f);
    fpu::Command (*decode)(const M68040Fpu& f, uint16_t word);
    int (*pendingException)(const M68040Fpu& f);
    int (*pendingPostInstruction)(const M68040Fpu& f);
    int (*execute)(M68040Fpu& f, const fpu::Command& c, uint32_t address, uint32_t* data);
    int (*clocks)(const M68040Fpu& f, const fpu::Command& c);
    bool (*storesData)(const M68040Fpu& f);
    void (*undoStore)(M68040Fpu& f);
    int (*registerList)(M68040Fpu& f, const fpu::Command& c, uint32_t dn, uint8_t* list);
    void (*readRegister)(const M68040Fpu& f, int n, uint32_t* data);
    void (*writeRegister)(M68040Fpu& f, int n, const uint32_t* data);
    int (*condition)(M68040Fpu& f, uint16_t predicate, bool& result);
    int (*saveFrame)(const M68040Fpu& f, uint32_t* frame);
    void (*frameSaved)(M68040Fpu& f);
    int (*frameLength)(uint16_t format);
    void (*restoreFrame)(M68040Fpu& f, const uint32_t* frame);
};
} // namespace detail

// The programmer's registers (M68040Fpu::getRegisters(), setRegisters())
struct M68040FpuRegisters {
    FpuExtended fp[8];
    uint32_t fpcr, fpsr, fpiar;
};

class M68040Fpu {
public:
    M68040Fpu();
    M68040Fpu(const M68040Fpu&) = delete;
    M68040Fpu& operator=(const M68040Fpu&) = delete;

    // Not from a callback of the Bus. setRegisters() returns false and changes nothing if FPCR or FPSR has a bit that
    // does not exist. It leaves a pending exception pending. FSAVE afterwards does not write a null frame, as after an
    // instruction that loads the registers; but writing the values that are there changes nothing.
    void getRegisters(M68040FpuRegisters& r) const;
    YAC68K_NODISCARD bool setRegisters(const M68040FpuRegisters& r);

private:
    friend struct M68040FpuAccess; // src/m68040_fpu.cpp
    template <int MODEL> friend class detail::Core;
    const detail::Fpu040Calls* calls_;
    bool undo_; // during accesses to memory: a bus error calls undoStore()
    fpu::Fpu040 fpu_;
};

} // namespace m68k
