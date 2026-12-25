// yac68k: the floating-point unit of the MC68060, for Cpu::set68060() (see yac68k/m68060.h)
//
// Not part of the core: only programs that use this class need the code of the FPU, the library yac68k::fpu_060 or the
// sources in YAC68K_FPU_060_SOURCES. The Cpu does everything with it that a program can see; what is here is for
// debuggers and the like.
#pragma once
#include <stdint.h>

#include "detail/fpu_060.h"
#include "detail/nodiscard.h"

namespace m68k {

class M68060Fpu;

namespace detail {
template <int MODEL> class Core;

// What the core calls. It goes through pointers, so that the core does not need the FPU to link (docs/fpu.md)
struct Fpu060Calls {
    void (*reset)(M68060Fpu& f);
    fpu::Command (*decode)(const M68060Fpu& f, uint16_t word);
    bool (*unimplementedAddress)(const fpu::Command& c, bool immediate);
    bool (*readsOperand)(const fpu::Command& c);
    int (*pendingException)(const M68060Fpu& f);
    int (*postInstructionException)(const M68060Fpu& f);
    int (*execute)(M68060Fpu& f, const fpu::Command& c, uint32_t address, uint32_t* data);
    int (*frameFormat)(const M68060Fpu& f);
    bool (*storesData)(const M68060Fpu& f);
    void (*undoStore)(M68060Fpu& f);
    int (*registerList)(M68060Fpu& f, const fpu::Command& c, uint32_t dn, uint8_t* list);
    void (*readRegister)(const M68060Fpu& f, int n, uint32_t* data);
    void (*writeRegister)(M68060Fpu& f, int n, const uint32_t* data);
    int (*condition)(M68060Fpu& f, uint16_t predicate, uint32_t address, bool& result);
    int (*unimplementedCondition)(M68060Fpu& f, uint32_t address);
    void (*saveFrame)(const M68060Fpu& f, uint32_t* frame);
    void (*frameSaved)(M68060Fpu& f);
    int (*frameLength)(uint32_t first);
    void (*restoreFrame)(M68060Fpu& f, const uint32_t* frame);
};
} // namespace detail

// The programmer's registers (M68060Fpu::getRegisters(), setRegisters())
struct M68060FpuRegisters {
    FpuExtended fp[8];
    uint32_t fpcr, fpsr, fpiar;
};

// The state of the FPU (M68060Fpu::saveState() / loadState()), apart from the CpuState of its Cpu
struct Fpu060State {
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveState() writes VERSION; loadState() accepts only it
    FpuExtended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    FpuExtended operand; // that FSAVE would store with the pending exception; 0 without one
    uint8_t used;        // 1: an instruction was executed since the reset, so FSAVE writes no null frame
    uint8_t pending;     // the vector of an exception that waits (48 to 55), or 0
    // 1: only the next FP instruction reports the pending exception (UM 6-19). 0: also RTE from a frame $3. The frame of
    // FSAVE does not have this difference
    uint8_t waits;
};

class M68060Fpu {
public:
    M68060Fpu();
    M68060Fpu(const M68060Fpu&) = delete;
    M68060Fpu& operator=(const M68060Fpu&) = delete;

    // Not from a callback of the Bus. setRegisters() returns false and changes nothing if FPCR or FPSR has a bit that
    // does not exist. It leaves a pending exception pending. If none is, FSAVE afterwards writes an IDLE frame, not a
    // NULL one, as after an instruction; but writing the values that are there changes nothing.
    void getRegisters(M68060FpuRegisters& r) const;
    YAC68K_NODISCARD bool setRegisters(const M68060FpuRegisters& r);
    // The vector of the pending exception, 48 to 55, or 0: it comes before the next FP instruction, or at once after
    // RTE of a frame $3 (README, "Software for the 68060")
    int pendingException() const { return fpu_.pendingException(); }
    // The whole state. Also not from a callback of the Bus. Load it after Cpu::loadState(), which resets the FPU if it
    // changes the model. loadState() returns false and changes nothing for another VERSION, bits that FPCR or FPSR does
    // not have, and what the FPU cannot have: with used = 0 an exception or registers other than those
    // of a reset; without an exception, waits or an operand; BSUN and divide by zero without waits.
    void saveState(Fpu060State& s) const;
    YAC68K_NODISCARD bool loadState(const Fpu060State& s);

private:
    friend struct M68060FpuAccess; // src/m68060_fpu.cpp
    template <int MODEL> friend class detail::Core;
    const detail::Fpu060Calls* calls_;
    bool undo_; // during accesses to memory: a bus error calls undoStore()
    fpu::Fpu060 fpu_;
};

} // namespace m68k
