// yac68k: the floating-point unit of the MC68060, for Cpu::set68060() (see yac68k/m68060.h)
//
// Not part of the core: only programs that use this class need the code of the FPU.
#pragma once

namespace m68k {

// So far it has no function: every FP instruction is a line F exception, and FSAVE and FRESTORE are privileged
// (README, "CPU model")
class M68060Fpu {
public:
    M68060Fpu() {}
    M68060Fpu(const M68060Fpu&) = delete;
    M68060Fpu& operator=(const M68060Fpu&) = delete;
};

} // namespace m68k
