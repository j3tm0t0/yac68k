// yac68k: the floating-point unit of the MC68040, for Cpu::set68040() (see yac68k/m68040.h)
//
// Not part of the core: only programs that use this class need the code of the FPU.
#pragma once

namespace m68k {

// So far it has no function: every FP instruction is a line F exception (README, "CPU model")
class M68040Fpu {
public:
    M68040Fpu() {}
    M68040Fpu(const M68040Fpu&) = delete;
    M68040Fpu& operator=(const M68040Fpu&) = delete;
};

} // namespace m68k
