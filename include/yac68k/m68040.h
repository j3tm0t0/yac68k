// yac68k: the parts of the MC68040 that a Cpu does not contain
//
// They are large, so a Cpu does not have them: the program supplies them, only if it uses the MC68040.
// M68040Unit is here; M68040Fpu, the floating-point unit, is in yac68k/m68040_fpu.h.
//
//   #include "yac68k/m68040.h"
//   #include "yac68k/m68040_fpu.h"
//   static m68k::M68040Unit unit;
//   static m68k::M68040Fpu fpu;
//   m68k::Cpu cpu(&bus);
//   cpu.set68040(&unit, &fpu);
//   if (!cpu.setModel(m68k::Model::M68040)) ... // not in this build, or an object is missing
//   cpu.reset();
//
// M68040Fpu also needs the library yac68k::fpu_040. Each Cpu needs its own objects. They must exist as long as the Cpu
// uses them, and are state, not configuration.
// The MC68LC040 (Model::M68LC040) and MC68EC040 (Model::M68EC040) have no FPU: cpu.set68040(&unit, nullptr), without
// yac68k/m68040_fpu.h and its library.
// Nothing here allocates memory. Still in progress (README, "MC68040").
#pragma once
#include "detail/unit_040.h"
#include "m68k.h"

namespace m68k {

namespace detail {
template <int MODEL> class Core;
}

// The registers of the MC68040's memory management units (Cpu::getMmu040Registers(), setMmu040Registers()), in the
// layouts of the M68040 User's Manual 3.1 (Figures 3-3 to 3-6). Bits that the manual shows as 0 are 0.
// On the MC68EC040 itt0, itt1, dtt0 and dtt1 are its access control registers IACR0, IACR1, DACR0 and DACR1, in the
// same layout (Figure B-4); the others hold what is written to them and have no effect
struct Mmu040Registers {
    uint32_t tc = 0;   // translation control: E 15, P 14. A 16-bit register
    uint32_t urp = 0;  // user root pointer: bits 31-9
    uint32_t srp = 0;  // supervisor root pointer: bits 31-9
    uint32_t itt0 = 0; // transparent translation, instructions: base 31-24, mask 23-16, E 15, S 14-13, U1 9, U0 8,
    uint32_t itt1 = 0; // CM 6-5, W 2
    uint32_t dtt0 = 0; // the same for data
    uint32_t dtt1 = 0;
    uint32_t mmusr = 0; // status of PTEST: address 31-12, B 11, G 10, U1 9, U0 8, S 7, CM 6-5, M 4, W 2, T 1, R 0
};

// The memory management units and the caches of the MC68040, and what the access error needs. About 12,600
// bytes, 8,192 of them the data of the caches: on a small system better a static object than one on the stack
class M68040Unit : private detail::CacheUnit040<64> {
public:
    M68040Unit() {}
    M68040Unit(const M68040Unit&) = delete;
    M68040Unit& operator=(const M68040Unit&) = delete;

private:
    friend class detail::CpuCore;
    template <int MODEL> friend class detail::Core;
    Mmu040Registers mmu_;
    // The TC that counts (updateTranslate040()): mmu_.tc, or 0 on the MC68EC040, whose pages have 4 KB
    uint32_t tc_ = 0;
    // The ATCs, the caches and the operand in progress: detail::CacheUnit040. Access errors (src/m68040_fault.inc),
    // within one step:
    Access writes_[2] = {};  // of the instruction: the write that failed, and the one after it
    bool writeLocked_ = false;
    uint8_t undoCcr_ = 0; // what an instruction has changed (CpuCore::undo040_ says which are in use)
    uint32_t undoA_[2] = {}, movemEa_ = 0;
};

} // namespace m68k
