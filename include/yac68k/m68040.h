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
// Nothing here allocates memory. Still in progress (README, "CPU model").
#pragma once
#include "m68k.h"

namespace m68k {

namespace detail {
template <int MODEL> class Core;
}

// The registers of the MC68040's memory management units (Cpu::getMmu040Registers(), setMmu040Registers()), in the
// layouts of the M68040 User's Manual 3.1 (Figures 3-3 to 3-6). Bits that the manual shows as 0 are 0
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

// The memory management units and the caches of the MC68040. So far only the MMUs, and what the access error needs
class M68040Unit {
public:
    M68040Unit() {}
    M68040Unit(const M68040Unit&) = delete;
    M68040Unit& operator=(const M68040Unit&) = delete;

private:
    friend class detail::CpuCore;
    template <int MODEL> friend class detail::Core;
    Mmu040Registers mmu_;
    // The address translation caches (UM 3-28, 3-29; src/m68040_mmu.inc), data and instructions: 16 sets of 4 entries.
    // atcTag_: logical address, FC2 in bit 1, V in bit 0. atcData_: as the MMUSR after PTEST: the page's address and
    // status bits, W of all levels, R in bit 0; without R only W, or B after a bus error
    uint32_t atcTag_[2][64] = {}, atcData_[2][64] = {};
    uint8_t atcCounter_[2] = {};
    void flushAtcs() {
        for (int i = 0; i < 64; i++) atcTag_[0][i] = atcTag_[1][i] = 0;
    }
    uint32_t physical_[2] = {}; // of the operand in progress, on its first and second page
    uint8_t firstPart_ = 0;     // its bytes on the first one
    // Access errors (src/m68040_fault.inc). Used only within one step
    enum : uint8_t { ATC_FAULT = 1, SECOND_PAGE = 2, ONLY_CHECKED = 4, LOCKED = 8 }; // ONLY_CHECKED: no write yet
    struct Access { // an operand, for the access error frame
        uint32_t addr, value;
        uint8_t size, fc; // size in bytes
        bool write;
        uint8_t why; // 0: bus error
    };
    Access access_ = {};     // the one in progress
    Access writes_[2] = {};  // of the instruction: the write that failed, and the one after it
    uint32_t cycleAddr_ = 0; // the last bus cycle of a write
    bool writeLocked_ = false;
    uint8_t undoCcr_ = 0; // what an instruction or exception has changed (CpuCore::undo040_ says which are in use)
    uint16_t undoSr_ = 0;
    uint32_t undoA_[2] = {}, undoSp_[3] = {}, undoPc_ = 0;
    uint32_t movemEa_ = 0, fieldAddr_ = 0;
};

} // namespace m68k
