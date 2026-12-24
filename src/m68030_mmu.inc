// MC68030 paged memory management unit: Core<MODEL> with MODEL >= 3 (included from m68k_core.inc).
//
// Sources: MC68030 Enhanced 32-bit Microprocessor User's Manual, third edition (UM30), section 9; M68000 Family
// Programmer's Reference Manual (PRM). The registers are in CpuCore (tc_, crp_, srp_, tt0_, tt1_, mmusr_; their
// checks for Cpu::setMmuRegisters() are in src/m68k_state.cpp).
//
// So far (M12.1): the line F words of coprocessor ID 0, which is the MMU on the 68030 and never a coprocessor (UM30
// 1-13, 10-4). None of them is a PMMU instruction yet (M12.4): each takes the rule of the encodings that the 68030 does
// not support (UM30 8-10, 9-64, 12-4): a privilege violation in user mode, the line F exception in supervisor mode.

namespace m68k {
namespace detail {

template <int MODEL> void Core<MODEL>::opMmu(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    opLineF(op);
}

} // namespace detail
} // namespace m68k
