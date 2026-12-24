// MC68040: bus operands, address errors and reset, Core<MODEL> with MODEL == 4 (included from m68k_core.inc). Where the
// 68040 differs from the 68020 by one line, the line is in the 68020's files, with MODEL == 4.
//
// Sources: M68040 User's Manual (UM40) and the M68000 Family Programmer's Reference Manual (PRM). The registers of its
// MMU are in the M68040Unit that the program supplies (yac68k/m68040.h).

namespace m68k {
namespace detail {

// The bytes of the next bus cycle of an operand with left bytes to go: the largest aligned byte, word or long word
// (UM40 7-6, 7-7). The 68040 has a 32-bit bus only: neither Bus::portWidth() nor the width of a bus class matters
template <int MODEL> int Core<MODEL>::pieceBytes040(uint32_t addr, int left) {
    if ((addr & 1) || left == 1) return 1;
    return (addr & 2) || left < 4 ? 2 : 4;
}

// The instructions besides the SR writes that T1 T0 = 01 traces although they do not change the flow (UM40 8-10): NOP,
// MOVEC, MOVES, MOVE USP, CAS, CAS2, CINV, CPUSH, PFLUSH and PTEST. MOVES and CAS.L are $0Exx
template <int MODEL> bool Core<MODEL>::syncTraced040(uint16_t op) {
    return op == 0x4e71 || (op & 0xfffe) == 0x4e7a || (op & 0xff00) == 0x0e00 || (op & 0xfff0) == 0x4e60 ||
           (op & 0xffc0) == 0x0ac0 || (op & 0xffc0) == 0x0cc0 || (op & 0xff00) == 0xf400 || (op & 0xffe0) == 0xf500 ||
           (op & 0xffd8) == 0xf548;
}

// An address error (UM40 8-8, 8-22): only an odd instruction address gives one. Frame $2 with vector 3; the stacked PC
// is the address of the instruction that caused it, +$08 the odd address - 1. It is taken after the instruction has
// completed ("after the currently executing instructions have completed", UM40 8-8), so everything else that the
// instruction does is done before this is called (a choice): BSR and JSR have pushed, RTS has popped, DBcc has counted.
// No trace exception follows. An odd exception vector comes here too, once the exception's frame is written: the PC is
// that of the instruction that took the exception, or after an interrupt that of the next one (a choice).
// While inGroup0_ is set (reset, a bus or address error in progress) it is a double fault: addressError() does not call
// this then
template <int MODEL> void Core<MODEL>::addressError040(uint32_t addr) {
    if (writeFaults_) restartPush040(); // src/m68040_fault.inc
    if (hasFp040()) fpu040_->undo_ = false; // at the odd vector of an FP exception, whose frame is written
    uint16_t old = getSR();
    // RTE to an odd address with a traced user mode: the copy of the loaded SR has S set (UM40 8-20)
    if (curOp_ == 0x4e73 && (old & 0xc000)) old |= 0x2000;
    inGroup0_ = true; // a bus error from here on halts
    faultTiming020(3);
    faultPcSet_ = faultNotInstr_ = false;
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(8);
    const uint32_t sp = a_[7] -= 12;
    writeRestart<4>(sp, (uint32_t)old << 16 | frameInstr_ >> 16);
    writeRestart<4>(sp + 4, frameInstr_ << 16 | formatWord(2, 3));
    writeRestart<4>(sp + 8, addr & ~1u);
    jumpVector(readVector(3));
    faultPcSet_ = false;
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// A Cpu that becomes a 68040: the objects as after power-on
template <int MODEL> void Core<MODEL>::powerOn040() {
    unit040_->mmu_ = Mmu040Registers();
    unit040_->flushAtcs();
    unit040_->atcCounter_[0] = unit040_->atcCounter_[1] = 0;
    updateTranslate040();
    if (hasFp040()) fpu040_->calls_->reset(*fpu040_);
    unit040_->clearCaches();
    unit040_->busFree_ = unit040_->fpFree_ = cycles_;
}

// Reset (UM40 3-31, 9-39): the MMUs and the transparent translation are off, their other bits keep their values. The
// FPU is in its reset state, of which FSAVE writes a null frame
template <int MODEL> void Core<MODEL>::reset040() {
    Mmu040Registers& m = unit040_->mmu_;
    m.tc &= ~(uint32_t)TC040_E;
    m.itt0 &= ~(uint32_t)TT040_E;
    m.itt1 &= ~(uint32_t)TT040_E;
    m.dtt0 &= ~(uint32_t)TT040_E;
    m.dtt1 &= ~(uint32_t)TT040_E;
    updateTranslate040(); // the ATCs keep their entries (UM40 3-31)
    if (hasFp040()) fpu040_->calls_->reset(*fpu040_);
    unit040_->busFree_ = unit040_->fpFree_ = cycles_;
}

} // namespace detail
} // namespace m68k
