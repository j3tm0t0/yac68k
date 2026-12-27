// MC68060: exceptions, RTE and reset, Core<MODEL> with MODEL == 6 (included from m68k_core.inc). Where the 68060
// differs from the 68020 or the 68040 by one line, the line is in their files, with MODEL == 6 or MODEL >= 4.
//
// Sources: M68060 User's Manual (UM60) and the M68000 Family Programmer's Reference Manual (PRM). Its MMU registers,
// BUSCR and PCR are in the M68060Unit that the program supplies (yac68k/m68060.h).
//
// What the 68060 does otherwise than the 68040 here (UM60 section 8, 11-1 to 11-5):
// - One supervisor stack. The M bit is stored and selects nothing; an interrupt clears it, without a throwaway frame
//   (Core::setSR(), setMaster(), interrupt020()).
// - No T0: SR bit 14 reads 0, and no instruction is traced as a change of flow.
// - Frames $0, $2, $3 and $4 only; RTE takes those and gives the format error for the others (rte060()).
// - As on the 68040, an instruction that takes an exception of group 2 or 3 is not traced after it (exception020()).
// - An interrupt is taken only after the first instruction of an exception handler has run (UM60 8-3, 8-14), whatever
//   the exception, reset included: jumpVector() and reset060() set interruptHeld_, attend() clears it before it runs
//   that instruction.
// - Bus errors and the faults of the MMUs: frame $4, and the instruction starts again (src/m68060_fault.inc).

namespace m68k {
namespace detail {

// An address error (UM60 8-5, 8-19): frame $2 with vector 3, the PC of the instruction that caused it, +$08 the odd
// address with bit 0 cleared. As on the 68040 it is taken when the instruction has done everything else (BSR and JSR
// have pushed; src/m68040_core.inc), and no trace exception follows. RTE to an odd address keeps the SR and SP as they
// were before the RTE (rte060()). While inGroup0_ is set it is a double fault: addressError() does not call this then
template <int MODEL> void Core<MODEL>::addressError060(uint32_t addr) {
    if (writeFaults_) restart060(); // the push of BSR or JSR (src/m68060_fault.inc)
    if (unit060_->buscr_) exceptionBuscr060(); // src/m68k_state.cpp
    if (hasFp060()) fpu060_->undo_ = false; // at the odd vector of an FP exception, whose frame is written
    const uint16_t old = getSR();
    inGroup0_ = true; // a bus error from here on halts
    faultTiming020(3);
    faultPcSet_ = faultNotInstr_ = false;
    setSupervisor(true);
    tflag_ = false;
    idle(8);
    const uint32_t sp = a_[7] -= 12;
    write<4>(sp, (uint32_t)old << 16 | frameInstr_ >> 16);
    write<4>(sp + 4, frameInstr_ << 16 | formatWord(2, 3));
    write<4>(sp + 8, addr & ~1u);
    jumpVector(readVector(3));
    faultPcSet_ = false;
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// RTE (UM60 8-19 to 8-21), in supervisor mode. The format word is read first; a format other than $0, $2, $3 and $4 is
// the format error (vector 14, frame $0 with the address of the RTE). Then the SR and the PC: an odd PC is an address
// error with the PC of the RTE, the SR and the SP as they were. Otherwise SP + 8 ($0), 12 ($2, $3) or 16 ($4), and the
// rest of the frame is not read: the 68060 restarts the instruction of an access error as any other. After $3 a pending
// floating-point exception is taken at once (fpRte060())
template <int MODEL> void Core<MODEL>::rte060() {
    static const uint8_t sizes[16] = {8, 0, 12, 12, 16, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    const uint32_t sp = a_[7];
    const uint32_t lo = read<4>(sp + 4); // PC low word, format word
    const int format = (int)(lo >> 12) & 15;
    // The timing's case: the rows of the 68020 until the 68060's timing (#200); $4 takes that of $2
    t020_.var = (uint8_t)(format == 4 ? 2 : format);
    t020_.n = 0;
    if (!sizes[format]) {
        t020_.var = RTE_FORMAT_ERROR;
        exception(14, frameInstr_, 4);
        return;
    }
    const uint32_t hi = read<4>(sp); // SR, PC high word
    const uint32_t pc = hi << 16 | lo >> 16;
    if (pc & 1) addressError(pc, false, true);
    if (format == 3 && fpRte060(sp, (uint16_t)(hi >> 16), pc)) return; // src/m68060_fp.inc
    a_[7] = sp + sizes[format];
    setSR((uint16_t)(hi >> 16));
    jump(pc);
}

// A Cpu that becomes a 68060: the registers of the unit as after power-on. The revision is the chip's, and stays
template <int MODEL> void Core<MODEL>::powerOn060() {
    unit060_->mmu_ = Mmu060Registers();
    unit060_->flushAtcs();
    unit060_->fetchFault_ = 0; // a fetch that failed on the 68040 waits still (CpuCore::failedFetch_)
    unit060_->atcCounter_[0] = unit060_->atcCounter_[1] = 0;
    unit060_->clearCaches();
    unit060_->clearBranches();
    unit060_->branchCounter_ = 0;
    updateTranslate060();
    unit060_->buscr_ = unit060_->pcr_ = 0;
    unit060_->lock_ = LOCK_NONE;
    lock060_ = false;
    updateSlow040();
    if (hasFp060()) fpu060_->calls_->reset(*fpu060_);
}

// Reset (UM60 8-14 to 8-16, Figure 8-5; 4-4, 7-5): TC, BUSCR and the PCR's bits are cleared, and the E bits of the four
// TTRs (CACR: reset()). The ATCs and the caches keep their entries. The handler's first instruction runs before an
// interrupt, as after any exception
template <int MODEL> void Core<MODEL>::reset060() {
    Mmu060Registers& m = unit060_->mmu_;
    m.tc = 0;
    m.itt0 &= ~(uint32_t)TT040_E;
    m.itt1 &= ~(uint32_t)TT040_E;
    m.dtt0 &= ~(uint32_t)TT040_E;
    m.dtt1 &= ~(uint32_t)TT040_E;
    updateTranslate060();
    writeBuscr060(0); // LOCK is negated (src/m68k_state.cpp)
    unit060_->pcr_ = 0;
    if (hasFp060()) fpu060_->calls_->reset(*fpu060_); // NANs in the FP registers, FPCR, FPSR and FPIAR 0 (UM60 8-15)
    interruptHeld_ = true; // reset() updates attention_
}

} // namespace detail
} // namespace m68k
