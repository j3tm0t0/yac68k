// MC68060: the floating-point instructions, Core<MODEL> with MODEL == 6 (included from m68k_ops.inc). The core finds
// the operands and takes the exceptions; everything else is in the M68060Fpu that the program supplies
// (yac68k/m68060_fpu.h), called through its pointers, so that a program without the FPU has none of its symbols. The
// operands are found by the functions of the 68040 (src/m68040_fp.inc).
//
// Sources: M68060 User's Manual (UM60) section 6, 8-8, 8-9, 8-19 to 8-21, appendix C, and the PRM, section 5 and 6. The
// choices are in docs/fpu.md ("The FPU of the MC68060") and on #18 (section 3 of the design).
//
// The order of an instruction:
// 1. A command word or an addressing mode that the instruction does not have: line F, frame $0, nothing else.
// 2. PCR.DFP = 1: the FPU is disabled. Vector 11, frame $4 (UM60 8-9), for every FP instruction, FSAVE and FRESTORE in
//    both modes too (in user mode a choice: 3-5 "any attempt to execute a floating-point instruction" against 8-10,
//    which gives them the privilege violation without a condition). The FPU does not see the instruction: a pending
//    exception stays pending, FPIAR stays.
// 3. An exception that an earlier instruction left pending: frame $0, the address of this instruction (UM60 6-20). Not
//    for FSAVE and FRESTORE.
// 4. An addressing mode that the chip leaves to software: vector 60, frame $0, the address of this instruction, nothing
//    else (UM60 8-8, 6-22).
// 5. The extension words and the operand, the operation, the store, and An after the last access.
// 6. An exception of the instruction itself, with the address of the next one (UM60 6-19 to 6-22): frame $2 for an
//    instruction that the chip leaves to software (vector 11) and for packed decimal (vector 55), with the address of
//    the operand, which is not read; $3 for FMOVE to memory or Dn. Frames $2 and $4 leave An as it was (a choice for
//    $2).
// No trace exception follows any of them.

namespace m68k {
namespace detail {

// ---------------------------------------------------------------- exceptions

// The frames with an address: $2, $3 and $4 (UM60 8-19 to 8-21). $4 is that of the disabled FPU: +$0C has the address
// of the FP instruction. pc: that of the next instruction
template <int MODEL> void Core<MODEL>::fpException060(int format, int vector, uint32_t pc, uint32_t address) {
    t020_.exc = (int16_t)vector; // the unit's time (src/m68020_timing.inc)
    t020_.special = true;
    noTrace_ = true;
    if (writeFaults_) restart060(); // the store of an FMOVE (src/m68060_fault.inc), as in exception020()
    if (unit060_->buscr_) exceptionBuscr060(); // SL and SLE, the end of the lock (src/m68k_state.cpp)
    setFaultPc(pc_);
    rememberSystem040(frameInstr_); // for a bus error on the frame (src/m68060_fault.inc)
    const uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    idle(4);
    const uint32_t sp = a_[7] -= format == 4 ? 16 : 12;
    write<4>(sp, (uint32_t)old << 16 | pc >> 16);
    write<4>(sp + 4, pc << 16 | formatWord(format, vector));
    write<4>(sp + 8, address);
    if (format == 4) write<4>(sp + 12, frameInstr_);
    jumpVector(readVector(vector));
}

// RTE from a frame $3 while the FPU has a post-instruction exception pending: it is taken at once, with the SR and PC
// that RTE loaded (UM60 8-20). One that waits for the next FP instruction (6-19) goes on waiting. After FRESTORE the
// FPU does not know which it was; then any one counts that can have a frame $3 (a choice). The address field is that
// of the old frame (a choice). A handler of a store that ends with RTE without FSAVE therefore comes back to itself.
// With PCR.DFP = 1 the FPU reports nothing; the exception waits until it is enabled (a choice). False if none is
// taken; then RTE goes on as usual
template <int MODEL> bool Core<MODEL>::fpRte060(uint32_t sp, uint16_t sr, uint32_t pc) {
    if (fpDisabled060()) return false;
    const int vector = fpu060_->calls_->postInstructionException(*fpu060_);
    if (!vector) return false;
    const uint32_t address = read<4>(sp + 8);
    rememberSystem040(frameInstr_); // a bus error on the new frame: the RTE starts again
    a_[7] = sp + 12;
    setSR(sr);
    fpException060(3, vector, pc, address);
    return true;
}

// The exception of the instruction itself. The FPU has noted it already, so a bus error on the frame undoes that: the
// instruction starts again, and so does its exception (UM60 8-17)
template <int MODEL> void Core<MODEL>::fpOwnException060(int format, int vector, uint32_t address) {
    fpu060_->undo_ = true;
    unit060_->time_.fpPost = format == 3; // its time has that of the FMOVE (src/m68060_timing.inc)
    if (format) fpException060(format, vector, pc_ + 2, address);
    else exception(vector, frameInstr_, 4); // BSUN
    fpu060_->undo_ = false;
}

// A bus error during the store of an FMOVE or FMOVEM to memory, the read of FMOVEM, or the exception of the instruction
// itself: the FPU is as before the instruction, which starts again
template <int MODEL> void Core<MODEL>::fpUndo060() {
    if (hasFp060() && fpu060_->undo_) fpu060_->calls_->undoStore(*fpu060_);
}

// PCR.DFP (UM60 3-5). The MC68LC060 and MC68EC060 have no FPU, and take the same exception for every FP instruction
// (UM60 1-3, 8-9); there DFP can be written and read, and has no effect (a choice)
template <int MODEL> bool Core<MODEL>::fpDisabled060() const { return !hasFp060() || (unit060_->pcr_ & 2) != 0; }

// ---------------------------------------------------------------- operands

// The address of an operand of len bytes that is not accessed, for frames $2 and $4, after the extension words of the
// instruction. Its extension words are read, and a memory indirect mode reads its pointer; An does not change. 0 for a
// register. An immediate operand: the address of its first word in frame $2 (as on the 68040), 0 in frame $4 (UM60
// 8-9: "valid only if the floating-point instruction references a memory operand"). -(An) with an operand in extended
// precision gives An - 4 in frame $4 (UM60 8-9), and the address of the operand, An - 12, in frame $2
template <int MODEL> uint32_t Core<MODEL>::fpEaOnly060(uint16_t op, int len, bool disabled, bool extended) {
    if (MODE <= 1) return 0;
    if (MODE == 7 && REG == 4) {
        const uint32_t addr = pc_ + 2;
        for (int i = len <= 2 ? 1 : len / 2; i > 0; i--) readExt();
        return disabled ? 0 : addr;
    }
    if (MODE == 3) return a_[REG];
    if (MODE == 4) return disabled && extended ? a_[REG] - 4 : a_[REG] - fpStep040(op, len);
    return ea<4>(MODE, REG);
}

// The disabled FPU (UM60 8-9): frame $4 with the address of the operand. The command word has been read
template <int MODEL> void Core<MODEL>::fpDisabledTrap060(uint16_t op, int len, bool extended) {
    const uint32_t addr = len ? fpEaOnly060(op, len, true, extended) : 0;
    fpException060(4, 11, pc_ + 2, addr);
}

// An instruction of the general type with the FPU disabled, or without an FPU. It is known by its command word without
// the FPU (fpOperand040(), the instructions of the MC68881 and the MC68040, which the 68060 recognizes: UM60 8-9), so
// that the 68LC060 and 68EC060 need no FPU object and a disabled FPU is not asked
template <int MODEL> void Core<MODEL>::fpDisabledGeneral060(uint16_t op) {
    useWord(pc_ + 2);
    const uint16_t word = irc_;
    int modes;
    const int len = fpOperand040(word, modes);
    if (len < 0 || (len && !(copEaBit(op) & modes))) return opLineF(op);
    readExt();
    // In extended precision: FMOVEM of FP registers (len is 12 for it), and FMOVE.X
    const int opclass = word >> 13;
    fpDisabledTrap060(op, len, opclass >= 6 || ((opclass == 2 || opclass == 3) && (word >> 10 & 7) == 2));
}

// Takes the exception of an earlier instruction, before this one has done anything. False if there is none
template <int MODEL> bool Core<MODEL>::fpPending060() {
    const int vector = fpu060_->calls_->pendingException(*fpu060_);
    if (vector) exception(vector, frameInstr_, 4);
    return vector != 0;
}

// ---------------------------------------------------------------- instructions

// The general type (PRM 5-1): arithmetic, FMOVE, FMOVECR, and FMOVE and FMOVEM of control and FP registers
template <int MODEL> void Core<MODEL>::opFpGeneral060(uint16_t op) {
    if (fpDisabled060()) return fpDisabledGeneral060(op);
    M68060Fpu& f = *fpu060_;
    useWord(pc_ + 2);
    const uint16_t word = irc_;
    const fpu::Command c = f.calls_->decode(f, word);
    if (c.transfer == fpu::kIllegal) return opLineF(op);
    const bool list = c.transfer == fpu::kRegistersIn || c.transfer == fpu::kRegistersOut;
    if (c.length) { // without an operand the bits of the addressing mode are ignored (a choice, as on the 68040)
        const int extra = !list ? 0 : c.transfer == fpu::kRegistersIn ? CEA_PI : CEA_PD;
        if (!(copEaBit(op) & (copEaClass(c.ea) | extra))) return opLineF(op);
    }
    if (fpPending060()) return;
    if (f.calls_->unimplementedAddress(c, MODE == 7 && REG == 4))
        return exception(fpu::kVectorUnimplementedAddress, frameInstr_, 4);
    readExt();
    if (list) return fpMovem060(op, word);
    uint32_t data[3] = {0, 0, 0}, addr = 0;
    // An instruction that the chip leaves to software, and packed decimal from memory: the operand is not read
    if (c.transfer == fpu::kUnimplemented || (c.transfer == fpu::kOperandIn && !f.calls_->readsOperand(c))) {
        if (c.length) addr = fpEaOnly060(op, c.length, false, false);
        const int vector = f.calls_->execute(f, c, frameInstr_, data);
        return fpOwnException060(2, vector, addr);
    }
    const bool out = c.transfer == fpu::kOperandOut || c.transfer == fpu::kControlOut;
    if (out && MODE > 1) addr = fpAddress040(op, c.length);
    // Of 8 bytes, not for FMOVEM of two control registers
    const bool isDouble = c.length == 8 && (c.transfer == fpu::kOperandIn || c.transfer == fpu::kOperandOut);
    // FMOVEM of control registers: long words, aligned at a multiple of 4 (UM60 10.2, 5.)
    const bool control = c.transfer == fpu::kControlIn || c.transfer == fpu::kControlOut;
    if (!out && c.length) addr = fpRead040(op, c.length, data, isDouble, control);
    const int vector = f.calls_->execute(f, c, frameInstr_, data);
    const int format = vector ? f.calls_->frameFormat(f) : 0;
    if (out) {
        if (c.transfer == fpu::kControlOut || f.calls_->storesData(f)) {
            f.undo_ = true;
            if (isDouble) beginDouble060(addr);
            fpWrite040(op, c.length, addr, data, control);
            undo040_ &= ~UNDO_DOUBLE;
            f.undo_ = false;
        }
        if (format != 2) fpFinishAn040(op, c.length); // packed decimal (frame $2) leaves An
    }
    if (vector) return fpOwnException060(format, vector, addr);
    prefetch();
}

// FMOVEM of FP registers with the list in the instruction (PRM 5-83). All of memory is read before a register changes
template <int MODEL> void Core<MODEL>::fpMovem060(uint16_t op, uint16_t word) {
    M68060Fpu& f = *fpu060_;
    const fpu::Command c = f.calls_->decode(f, word);
    const uint32_t addr = fpAddress040(op, 0);
    uint8_t list[8];
    const int n = f.calls_->registerList(f, c, 0, list);
    f.undo_ = true; // a bus error: NULL stays NULL (UM60 6-36, D-17)
    if (c.transfer == fpu::kRegistersIn) {
        uint32_t data[24];
        for (int i = 0; i < n; i++) { // each register one operand of 12 bytes (fpOperand060(), UM60 10.2, 5.)
            fpOperand060(addr + 12 * (uint32_t)i, 12);
            for (int k = 0; k < 3; k++) data[3 * i + k] = read<4>(addr + 12 * (uint32_t)i + 4 * (uint32_t)k);
        }
        fpOperand060(0, 0);
        for (int i = 0; i < n; i++) f.calls_->writeRegister(f, list[i], data + 3 * i);
    } else {
        for (int i = 0; i < n; i++) { // to -(An) the registers go down, the long words of each one up
            uint32_t data[3];
            f.calls_->readRegister(f, list[i], data);
            const uint32_t a = MODE == 4 ? addr - 12 * (uint32_t)(i + 1) : addr + 12 * (uint32_t)i;
            fpOperand060(a, 12);
            const bool held = holdLock060(); // each register one operand for LE (src/m68k_core.h)
            for (int k = 0; k < 3; k++) write<4>(a + 4 * (uint32_t)k, data[k]);
            endOperand060(held);
        }
        fpOperand060(0, 0);
    }
    f.undo_ = false;
    fpFinishAn040(op, 12 * n);
    prefetch();
}

// FBcc.W and FBcc.L (PRM 5-20); FNOP is FBF.W with a displacement of 0. BSUN: vector 48, frame $0, the address of this
// instruction. An odd target is an address error also if the branch is not taken, as for Bcc
template <int MODEL> void Core<MODEL>::opFpBcc060(uint16_t op) {
    const bool isLong = (op & 0x40) != 0;
    if (fpDisabled060()) {
        readExt();
        if (isLong) readExt();
        return fpException060(4, 11, pc_ + 2, 0);
    }
    if (fpPending060()) return;
    uint32_t target = pc_ + 2;
    uint16_t low = 0;
    useWord(pc_ + 2);
    if (isLong) {
        low = fetch(pc_ + 4);
        useWord(pc_ + 4);
        target += (uint32_t)irc_ << 16 | low;
    } else {
        target += sext16(irc_);
    }
    t020_.var = (int32_t)(target - pc_) <= 0; // backward, for the timing (src/m68060_timing.inc)
    bool result = false;
    const int vector = fpu060_->calls_->condition(*fpu060_, op, frameInstr_, result);
    if (vector) return fpOwnException060(0, vector, 0);
    if (target & 1) addressError(target, false, true);
    if (result) return jump(target);
    if (isLong) { // as bccLong(): past the high word, with the low word in IRC, so that it is fetched once
        pc_ += 2;
        irc_ = low;
    }
    readExt();
    prefetch();
}

// FScc, FDBcc and FTRAPcc, which the chip leaves to software (UM60 6-20): vector 11, frame $2 with the address of the
// next instruction. Their extension words are read; the address field is that of the operand of FScc in memory, which
// is not written, and 0 otherwise (a choice). Dn of FDBcc does not count
template <int MODEL> void Core<MODEL>::opFpCondition060(uint16_t op) {
    const bool scc = MODE != 1 && !(MODE == 7 && REG >= 2);
    const bool trapcc = MODE == 7 && REG >= 2;
    const bool disabled = fpDisabled060();
    if (!disabled && fpPending060()) return;
    readExt(); // the condition
    uint32_t addr = 0;
    if (scc) {
        addr = fpEaOnly060(op, 1, disabled, false);
    } else if (trapcc) {
        for (int i = REG == 4 ? 0 : REG - 1; i > 0; i--) readExt();
    } else {
        readExt(); // the displacement of FDBcc
    }
    if (disabled) return fpException060(4, 11, pc_ + 2, addr);
    const int vector = fpu060_->calls_->unimplementedCondition(*fpu060_, frameInstr_);
    fpOwnException060(2, vector, addr);
}

// FSAVE (UM60 6-35, D-14): three long words, from the lowest address up (a choice). The FPU keeps its state until the
// last write is done. Privileged; with the FPU disabled the line F exception comes first
template <int MODEL> void Core<MODEL>::opFsave060(uint16_t op) {
    if (fpDisabled060()) return fpDisabledTrap060(op, 12, false);
    if (!sflag_) return privilegeViolation();
    M68060Fpu& f = *fpu060_;
    uint32_t frame[fpu::Fpu060::kFrameLength];
    f.calls_->saveFrame(f, frame);
    const uint32_t addr = fpAddress040(op, 4 * fpu::Fpu060::kFrameLength);
    fpOperand060(addr, 4 * fpu::Fpu060::kFrameLength); // one operand of 12 bytes for the timing (UM60 10.2, 5.)
    const bool held = holdLock060(); // the frame one operand for LE (src/m68k_core.h)
    for (int i = 0; i < fpu::Fpu060::kFrameLength; i++) write<4>(addr + 4 * (uint32_t)i, frame[i]);
    fpOperand060(0, 0);
    endOperand060(held);
    f.calls_->frameSaved(f);
    fpFinishAn040(op, 4 * fpu::Fpu060::kFrameLength);
    prefetch();
}

// FRESTORE (UM60 6-36, D-16). A format that the 68060 does not have is a format error, which changes nothing. The
// whole frame is read before the FPU changes
template <int MODEL> void Core<MODEL>::opFrestore060(uint16_t op) {
    if (fpDisabled060()) return fpDisabledTrap060(op, 12, false);
    if (!sflag_) return privilegeViolation();
    M68060Fpu& f = *fpu060_;
    const uint32_t addr = fpAddress040(op, 0);
    uint32_t frame[fpu::Fpu060::kFrameLength];
    fpOperand060(addr, 4 * fpu::Fpu060::kFrameLength); // one operand of 12 bytes for the timing (UM60 10.2, 5.)
    frame[0] = read<4>(addr);
    if (!f.calls_->frameLength(frame[0])) {
        fpOperand060(0, 0);
        return exception(14, frameInstr_, 4);
    }
    for (int i = 1; i < fpu::Fpu060::kFrameLength; i++) frame[i] = read<4>(addr + 4 * (uint32_t)i);
    fpOperand060(0, 0);
    f.calls_->restoreFrame(f, frame);
    fpFinishAn040(op, 4 * fpu::Fpu060::kFrameLength);
    prefetch();
}

} // namespace detail
} // namespace m68k
