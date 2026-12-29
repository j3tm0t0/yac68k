// MC68020 exception processing: Core<MODEL> with MODEL >= 2 (included from m68k_core.inc). exception(),
// interrupt(), opRte() and execOne() call into this file for the 68020; the 68000 and 68010 do not use it.
//
// Sources: MC68020 User's Manual (UM) section 6 and the M68000 Family Programmer's Reference Manual (PRM).
// - Frames (UM 6.4, Table 6-5). Word 3 is the format (bits 15-12) and the vector offset.
//   - $0, 4 words: interrupts, TRAP #n, format error, illegal instruction, line A, line F, privilege violation.
//   - $1, 4 words: the throwaway frame of an interrupt taken with M = 1.
//   - $2, 6 words: CHK, CHK2, TRAPcc, TRAPV (and cpTRAPcc), trace, zero divide. +$08 is the address of the
//     instruction that caused the exception.
//   - $9 (coprocessor mid-instruction) is in src/m68020_cop.inc; $A and $B (bus and address errors) in
//     src/m68020_fault.inc.
// - Write order: UM 6-26 says the processor uses long-word transfers wherever possible and does not necessarily
//   write the frame in sequential order; UM 6-1 that the order of the bus cycles is not guaranteed. Here every frame
//   is written as long words in ascending address order (SP, SP + 4, SP + 8), and RTE reads the first two long words
//   in the same order. This order is a choice: the manual does not give one.
// - Clocks: src/m68020_timing.inc (exception processing is a unit of its own, or part of the instruction that takes it).

namespace m68k {
namespace detail {

// Before each instruction: the address of the instruction, and what the trace bits ask for (UM 6.1.7, Table 6-2).
// T1 T0 = 10 traces every instruction, 01 only a change of flow. 11 is reserved in the manual: here it traces every
// instruction, as T1 alone does (a choice). op is the instruction's opcode: an instruction that writes the SR is a
// change of flow, so traceFlow_ is left clear for it here, while the opcode is known (curOp_ may be changed later in
// the instruction)
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::beginInstr020(uint16_t op) {
    frameInstr_ = pc_;
    if (MODEL == 4) undo040_ = 0; // src/m68040_fault.inc
    if (MODEL == 6) undo040_ = UNDO_REGISTERS; // those of beginSnap020() (src/m68060_fault.inc)
    traceFlow_ = t0flag_ && flowTraced020(op);
    beginSnap020(); // (instrPc_ too)
    if (FAULT020) setInInstr(IS_INSTR);
    flow_ = false; // (last, beside execOne()'s flags: one store)
}

// With T0 set: whether op is traced only if it changes the flow of control
template <int MODEL> bool Core<MODEL>::flowTraced020(uint16_t op) const {
    return !tflag_ && !srWrite020(op) && !(MODEL == 4 && syncTraced040(op));
}

// The snapshot for a bus error (src/m68020_fault.inc), at the start of an instruction or of exception processing
// between two: the registers, the flags, IRC and the address (beginInstruction(), shared with the 68010) and the third
// stack pointer. T1, T0, S, M and the mask are saved only when they change (saveSys(); startSR()).
// The 68040 uses only the address: it notes what an instruction changes (src/m68040_fault.inc). The 68060 uses the
// registers and the flags (undoRegisters060())
template <int MODEL> void Core<MODEL>::beginSnap020() {
    if (MODEL == 4) {
        instrPc_ = pc_;
        return;
    }
    beginInstruction();
    if (MODEL == 6) return;
    snapOtherSsp_ = otherSsp_;
    copDialog_ = false;
}

// Whether op writes the SR: MOVE to SR, ANDI / ORI / EORI to SR, STOP and RTE
template <int MODEL> bool Core<MODEL>::srWrite020(uint16_t op) {
    return op == 0x007c || op == 0x027c || op == 0x0a7c || (op & 0xffc0) == 0x46c0 || op == 0x4e72 || op == 0x4e73;
}

// The frame format of an exception that exception() takes on the 68020: $2 for the instruction traps that UM Table
// 6-5 lists with it (zero divide 5, CHK and CHK2 6, TRAPcc, TRAPV and cpTRAPcc 7) and for trace (9), and on the 68030
// for the MMU configuration exception (56, UM30 8-21, 8-22); $0 for the others. Interrupts do not come here
// (interrupt020()), so a device's vector number never selects $2
template <int MODEL> int Core<MODEL>::format020(int vector) {
    return (vector >= 5 && vector <= 7) || vector == 9 || (MODEL == 3 && vector == 56) ? 2 : 0;
}

// Whether the trace exception is taken after this instruction. With T1 set (10 or 11): always. With 01 only after a
// change of flow (UM 6.1.7): a branch taken, a jump, a return, an instruction trap (jump() sets flow_, and so does
// JSR, which loads the PC itself), and an instruction that writes the SR: MOVE to SR, ANDI / ORI / EORI to SR, STOP and RTE. An
// instruction that writes only the CCR (MOVE to CCR, ANDI / ORI / EORI to CCR) is not a change of flow here: the
// manual names SR manipulations only (a choice). STOP is one of the SR writes, so under 01 it is traced and does not
// stop; UM 6-10 says so for 10 only (a choice). A BKPT whose replacement word is executed is traced as that word
// (opBkpt() clears traceFlow_ when the word writes the SR).
// A trap taken by the instruction is stacked first, then the trace frame on top of it, so the trace handler runs
// first (UM 6-20, 6.1.11; UM 6-6 reads as if the trace came after the RTE of the trap handler)
template <int MODEL> bool Core<MODEL>::traced020() const {
    return !traceFlow_ || flow_;
}

// Write a frame at a_[7] (already lowered by its size) in ascending long words. The instruction address is used by
// format $2 only
template <int MODEL> void Core<MODEL>::writeFrame020(int format, int vector, uint16_t sr, uint32_t pc) {
    const uint32_t sp = a_[7];
    writeRestart<4>(sp, (uint32_t)sr << 16 | pc >> 16);
    writeRestart<4>(sp + 4, pc << 16 | formatWord(format, vector));
    if (format == 2) writeRestart<4>(sp + 8, frameInstr_);
}

// A group 1 or 2 exception (exception() with MODEL >= 2): frame $0 or $2 on the active supervisor stack, the MSP if
// M = 1 (only interrupts change M). pushPc is the stacked PC. The trace (vector 9) comes here only when traced020():
// its callers, execOne() and copResume(), ask before they start the trace's unit
template <int MODEL> void Core<MODEL>::exception020(int vector, uint32_t pushPc, int idleBefore, int format) {
    t020_.exc = (int16_t)vector; // the unit's time (src/m68020_timing.inc); a unit takes at most one exception here
    t020_.special = true;
    // 68040: no trace exception after a trap or a format error; its handler has to look at the stacked SR (UM40 8-20).
    // The 68020 stacks both
    if (MODEL >= 4 && vector != 9) noTrace_ = true; // and the 68060 (UM60 8-11)
    if (MODEL == 6 && writeFaults_) restart060(); // src/m68060_fault.inc
    if (MODEL == 6 && unit060_->buscr_) exceptionBuscr060(); // src/m68k_state.cpp
    // A bus error on the frame of a trap runs the instruction again; on that of a trace, RTE goes to the next one
    if (vector == 9) {
        beginSnap020();
        setInInstr(IS_TRACE);
    }
    if (MODEL >= 4) { // a bus error on the frame (src/m68040_fault.inc)
        if (vector == 9) undo040_ = UNDO_TRACE;
        rememberSystem040(vector == 9 ? pc_ : frameInstr_);
    }
    stopped_ = false; // exception processing ends the stopped state (e.g. a trace of STOP: UM 6-10)
    if (HAS_COP && copDialog_) copExc_ = true; // a trap at the end of a coprocessor instruction (cpTRAPcc)
    updateAttention();
    setFaultPc(pc_); // PC stacked by an address or bus error on the stack writes
    const uint16_t old = getSR();
    saveSys();
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(idleBefore);
    a_[7] -= format == 2 ? 12 : 8;
    writeFrame020(format, vector, old, pushPc);
    jumpVector(readVector(vector));
}

// An interrupt on the 68020 (UM 6.1.9, Figure 6-5): the acknowledge cycle, then a $0 frame on the active supervisor
// stack. With M = 1 that is the MSP; M is then cleared, and a $1 (throwaway) frame with the same PC and vector offset
// goes on the ISP, its copy of the SR with S set (UM 6-17). The handler runs on the ISP with M = 0
template <int MODEL> void Core<MODEL>::interrupt020(int level) {
    // Between two reads of the response CIR of a coprocessor instruction: frame $9, which RTE continues (UM20 7.5.2.6)
    const bool cop = HAS_COP && copState_ == COP_RESPONSE;
    copState_ = COP_NONE;
    if (MODEL == 6 && unit060_->buscr_) exceptionBuscr060(); // before the acknowledge cycle (src/m68k_state.cpp)
    if (MODEL >= 4) {
        frameInstr_ = pc_; // for an address error at an odd vector (src/m68040_core.inc)
        undo040_ = UNDO_INTERRUPT;
        rememberSystem040(pc_); // for a bus error on the frame (src/m68040_fault.inc)
    }
    beginSnap020(); // a bus error on the frame: RTE goes back to the next instruction
    copDialog_ = cop; // (or, during that dialog, one in the dialog before its response read: src/m68020_fault.inc)
    if (cop) {
        copPhase_ = COPP_RESPONSE;
        copStep_ = 0;
        copStepPc_ = pc_;
        copExc_ = true; // (its frame and vector are written and read again)
    }
    setFaultPc(pc_);
    const uint16_t old = getSR();
    saveSys();
    if (MODEL == 6) mflag_ = false; // the 68060: M cleared, no throwaway frame (UM60 11-1)
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    imask_ = level;
    updateAttention();
    const bool master = mflag_;
    idle(4);
    plainCycle(false); // the acknowledge cycle
    int vec;
    if (YAC68K_SETJMP(iackAbort_)) {
        vec = 24; // a bus error in the acknowledge cycle: spurious interrupt (UM 6-17)
    } else {
        inIack_ = true;
        vec = bus_->interruptAck(level);
    }
    inIack_ = false;
    idle(4);
    if (vec == -1) {
        vec = 24 + level; // autovector
        idle(4);
    } else if (vec < 0) {
        vec = 24;
    }
    if (cop) {
        a_[7] -= 20;
        copWriteFrame9(vec, old);
    } else {
        a_[7] -= 8;
        writeFrame020(0, vec, old, pc_);
    }
    if (mflag_) {
        setMaster(false);
        a_[7] -= 8;
        uint16_t sr = (uint16_t)(old | 0x2000);
        // 68040: also the new interrupt mask (UM40 8-15). M stays 1, so that RTE goes to the frame on the MSP, as UM40
        // 8-21 describes it; 8-15 calls the M bit of this copy clear (a choice)
        if (MODEL == 4) sr = (uint16_t)((sr & ~0x0700) | level << 8);
        writeFrame020(1, vec, sr, cop ? pc_ + 2 : pc_); // frame $9: the scanPC
    }
    const uint32_t handler = readVector(vec);
    copDialog_ = false; // frame $9 is written: the dialog is in it
    if (cop) { // UM81 Table 8-24, mid-instruction: 36 clocks with 8 bus cycles, on the M stack 47 with 11, as in copTake()
        t020_.row = -1;
        t020_.op = copOp_;
        t020_.data--;
        copRow(master ? 14 : 12, master ? 10 : 7);
        t020_.data++;
        jumpVector(handler);
        copPass(0); // the read of the vector
        return;
    }
    jumpVector(handler);
}

// RTE on the 68020 (UM 6.1.12, Figure 6-7), in supervisor mode. Reads the SR, PC and format word as two long words.
// - $0: SR and PC, SP + 8. $2: SR and PC, SP + 12 (the instruction address is not read).
// - $1 (throwaway): SP + 8 on the stack that holds the frame, then the SR, which may select another stack; then RTE
//   starts again with the frame on top of the stack now active. If that SR has S = 0, it is the USP, read with the
//   user data function code (UM 6-20: the next frame may be on any of the three stacks).
// - $9: the coprocessor dialog goes on (rteCop(), src/m68020_cop.inc). A format error on the 68040.
// - $7, on the 68040 only: rteAccess040() (src/m68040_fault.inc).
// - $3, on the 68040 only: as $2, unless another floating-point post-instruction exception is pending.
// - $4, on the 68LC040 and 68EC040 only: SR and PC, SP + 16 (UM40 A-7, B-11).
// - $A and $B: rteA020() and rteB020() (src/m68020_fault.inc). Format errors on the 68040 until its access error
//   frame exists.
// - Any other format: the format error exception (vector 14, frame $0 with the address of the RTE) below the frame,
//   which stays (UM 6-22).
// A chain of throwaway frames is followed at most 8 deep; a ninth is a format error. The manual sets no limit, but a
// forged chain (memory full of $1 frames) would otherwise never end (a choice). The format error is in priority group
// 2 with the traps (UM Table 6-4), so a traced RTE that takes it is followed by the trace exception, as TRAP is; not
// on the 68040 (exception020())
static const uint8_t RTE_FORMAT_ERROR = 16; // t020_.var after RTE took the format error (src/m68020_timing.inc)

template <int MODEL> void Core<MODEL>::rte020() {
    if (MODEL == 6) return rte060(); // src/m68060_core.inc
    if (MODEL == 4) rememberSystem040(frameInstr_); // src/m68040_fault.inc
    istate_ |= IS_RESTART; // a bus error whose log does not fit (a chain of frames): RTE runs again from its start
    for (int depth = 0;; depth++) {
        const uint32_t sp = a_[7];
        const uint32_t hi = read<4>(sp);     // SR, PC high word
        const uint32_t lo = read<4>(sp + 4); // PC low word, format word
        const int format = (int)(lo >> 12) & 15;
        t020_.var = (uint8_t)format; // the timing's case: the last frame, after n throwaway frames
        t020_.n = (uint16_t)depth;
        const uint16_t sr = (uint16_t)(hi >> 16);
        if (format == 1 && depth < 8) {
            a_[7] = sp + 8;
            setSR(sr);
            continue;
        }
        if (HAS_COP && format == 9) return rteCop(sp, hi, lo); // src/m68020_cop.inc
        if (FAULT020 && format == 0xa) return rteA020(sp, hi, lo); // src/m68020_fault.inc
        if (FAULT020 && format == 0xb) return rteB020(sp, hi, lo);
        if (MODEL == 4 && format == 7) return rteAccess040(sp, hi, lo); // src/m68040_fault.inc
        // 68040: also $3 (floating-point post-instruction), as long as $2 (UM40 8-23)
        if (MODEL == 4 && format == 3 && fpRte040(sp, sr, hi << 16 | lo >> 16)) return; // src/m68040_fp.inc
        const bool eight = MODEL == 4 && format == 4 && !hasFp040(); // words
        if (format == 0 || format == 2 || (MODEL == 4 && format == 3) || eight) {
            a_[7] = sp + (format == 0 ? 8 : eight ? 16 : 12);
            setSR(sr);
            jump(hi << 16 | lo >> 16);
            return;
        }
        t020_.var = RTE_FORMAT_ERROR; // the timing: no row
        exception(14, frameInstr_, 4);
        return;
    }
}

} // namespace detail
} // namespace m68k
