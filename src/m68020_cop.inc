// MC68020 coprocessor interface: Core<MODEL> with MODEL >= 2 (included from m68k_core.inc). The core speaks the
// protocol of the coprocessor interface through Bus::cpuSpaceRead() / cpuSpaceWrite(); it knows nothing of the FPU
// or any other coprocessor. The 68000 and 68010 do not use this file (line F stays the line F exception there).
//
// Sources: MC68020/MC68EC020 User's Manual (UM20) section 7, and 6.1.12 / 6.4 for the frames; the M68000 Family
// Programmer's Reference Manual for the instruction formats. The design and the choices are in the comments of #89 and
// #44.
//
// - Coprocessor interface registers (CIRs, UM20 7.3, Figure 7-5) in CPU space, at 0x20000 | CpID << 13 | offset:
//   one Bus call per access, the value right-aligned in `value`. Words: response $00, control $02, save $04, restore
//   $06, operation word $08, command $0A, condition $0E, register select $14. Long words: operand $10, instruction
//   address $18, operand address $1C. An operand that is not a multiple of 4 bytes goes through the operand CIR as long
//   words and then one access of 1 or 2 bytes; 3 bytes are a word at $10 and a byte at $12 (UM20 7.3.8; the Bus has
//   no size 3 in CPU space, a choice).
// - CpID 0 is a coprocessor like the others (UM20 6-7 and 5.4.3 give it to the MMU; 7.1.3 says the 68020 never runs
//   coprocessor cycles with it: the manual contradicts itself, a choice).
// - The first access of an instruction: a bus error there (the Bus returns false, or calls Cpu::busError()) means that
//   no coprocessor answers: the line F exception, frame $0 with the address of the instruction (UM20 7.5.2.2). A bus
//   error on any later access is an ordinary bus error.
// - Response primitives (UM20 7.4): null, evaluate effective address and transfer data, transfer single main processor
//   register, transfer multiple coprocessor registers, take pre-, mid- and post-instruction exception. Every other
//   primitive is a protocol violation (vector 13, frame $9), which UM20 7.4 and 7.5.2.1 describe so that software can
//   emulate it. The PC bit is served for every primitive, also one that ends in an exception (UM20 7.4.2).
// - A null primitive with CA = 1, and for cpGEN with a trace pending (T1) one with CA = 0 and PF = 0, makes the
//   instruction wait: step() returns, and the next step reads the response CIR again. With IA = 1 interrupts are taken
//   in between, with frame $9; with IA = 0 none are. For the conditional instructions a null with CA = 0 always ends
//   the dialog with TF as the result, trace or not (UM20 Table 7-3, 7.5.2.5). While an instruction waits, pc() and
//   Registers::pc give its address, as before it began: the PC alone does not tell that it has begun (CpuState does). The same for FRESTORE when the coprocessor answers "not ready" ($01xx), without
//   interrupts (UM20 7.2.3.2.2). FSAVE with "not ready" starts again: interrupts in between use frame $0, as UM20 says.
// - Frame $9 (UM20 Figure 7-43), 10 words, written as 5 long words in ascending order: SR, scanPC, $9 and the vector
//   offset, the instruction's address, the internal word (copInternal_), the operation word, the effective address.
//   RTE takes all of it from the frame and reads the response CIR again in the next step.
// - Clocks: 4 per CIR access, as for any bus cycle, until the 68020 timing (M10.10).

namespace m68k {
namespace detail {

namespace {
// Effective address classes of UM20 Table 7-4 and of the instruction formats, as bits per mode (as in
// m68k_decode.inc, which this file comes before)
enum : int {
    CEA_DN = 1 << 0,
    CEA_AN = 1 << 1,
    CEA_AI = 1 << 2,
    CEA_PI = 1 << 3,
    CEA_PD = 1 << 4,
    CEA_DI = 1 << 5,
    CEA_IX = 1 << 6,
    CEA_AW = 1 << 7,
    CEA_AL = 1 << 8,
    CEA_PCD = 1 << 9,
    CEA_PCX = 1 << 10,
    CEA_IM = 1 << 11,
    CEA_ALL = 0xfff,
    CEA_CTRL = CEA_AI | CEA_DI | CEA_IX | CEA_AW | CEA_AL | CEA_PCD | CEA_PCX,
    CEA_CALT = CEA_AI | CEA_DI | CEA_IX | CEA_AW | CEA_AL,
    CEA_MALT = CEA_CALT | CEA_PI | CEA_PD,
    CEA_DALT = CEA_MALT | CEA_DN,
    CEA_ALT = CEA_DALT | CEA_AN,
    CEA_DATA = CEA_ALL & ~CEA_AN,
    CEA_MEM = CEA_ALL & ~(CEA_DN | CEA_AN),
};
inline int copEaBit(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    if (mode < 7) return 1 << mode;
    return reg <= 4 ? 1 << (7 + reg) : 0;
}
// The valid EA field of the evaluate effective address and transfer data primitive (UM20 Table 7-4)
inline int copEaClass(int field) {
    static const int kClass[8] = {CEA_CALT, CEA_DALT, CEA_MALT, CEA_ALT, CEA_CTRL, CEA_DATA, CEA_MEM, CEA_ALL};
    return kClass[field & 7];
}
} // namespace

// ---------------------------------------------------------------- CIR access

template <int MODEL> uint32_t Core<MODEL>::copAddr(int cir) const {
    return 0x20000u | (uint32_t)((copOp_ >> 9) & 7) << 13 | (uint32_t)cir;
}

// The first CIR access of an instruction, always a word (command, condition, save or restore CIR). False if nothing
// answered (the Bus returned false or called busError())
template <int MODEL> bool Core<MODEL>::copFirstAccess(int cir, bool write, uint32_t& v) {
    plainCycle(write);
    // volatile: the values live across setjmp (a longjmp back may leave other locals with stale values)
    volatile const uint32_t a = copAddr(cir);
    volatile const bool w = write;
    uint32_t* volatile out = &v;
    volatile uint32_t value = write ? v : 0;
    volatile bool answered = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false; // Cpu::busError() in the access: the same as no answer
    } else {
        inIack_ = true;
        uint32_t x = value;
        answered = w ? bus_->cpuSpaceWrite(a, 2, x) : bus_->cpuSpaceRead(a, 2, x);
        value = x;
        inIack_ = false;
    }
    if (!answered) return false;
    copDialog_ = true;
    if (!w) *out = value & 0xffff;
    return true;
}

template <int MODEL> uint32_t Core<MODEL>::copRead(int cir, int size) {
    plainCycle(false);
    const uint32_t a = copAddr(cir);
    opAddr_ = a; // for the frame of a bus error (src/m68020_fault.inc)
    opSize_ = (uint8_t)size;
    uint32_t v = 0;
    if (!bus_->cpuSpaceRead(a, size, v)) busError(a, false, 7);
    return size == 4 ? v : v & ((1u << (8 * size)) - 1);
}

template <int MODEL> void Core<MODEL>::copWrite(int cir, int size, uint32_t v) {
    plainCycle(true);
    const uint32_t a = copAddr(cir);
    opAddr_ = a; // for the frame of a bus error (src/m68020_fault.inc)
    opSize_ = (uint8_t)size;
    if (!bus_->cpuSpaceWrite(a, size, size == 4 ? v : v & ((1u << (8 * size)) - 1))) busError(a, true, 7);
}

// ---------------------------------------------------------------- exceptions of the interface

// An exception taken by a coprocessor instruction. Format $0: the stacked PC is the instruction's address, so that RTE
// starts it again (pre-instruction: UM20 Figure 7-41). $2: the scanPC, and the instruction's address at +$08
// (post-instruction, Figure 7-45). $9: mid-instruction (Figure 7-43). Not exception020(): a coprocessor may give any
// vector number, 9 included, which exception020() treats as the trace
template <int MODEL> void Core<MODEL>::copTake(int vector, int format) {
    noTrace_ = format != 2; // only after a post-instruction exception is the instruction complete (and traced)
    if (vector == 11) { // the time (src/m68020_timing.inc): line F's row; other exceptions here have no row
        t020_.exc = 11;
        t020_.special = true;
    }
    const uint32_t scan = pc_ + 2;
    setFaultPc(pc_);
    const uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(4);
    if (format == 9) {
        a_[7] -= 20;
        copWriteFrame9(vector, old);
    } else {
        a_[7] -= format == 2 ? 12 : 8;
        frameInstr_ = copPc_;
        writeFrame020(format, vector, old, format == 2 ? scan : copPc_);
    }
    jumpVector(read<4>(vectorAddress(vector)));
    // Trace on change of flow (T0): a cpGEN is traced only after a transfer status register and scanPC primitive
    // with DR = 1 (UM20 7.5.2.5), which is not served here, so never; not after a post-instruction exception either.
    // A conditional instruction that takes one is traced, as a trap that is taken (TRAPcc) is
    if (((copOp_ >> 6) & 7) == 0) flow_ = false;
}

// Frame $9 at a_[7] (already lowered by 20)
template <int MODEL> void Core<MODEL>::copWriteFrame9(int vector, uint16_t sr) {
    const uint32_t sp = a_[7], scan = pc_ + 2;
    write<4>(sp, (uint32_t)sr << 16 | scan >> 16);
    write<4>(sp + 4, scan << 16 | formatWord(9, vector));
    write<4>(sp + 8, copPc_);
    write<4>(sp + 12, (uint32_t)copInternal_ << 16 | copOp_);
    write<4>(sp + 16, copEa_);
}

// The coprocessor asked for something that the instruction's addressing mode does not allow: abort it (AB in the
// control CIR) and take the line F exception (UM20 7.5.2.2)
template <int MODEL> void Core<MODEL>::copAbortLineF() {
    copWrite(0x02, 2, 1);
    copTake(11, 0);
}

// An invalid format word in FSAVE or FRESTORE: abort, then the format error, frame $0 (UM20 7.5.1.5, 7.5.2.7)
template <int MODEL> void Core<MODEL>::copFormatError() {
    copWrite(0x02, 2, 1);
    copTake(14, 0);
}

// RTE of frame $9 (rte020() has read the first two long words). The rest of the frame gives the dialog back; the next
// step reads the response CIR. An operation word that is not cpGEN or a conditional instruction, or an internal word
// with other bits, is a format error: the manual does not describe that case (a choice)
template <int MODEL> void Core<MODEL>::rteCop(uint32_t sp, uint32_t hi, uint32_t lo) {
    const uint32_t pc = read<4>(sp + 8);
    const uint32_t w = read<4>(sp + 12);
    const uint32_t ea = read<4>(sp + 16);
    const uint16_t op = (uint16_t)w, internal = (uint16_t)(w >> 16);
    // On the 68030 coprocessor ID 0 is the MMU, which has no dialog (src/m68030_mmu.inc)
    if (!copResumable(op, internal) || (MODEL >= 3 && (op & 0x0e00) == 0)) {
        exception(14, frameInstr_, 4);
        return;
    }
    a_[7] = sp + 20;
    setSR((uint16_t)(hi >> 16));
    const uint32_t scan = hi << 16 | lo >> 16;
    copOp_ = op;
    copInternal_ = internal;
    copPc_ = pc;
    copEa_ = ea;
    // The pipe again: pc_ is scanPC - 2 while the instruction runs, IRC the word at the scanPC. The word after the
    // operation word is read too (copIrc_), so that Registers shows the instruction from its start while it waits
    setFaultPc(pc_ + 2); // as jump() of the other RTEs (nothing set it before in this RTE)
    flowChanged();       // RTE loads the PC: the holding register is emptied, and T0 sees a change of flow
    copDialog_ = true;   // a bus error on these fetches is one in the dialog (src/m68020_fault.inc, #222)
    copIrc_ = fetch(pc + 2);
    pc_ = scan - 2;
    ird_ = op;
    irc_ = fetch(scan);
    // The response first, as the 68020 reads it right after RTE. The RTE is not traced: it continues the instruction,
    // which is traced when it ends, as its trace bits at its start ask (copInternal_)
    copSuspend(COP_RESPONSE, false);
}

// ---------------------------------------------------------------- instructions

// Start a coprocessor instruction: its operation word and address, and the trace bits it started with
template <int MODEL> void Core<MODEL>::copBegin(uint16_t op) {
    copOp_ = op;
    copIrc_ = irc_;
    copPc_ = pc_;
    copEa_ = 0;
    copInternal_ = (uint16_t)((tflag_ ? COP_T1 : 0) | (t0flag_ ? COP_T0 : 0));
}

// cpGEN (UM20 7.2.1): the command word to the command CIR; the scanPC then points after it
template <int MODEL> void Core<MODEL>::opCpGen(uint16_t op) {
    copBegin(op);
    uint32_t cmd = readExt();
    if (!copFirstAccess(0x0a, true, cmd)) return copTake(11, 0);
    copDialog();
}

// cpBcc.W / cpBcc.L (UM20 7.2.2.1): the operation word to the condition CIR; the scanPC points after it
template <int MODEL> void Core<MODEL>::opCpBcc(uint16_t op) {
    copBegin(op);
    uint32_t w = op;
    if (!copFirstAccess(0x0e, true, w)) return copTake(11, 0);
    copDialog();
}

// cpScc, cpDBcc, cpTRAPcc (UM20 7.2.2.2 to 7.2.2.4): the word after the operation word to the condition CIR
template <int MODEL> void Core<MODEL>::opCpScc(uint16_t op) {
    copBegin(op);
    uint32_t w = readExt();
    if (!copFirstAccess(0x0e, true, w)) return copTake(11, 0);
    copDialog();
}
template <int MODEL> void Core<MODEL>::opCpDbcc(uint16_t op) { opCpScc(op); }
template <int MODEL> void Core<MODEL>::opCpTrapcc(uint16_t op) { opCpScc(op); }

// The response loop of cpGEN and the conditional instructions (UM20 7.4)
template <int MODEL> void Core<MODEL>::copDialog() {
    const bool conditional = ((copOp_ >> 6) & 7) != 0;
    for (;;) {
        const uint16_t w = (uint16_t)copRead(0x00, 2);
        if (w & 0x4000) copWrite(0x18, 4, copPc_); // PC: the instruction's address first (UM20 7.4.2)
        const bool ca = (w & 0x8000) != 0;
        const int function = (w >> 8) & 0x3f; // bits 13-8 select the primitive (UM20 7.6)
        if ((function & 0x3e) == 0x08) { // null (Figure 7-24)
            const bool ia = (function & 1) != 0;
            if (ca) return copSuspend(COP_RESPONSE, ia);
            if (conditional) return copEndConditional((w & 1) != 0);
            // General: with a trace pending, wait for PF = 1 (UM20 7.5.2.5, Table 7-3)
            if ((copInternal_ & COP_T1) && !(w & 2)) return copSuspend(COP_RESPONSE, ia);
            return copEndGeneral();
        }
        if ((function & 0x18) == 0x10) { // evaluate effective address and transfer data (Figure 7-29)
            if (conditional) return copTake(13, 9);
            if (!copEaTransfer(w)) return;
        } else if ((function & 0x1f) == 0x0c) { // transfer single main processor register (Figure 7-33)
            if (conditional && !ca) return copTake(13, 9);
            copRegister(w);
        } else if ((function & 0x1f) == 0x01) { // transfer multiple coprocessor registers (Figure 7-37)
            if (conditional || (w & 1)) return copTake(13, 9); // odd length: UM20 Table 7-6
            if (!copMultiple(w)) return;
        } else if (function >= 0x1c && function <= 0x1e) { // take pre-, mid-, post-instruction exception
            copWrite(0x02, 2, 2);                            // XA: acknowledge (UM20 7.4.18)
            return copTake(w & 0xff, function == 0x1c ? 0 : function == 0x1d ? 9 : 2);
        } else {
            return copTake(13, 9); // any other primitive: protocol violation (UM20 7.5.2.1), the control CIR untouched
        }
        if (ca) continue;
        // CA = 0 ends the dialog of a general instruction, unless a trace is pending: then the response CIR is read
        // until a null primitive with PF = 1 (UM20 7.5.2.5). Only the transfer of a single register gets here in a
        // conditional instruction, with CA = 1
        if (copInternal_ & COP_T1) continue;
        return copEndGeneral();
    }
}

// The instruction waits for the coprocessor: step() returns, and the next step goes on (copResume())
template <int MODEL> void Core<MODEL>::copSuspend(int state, bool interrupts) {
    copState_ = (uint8_t)state;
    copInterrupts_ = interrupts;
    updateAttention();
    noTrace_ = true; // the instruction is not complete
}

// The next step of an instruction that waits (attend()): as execOne() with the values of its start
template <int MODEL> void Core<MODEL>::copResume() {
    const int state = copState_;
    copState_ = COP_NONE;
    updateAttention();
    beginSnap020(); // the state now, for a bus fault (src/m68020_fault.inc)
    setInInstr(IS_INSTR);
    copDialog_ = true;
    curOp_ = copOp_;
    instrPc_ = frameInstr_ = copPc_;
    const bool t1 = (copInternal_ & COP_T1) != 0, t0 = (copInternal_ & COP_T0) != 0;
    flow_ = false;
    traceFlow_ = (copInternal_ & (COP_T1 | COP_T0)) == COP_T0; // T1 T0 = 01 (11 traces all: beginInstr020())
    noTrace_ = false;
    faultPcSet_ = false;
    if (state == COP_RESTORE)
        copRestoreWait();
    else
        copDialog();
    if ((t1 || t0) && !noTrace_ && traced020()) {
        finishTiming020(); // the time of this step, then the trace as a unit of its own, as in execOne()
        beginTrace020();
        exception(9, pc_, 4); // attend() ends the trace's unit
    }
    if (!copState_ && pipeFault_) pipeBoundary020(); // the end of the instruction, as in execOne()
}

// The end of a general instruction: the next instruction is at the scanPC
template <int MODEL> void Core<MODEL>::copEndGeneral() { prefetch(); }

// The end of a conditional instruction with the condition from the coprocessor. The scanPC points after its
// coprocessor-defined extension words (UM20 7.4.1)
template <int MODEL> void Core<MODEL>::copEndConditional(bool tf) {
    const int type = (copOp_ >> 6) & 7;
    if (type >= 2) { // cpBcc: the displacement counts from its own address (UM20 7.2.2.1.2)
        const uint32_t base = pc_ + 2;
        const uint32_t disp = type == 3 ? readExtLong() : (uint32_t)(int32_t)(int16_t)readExt();
        if (tf)
            jump(base + disp);
        else
            prefetch();
        return;
    }
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    if (mode == 1) { // cpDBcc (UM20 7.2.2.3.2)
        const uint32_t base = pc_ + 2;
        const uint32_t disp = (uint32_t)(int32_t)(int16_t)readExt();
        if (!tf) {
            const uint32_t count = (d_[reg] - 1) & 0xffff;
            setD<2>(reg, count);
            if (count != 0xffff) return jump(base + disp);
        }
        return prefetch();
    }
    // cpTRAPcc: skip the operand words (UM20 7.2.2.4, Table 7-1). The decoder takes registers 2 to 4 in mode 7 for it,
    // and cpScc has only 0 and 1 there
    if (mode == 7 && reg >= 2) {
        const int words = reg == 2 ? 1 : reg == 3 ? 2 : 0;
        for (int i = 0; i < words; i++) readExt();
        prefetch();
        if (tf) exception(7, pc_, 0); // frame $2: the next instruction, and the cpTRAPcc's address (UM20 7.5.2.4)
        return;
    }
    // cpScc: only now the effective address, so that an exception in the dialog leaves An unchanged (UM20 7.2.2.2.2)
    const uint32_t v = tf ? 0xff : 0;
    if (mode == 0) {
        setD<1>(reg, v);
    } else {
        const uint32_t a = ea<1>(mode, reg);
        write<1>(a, v);
    }
    prefetch();
}

// Evaluate effective address and transfer data (UM20 7.4.9, Table 7-6). False if the instruction ended (an exception)
template <int MODEL> bool Core<MODEL>::copEaTransfer(uint16_t w) {
    const int len = w & 0xff;
    const bool toMem = (w & 0x2000) != 0; // DR = 1: from the coprocessor
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    const int bit = copEaBit(copOp_);
    if (!(bit & copEaClass((w >> 8) & 7))) { // valid EA in bits 10-8 (Figure 7-29)
        copAbortLineF();
        return false;
    }
    const bool imm = bit == CEA_IM, pcRel = (bit & (CEA_PCD | CEA_PCX)) != 0;
    if ((mode <= 1 && len != 1 && len != 2 && len != 4) || (imm && (toMem || (len > 1 && (len & 1)))) ||
        (toMem && pcRel)) {
        copTake(13, 9);
        return false;
    }
    if (mode <= 1) { // a register: 1, 2 or 4 bytes; into An sign-extended, into Dn only the low bytes
        const uint32_t mask = len == 4 ? 0xffffffff : len == 2 ? 0xffff : 0xff;
        uint32_t& r = mode == 0 ? d_[reg] : a_[reg];
        if (!toMem) {
            copWrite(0x10, len, r & mask);
        } else {
            const uint32_t v = copRead(0x10, len);
            if (mode == 1)
                r = len == 1 ? sext8(v) : len == 2 ? sext16(v) : v;
            else
                r = (r & ~mask) | v;
        }
        return true;
    }
    if (imm) { // from the instruction stream: one byte in the low half of a word, else whole words (UM20 7.4.9)
        if (len == 1) {
            copWrite(0x10, 1, readExt() & 0xff);
            return true;
        }
        int i = 0;
        for (; i + 4 <= len; i += 4) copWrite(0x10, 4, readExtLong());
        if (i < len) copWrite(0x10, 2, readExt());
        return true;
    }
    uint32_t addr;
    const int step = len == 1 && reg == 7 ? 2 : len; // a byte keeps A7 even
    if (mode == 3) {
        addr = a_[reg];
    } else if (mode == 4) {
        a_[reg] -= (uint32_t)step;
        addr = a_[reg];
    } else {
        addr = ea<4>(mode, reg);
    }
    copEa_ = addr;
    copInternal_ |= COP_EA;
    copMove(addr, len, toMem, pcRel);
    if (mode == 3) a_[reg] += (uint32_t)step;
    return true;
}

// len bytes between memory at addr (ascending) and the operand CIR: long words, then 1 to 3 bytes (UM20 7.3.8)
template <int MODEL> void Core<MODEL>::copMove(uint32_t addr, int len, bool toMem, bool prog) {
    int i = 0;
    for (; i + 4 <= len; i += 4) {
        if (toMem)
            write<4>(addr + (uint32_t)i, copRead(0x10, 4));
        else
            copWrite(0x10, 4, read<4>(addr + (uint32_t)i, prog));
    }
    const int left = len - i;
    if (left == 0) return;
    const uint32_t a = addr + (uint32_t)i;
    // The rest is aligned to the most significant byte of the operand CIR (UM20 7.3.8). Three bytes are a word at
    // $10 and a byte at $12, the bus cycles to a 16-bit port, as the Bus has no size 3 in CPU space (a choice)
    if (toMem) {
        if (left == 1) {
            write<1>(a, copRead(0x10, 1));
        } else if (left == 2) {
            write<2>(a, copRead(0x10, 2));
        } else {
            const uint32_t hi = copRead(0x10, 2);
            write<3>(a, hi << 8 | copRead(0x12, 1));
        }
    } else {
        if (left == 1) {
            copWrite(0x10, 1, read<1>(a, prog));
        } else if (left == 2) {
            copWrite(0x10, 2, read<2>(a, prog));
        } else {
            const uint32_t v = read<3>(a, prog);
            copWrite(0x10, 2, v >> 8);
            copWrite(0x12, 1, v & 0xff);
        }
    }
}

// Transfer single main processor register (UM20 7.4.13): a long word between Dn / An and the operand CIR
template <int MODEL> void Core<MODEL>::copRegister(uint16_t w) {
    uint32_t& r = (w & 8) ? a_[w & 7] : d_[w & 7];
    if (w & 0x2000)
        r = copRead(0x10, 4);
    else
        copWrite(0x10, 4, r);
}

// Transfer multiple coprocessor registers (UM20 7.4.16): the effective address, then the register select CIR, whose
// ones count the operands of len bytes each. To the coprocessor (DR = 0): control modes and (An)+; from it (DR = 1):
// control alterable modes and -(An), as the text of UM20 7.4.16 says (Table 7-6 has the two the wrong way round)
template <int MODEL> bool Core<MODEL>::copMultiple(uint16_t w) {
    const int len = w & 0xff;
    const bool toMem = (w & 0x2000) != 0;
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    const int bit = copEaBit(copOp_);
    if (!(bit & (toMem ? CEA_CALT | CEA_PD : CEA_CTRL | CEA_PI))) {
        copAbortLineF();
        return false;
    }
    const bool pcRel = (bit & (CEA_PCD | CEA_PCX)) != 0;
    uint32_t addr = mode == 3 || mode == 4 ? a_[reg] : ea<4>(mode, reg);
    uint32_t mask = copRead(0x14, 2);
    int n = 0;
    for (; mask; mask &= mask - 1) n++;
    for (int k = 0; k < n; k++) {
        if (mode == 4) { // the operands go down, the bytes of each one up (UM20 Figure 7-38)
            a_[reg] -= (uint32_t)len;
            copMove(a_[reg], len, true, false);
        } else if (mode == 3) {
            copMove(a_[reg], len, false, false);
            a_[reg] += (uint32_t)len;
        } else {
            copMove(addr + (uint32_t)(k * len), len, toMem, pcRel);
        }
    }
    copEa_ = mode == 3 || mode == 4 ? a_[reg] : addr;
    copInternal_ |= COP_EA;
    return true;
}

// cpSAVE (UM20 7.2.3.3): privileged, checked before any access. The save CIR first; "not ready" ($01xx) starts the
// instruction again, so that interrupts are taken with frame $0 before it reads the save CIR again; an invalid format
// ($02 to $0F) or a length that is not a multiple of 4 is a format error. Then the format word and an unused word at
// the effective address, and the long words of the frame from the highest address down (Figure 7-14)
template <int MODEL> void Core<MODEL>::opCpSave(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    copBegin(op);
    uint32_t f = 0;
    if (!copFirstAccess(0x04, false, f)) return copTake(11, 0);
    const uint32_t format = f >> 8;
    if (format == 0x01) {
        noTrace_ = true; // pc_, IRD and IRC are still those of this instruction: the next step runs it again
        return;
    }
    if ((format >= 0x02 && format <= 0x0f) || (format >= 0x10 && (f & 3))) return copFormatError();
    const uint32_t size = format == 0 ? 0 : f & 0xff;
    const int mode = (op >> 3) & 7, reg = op & 7;
    uint32_t addr;
    if (mode == 4) {
        a_[reg] -= 4 + size;
        addr = a_[reg];
    } else {
        addr = ea<4>(mode, reg);
    }
    write<4>(addr, f << 16);
    for (uint32_t i = size; i >= 4; i -= 4) write<4>(addr + i, copRead(0x10, 4));
    prefetch();
}

// cpRESTORE (UM20 7.2.3.4): privileged. The format word from memory to the restore CIR, then the restore CIR read
template <int MODEL> void Core<MODEL>::opCpRestore(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    copBegin(op);
    const int mode = (op >> 3) & 7, reg = op & 7;
    const uint32_t addr = mode == 3 ? a_[reg] : ea<4>(mode, reg);
    uint32_t f = read<2>(addr, mode == 7 && (reg == 2 || reg == 3));
    if (!copFirstAccess(0x06, true, f)) return copTake(11, 0);
    copFormat_ = (uint16_t)f;
    copEa_ = addr;
    copRestoreWait();
}

// The rest of cpRESTORE: the restore CIR answers. "Not ready" ($01xx): read it again in the next step, without taking
// interrupts (UM20 7.2.3.2.2). Invalid ($02 to $0F): format error. Then the length of the format word read from memory
// (UM20 Figure 7-18, note 2): not a multiple of 4 is a format error, after the write and the read (UM20 7.5.2.7);
// otherwise the long words go up from the effective address + 4 to the operand CIR. (An)+ moves An past the frame
template <int MODEL> void Core<MODEL>::copRestoreWait() {
    const uint32_t r = copRead(0x06, 2) >> 8;
    if (r == 0x01) return copSuspend(COP_RESTORE, false);
    if (r >= 0x02 && r <= 0x0f) return copFormatError();
    const uint32_t format = copFormat_ >> 8u;
    const uint32_t size = format >= 0x10 ? copFormat_ & 0xffu : 0;
    if (size & 3) return copFormatError();
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    const bool prog = mode == 7 && (reg == 2 || reg == 3);
    for (uint32_t i = 4; i < 4 + size; i += 4) copWrite(0x10, 4, read<4>(copEa_ + i, prog));
    if (mode == 3) a_[reg] += 4 + size;
    prefetch();
}

} // namespace detail
} // namespace m68k
