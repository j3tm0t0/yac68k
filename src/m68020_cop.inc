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
//   error on any later access is an ordinary bus error, $B, and its RTE goes on at the point in the dialog where it
//   came (UM30 10.5.2.8). The dialog is a row of steps with at most one access each (copStep(), copDone()): what a
//   step changes is kept only when its access is complete, and $B (kind 7) holds the phase, the number of steps done
//   and the few values that later steps use (copSel_, copEa_, copHeld_). RTE skips the steps that were done: no access
//   that was complete is made again; the one that failed is made again unchanged, or not at all when the handler made
//   it (DF clear).
// - Response primitives (UM20 7.4): all of them. A word whose bits 13-8 name none, a primitive in an instruction
//   category that may not use it, and a length or select code that is not allowed are a protocol violation (vector 13,
//   frame $9). The PC bit is served for every primitive, also one that ends in an exception (UM20 7.4.2).
// - A null primitive with CA = 1, and for cpGEN with a trace pending (T1) one with CA = 0 and PF = 0, makes the
//   instruction wait: step() returns, and the next step reads the response CIR again. With IA = 1 interrupts are taken
//   in between, with frame $9; with IA = 0 none are. For the conditional instructions a null with CA = 0 always ends
//   the dialog with TF as the result, trace or not (UM20 Table 7-3, 7.5.2.5). While an instruction waits, pc() and
//   Registers::pc give its address, as before it began: the PC alone does not tell that it has begun (CpuState does). The same for FRESTORE when the coprocessor answers "not ready" ($01xx), without
//   interrupts (UM20 7.2.3.2.2). FSAVE with "not ready" starts again: interrupts in between use frame $0, as UM20 says.
// - Frame $9 (UM20 Figure 7-43), 10 words, written as 5 long words in ascending order: SR, scanPC, $9 and the vector
//   offset, the instruction's address, the internal word (copInternal_), the operation word, the effective address.
//   RTE takes all of it from the frame and reads the response CIR again in the next step.
// - Clocks: the CPU's part of the tables in section 8.5 of the MC68881/MC68882 User's Manual (UM81), cache case, which are
//   for an MC68020; the 68030 takes them too (an inference: README, "Time of a coprocessor instruction"). They pass
//   while the dialog goes on (copPass()), so that the coprocessor sees them between the accesses:
//   - Start (Table 8-9: 14): the command or condition CIR is written in clocks 2 to 5, and the response CIR read from 5
//     (Figure 8-4).
//   - Each read of the response CIR: a bus cycle of 5 clocks, then 4 (Figure 8-4). The coprocessor sees it after 3, where
//     the figures let it begin with the instruction. 1 more before the CPU reads it again after a null primitive (10
//     from one to the next, 8.4, Figure 8-3), 2 after a transfer (Figure 8-5).
//   - Any other access: 3, and the coprocessor sees it at the end, from where UM81 8-24 counts. But the first access of
//     an instruction it sees at the start, before any clock of the instruction.
//   - The end: 4 (Table 8-10), or Table 8-20 for a conditional instruction; 8-23 for FSAVE and FRESTORE. Code fetched
//     there costs its share of the worst case, elsewhere its bus cycles.
//   - A transfer of an operand: what Tables 8-11, 8-12, 8-21 and 8-22 have beyond these, and the time of Table 8-1 for
//     the effective address. FMOVEM from memory: 31 clocks for a register, as in both rows of Table 8-6 (8-21 has 23).
//   - Exceptions, and interrupts with frame $9 (src/m68020_exc.inc): Table 8-24. Its RTE of frame $9 has the read of
//     the response CIR that follows. Here that read has its own time, and the row of RTE is 5 clocks less
//     (rowTime020(), rowTime030()).
//   The tables have 3 clocks for a bus cycle of the memory. The cycles that happen count instead, by the rules of the
//   model. What only other coprocessors ask for is not in the manual: its accesses, and 2 before the next response.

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
// Bits 13-8 (DR and the function) of the busy primitive, 1 0 0 1 0 0 (UM20 Figure 7-23; bit 15 is shown as 1, and
// is not looked at), and bits 12-8 of the take address and transfer data primitive, 0 0 1 0 1 (Figure 7-31)
enum : int { COP_BUSY = 0x24, COP_TAKE_ADDRESS = 0x05 };
// What follows a primitive (copPrimitive())
enum : int { COP_NEXT, COP_AGAIN, COP_ENDED };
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
    t020_.data--; // (the row of line F, without an answer, counts it as before)
    copDialog_ = true;
    if (!w) *out = value & 0xffff;
    return true;
}

// The access that failed in the dialog (RTE of $B kind 7): told by the internal words, which the handler gives back
template <int MODEL> bool Core<MODEL>::copPending(int cir, int size, bool write) const {
    return copPendingWrite_ == write && copPendingCir_ == cir && copPendingSize_ == size;
}

template <int MODEL> uint32_t Core<MODEL>::copRead(int cir, int size) {
    const uint32_t a = copAddr(cir);
    // The failed read, done by the handler (RTE of $B kind 7 with DF clear): the first access to the coprocessor after
    // RTE, if it is that one (register, size and direction as the frame's internal words have them; else it is made)
    if (copHandlerDid_ || copResend_) {
        const bool did = copHandlerDid_ && copPending(cir, size, false);
        copHandlerDid_ = copResend_ = false;
        if (did) {
            if (cir <= 0x06) copPass(2 + 4); // (as below)
            return copHandlerValue_ & (size == 4 ? 0xffffffffu : (1u << (8 * size)) - 1);
        }
    }
    copPass(3); // to where the coprocessor sees the access: the end, or of a cycle of 5 clocks 3
    opAddr_ = a; // for the frame of a bus error (src/m68020_fault.inc)
    opSize_ = (uint8_t)size;
    opPart_ = 0;
    opWrite_ = false;
    uint32_t v = 0;
    if (!bus_->cpuSpaceRead(a, size, v)) busError(a, false, 7);
    if (cir <= 0x06) copPass(2 + 4); // the response or restore CIR
    return size == 4 ? v : v & ((1u << (8 * size)) - 1);
}

template <int MODEL> void Core<MODEL>::copWrite(int cir, int size, uint32_t v) {
    const uint32_t a = copAddr(cir);
    if (copHandlerDid_ || copResend_) { // the failed write (as in copRead()): made by the handler, or again with the DOB
        const bool same = copPending(cir, size, true);
        const bool did = copHandlerDid_ && same, resend = copResend_ && same;
        copHandlerDid_ = copResend_ = false;
        if (did) return;
        if (resend) v = copResendValue_ & (size == 4 ? 0xffffffffu : (1u << (8 * size)) - 1);
    }
    copPass(3);
    opAddr_ = a; // for the frame of a bus error (src/m68020_fault.inc): also the data, for its DOB
    opSize_ = (uint8_t)size;
    opValue_ = v; // the data output buffer
    opWrite_ = true;
    if (!bus_->cpuSpaceWrite(a, size, size == 4 ? v : v & ((1u << (8 * size)) - 1))) busError(a, true, 7);
}

// ---------------------------------------------------------------- exceptions of the interface

// An exception taken by a coprocessor instruction. Format $0: the stacked PC is the instruction's address, so that RTE
// starts it again (pre-instruction: UM20 Figure 7-41). $2: the scanPC, and the instruction's address at +$08
// (post-instruction, Figure 7-45). $9: mid-instruction (Figure 7-43). Not exception020(): a coprocessor may give any
// vector number, 9 included, which exception020() treats as the trace
template <int MODEL> void Core<MODEL>::copTake(int vector, int format) {
    copExc_ = copDialog_;
    noTrace_ = format != 2; // only after a post-instruction exception is the instruction complete (and traced)
    if (vector == 11) { // the time (src/m68020_timing.inc): line F's row; other exceptions here have no row
        t020_.exc = 11;
        t020_.special = true;
    }
    const uint32_t scan = pc_ + 2;
    setFaultPc(pc_);
    const uint16_t old = getSR();
    saveSys(); // a bus error on the frame or the vector puts S, M and the trace bits back (src/m68020_fault.inc)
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
    // Trace on change of flow (T0): a cpGEN is traced only after a transfer status register and scanPC primitive
    // with DR = 1 (UM20 7.5.2.5), the only one that sets flow_ before this in a cpGEN; so after a post-instruction
    // exception only then. A conditional instruction that takes one is traced, as a trap that is taken (TRAPcc) is
    const bool statusIn = flow_;
    const uint32_t handler = read<4>(vectorAddress(vector));
    // The frame is written: a failed fetch of the handler is one of exception processing, as after an interrupt
    // (src/m68020_fault.inc: marked, taken when the handler uses the word), not one in the dialog, nor one of the
    // instruction, which would run again from its start without the coprocessor's answers
    // A post-instruction exception completes the instruction, which is traced: when the fetch of the handler fails,
    // the trace exception still comes first, its frame on top of this one (aborted()); the handler's word is marked,
    // and its fault comes when the word is used, after the trace handler (as for a trap, src/m68020_exc.inc)
    const bool general = ((copOp_ >> 6) & 7) == 0;
    copTraceTake_ = format == 2 && (copInternal_ & (COP_T1 | COP_T0)) && (!traceFlow_ || !general || statusIn);
    // UM81 Table 8-24: 22 clocks with 5 bus cycles, mid-instruction 32 with 8, the format error 24 with 5; the write of
    // the control CIR before it, 3 clocks, is part of that (none for a protocol violation, which is no answer that asks
    // for vector 13). Format $2 is not in the table: as pre-instruction. Before the jump, whose fetch may end the step;
    // the vector's cycle comes after it
    if (vector != 11) {
        const bool formatError = ((copOp_ >> 6) & 7) >= 4; // cpSAVE, cpRESTORE
        const bool violation = vector == 13 && format == 9 && ((copResp_ >> 8) & 0x3f) != 0x1d;
        t020_.data--;
        copRow((formatError ? 9 : format == 9 ? 8 : 7) - (violation ? 0 : 3), format == 9 ? 7 : 4);
        t020_.data++;
    }
    copDialog_ = false;
    setInInstr(0);
    jumpVector(handler);
    copTraceTake_ = false;
    if (((copOp_ >> 6) & 7) == 0) flow_ = statusIn;
    if (vector != 11) copPass(0); // the read of the vector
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
    if (copStep()) {
        copWrite(0x02, 2, 1);
        copDone();
    }
    copTake(11, 0);
}

// An invalid format word in FSAVE or FRESTORE: abort, then the format error, frame $0 (UM20 7.5.1.5, 7.5.2.7)
template <int MODEL> void Core<MODEL>::copFormatError() {
    if (copStep()) {
        copWrite(0x02, 2, 1);
        copDone();
    }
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
    if (!copResumable(op, internal) || (MODEL == 3 && (op & 0x0e00) == 0)) {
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
    // A bus error on the fetch of the word after the operation word is one of this RTE (src/m68020_fault.inc: the
    // frame stays); on that of the scanPC one in the dialog, before the response read
    copIrc_ = fetch(pc + 2);
    useWord(pc + 2); // (kept for a restart: used now)
    copDialog_ = true;
    pc_ = scan - 2;
    copPhase_ = COPP_RESPONSE;
    copStep_ = 0;
    copMark();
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
    copPass(5);
    copDialog();
}

// cpBcc.W / cpBcc.L (UM20 7.2.2.1): the operation word to the condition CIR; the scanPC points after it
template <int MODEL> void Core<MODEL>::opCpBcc(uint16_t op) {
    copBegin(op);
    uint32_t w = op;
    if (!copFirstAccess(0x0e, true, w)) return copTake(11, 0);
    copPass(5);
    copDialog();
}

// cpScc, cpDBcc, cpTRAPcc (UM20 7.2.2.2 to 7.2.2.4): the word after the operation word to the condition CIR
template <int MODEL> void Core<MODEL>::opCpScc(uint16_t op) {
    copBegin(op);
    uint32_t w = readExt();
    if (!copFirstAccess(0x0e, true, w)) return copTake(11, 0);
    copPass(5);
    copDialog();
}
template <int MODEL> void Core<MODEL>::opCpDbcc(uint16_t op) { opCpScc(op); }
template <int MODEL> void Core<MODEL>::opCpTrapcc(uint16_t op) { opCpScc(op); }

// The response loop of cpGEN and the conditional instructions (UM20 7.4). resume: RTE of $B goes on with the primitive
// in copResp_ (copContinue())
template <int MODEL> void Core<MODEL>::copDialog(bool resume) {
    for (;;) {
        uint16_t w;
        if (resume) {
            resume = false;
            w = copResp_;
        } else {
            copEnter(COPP_RESPONSE, 0);
            w = (uint16_t)copRead(0x00, 2);
            copResp_ = w;
            copEnter(COPP_PRIMITIVE, 0);
        }
        const int next = copPrimitive(w);
        if (next == COP_ENDED) return;
        if (next == COP_AGAIN) continue;
        // CA = 0 ends the dialog of a general instruction, unless a trace is pending: then the response CIR is read
        // until a null primitive with PF = 1 (UM20 7.5.2.5). A conditional instruction gets here only with CA = 1
        if ((w & 0x8000) || (copInternal_ & COP_T1)) {
            copPass(2);
            continue;
        }
        return copEndGeneral();
    }
}

// The primitive w (its response read): COP_ENDED if the instruction ended or waits, COP_AGAIN if the response CIR is
// read again whatever CA is, else COP_NEXT (CA says)
template <int MODEL> int Core<MODEL>::copPrimitive(uint16_t w) {
    const bool conditional = ((copOp_ >> 6) & 7) != 0;
    if ((w & 0x4000) && copStep()) { // PC: the instruction's address first (UM20 7.4.2)
        copWrite(0x18, 4, copPc_);
        copDone();
    }
    const bool ca = (w & 0x8000) != 0;
    const int function = (w >> 8) & 0x3f; // bits 13-8 select the primitive (UM20 7.6)
    if ((function & 0x3e) == 0x08) { // null (Figure 7-24)
        const bool ia = (function & 1) != 0;
        if (ca) return copPass(1), copSuspend(COP_RESPONSE, ia), COP_ENDED;
        if (conditional) return copEndConditional((w & 1) != 0), COP_ENDED;
        // General: with a trace pending, wait for PF = 1 (UM20 7.5.2.5, Table 7-3)
        if ((copInternal_ & COP_T1) && !(w & 2)) return copPass(1), copSuspend(COP_RESPONSE, ia), COP_ENDED;
        return copEndGeneral(), COP_ENDED;
    }
    // Primitives that a conditional instruction may use only with CA = 1, or not at all: a protocol violation
    // otherwise (UM20 7.4.6 to 7.4.17)
    const int code = function & 0x1f; // without DR
    if ((function & 0x18) == 0x10) { // evaluate effective address and transfer data (Figure 7-29)
        if (conditional) return copTake(13, 9), COP_ENDED;
        if (!copEaTransfer(w)) return COP_ENDED;
    } else if (function == COP_BUSY) { // busy (UM20 7.4.3): start the instruction again
        return copBusy(), COP_ENDED;
    } else if (function == 0x04) { // supervisor check (UM20 7.4.5)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        if (!sflag_) {
            if (copStep()) { // AB, then the privilege violation with frame $0 (UM20 7.5.2.3)
                copWrite(0x02, 2, 1);
                copDone();
            }
            return copTake(8, 0), COP_ENDED;
        }
        copPass(2);
        return COP_AGAIN; // the response CIR again, whatever CA is
    } else if (function == 0x07) { // transfer operation word (UM20 7.4.6)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        if (copStep()) {
            copWrite(0x08, 2, copOp_);
            copDone();
        }
    } else if (function == 0x0f) { // transfer from instruction stream (UM20 7.4.7)
        if ((conditional && !ca) || (w & 1)) return copTake(13, 9), COP_ENDED;
        copFromStream(w & 0xff);
    } else if (function == 0x0a) { // evaluate and transfer effective address (UM20 7.4.8)
        if (conditional) return copTake(13, 9), COP_ENDED;
        if (!copEaAddress()) return COP_ENDED;
    } else if (function == 0x20) { // write to previously evaluated effective address (UM20 7.4.10)
        if (conditional) return copTake(13, 9), COP_ENDED;
        copMove(copEa_, w & 0xff, true, false);
    } else if (code == COP_TAKE_ADDRESS) { // take address and transfer data (UM20 7.4.11)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        if (copStep()) {
            copSel_ = copRead(0x1c, 4);
            copDone();
        }
        copMove(copSel_, w & 0xff, (w & 0x2000) != 0, false);
    } else if (code == 0x0e) { // transfer to / from top of stack (UM20 7.4.12)
        const int len = w & 0xff;
        if ((conditional && !ca) || (len != 1 && len != 2 && len != 4)) return copTake(13, 9), COP_ENDED;
        copStack(len, (w & 0x2000) != 0);
    } else if (code == 0x0c) { // transfer single main processor register (Figure 7-33)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        copRegister(w);
    } else if (code == 0x0d) { // transfer main processor control register (UM20 7.4.14)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        if (!copControl((w & 0x2000) != 0)) return copTake(13, 9), COP_ENDED;
    } else if (code == 0x06) { // transfer multiple main processor registers (UM20 7.4.15)
        if (conditional && !ca) return copTake(13, 9), COP_ENDED;
        copMainRegisters((w & 0x2000) != 0);
    } else if (code == 0x01) { // transfer multiple coprocessor registers (Figure 7-37)
        if (conditional || (w & 1)) return copTake(13, 9), COP_ENDED; // odd length: UM20 Table 7-6
        if (!copMultiple(w)) return COP_ENDED;
    } else if ((code & 0x1e) == 0x02) { // transfer status register and scanPC (UM20 7.4.17)
        if (conditional) return copTake(13, 9), COP_ENDED;
        copStatus((w & 0x2000) != 0, (w & 0x0100) != 0);
    } else if (function >= 0x1c && function <= 0x1e) { // take pre-, mid-, post-instruction exception
        if (copStep()) { // XA: acknowledge (UM20 7.4.18)
            copWrite(0x02, 2, 2);
            copDone();
        }
        return copTake(w & 0xff, function == 0x1c ? 0 : function == 0x1d ? 9 : 2), COP_ENDED;
    } else {
        return copTake(13, 9), COP_ENDED; // any other primitive: protocol violation (UM20 7.5.2.1), the control CIR untouched
    }
    return COP_NEXT;
}

// The instruction waits for the coprocessor: step() returns, and the next step goes on (copResume())
template <int MODEL> void Core<MODEL>::copSuspend(int state, bool interrupts) {
    // A wait is a state that loadState() takes: IRD the operation word (after RTE of $B kind 7 it may still hold the
    // opcode of a step), and an instruction and internal word that can wait so (copWaitValid()). That check is a guard:
    // the checks of the frame (copFrameValid()) and the dialog leave nothing that fails it
    ird_ = copOp_;
    if (!copWaitValid(model_, state, copOp_, copInternal_, state == COP_RESTORE ? copFormat_ : 0, interrupts))
        return copTake(14, 0);
    copState_ = (uint8_t)state;
    copInterrupts_ = interrupts;
    updateAttention();
    noTrace_ = true; // the instruction is not complete
}

// The start of a step of the dialog: the snapshot that a bus error puts back (beginSnap020() without the instruction's
// address and operation word, and in the dialog), and its PC
template <int MODEL> void Core<MODEL>::copMark() {
    const uint32_t pc = instrPc_;
    const uint16_t op = instrOp_;
    beginInstruction();
    instrPc_ = pc;
    instrOp_ = op;
    snapOtherSsp_ = otherSsp_;
    setInInstr(IS_INSTR);
    copStepPc_ = pc_;
    copStepIrd_ = ird_; // (the next opcode after the prefetch at the end)
    copExc_ = false;
}

// The start of a phase of the dialog, sel its value (copSel_). In a continuation by RTE of $B the phase and its value
// are those of the frame, and the steps that were complete are skipped (copSkip_)
template <int MODEL> void Core<MODEL>::copEnter(int phase, uint32_t sel) {
    if (copResuming_) {
        copResuming_ = false;
    } else {
        copPhase_ = (uint8_t)phase;
        copSel_ = sel;
        copSkip_ = 0; // a new phase: the steps of a continuation were those of the phase before
    }
    copStep_ = 0;
    copMark();
}

// The most steps that a phase can have, for the check of a $B frame of kind 7 (copFrameValid()): RTE skips that many
// at most. What the steps are: copEaTransfer(), copMove() and the other functions here; a path that ends sooner (a
// protocol violation, line F) has fewer. len is the length in a primitive's bits 7-0
template <int MODEL> int Core<MODEL>::copStepLimit(int phase, uint16_t op, uint16_t resp, uint32_t sel, uint16_t format) {
    const int mode = (op >> 3) & 7, reg = op & 7, len = resp & 0xff;
    const int move = 2 * (len / 4) + (len % 4 == 0 ? 0 : len % 4 == 3 ? 3 : 2); // copMove()
    const int stream = 2 * ((len + 3) / 4);                                     // copFromStream()
    int n = 0;
    for (uint32_t m = sel & 0xffff; m; m &= m - 1) n++;
    switch (phase) {
    case COPP_RESPONSE: return 0;
    case COPP_END: {
        if (!(sel & 2)) return 1;
        const int type = (op >> 6) & 7;
        if (type >= 2 || mode == 1) return 2;
        if ((mode == 7 && reg >= 2) || mode == 0) return 1;
        return 3;
    }
    case COPP_SAVE: return 3 + 2 * ((format >> 8) == 0 ? 0 : (format & 0xff) / 4);
    case COPP_RESTORE: return 2 + 2 * ((format >> 8) >= 0x10 ? (format & 0xff) / 4 : 0) + (mode == 3);
    default: break;
    }
    const int pc = (resp & 0x4000) ? 1 : 0, function = (resp >> 8) & 0x3f, code = function & 0x1f;
    int steps = 0;
    if ((function & 0x18) == 0x10) // evaluate effective address and transfer data
        steps = mode <= 1 ? 1 : mode == 7 && reg == 4 ? (len == 1 ? 2 : stream) : 1 + move + (mode == 3);
    else if (function == 0x04 || function == 0x07 || code == 0x0c || (function >= 0x1c && function <= 0x1e))
        steps = 1; // supervisor check (AB), operation word, single register, take exception (XA)
    else if (function == 0x0f)
        steps = stream;
    else if (function == 0x0a || code == 0x0d)
        steps = 2; // evaluate and transfer effective address; control register
    else if (function == 0x20)
        steps = move;
    else if (code == COP_TAKE_ADDRESS || code == 0x0e)
        steps = 1 + move; // take address, top of stack
    else if (code == 0x06)
        steps = 1 + n; // multiple main processor registers
    else if (code == 0x01)
        steps = 2 + n * (move + (mode == 3 || mode == 4)); // multiple coprocessor registers
    else if ((code & 0x1e) == 0x02)
        steps = (resp & 0x2000) ? 3 : 1 + ((resp & 0x0100) ? 1 : 0); // status register and scanPC
    if (steps < 1) steps = 1; // (line F or a format error after AB: one step)
    return pc + steps;
}

// RTE of $B kind 7 (src/m68020_fault.inc, which has put back the registers and the position): the dialog goes on at
// the step that failed. True if the instruction is traced now, as in copResume(): RTE takes the trace
template <int MODEL> bool Core<MODEL>::copContinue() {
    copDialog_ = true;
    curOp_ = copOp_;
    instrPc_ = frameInstr_ = copPc_;
    instrOp_ = copOp_;
    const bool t1 = (copInternal_ & COP_T1) != 0, t0 = (copInternal_ & COP_T0) != 0;
    flow_ = (copInternal_ & COP_FLOW) != 0;
    traceFlow_ = (copInternal_ & (COP_T1 | COP_T0)) == COP_T0;
    noTrace_ = false;
    faultPcSet_ = false;
    copResuming_ = true;
    switch (copPhase_) {
    case COPP_RESPONSE:
        copResuming_ = false;
        copSkip_ = 0;
        copDialog();
        break;
    case COPP_PRIMITIVE:
        copResuming_ = false;
        copStep_ = 0;
        copMark();
        copDialog(true);
        break;
    case COPP_END:
        if (copSel_ & 2)
            copEndConditional((copSel_ & 1) != 0);
        else
            copEndGeneral();
        break;
    case COPP_SAVE: copSaveRest(); break;
    default: copRestoreWait(); break;
    }
    copResuming_ = false;
    copSkip_ = 0;
    return (t1 || t0) && !noTrace_ && traced020();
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
    flow_ = (copInternal_ & COP_FLOW) != 0; // a transfer status register and scanPC primitive before the wait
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
}

// The end of a general instruction: the next instruction is at the scanPC
template <int MODEL> void Core<MODEL>::copEndGeneral() {
    copEnter(COPP_END, 0);
    if (copStep()) {
        prefetch();
        copEnd(4, 1, 1);
        copDone();
    }
}

// The end of a conditional instruction with the condition from the coprocessor. The scanPC points after its
// coprocessor-defined extension words (UM20 7.4.1)
template <int MODEL> void Core<MODEL>::copEndConditional(bool tf) {
    copEnter(COPP_END, 2 | (tf ? 1u : 0u));
    const int type = (copOp_ >> 6) & 7;
    if (type >= 2) { // cpBcc: the displacement counts from its own address (UM20 7.2.2.1.2)
        if (copStep()) {
            copHeld_ = type == 3 ? readExtLong() : (uint32_t)(int32_t)(int16_t)readExt();
            copDone();
        }
        const uint32_t base = pc_ - (type == 3 ? 2 : 0); // (pc_ is past the displacement)
        if (copStep()) {
            if (tf) // (a word displacement from the frame is a word: copHeld_ is an internal word of $B kind 7)
                jump(base + (type == 3 ? copHeld_ : sext16(copHeld_)));
            else
                prefetch();
            if (tf || type == 3)
                copEnd(tf ? 6 : 4, 3, 2);
            else
                copEnd(4, 1, 1);
            copDone();
        }
        return;
    }
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    if (mode == 1) { // cpDBcc (UM20 7.2.2.3.2)
        if (copStep()) {
            copHeld_ = (uint32_t)(int32_t)(int16_t)readExt();
            copDone();
        }
        const uint32_t base = pc_; // (past the displacement)
        if (copStep()) {
            bool taken = false;
            if (!tf) {
                const uint32_t count = (d_[reg] - 1) & 0xffff;
                setD<2>(reg, count);
                taken = count != 0xffff;
            }
            if (taken)
                jump(base + sext16(copHeld_));
            else
                prefetch();
            if (tf)
                copEnd(6, 1, 1);
            else if (taken)
                copEnd(6, 3, 2);
            else
                copEnd(10, 5, 3);
            copDone();
        }
        return;
    }
    // cpTRAPcc: skip the operand words (UM20 7.2.2.4, Table 7-1). The decoder takes registers 2 to 4 in mode 7 for it,
    // and cpScc has only 0 and 1 there
    if (mode == 7 && reg >= 2) {
        if (copStep()) {
            const int words = reg == 2 ? 1 : reg == 3 ? 2 : 0;
            for (int i = 0; i < words; i++) readExt();
            prefetch();
            copEnd((tf ? 0 : 4) + 2 * words, words == 1 ? 0 : 1, 1);
            copDone();
        }
        if (tf) {
            copPass(10); // UM81 Table 8-20: 25 clocks with 5 bus cycles
            exception(7, pc_, 0); // frame $2: the next instruction, and the cpTRAPcc's address (UM20 7.5.2.4)
            copRow(0, 5);
        }
        return;
    }
    // cpScc: only now the effective address, so that an exception in the dialog leaves An unchanged (UM20 7.2.2.2.2)
    const uint32_t v = tf ? 0xff : 0;
    if (mode == 0) {
        if (copStep()) {
            setD<1>(reg, v);
            prefetch();
            copEnd(4, 0, 1);
            copDone();
        }
        return;
    }
    if (copStep()) {
        copEa_ = ea<1>(mode, reg);
        // Table 8-20: 8 for (An)+ and -(An), 6 for the others and their time in Table 8-1; 1 less if the condition is false.
        // With the write
        copPass(mode == 3 || mode == 4 ? 5 - !tf : 3 + copEaTime());
        copDone();
    }
    if (copStep()) {
        write<1>(copEa_, v);
        copDone();
    }
    if (copStep()) {
        prefetch();
        copEnd(0, 0, 1);
        copDone();
    }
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
        if (copStep()) {
            const uint32_t mask = len == 4 ? 0xffffffff : len == 2 ? 0xffff : 0xff;
            uint32_t& r = mode == 0 ? d_[reg] : a_[reg];
            if (!toMem) {
                copWrite(0x10, len, r & mask);
            } else {
                const uint32_t v = copRead(0x10, len);
                copPass(3); // (17 clocks, UM81 Table 8-21; after the read, where a fault does not count it twice)
                if (mode == 1)
                    r = len == 1 ? sext8(v) : len == 2 ? sext16(v) : v;
                else
                    r = (r & ~mask) | v;
            }
            copDone();
        }
        return true;
    }
    if (imm) { // from the instruction stream: one byte in the low half of a word, else whole words (UM20 7.4.9)
        if (len == 1) {
            if (copStep()) {
                copHeld_ = readExt() & 0xff; // (14 clocks, UM81 Table 8-12: nothing for the word)
                copDone();
            }
            if (copStep()) {
                copWrite(0x10, 1, copHeld_);
                copDone();
            }
            return true;
        }
        copFromStream(len);
        return true;
    }
    const int step = len == 1 && reg == 7 ? 2 : len; // a byte keeps A7 even
    if (copStep()) {
        uint32_t addr;
        if (mode == 3) {
            addr = a_[reg];
        } else if (mode == 4) {
            a_[reg] -= (uint32_t)step;
            addr = a_[reg];
        } else {
            addr = ea<4>(mode, reg);
        }
        copEa_ = addr;
        copPass(2 + copEaTime());
        copInternal_ |= COP_EA;
        copDone();
    }
    copMove(copEa_, len, toMem, pcRel);
    if (mode == 3 && copStep()) {
        a_[reg] += (uint32_t)step;
        copDone();
    }
    return true;
}

// len bytes between memory at addr (ascending) and the operand CIR: long words, then 1 to 3 bytes (UM20 7.3.8)
template <int MODEL> void Core<MODEL>::copMove(uint32_t addr, int len, bool toMem, bool prog) {
    // Each access is a step: what one side gave waits in copHeld_ for the other side
    int i = 0;
    for (; i + 4 <= len; i += 4) {
        if (copStep()) {
            copHeld_ = toMem ? copRead(0x10, 4) : read<4>(addr + (uint32_t)i, prog);
            copDone();
        }
        if (copStep()) {
            if (toMem)
                write<4>(addr + (uint32_t)i, copHeld_);
            else
                copWrite(0x10, 4, copHeld_);
            copDone();
        }
    }
    const int left = len - i;
    if (left == 0) return;
    const uint32_t a = addr + (uint32_t)i;
    // The rest is aligned to the most significant byte of the operand CIR (UM20 7.3.8). Three bytes are a word at
    // $10 and a byte at $12, the bus cycles to a 16-bit port, as the Bus has no size 3 in CPU space (a choice)
    if (toMem) {
        if (copStep()) {
            copHeld_ = copRead(0x10, left == 1 ? 1 : 2);
            copDone();
        }
        if (left == 3 && copStep()) {
            copHeld_ = copHeld_ << 8 | copRead(0x12, 1);
            copDone();
        }
        if (copStep()) {
            if (left == 1)
                write<1>(a, copHeld_);
            else if (left == 2)
                write<2>(a, copHeld_);
            else
                write<3>(a, copHeld_);
            copDone();
        }
    } else {
        if (copStep()) {
            copHeld_ = left == 1 ? read<1>(a, prog) : left == 2 ? read<2>(a, prog) : read<3>(a, prog);
            copDone();
        }
        if (copStep()) {
            if (left == 3)
                copWrite(0x10, 2, copHeld_ >> 8);
            else
                copWrite(0x10, left, copHeld_);
            copDone();
        }
        if (left == 3 && copStep()) {
            copWrite(0x12, 1, copHeld_ & 0xff);
            copDone();
        }
    }
}

// Busy (UM20 7.4.3): the instruction starts again from its operation word, so that interrupts are taken first with
// frame $0 (pre-instruction): step() returns with the PC, IRD and IRC of its start. It is not complete, so it is not
// traced. An instruction that a breakpoint acknowledge cycle gave is in IRD: it starts again without a new cycle, and
// after an interrupt the RTE returns to the BKPT, whose cycle comes again (the special case of UM20 7.4.3)
template <int MODEL> void Core<MODEL>::copBusy() {
    pc_ = copPc_;
    ird_ = copOp_;
    irc_ = copIrc_;
    noTrace_ = true;
}

// Transfer from instruction stream (UM20 7.4.7): len bytes (even) from the scanPC to the operand CIR, long words and
// a last word
template <int MODEL> void Core<MODEL>::copFromStream(int len) {
    const bool control = (copOp_ & 0x01c0) == 0 && (copIrc_ & 0xe000) == 0x8000; // cpGEN; (cpBcc: a displacement)
    for (int i = 0; i < len; i += 4) {
        const int n = len - i >= 4 ? 4 : 2;
        if (copStep()) {
            copHeld_ = n == 4 ? readExtLong() : readExt();
            // 18, 22 and 26 clocks for 1 to 3 long words (UM81 Table 8-12), but 16, 18 and 21 to control registers (8-21,
            // cache case)
            if (i == 0 && len > 2) copPass(control ? (len == 4 ? 2 : 1) : 3 + len / 4);
            copDone();
        }
        if (copStep()) {
            copWrite(0x10, n, copHeld_);
            copDone();
        }
    }
}

// Evaluate and transfer effective address (UM20 7.4.8): control alterable modes only, else abort and line F. The
// address goes to the operand address CIR and is kept for the write to previously evaluated effective address
template <int MODEL> bool Core<MODEL>::copEaAddress() {
    if (!(copEaBit(copOp_) & CEA_CALT)) {
        copAbortLineF();
        return false;
    }
    if (copStep()) {
        copEa_ = ea<4>((copOp_ >> 3) & 7, copOp_ & 7);
        copPass(copEaTime());
        copInternal_ |= COP_EA;
        copDone();
    }
    if (copStep()) {
        copWrite(0x1c, 4, copEa_);
        copDone();
    }
    return true;
}

// Transfer to / from top of stack (UM20 7.4.12): 1, 2 or 4 bytes; from (A7)+ (DR = 0) or to -(A7) (DR = 1). A byte
// moves A7 by 2
template <int MODEL> void Core<MODEL>::copStack(int len, bool toMem) {
    const uint32_t step = len == 1 ? 2 : (uint32_t)len;
    if (toMem) {
        if (copStep()) {
            a_[7] -= step;
            copDone();
        }
        copMove(a_[7], len, true, false);
    } else {
        copMove(a_[7], len, false, false);
        if (copStep()) {
            a_[7] += step;
            copDone();
        }
    }
}

// Transfer main processor control register (UM20 7.4.14, Table 7-5): the select code from the register select CIR,
// bits 11-0 (bits 15-12 are not looked at), then a long word. False for another code (a protocol violation). USP,
// MSP and ISP are those of the stack pointer model also in the user state
template <int MODEL> bool Core<MODEL>::copControl(bool toCpu) {
    if (copStep()) {
        copSel_ = copRead(0x14, 2);
        copDone();
    }
    const int code = (int)copSel_ & 0xfff;
    uint32_t* r;
    uint32_t& ssp = sflag_ ? a_[7] : inactiveSp_; // the SSP that M selects
    switch (code) {
    case 0x000:
    case 0x001:
    case 0x002: r = nullptr; break;
    case 0x800: r = sflag_ ? &inactiveSp_ : &a_[7]; break;
    case 0x801: r = &vbr_; break;
    case 0x802: r = &caar_; break;
    case 0x803: r = mflag_ ? &ssp : &otherSsp_; break;
    case 0x804: r = mflag_ ? &otherSsp_ : &ssp; break;
    default: return false;
    }
    if (!copStep()) return true;
    if (!toCpu) {
        copWrite(0x10, 4, r ? *r : code == 0x000 ? sfc_ : code == 0x001 ? dfc_ : cacr_);
    } else {
        const uint32_t v = copRead(0x10, 4);
        if (code == 0x000)
            sfc_ = v & 7;
        else if (code == 0x001)
            dfc_ = v & 7;
        else if (code == 0x002)
            writeCacr(v);
        else
            *r = v;
    }
    copDone();
    return true;
}

// Transfer multiple main processor registers: the mask from the register select CIR (UM20 Figure 7-36), a long word
// each. The order D0 to D7, then A0 to A7 is that of UM30 10.4.15 (10-52); UM20 7.4.15 (7-44) says D7-D0, then
// A7-A0 (README: a choice)
template <int MODEL> void Core<MODEL>::copMainRegisters(bool toCpu) {
    if (copStep()) {
        copSel_ = copRead(0x14, 2);
        copDone();
    }
    for (int i = 0; i < 16; i++) {
        if (!((copSel_ >> i) & 1) || !copStep()) continue;
        uint32_t& r = i < 8 ? d_[i] : a_[i - 8];
        if (toCpu)
            r = copRead(0x10, 4);
        else
            copWrite(0x10, 4, r);
        copDone();
    }
}

// Transfer status register and scanPC (UM20 7.4.17). To the coprocessor: the scanPC to the instruction address CIR
// (SP = 1), then SR to the operand CIR. From it: SR from the operand CIR, then the scanPC from the instruction address
// CIR (SP = 1); the words prefetched past the scanPC are fetched again in the space of the new S, and the instruction
// counts as a change of flow for the T0 trace, also after a wait (COP_FLOW). An odd scanPC is an address error (UM30
// Table 10-6)
template <int MODEL> void Core<MODEL>::copStatus(bool toCpu, bool sp) {
    if (!toCpu) {
        if (sp && copStep()) {
            copWrite(0x18, 4, pc_ + 2);
            copDone();
        }
        if (copStep()) {
            copWrite(0x10, 2, getSR());
            copDone();
        }
        return;
    }
    if (copStep()) {
        setSR((uint16_t)copRead(0x10, 2));
        copDone();
    }
    if (copStep()) {
        copHeld_ = sp ? copRead(0x18, 4) : pc_ + 2;
        copDone();
    }
    if (copStep()) {
        const uint32_t scan = copHeld_;
        setFaultPc(pc_ + 2); // as in the RTE of frame $9
        if (scan & 1) addressError(scan, false, true);
        flowChanged();
        copInternal_ |= COP_FLOW;
        pc_ = scan - 2;
        irc_ = fetch(scan);
        copDone();
    }
}

// Transfer single main processor register (UM20 7.4.13): a long word between Dn / An and the operand CIR
template <int MODEL> void Core<MODEL>::copRegister(uint16_t w) {
    if (!copStep()) return;
    uint32_t& r = (w & 8) ? a_[w & 7] : d_[w & 7];
    if (w & 0x2000)
        r = copRead(0x10, 4);
    else
        copWrite(0x10, 4, r);
    copDone();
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
    if (copStep()) {
        copEa_ = mode == 3 || mode == 4 ? a_[reg] : ea<4>(mode, reg);
        copPass((toMem ? 9 : 7) + copEaTime()); // UM81 Table 8-21: 23 and 21 clocks, with the select CIR and the response
        copDone();
    }
    const uint32_t addr = copEa_;
    if (copStep()) {
        copSel_ = copRead(0x14, 2);
        copDone();
    }
    int n = 0;
    for (uint32_t mask = copSel_ & 0xffff; mask; mask &= mask - 1) n++;
    for (int k = 0; k < n; k++) {
        if (mode == 4) { // the operands go down, the bytes of each one up (UM20 Figure 7-38)
            if (copStep()) {
                a_[reg] -= (uint32_t)len;
                copPass(7);
                copDone();
            }
            copMove(a_[reg], len, true, false);
        } else if (mode == 3) {
            copMove(a_[reg], len, false, false);
            if (copStep()) {
                copPass(13); // 31 clocks for a register, with its 6 bus cycles
                a_[reg] += (uint32_t)len;
                copDone();
            }
        } else {
            const int skipped = copSkip_, steps = 2 * ((len + 3) / 4); // (len is even)
            copMove(addr + (uint32_t)(k * len), len, toMem, pcRel);
            if (skipped < steps) copPass(toMem ? 7 : 13);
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
    if ((f >> 8) == 0x01) {
        copPass(10); // UM81 8.4: as after a null primitive
        noTrace_ = true; // pc_, IRD and IRC are still those of this instruction: the next step runs it again
        return;
    }
    copFormat_ = (uint16_t)f;
    copPass(12); // UM81 Table 8-9: 15 with the write of the format word
    copSaveRest();
}

// The rest of cpSAVE, after the read of the save CIR (copFormat_)
template <int MODEL> void Core<MODEL>::copSaveRest() {
    copEnter(COPP_SAVE, 0);
    const uint32_t f = copFormat_, format = f >> 8;
    if ((format >= 0x02 && format <= 0x0f) || (format >= 0x10 && (f & 3))) return copFormatError();
    const uint32_t size = format == 0 ? 0 : f & 0xff;
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    if (copStep()) {
        if (mode == 4) {
            a_[reg] -= 4 + size;
            copEa_ = a_[reg];
        } else {
            copEa_ = ea<4>(mode, reg);
        }
        copPass(copEaTime());
        copDone();
    }
    if (copStep()) {
        write<4>(copEa_, f << 16);
        copDone();
    }
    for (uint32_t i = size; i >= 4; i -= 4) {
        if (copStep()) {
            copHeld_ = copRead(0x10, 4);
            copDone();
        }
        if (copStep()) {
            write<4>(copEa_ + i, copHeld_);
            copDone();
        }
    }
    if (copStep()) {
        prefetch();
        copEnd(1, 2, 1); // UM81 Table 8-23
        copDone();
    }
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
    copPass(6 + copEaTime()); // UM81 Table 8-9: 18 with the read of the format word and that of the restore CIR
    copRestoreWait();
}

// The rest of cpRESTORE: the restore CIR answers. "Not ready" ($01xx): read it again in the next step, without taking
// interrupts (UM20 7.2.3.2.2). Invalid ($02 to $0F): format error. Then the length of the format word read from memory
// (UM20 Figure 7-18, note 2): not a multiple of 4 is a format error, after the write and the read (UM20 7.5.2.7);
// otherwise the long words go up from the effective address + 4 to the operand CIR. (An)+ moves An past the frame
template <int MODEL> void Core<MODEL>::copRestoreWait() {
    copEnter(COPP_RESTORE, 0);
    if (copStep()) {
        copSel_ = copRead(0x06, 2) >> 8;
        copDone();
    }
    const uint32_t r = copSel_;
    if (r == 0x01) return copPass(1), copSuspend(COP_RESTORE, false);
    if (r >= 0x02 && r <= 0x0f) return copFormatError();
    const uint32_t format = copFormat_ >> 8u;
    const uint32_t size = format >= 0x10 ? copFormat_ & 0xffu : 0;
    if (size & 3) return copFormatError();
    const int mode = (copOp_ >> 3) & 7, reg = copOp_ & 7;
    const bool prog = mode == 7 && (reg == 2 || reg == 3);
    for (uint32_t i = 4; i < 4 + size; i += 4) {
        if (copStep()) {
            copHeld_ = read<4>(copEa_ + i, prog);
            copDone();
        }
        if (copStep()) {
            copWrite(0x10, 4, copHeld_);
            copDone();
        }
    }
    if (mode == 3 && copStep()) {
        a_[reg] += 4 + size;
        copDone();
    }
    if (copStep()) {
        prefetch();
        copEnd(3, 1, 1); // UM81 Table 8-23
        copDone();
    }
}

} // namespace detail
} // namespace m68k
