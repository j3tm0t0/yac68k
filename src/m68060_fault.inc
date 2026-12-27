// MC68060: access errors, Core<MODEL> with MODEL == 6 (included from m68k_core.inc): bus errors and the faults of the
// MMUs, frame $4 with the fault status long word (FSLW). Source: M68060 User's Manual (UM60) 8-5, 8-6 and 8-21 to 8-28.
// The bus cycles are the code of the 68040 (src/m68040_fault.inc), but every access that fails, also a write, ends its
// instruction, which starts again after RTE (UM60 8-21): RTE reads only the SR, the PC and the format.
//
// So the registers go back to what they were when the instruction began. They are all copied then (beginInstruction(),
// shared with the 68010 and 68020), not one by one as on the 68040, because an instruction that writes has changed its
// condition codes, and MOVEM its registers. Exception processing notes the SR and the stack pointers in addition
// (rememberSystem040()): the exception comes again after RTE; but a trace exception is lost, as the traced instruction
// is complete and the frame has no bit for it (a choice).
//
// The exception are the bus errors on buffered writes (UM60 8-27, 8-28): the write is lost, and the access error comes
// after the instruction, with the address of the next one (writeFaults_, finishWrites060()). They are
// - writes through the store buffer (writeBuffered060()), with SBE: with ESB in the CACR, unless the page is
//   noncachable precise or the operand locked. Of a write in several bus cycles, those after the one that failed are
//   done
// - pushes of dirty lines, and the write of MOVE16 to a page that is not noncachable precise (8-27), with PBE, with or
//   without ESB. The bus cycles after the error are not done
// Neither buffer is there, as every other bus access would wait until they are empty (5-14).
// If the instruction does not get to its end, because of another access error, an odd branch target or a trap, the
// error of the write comes instead, and the instruction starts again, so that the other exception comes then (a choice:
// UM60 8-28 discards the other exception, and says that the PC has no relationship to the write). More choices:
// - A copyback write that goes to memory (the data cache is off, or NAD) is buffered too: 8-27 counts copyback to the
//   imprecise modes. MOVES with the function codes 0, 3, 4 and 7 is not
// - The writes of exception processing are not buffered; a push that fails there ends it, and it starts again after RTE
// - The FSLW has WE too, and for a push SIZE = 11, TT and TM = 0. The address is that of the operand, for a push the
//   physical one of the line ("meaningless", 8-28)
// - A line whose push failed is as after a push without an error

namespace m68k {
namespace detail {

// For undoInstr040(), after the SR and the stack pointers of UNDO_SYSTEM. Not after an interrupt or a trace exception,
// which come between two instructions
template <int MODEL> void Core<MODEL>::undoRegisters060() {
    if (!(undo040_ & UNDO_REGISTERS)) return;
    for (int i = 0; i < 8; i++) d_[i] = snapD_[i];
    for (int i = 0; i < 8; i++) a_[i] = snapA_[i];
    flagX_ = snapFlags_[0];
    flagN_ = snapFlags_[1];
    flagZ_ = snapFlags_[2];
    flagV_ = snapFlags_[3];
    flagC_ = snapFlags_[4];
}

// Whether the operand at addr, which the instruction reads or writes now, is one that it reads and writes: RW = 11 in
// the FSLW (UM60 8-23). Not the pointer of a memory indirect mode, nor the first operand of the forms with two -(An)
template <int MODEL> bool Core<MODEL>::modified060(uint32_t addr) const {
    if (MODEL != 6 || (undo040_ & (UNDO_REGISTERS | UNDO_SYSTEM | UNDO_POINTER)) != UNDO_REGISTERS) return false;
    const uint16_t op = t020_.op; // not curOp_: MOVE to -(An) changes that
    const int size = (op >> 6) & 3, mode = (op >> 3) & 7, x = (op >> 9) & 7;
    if (mode == 0) return false;
    switch (op >> 12) {
    case 0x0:
        if (op & 0x100) return size != 0; // BCHG, BCLR, BSET Dn; not BTST
        if ((op & 0xf00) == 0x800) return size != 0; // the same with #n
        if (size == 3) return (op & 0x800) != 0;       // CAS; CHK2 and CMP2 have no write
        return (op & 0xf00) != 0xc00 && (op & 0xf00) != 0xe00; // ORI, ANDI, SUBI, ADDI, EORI; not CMPI and MOVES
    case 0x4:
        if ((op & 0x100) || mode == 1) return false; // mode 1: LINK.L
        // NEGX, NEG, NOT; NBCD, TAS
        return (size != 3 && ((op & 0xf00) == 0 || (op & 0xf00) == 0x400 || (op & 0xf00) == 0x600)) ||
               (op & 0xffc0) == 0x4800 || (op & 0xffc0) == 0x4ac0;
    case 0x5: return size != 3; // ADDQ, SUBQ
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd:
        if (!(op & 0x100) || size == 3) return false;
        if (mode != 1) return true; // OR, SUB, EOR, AND, ADD Dn,<ea>
        // SBCD, SUBX, ABCD, ADDX -(Ay),-(Ax): not PACK, UNPK, CMPM, EXG. The operand at Ax is the second one: with
        // the same register for both, that at the lower address
        if ((op >> 12) == 0xb || (((op >> 12) == 0x8 || (op >> 12) == 0xc) && size != 0)) return false;
        return addr == a_[x] && (x == (op & 7) ? snapA_[x] - addr > (x == 7 && size == 0 ? 2u : 1u << size)
                                              : addr != snapA_[x]);
    case 0xe:
        if (!(op & 0x800)) return true; // the shifts of a word; those of a register have no operand to ask about
        return (op & 0x700) == 0x200 || (op & 0x700) == 0x400 || (op & 0x700) >= 0x600; // BFCHG, BFCLR, BFSET, BFINS
    default: return false;
    }
}

// For writeSlow040(): both pages of the operand are translated before its first bus cycle
template <int MODEL> void Core<MODEL>::writeSlow060(uint32_t addr, uint32_t v, int size, int fc, bool fast) {
    if (lock060_) fast = false; // an operand of the lock of BUSCR goes to the Bus, as those of CAS
    if (fast && translate040_ && !dataCache040()) {
        if (uint8_t* p = hostOperand040(addr, size, fc, Unit040::HOST_WRITE)) {
            for (int i = size - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
    }
    noteAccess040(addr, size, v, fc, true);
    if (!busLocked_) // of TAS and CAS checkLocked040() has done it
        if (const uint8_t why = locate040(addr, size, fc, true)) atcFault040(why);
    const M68060Unit& u = *unit060_;
    misaligned060(addr, size, u.mode_[0], true); // src/m68060_timing.inc
    const int rest = size - u.firstPart_;
    const bool held = holdLock060();
    writeData040(u.physical_[0], v >> (8 * rest), u.firstPart_, fc, fast, u.mode_[0]);
    if (rest) writeData040(u.physical_[1], v, rest, fc, fast, u.mode_[1]);
    endOperand060(held);
}

// n bytes of the operand in progress, on its first or second page, at pa: through the data cache with that page's mode
template <int MODEL>
void Core<MODEL>::writePart060(int page, uint32_t pa, uint32_t v, int n, int fc, bool fast) {
    writeData040(pa, v, n, fc, fast, unit060_->mode_[page]);
}

// A part of a write that goes to memory, for writeData040(). False is only for the 68040
template <int MODEL>
bool Core<MODEL>::writeMemory040(uint32_t pa, uint32_t v, int left, int fc, bool fast, uint8_t mode) {
    if (MODEL != 6) return tryWrite040(pa, v, left, fc, fast);
    if (buffered060(fc, mode)) return writeBuffered060(pa, v, left, fc, fast), true;
    unit060_->time_.kind = Timing060::PRECISE; // the instruction waits for it (src/m68060_timing.inc)
    writeRest040(pa, v, left, fc, fast);
    unit060_->time_.kind = Timing060::NONE;
    return true;
}

// The last left bytes of a write that goes through the store buffer, at pa. The buffer itself is not modelled, as the
// order on the bus is that of the program; but a bus error comes after the instruction, and the other writes are done
template <int MODEL>
void Core<MODEL>::writeBuffered060(uint32_t pa, uint32_t v, int left, int fc, bool fast) {
    unit060_->time_.kind = Timing060::BUFFERED; // beside the instruction (src/m68060_timing.inc)
    while (left > 0) {
        const int n = pieceBytes040(pa, left);
        const uint32_t part = v >> (8 * (left - n));
        CycleClass c;
        if (fast && cyclePage(pa, fc, true, c) && !failsAgain060(pa, true)) {
            writeRest040(pa, part, n, fc, fast); // cannot fail
        } else if (!tryWrite040(pa, part, n, fc, fast)) {
            const M68060Unit& u = *unit060_;
            lose060(faultStatus060() | FSLW_SBE, undo040_ & (UNDO_FIELD | UNDO_DOUBLE) ? u.fieldAddr_ : u.access_.addr);
        }
        pa += (uint32_t)n;
        left -= n;
    }
    unit060_->time_.kind = Timing060::NONE;
}

// The bus cycle of a buffered write of S bytes, for the blocks. False: bus error, and nothing else has been done: the
// instruction comes again, and failAgain060() gives its write the same end
template <int MODEL> bool Core<MODEL>::busStore060(uint32_t pa, uint32_t v, int size) {
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        busWriteCycle(pa, size, v, fcData());
        inIack_ = false;
        return true;
    }
}
// The same for a read, and readAgain060()
template <int MODEL> bool Core<MODEL>::busLoad060(uint32_t pa, uint32_t& v, int size) {
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        v = busReadCycle(pa, size, fcData());
        inIack_ = false;
        return true;
    }
}
template <int MODEL> void Core<MODEL>::readAgain060(uint32_t pa, int fc) {
    unit060_->failed_ = M68060Unit::FAILED_NONE;
    cycles_ += unit060_->failedWaits_;
    busError(pa, false, fc);
}
template <int MODEL> void Core<MODEL>::failAgain060(uint32_t pa, int fc) {
    unit060_->failed_ = M68060Unit::FAILED_NONE;
    cycles_ += unit060_->failedWaits_;
    busError(pa, true, fc); // (to tryWrite040(), if it is buffered)
}

// A buffered write or a push is lost: the FSLW and the address for the frame. The first one counts, but SBE and PBE are
// both set if there was one of each kind
template <int MODEL> void Core<MODEL>::lose060(uint32_t fslw, uint32_t addr) {
    M68060Unit& u = *unit060_;
    if (writeFaults_) {
        u.lostStatus_ |= fslw & (FSLW_SBE | FSLW_PBE);
        return;
    }
    writeFaults_ = 1;
    u.lostStatus_ = fslw;
    u.lostAddr_ = addr;
}

// A push of a dirty line failed. In exception processing it ends that; after a second fault the CPU halts
template <int MODEL> void Core<MODEL>::latePush060() {
    const uint32_t lock = locked040() ? FSLW_LK : 0; // not for the lines of TAS and CAS: they go before the lock
    if (!inGroup0_) lose060(lock | FSLW_PBE | FSLW_WRITE | FSLW_LONG | FSLW_WORD | FSLW_WE, unit060_->pushAddr_);
    if (exception040()) pushFault040();
}

// The write of MOVE16, whose line is in the push buffer
template <int MODEL> void Core<MODEL>::moveLine060(int fc, uint8_t mode) {
    M68060Unit& u = *unit060_;
    u.access_.why = Unit040::LINE;
    if (mode == Unit040::NONCACHABLE || locked040()) {
        lockOperand060();
        writePush040(fc, !lock060_);
        lockWritten060();
    } else if (!pushCycles040(fc)) lose060(faultStatus060() | FSLW_PBE, u.access_.addr);
    u.access_.why = 0;
}

// The line of pa could not be read as far as the operand needs it: fillCount_ long words, the first one that of pa. Not
// in exception processing: its accesses make no new line
template <int MODEL> void Core<MODEL>::fillFault060(uint32_t pa) {
    M68060Unit& u = *unit060_;
    u.cycleAddr_ = u.fillCount_ ? (pa & ~3u) + 4u * u.fillCount_ : pa;
    u.access_.why = Unit040::FILL;
    group0(2, u.access_.addr, u.access_.write, u.access_.fc);
}

// The access error after an instruction with a buffered write that failed: the PC is that of the next instruction, and
// the write is lost. A trace exception of the instruction does not come: the error takes the place of every other
// exception (UM60 8-28)
template <int MODEL> void Core<MODEL>::finishWrites060() {
    writeFaults_ = 0;
    updateSlow040();
    undo040_ = 0;
    accessError060(pc_, unit060_->lostAddr_, unit060_->lostStatus_);
    finishTiming020();
}

// Why a long word of instructions could not be read, for the time when one of its words is used (needWord040())
template <int MODEL> void Core<MODEL>::noteFetch060(bool atc) {
    M68060Unit& u = *unit060_;
    u.fetchFault_ = atc ? u.fault_ : FSLW_RE | (translate040_ ? u.fault_ & mmu060::TTR : 0);
    if (locked040()) u.fetchFault_ |= FSLW_LK; // when the word was fetched, not when it is used
}

// The FSLW of the access in access_ (UM60 8-22 to 8-24). Choices:
// - LK is that of the access that failed: every one while BUSCR.L is set, instruction fetches and pushes too; else the
//   operand of TAS and CAS, and of a table search only its locked read-modify-write (Figure 4-9), which
//   searchTables040() notes. 8-22 lists "table searches" without more. The translation for TAS and CAS and the pushes
//   of their lines come before their lock
// - An instruction fetch has SIZE = long
// - A copyback write whose line cannot be read has RW = write, or both, and RE
// - A bit field in more than one byte has SIZE = long if it is not in 2 bytes; the two parts of one in 5 bytes are the
//   first and a later access of one operand
// - A double precision operand has SIZE = double ("the original access size"), though the core accesses it as two long
//   words. It is misaligned if its address is not a multiple of 8; what is beyond the next one is the later access.
//   Extended precision and packed decimal operands and FMOVEM: the manual has no size for them, so each long word is an
//   operand
template <int MODEL> uint32_t Core<MODEL>::faultStatus060() const {
    const M68060Unit& u = *unit060_;
    const Unit040::Access& a = u.access_;
    uint32_t v = (uint32_t)(a.fc & 7) << 16;
    if ((a.fc & 3) == 2) { // MOVES has no such function code left
        uint32_t why = u.fetchFault_;
        if (!why) why = a.why ? mmu060::PF : FSLW_RE; // it came with loadState()
        return v | why | FSLW_READ | FSLW_LONG | FSLW_IO | (u.extensionWord_ ? FSLW_MA : 0);
    }
    if ((a.fc & 3) != 1) v |= FSLW_ALTERNATE;
    v |= modified060(a.addr) ? FSLW_READ | FSLW_WRITE : a.write ? FSLW_WRITE : FSLW_READ;
    const bool field = (undo040_ & UNDO_FIELD) != 0; // of 5 bytes
    const bool line = (a.why & Unit040::LINE) != 0; // MOVE16: SIZE = 11, TT = 01
    v |= line ? FSLW_LONG | FSLW_WORD | FSLW_LINE : field || a.size > 2 ? FSLW_LONG : a.size == 2 ? FSLW_WORD : 0;
    if (locked040()) v |= FSLW_LK; // not for the translation of TAS and CAS, which comes before their lock
    bool later = field && a.addr != u.fieldAddr_;
    if (a.why & Unit040::ATC_FAULT) { // a fault of the MMU
        v |= u.fault_;
        if (a.why & Unit040::SECOND_PAGE) later = true;
    } else {
        v |= a.write && !(a.why & Unit040::FILL) ? FSLW_WE : FSLW_RE;
        if (line) return v | u.fault_; // TTR
        // Of a byte there is one bus cycle, which TAS does not note
        const uint32_t before = a.size > 1 ? u.cycleAddr_ - (slow040_ ? u.physical_[0] : a.addr) : 0;
        if (before) later = true;
        if (slow040_) v |= u.matched_[before >= u.firstPart_ ? 1 : 0];
    }
    if (undo040_ & UNDO_DOUBLE) {
        v |= FSLW_LONG | FSLW_WORD; // SIZE = 11
        // The bytes of the long word in access_ before the one that failed. On the second page the difference of the
        // physical addresses is another number, but not a small one: always a later access
        const uint32_t done = !(a.why & Unit040::ATC_FAULT) ? u.cycleAddr_ - (slow040_ ? u.physical_[0] : a.addr)
                              : a.why & Unit040::SECOND_PAGE ? u.firstPart_
                              : 0;
        later = a.addr + done - u.fieldAddr_ >= 8 - (u.fieldAddr_ & 7);
    }
    return later ? v | FSLW_MA : v;
}

// Before the accesses to a double precision operand at addr. The caller clears UNDO_DOUBLE after them
template <int MODEL> void Core<MODEL>::beginDouble060(uint32_t addr) {
    unit060_->fieldAddr_ = addr;
    undo040_ |= UNDO_DOUBLE;
}

// Frame $4 with vector 2 (UM60 8-21), and the handler
template <int MODEL> void Core<MODEL>::accessError060(uint32_t pc, uint32_t addr, uint32_t fslw) {
    if (unit060_->buscr_) exceptionBuscr060(); // src/m68k_state.cpp
    inGroup0_ = true; // another bus error from here on halts
    faultTiming020(2);
    faultPcSet_ = faultNotInstr_ = false;
    const uint32_t old = getSR();
    stopped_ = false;
    updateAttention();
    setSupervisor(true);
    tflag_ = false;
    idle(8);
    const uint32_t sp = a_[7] -= 16;
    this->template write<4>(sp, old << 16 | pc >> 16);
    this->template write<4>(sp + 4, pc << 16 | formatWord(4, 2));
    this->template write<4>(sp + 8, addr);
    this->template write<4>(sp + 12, fslw);
    jumpVector(readVector(2));
    faultPcSet_ = false;
    inGroup0_ = false;
}

// For restart040(): the access in access_ failed
template <int MODEL> void Core<MODEL>::restart060() {
    const M68060Unit& u = *unit060_;
    uint32_t fslw = faultStatus060();
    // The address is the operand's, "regardless of which bus cycle actually faulted", and for an extension word that of
    // the opword (UM60 8-22, 8.4.4.2); MA says that it was a later bus cycle or an extension word
    uint32_t addr = u.access_.addr;
    if (fslw & FSLW_IO) addr = frameInstr_;
    else if (undo040_ & (UNDO_FIELD | UNDO_DOUBLE)) addr = u.fieldAddr_;
    if (writeFaults_) { // an earlier buffered write or push of this instruction failed: that error comes now
        fslw = u.lostStatus_;
        addr = u.lostAddr_;
        writeFaults_ = 0;
        updateSlow040();
    }
    if (busLocked_) lockBus(false);
    const int interrupt = undo040_ & UNDO_INTERRUPT ? imask_ : 0;
    undoInstr040();
    const uint32_t pc = undo040_ & UNDO_SYSTEM ? u.undoPc_ : frameInstr_;
    unit060_->access_.why = 0;
    undo040_ = 0; // the frame is not an operand of the instruction
    accessError060(pc, addr, fslw);
    if (interrupt) { // as on the 68040 (restart040()): the interrupt comes again only after RTE
        if (interrupt == 7 && imask_ == 7) nmiPending_ = true;
        imask_ = interrupt;
        updateAttention();
    }
    YAC68K_LONGJMP(abort_, 1);
}

} // namespace detail
} // namespace m68k
