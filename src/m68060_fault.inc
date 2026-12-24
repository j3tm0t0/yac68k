// MC68060: access errors, Core<MODEL> with MODEL == 6 (included from m68k_core.inc): bus errors and the faults of the
// MMUs, frame $4 with the fault status long word (FSLW). Source: M68060 User's Manual (UM60) 8-5, 8-6 and 8-21 to 8-28.
// The bus cycles are the code of the 68040 (src/m68040_fault.inc), but every access that fails, also a write, ends its
// instruction, which starts again after RTE (UM60 8-21): RTE reads only the SR, the PC and the format.
//
// So the registers go back to what they were when the instruction began. They are all copied then
// (rememberRegisters060()), not one by one as on the 68040, because an instruction that writes has changed its
// condition codes, and MOVEM its registers. Exception processing notes the SR and the stack pointers in addition
// (rememberSystem040()): the exception comes again after RTE; but a trace exception is lost, as the traced instruction
// is complete and the frame has no bit for it (a choice).
//
// Bus errors on buffered writes are different (UM60 8-27, 8-28): the write is lost, and the access error comes after
// the instruction, with the address of the next one (writeFaults_, finishWrites060()). They are
// - writes through the store buffer: with ESB in the CACR, unless the page is noncachable precise or the operand
//   locked. There is no buffer here, as every other bus access would wait until it is empty (5-14). Of a write in
//   several bus cycles, those after the one that failed are done
// - pushes of dirty lines, and the write of MOVE16 to a page that is not noncachable precise (8-27), with or without
//   ESB; the bus cycles after the error are not done
// Only the first one is reported, with SBE and PBE if there was one of each kind. It replaces the trace exception of
// the instruction (8-28). Choices:
// - A copyback write that goes to memory (the data cache is off, or NAD) is buffered too: 8-27 counts copyback to the
//   imprecise modes. MOVES with the function codes 0, 3, 4 and 7 is not
// - If a later access of the same instruction has a fault, or it ends in an address error, the frame is that of the
//   first write, but the instruction starts again
// - The writes of exception processing are not buffered; a push that fails there ends it, and it starts again after RTE
// - The FSLW has WE too, and for a push SIZE = 11, TT and TM = 0. The address is that of the operand, for a push the
//   physical one of the line ("meaningless", 8-28)
// - A line whose push failed is as after a push without an error

namespace m68k {
namespace detail {

// Before each instruction. The copies are those of the 68010, which has another use for them
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::rememberRegisters060() {
    for (int i = 0; i < 8; i++) snapD_[i] = d_[i];
    for (int i = 0; i < 8; i++) snapA_[i] = a_[i];
    snapFlags_[0] = flagX_;
    snapFlags_[1] = flagN_;
    snapFlags_[2] = flagZ_;
    snapFlags_[3] = flagV_;
    snapFlags_[4] = flagC_;
    undo040_ = UNDO_REGISTERS;
}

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
        if (op & 0x100) return mode != 1 && size != 0; // BCHG, BCLR, BSET Dn; not BTST and MOVEP
        if ((op & 0xf00) == 0x800) return size != 0;   // the same with #n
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
        if (size != 3) return false;
        if (!(op & 0x800)) return true; // the shifts of a word
        return (op & 0x700) == 0x200 || (op & 0x700) == 0x400 || (op & 0x700) >= 0x600; // BFCHG, BFCLR, BFSET, BFINS
    default: return false;
    }
}

// For writeSlow040(): both pages of the operand are translated before its first bus cycle
template <int MODEL> void Core<MODEL>::writeSlow060(uint32_t addr, uint32_t v, int size, int fc, bool fast) {
    noteAccess040(addr, size, v, fc, true);
    if (!busLocked_) // TAS and CAS: checkLocked040() has done it
        if (const uint8_t why = locate040(addr, size, fc, true)) atcFault040(why);
    const M68060Unit& u = *unit060_;
    const int rest = size - u.firstPart_;
    writeData040(u.physical_[0], v >> (8 * rest), u.firstPart_, fc, fast, u.mode_[0]);
    if (rest) writeData040(u.physical_[1], v, rest, fc, fast, u.mode_[1]);
}

// A part of a write that goes to memory, for writeData040(). The 68060 goes through the store buffer or, if a bus error
// has to start the instruction again, not; false is only for the 68040
template <int MODEL>
bool Core<MODEL>::writeMemory040(uint32_t pa, uint32_t v, int left, int fc, bool fast, uint8_t mode) {
    if (MODEL != 6) return tryWrite040(pa, v, left, fc, fast);
    const bool precise = mode == Unit040::NONCACHABLE || mode == Unit040::BYPASS || locked040() || exception040();
    if (precise || !(cacr_ & CACR060_ESB)) {
        writeRest040(pa, v, left, fc, fast);
        return true;
    }
    while (left > 0 && !tryWrite040(pa, v, left, fc, fast)) {
        const M68060Unit& u = *unit060_;
        const uint32_t fslw = faultStatus060() | FSLW_SBE;
        late060(fslw, undo040_ & UNDO_FIELD ? u.fieldAddr_ : u.access_.addr);
        const int done = (int)(u.cycleAddr_ - pa); // go on after the bus cycle that failed
        const int n = done + pieceBytes040(u.cycleAddr_, left - done);
        pa += (uint32_t)n;
        left -= n;
    }
    return true;
}

// A bus error on a buffered write or a push
template <int MODEL> void Core<MODEL>::late060(uint32_t fslw, uint32_t addr) {
    M68060Unit& u = *unit060_;
    if (writeFaults_) {
        u.late_ |= fslw & (FSLW_SBE | FSLW_PBE);
        return;
    }
    u.late_ = fslw;
    u.lateAddr_ = addr;
    writeFaults_ = 1;
}

// A push of a dirty line failed. In exception processing it ends that; after a second fault the CPU halts
template <int MODEL> void Core<MODEL>::latePush060() {
    if (!inGroup0_) late060(FSLW_PBE | FSLW_WRITE | FSLW_LONG | FSLW_WORD | FSLW_WE, unit060_->pushAddr_);
    if (exception040()) pushFault040();
}

// The write of MOVE16, whose line is in the push buffer
template <int MODEL> void Core<MODEL>::moveLine060(int fc, uint8_t mode) {
    M68060Unit& u = *unit060_;
    u.access_.why = Unit040::LINE;
    if (mode == Unit040::NONCACHABLE || locked040()) writePush040(fc);
    else if (!pushCycles040(fc)) late060(faultStatus060() | FSLW_PBE, u.access_.addr);
    u.access_.why = 0;
}

// The line of pa could not be read as far as the operand needs it: fillCount_ long words, the first one that of pa
template <int MODEL> void Core<MODEL>::fillFault060(uint32_t pa) {
    M68060Unit& u = *unit060_;
    u.cycleAddr_ = u.fillCount_ ? (pa & ~3u) + 4u * u.fillCount_ : pa;
    if (!inGroup0_) u.access_.why = Unit040::FILL;
    group0(2, u.access_.addr, u.access_.write, u.access_.fc);
}

// The end of an instruction with a bus error on a buffered write or a push
template <int MODEL> void Core<MODEL>::finishWrites060() {
    writeFaults_ = 0;
    undo040_ = 0;
    updateSlow040();
    accessError060(pc_, unit060_->lateAddr_, unit060_->late_);
    finishTiming020();
}

// Why a long word of instructions could not be read, for the time when one of its words is used (needWord040())
template <int MODEL> void Core<MODEL>::noteFetch060(bool atc) {
    M68060Unit& u = *unit060_;
    u.fetchFault_ = atc ? u.fault_ : FSLW_RE | (translate040_ ? u.fault_ & mmu060::TTR : 0);
}

// The FSLW of the access in access_ (UM60 8-22 to 8-24). Choices:
// - LK is set for every bus error of a table search, as 8-22 lists the table searches as locked
// - An instruction fetch has SIZE = long
// - A copyback write whose line cannot be read has RW = write, or both, and RE
// - A bit field in more than one byte has SIZE = long if it is not in 2 bytes; the two parts of one in 5 bytes are the
//   first and a later access of one operand
template <int MODEL> uint32_t Core<MODEL>::faultStatus060() const {
    const M68060Unit& u = *unit060_;
    const Unit040::Access& a = u.access_;
    uint32_t v = (uint32_t)(a.fc & 7) << 16;
    if ((a.fc & 3) == 2) { // MOVES has no such function code left
        uint32_t why = u.fetchFault_;
        if (!why) why = a.why ? mmu060::PF : FSLW_RE; // it came with loadState()
        return v | why | (why & mmu060::TWE ? FSLW_LK : 0) | FSLW_READ | FSLW_LONG | FSLW_IO |
               (u.extensionWord_ ? FSLW_MA : 0);
    }
    if ((a.fc & 3) != 1) v |= FSLW_ALTERNATE;
    v |= modified060(a.addr) ? FSLW_READ | FSLW_WRITE : a.write ? FSLW_WRITE : FSLW_READ;
    const bool field = (undo040_ & UNDO_FIELD) != 0; // of 5 bytes
    const bool line = (a.why & Unit040::LINE) != 0; // MOVE16: SIZE = 11, TT = 01
    v |= line ? FSLW_LONG | FSLW_WORD | FSLW_LINE : field || a.size > 2 ? FSLW_LONG : a.size == 2 ? FSLW_WORD : 0;
    if (locked040() || (a.why & Unit040::LOCKED)) v |= FSLW_LK;
    bool later = field && a.addr != u.fieldAddr_;
    if (a.why & Unit040::ATC_FAULT) { // a fault of the MMU
        v |= u.fault_;
        if (u.fault_ & mmu060::TWE) v |= FSLW_LK;
        if (a.why & Unit040::SECOND_PAGE) later = true;
    } else {
        v |= a.write && !(a.why & Unit040::FILL) ? FSLW_WE : FSLW_RE;
        if (line) return v | u.fault_; // TTR
        // Of a byte there is one bus cycle, which TAS does not note
        const uint32_t before = a.size > 1 ? u.cycleAddr_ - (slow040_ ? u.physical_[0] : a.addr) : 0;
        if (before) later = true;
        if (slow040_) v |= u.matched_[before >= u.firstPart_ ? 1 : 0];
    }
    return later ? v | FSLW_MA : v;
}

// Frame $4 with vector 2 (UM60 8-21), and the handler
template <int MODEL> void Core<MODEL>::accessError060(uint32_t pc, uint32_t addr, uint32_t fslw) {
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
    const bool late = writeFaults_ != 0; // a buffered write or a push before this access
    const uint32_t fslw = late ? u.late_ : faultStatus060();
    // An extension word is reported with the address of the first word (UM60 8-22), a bit field with that of the field
    uint32_t addr = u.access_.addr;
    if (late) addr = u.lateAddr_;
    else if (fslw & FSLW_IO) addr = frameInstr_;
    else if (undo040_ & UNDO_FIELD) addr = u.fieldAddr_;
    if (busLocked_) lockBus(false);
    const int interrupt = undo040_ & UNDO_INTERRUPT ? imask_ : 0;
    undoInstr040();
    const uint32_t pc = undo040_ & UNDO_SYSTEM ? u.undoPc_ : frameInstr_;
    unit060_->access_.why = 0;
    writeFaults_ = 0;
    updateSlow040();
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
