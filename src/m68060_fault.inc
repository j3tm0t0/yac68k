// MC68060: access errors, Core<MODEL> with MODEL == 6 (included from m68k_core.inc): bus errors and the faults of the
// MMUs, frame $4 with the fault status long word (FSLW). Source: M68060 User's Manual (UM60) 8-5, 8-6 and 8-21 to 8-28.
// The bus cycles are the code of the 68040 (src/m68040_fault.inc), but every access that fails, also a write, ends its
// instruction, which starts again after RTE (UM60 8-21): RTE reads only the SR, the PC and the format.
//
// The exception is a bus error on a buffered write (writeBuffered060()): it comes after the instruction, with SBE. If
// the instruction does not get to its end, because of another access error, an odd branch target or a trap, the error
// of the write comes instead, and the instruction starts again, so that the other exception comes then (a choice: UM60
// 8-28 discards the other exception, and says that the PC has no relationship to the write).
//
// So the registers go back to what they were when the instruction began. They are all copied then
// (rememberRegisters060()), not one by one as on the 68040, because an instruction that writes has changed its
// condition codes, and MOVEM its registers. Exception processing notes the SR and the stack pointers in addition
// (rememberSystem040()): the exception comes again after RTE; but a trace exception is lost, as the traced instruction
// is complete and the frame has no bit for it (a choice).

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
    noteAccess040(addr, size, v, fc, true);
    if (!busLocked_) // of TAS and CAS checkLocked040() has done it
        if (const uint8_t why = locate040(addr, size, fc, true)) atcFault040(why);
    const M68060Unit& u = *unit060_;
    const int rest = size - u.firstPart_;
    writePart060(0, u.physical_[0], v >> (8 * rest), u.firstPart_, fc, fast);
    writePart060(1, u.physical_[1], v, rest, fc, fast);
}

// n bytes of the operand in progress, on its first or second page, at pa. Each page has its own cache mode
template <int MODEL>
void Core<MODEL>::writePart060(int page, uint32_t pa, uint32_t v, int n, int fc, bool fast) {
    if (buffered060(fc, unit060_->mode_[page])) return writeBuffered060(pa, v, n, fc, fast);
    writeRest040(pa, v, n, fc, fast);
}

// The last left bytes of a write that goes through the store buffer, at pa: with ESB in the CACR, on a write-through or
// a cache-inhibited imprecise page (UM60 5-14, 8-27). The buffer itself is not modelled, as the order on the bus is
// that of the program; but a bus error comes after the instruction, and the other writes are done. The first one counts
template <int MODEL>
void Core<MODEL>::writeBuffered060(uint32_t pa, uint32_t v, int left, int fc, bool fast) {
    while (left > 0) {
        const int n = pieceBytes040(pa, left);
        const uint32_t part = v >> (8 * (left - n));
        if (!tryWrite040(pa, part, n, fc, fast) && !writeFaults_) {
            writeFaults_ = 1;
            unit060_->lostAddr_ = undo040_ & (UNDO_FIELD | UNDO_DOUBLE) ? unit060_->fieldAddr_ : unit060_->access_.addr;
            unit060_->lostStatus_ = faultStatus060() | FSLW_SBE;
        }
        pa += (uint32_t)n;
        left -= n;
    }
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
}

// The FSLW of the access in access_ (UM60 8-22 to 8-24). Choices:
// - LK is that of the access that failed: the operand of TAS and CAS, and of a table search only its locked
//   read-modify-write (Figure 4-9), which searchTables040() notes. 8-22 lists "table searches" without more. The
//   translation for TAS and CAS comes before their lock
// - An instruction fetch has SIZE = long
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
    v |= field || a.size > 2 ? FSLW_LONG : a.size == 2 ? FSLW_WORD : 0;
    if (busLocked_) v |= FSLW_LK;
    bool later = field && a.addr != u.fieldAddr_;
    if (a.why) { // a fault of the MMU
        v |= u.fault_;
        if (a.why & Unit040::SECOND_PAGE) later = true;
    } else {
        v |= a.write ? FSLW_WE : FSLW_RE;
        // Of a byte there is one bus cycle, which TAS does not note
        const uint32_t before = a.size > 1 ? u.cycleAddr_ - (slow040_ ? u.physical_[0] : a.addr) : 0;
        if (before) later = true;
        if (slow040_) v |= u.matched_[before >= u.firstPart_ ? 1 : 0];
    }
    if (undo040_ & UNDO_DOUBLE) {
        v |= FSLW_LONG | FSLW_WORD; // SIZE = 11
        // The bytes of the long word in access_ before the one that failed. On the second page the difference of the
        // physical addresses is another number, but not a small one: always a later access
        const uint32_t done = !a.why ? u.cycleAddr_ - (slow040_ ? u.physical_[0] : a.addr)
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
    if (writeFaults_) { // an earlier write of this instruction failed in the store buffer: that error comes now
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
