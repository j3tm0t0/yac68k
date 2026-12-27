// MC68060: the integer instructions that differ from the 68040's, Core<MODEL> with MODEL == 6 (included from
// m68k_ops.inc; sources: src/m68060_core.inc). The line F words are sorted by privileged060().

namespace m68k {
namespace detail {

// MOVEC (UM60 D-22, D-23): SFC, DFC, CACR, TC, ITT0, ITT1, DTT0, DTT1, BUSCR, USP, VBR, URP, SRP
// and PCR. There is no MSP, ISP, MMUSR or CAAR: another code is an illegal instruction (D-23, 11-4). Bits that a
// register does not have are ignored on a write and read 0 (D-22). CABC and CUBC of the CACR clear the branch cache
// and read 0. The identification and the revision of the PCR ignore writes (UM60 3-5).
// An unknown code is the illegal instruction exception also in user mode: Table 8-3 puts it (2.2) before the privilege
// violation (2.3)
template <int MODEL> void Core<MODEL>::movec060(uint16_t op) {
    useWord(pc_ + 2);
    const uint16_t ext = irc_;
    const int code = ext & 0xfff; // the timing's row: SFC, DFC, USP, VBR, PCR or the others (src/m68060_timing.inc)
    t020_.var = !(code <= 1 || code == 0x800 || code == 0x801 || code == 0x808);
    M68060Unit& u = *unit060_;
    Mmu060Registers& m = u.mmu_;
    uint32_t* reg = nullptr; // where the register is, and the bits that it has
    uint32_t bits = 0xffffffff;
    switch (ext & 0xfff) {
    case 0x000: reg = &sfc_, bits = 7; break;
    case 0x001: reg = &dfc_, bits = 7; break;
    case 0x002: reg = &cacr_, bits = cacrBits(Model::M68060); break;
    case 0x003: reg = &m.tc, bits = TC060_BITS; break;
    case 0x004: reg = &m.itt0, bits = TT040_BITS; break;
    case 0x005: reg = &m.itt1, bits = TT040_BITS; break;
    case 0x006: reg = &m.dtt0, bits = TT040_BITS; break;
    case 0x007: reg = &m.dtt1, bits = TT040_BITS; break;
    case 0x008: reg = &u.buscr_, bits = BUSCR_BITS; break;
    case 0x800: reg = &inactiveSp_; break; // the USP, as S = 1
    case 0x801: reg = &vbr_; break;
    case 0x806: reg = &m.urp, bits = RP040_BITS; break;
    case 0x807: reg = &m.srp, bits = RP040_BITS; break;
    case 0x808: reg = &u.pcr_, bits = PCR060_BITS; break;
    default: return opIllegal(op);
    }
    if (!sflag_) return privilegeViolation();
    readExt();
    uint32_t& rn = (ext & 0x8000) ? a_[(ext >> 12) & 7] : d_[(ext >> 12) & 7];
    if (op & 1) {
        if (reg == &u.buscr_) writeBuscr060(rn & bits); // src/m68k_state.cpp
        else *reg = rn & bits;
        if (reg == &cacr_ && (rn & (CACR060_CABC | CACR060_CUBC))) u.clearBranches(!(rn & CACR060_CABC));
        updateTranslate060();
        // The instructions after a change of the translation come through the new one (a choice, as on the 68040)
        const int c = ext & 0xfff; // TC, the TTRs, URP and SRP
        if ((c >= 0x003 && c <= 0x007) || c == 0x806 || c == 0x807) return refetch();
    } else {
        rn = reg == &u.pcr_ ? pcr060() : *reg;
    }
    prefetch();
}

// The line F words of the 68060 that are privileged (UM60 8-9, 8.2.5): PFLUSH $F500-$F51F, PLPAW $F588-$F58F, PLPAR
// $F5C8-$F5CF, and CINV and CPUSH with a scope (bits 4-3) other than 00. The FP instructions, FSAVE and FRESTORE are
// in decodeFp060(). Every other line F word but LPSTOP is the line F exception: PTEST, which UM60 8-9 gives as the
// example (11-4 calls it an illegal instruction: 8-9 defines the two exceptions, a choice), and CINV and CPUSH with the
// scope 00 (D-12: "illegal instruction trap"; the same choice). MOVE16 is not privileged (decodeLineF())
template <int MODEL> bool Core<MODEL>::privileged060(uint16_t op) {
    if ((op & 0xffe0) == 0xf500 || (op & 0xffb8) == 0xf588) return true;
    return (op & 0xff00) == 0xf400 && (op & 0x18) != 0;
}

// The line F words of privileged060()
template <int MODEL> void Core<MODEL>::opPrivileged060(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    if ((op & 0xffe0) == 0xf500) return opPflush040(op); // src/m68040_mmu.inc
    if ((op & 0xffb8) == 0xf588) return opPlpa060(op);   // src/m68060_mmu.inc
    opCache040(op);                                      // CINV and CPUSH: src/m68040_cache.inc
}

// The instructions that the 68060 leaves to software (UM60 8-8, C-5): MOVEP, CHK2, CMP2, CAS2, MULU.L and MULS.L with
// a 64-bit product, DIVU.L and DIVS.L with a 64-bit dividend, and CAS.W and CAS.L at an address that is not a multiple
// of the size. The unimplemented integer instruction exception, vector 61, frame $0 with the address of the
// instruction. Nothing has changed: no operand was accessed, and CAS undoes (An)+ and -(An) (a memory indirect mode has
// read its pointer). A forbidden addressing mode is the illegal instruction exception as before (Table 8-3: 2.2
// before 2.5). As after every exception but trace, no trace exception follows
template <int MODEL> void Core<MODEL>::opUnimplemented060(uint16_t) {
    unimplemented060();
}

template <int MODEL> void Core<MODEL>::unimplemented060() {
    exception(61, frameInstr_, 0);
}

// HALT (UM60 9-30, $4AC8): privileged, a privilege violation in user mode. In supervisor mode it would stop the
// processor until the debug port restarts it; there is no debug port here, so it is the illegal instruction exception,
// as on the other models (a choice). PULSE (UM60 9-30, $4ACC) only drives the PSTx pins, in both modes: it has NOP's
// handler (src/m68k_decode.inc), and for now NOP's time
template <int MODEL> void Core<MODEL>::opHalt060(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    opIllegal(op);
}

// LPSTOP #imm (UM60 D-19, D-20, 7-38): $F800, $01C0, the immediate. With another second word it is a line F word, in
// both modes (a choice: the line F exception, 2.1 in Table 8-3, comes before the privilege violation, 2.3). In user
// mode, or with S clear in the immediate, a privilege violation, before the bus cycle (a choice). Otherwise the
// broadcast cycle, a write of the immediate in CPU space at $FFFFFFFE: Bus::cpuSpaceWrite(0xfffffffe, 2, imm), whose
// result is ignored (TA and TEA both end it; Cpu::busError() there is caught). Then as STOP: the immediate goes to the
// SR, the PC to the next instruction, and the CPU stops until an interrupt or reset. With T set at the start the trace
// exception ends it at once. While stopped, getRegisters() gives the address of LPSTOP and its first two words, as for
// STOP: given back to setRegisters(), they run it again
template <int MODEL> void Core<MODEL>::opLpstop060(uint16_t op) {
    useWord(pc_ + 2);
    if (irc_ != 0x01c0) return opLineF(op);
    if (!sflag_) return privilegeViolation();
    readExt();
    useWord(pc_ + 2);
    const uint16_t imm = irc_;
    if (!(imm & 0x2000)) {
        pc_ = frameInstr_; // the stacked PC is that of LPSTOP
        return privilegeViolation();
    }
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
    } else {
        inIack_ = true;
        plainCycle(true);
        bus_->cpuSpaceWrite(0xfffffffe, 2, imm);
        inIack_ = false;
    }
    setSR(imm);
    pc_ += 4;
    irc_ = 0x01c0; // the words of LPSTOP for getRegisters(); nothing reads them before the next jump()
    idle(4);
    stopped_ = true;
    updateAttention();
}

} // namespace detail
} // namespace m68k
