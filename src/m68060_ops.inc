// MC68060: the integer instructions that differ from the 68040's, Core<MODEL> with MODEL == 6 (included from
// m68k_ops.inc; sources: src/m68060_core.inc). The line F words are sorted by privileged060().

namespace m68k {
namespace detail {

// MOVEC (UM60 D-22, D-23): SFC, DFC, CACR, TC, ITT0, ITT1, DTT0, DTT1, BUSCR, USP, VBR, URP, SRP
// and PCR. There is no MSP, ISP, MMUSR or CAAR: another code is an illegal instruction (D-23, 11-4). Bits that a
// register does not have are ignored on a write and read 0 (D-22). CABC and CUBC of the CACR clear the branch cache,
// which is not modelled (README), and read 0. The identification and the revision of the PCR ignore writes (UM60 3-5).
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
// $F5C8-$F5CF, CINV and CPUSH with a scope (bits 4-3) other than 00, and FSAVE (control alterable or -(An)) and
// FRESTORE (control or (An)+; D-14, D-15). Every other line F word is the line F exception: PTEST, which UM60 8-9 gives
// as the example (11-4 calls it an illegal instruction: 8-9 defines the two exceptions, a choice), and CINV and CPUSH
// with the scope 00 (D-12: "illegal instruction trap"; the same choice). MOVE16 is not privileged (decodeLineF()).
// LPSTOP and the FP instructions are not there yet (#187, #190)
template <int MODEL> bool Core<MODEL>::privileged060(uint16_t op) {
    if ((op & 0xffe0) == 0xf500 || (op & 0xffb8) == 0xf588) return true;
    if ((op & 0xff00) == 0xf400) return (op & 0x18) != 0;
    const int mode = (op >> 3) & 7, reg = op & 7;
    const bool alterable = mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 1); // control alterable
    if ((op & 0xffc0) == 0xf300) return alterable || mode == 4;                          // FSAVE
    if ((op & 0xffc0) == 0xf340) return alterable || mode == 3 || (mode == 7 && (reg == 2 || reg == 3)); // FRESTORE
    return false;
}

// The privileged line F instructions. The others do nothing yet: in supervisor mode the line F exception
template <int MODEL> void Core<MODEL>::opPrivileged060(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    if ((op & 0xffe0) == 0xf500) return opPflush040(op); // src/m68040_mmu.inc
    if ((op & 0xffb8) == 0xf588) return opPlpa060(op);   // src/m68060_mmu.inc
    if ((op & 0xff00) == 0xf400) return opCache040(op);  // src/m68040_cache.inc
    opLineF(op);
}

} // namespace detail
} // namespace m68k
