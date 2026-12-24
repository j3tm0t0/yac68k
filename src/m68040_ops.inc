// MC68040: the integer instructions that differ from the 68020's, Core<MODEL> with MODEL == 4 (included from
// m68k_ops.inc; sources: src/m68040_core.inc). The line F words are sorted in src/m68k_decode.inc.

namespace m68k {
namespace detail {

// The privileged line F instructions. None of them does its work yet: in supervisor mode the line F exception
template <int MODEL> void Core<MODEL>::opPrivileged040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    opLineF(op);
}

// MOVEC (PRM 6-22), in supervisor mode. Not CAAR ($802), as the 68040 has none, but the registers of its MMUs. Another
// code is an illegal instruction. The bits that a register does not have are ignored on a write and read 0 (a choice;
// UM40 3-3 asks for zeros in bits 8-0 of the root pointers)
template <int MODEL> void Core<MODEL>::movec040(uint16_t op) {
    useWord(pc_ + 2);
    const uint16_t ext = irc_;
    Mmu040Registers& m = unit040_->mmu_;
    uint32_t* reg = nullptr; // where the register is, and the bits that it has
    uint32_t bits = 0xffffffff;
    switch (ext & 0xfff) {
    case 0x000: reg = &sfc_, bits = 7; break;
    case 0x001: reg = &dfc_, bits = 7; break;
    case 0x002: reg = &cacr_, bits = cacrBits(Model::M68040); break;
    case 0x003: reg = &m.tc, bits = TC040_BITS; break;
    case 0x004: reg = &m.itt0, bits = TT040_BITS; break;
    case 0x005: reg = &m.itt1, bits = TT040_BITS; break;
    case 0x006: reg = &m.dtt0, bits = TT040_BITS; break;
    case 0x007: reg = &m.dtt1, bits = TT040_BITS; break;
    case 0x800: reg = &inactiveSp_; break; // the USP, as S = 1
    case 0x801: reg = &vbr_; break;
    case 0x803: reg = mflag_ ? &a_[7] : &otherSsp_; break; // MSP
    case 0x804: reg = mflag_ ? &otherSsp_ : &a_[7]; break; // ISP
    case 0x805: reg = &m.mmusr, bits = MMUSR040_BITS; break;
    case 0x806: reg = &m.urp, bits = RP040_BITS; break;
    case 0x807: reg = &m.srp, bits = RP040_BITS; break;
    default: return opIllegal(op);
    }
    readExt();
    uint32_t& rn = (ext & 0x8000) ? a_[(ext >> 12) & 7] : d_[(ext >> 12) & 7];
    if (op & 1) {
        *reg = rn & bits;
        updateTranslate040();
        // The instructions after a change of the translation come through the new one (a choice)
        if ((ext & 0xfff) >= 0x003 && (ext & 0xfff) <= 0x007) return refetch();
        if ((ext & 0xfff) == 0x806 || (ext & 0xfff) == 0x807) return refetch();
    } else {
        rn = *reg;
    }
    prefetch();
}

// BKPT (UM40 7-35): the breakpoint acknowledge cycle is a byte read at address 0, whatever the number, and the illegal
// instruction exception follows however it ends
template <int MODEL> void Core<MODEL>::bkpt040(uint16_t op) {
    plainCycle(false);
    t020_.bkpt = t020_.special = true; // the time: BKPT's row + the illegal instruction exception's
    uint32_t value = 0;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false; // Cpu::busError() in the cycle: no difference
    } else {
        inIack_ = true;
        bus_->cpuSpaceRead(0, 1, value);
        inIack_ = false;
    }
    opIllegal(op);
}

// DBcc. An odd target is an address error also when it is not reached, as for Bcc (UM40 8-8; for DBcc a choice), with
// the count done
template <int MODEL> void Core<MODEL>::dbcc040(uint16_t op) {
    useWord(pc_ + 2);
    const uint32_t target = pc_ + 2 + sext16(irc_);
    bool taken = false;
    if (!cond((op >> 8) & 15)) {
        const uint16_t count = (uint16_t)(d_[REG] - 1);
        setD<2>(REG, count);
        taken = count != 0xffff;
    }
    if (target & 1) addressError(target, false, true);
    if (taken) return jump(target);
    readExt();
    prefetch();
}

} // namespace detail
} // namespace m68k
