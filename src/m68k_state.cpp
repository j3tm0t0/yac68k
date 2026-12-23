// yac68k: the functions of CpuCore that only read or write the state (registers, CpuState, fast pages)
#include "yac68k/m68k.h"

namespace m68k {

namespace detail {

CpuCore::CpuCore(Bus* bus) : bus_(bus) {
    clearFastPages();
    for (int i = 0; i < 8; i++) d_[i] = a_[i] = 0;
    inactiveSp_ = 0;
    pc_ = 0;
    ird_ = irc_ = 0;
    flagX_ = flagN_ = flagZ_ = flagV_ = flagC_ = 0;
    sflag_ = true;
    tflag_ = false;
    imask_ = 7;
    updateAttention();
}

void CpuCore::getRegisters(Registers& r) const {
    for (int i = 0; i < 8; i++) r.d[i] = d_[i];
    for (int i = 0; i < 7; i++) r.a[i] = a_[i];
    if (sflag_) {
        r.ssp = a_[7];
        r.usp = inactiveSp_;
    } else {
        r.usp = a_[7];
        r.ssp = inactiveSp_;
    }
    r.sr = getSR();
    r.pc = pc(); // the address of the STOP while stopped
    r.prefetch[0] = ird_;
    r.prefetch[1] = irc_;
}

void CpuCore::setRegisters(const Registers& r) {
    for (int i = 0; i < 8; i++) d_[i] = r.d[i];
    for (int i = 0; i < 7; i++) a_[i] = r.a[i];
    tflag_ = (r.sr & 0x8000) != 0;
    if (hasMaster()) {
        // The SSP that the new M selects is r.ssp; the other one keeps its value (setMaster() moves it to otherSsp_)
        t0flag_ = (r.sr & 0x4000) != 0;
        setMaster((r.sr & 0x1000) != 0);
    }
    sflag_ = (r.sr & 0x2000) != 0;
    imask_ = (r.sr >> 8) & 7;
    setCCR((uint8_t)r.sr);
    if (sflag_) {
        a_[7] = r.ssp;
        inactiveSp_ = r.usp;
    } else {
        a_[7] = r.usp;
        inactiveSp_ = r.ssp;
    }
    pc_ = r.pc;
    ird_ = r.prefetch[0];
    irc_ = r.prefetch[1];
    halted_ = stopped_ = false;
    loopArmed_ = loopActive_ = false; // the next pass of a loop reads its words again
    if (model_ == Model::M68010) curOp_ = 0; // no loopable instruction has just ended (attend())
    updateAttention();
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
}

// The SSP that M selects is in a_[7] if S = 1, else in inactiveSp_; the other one is in otherSsp_
void CpuCore::getControlRegisters(ControlRegisters& r) const {
    r.vbr = vbr_;
    r.sfc = sfc_;
    r.dfc = dfc_;
    r.cacr = cacr_;
    r.caar = caar_;
    if (hasMaster()) {
        uint32_t selected = sflag_ ? a_[7] : inactiveSp_;
        r.msp = mflag_ ? selected : otherSsp_;
        r.isp = mflag_ ? otherSsp_ : selected;
    } else {
        r.msp = r.isp = 0;
    }
}

bool CpuCore::setControlRegisters(const ControlRegisters& r) {
    if (model_ == Model::M68000 || r.sfc > 7 || r.dfc > 7) return false; // the 68000 has none
    if (!hasMaster() && (r.cacr | r.caar | r.msp | r.isp) != 0) return false;
    vbr_ = r.vbr;
    sfc_ = r.sfc;
    dfc_ = r.dfc;
    if (hasMaster()) {
        cacr_ = r.cacr & CACR_BITS; // C and CE read 0 (their effect on the cache: M10.9), the other bits do not exist
        caar_ = r.caar;
        uint32_t& selected = sflag_ ? a_[7] : inactiveSp_;
        selected = mflag_ ? r.msp : r.isp;
        otherSsp_ = mflag_ ? r.isp : r.msp;
    }
    return true;
}

void CpuCore::setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write) {
    page &= FAST_PAGES - 1;
    fastRead_[supervisor ? 1 : 0][page] = read;
    fastWrite_[supervisor ? 1 : 0][page] = write;
}

void CpuCore::clearFastPages() {
    for (int s = 0; s < 2; s++) {
        for (int i = 0; i < FAST_PAGES; i++) {
            fastRead_[s][i] = nullptr;
            fastWrite_[s][i] = nullptr;
        }
    }
}

void CpuCore::saveState(CpuState& s) const {
    s.version = CpuState::VERSION;
    for (int i = 0; i < 8; i++) {
        s.d[i] = d_[i];
        s.a[i] = a_[i];
    }
    s.inactiveSp = inactiveSp_;
    s.pc = pc_;
    s.ird = ird_;
    s.irc = irc_;
    s.flagX = flagX_;
    s.flagN = flagN_;
    s.flagZ = flagZ_;
    s.flagV = flagV_;
    s.flagC = flagC_;
    s.sflag = sflag_;
    s.tflag = tflag_;
    s.imask = imask_;
    s.cycles = cycles_;
    s.ipl = ipl_;
    s.lastIpl = lastIpl_;
    s.nmiPending = nmiPending_;
    s.halted = halted_;
    s.stopped = stopped_;
    s.inGroup0 = inGroup0_;
    s.faultPc = faultPcSet_ ? faultPc_ : NO_FAULT_PC;
    s.faultNotInstr = faultNotInstr_;
    s.noTrace = noTrace_;
    s.inIack = inIack_;
    s.curOp = curOp_;
    s.model = model_;
    s.vbr = vbr_;
    s.sfc = sfc_;
    s.dfc = dfc_;
    s.t0flag = t0flag_;
    s.mflag = mflag_;
    s.otherSsp = otherSsp_;
    s.cacr = cacr_;
    s.caar = caar_;
    s.loopArmed = loopArmed_;
    s.loopActive = loopActive_;
    s.loopOp = loopArmed_ || loopActive_ ? loopOp_ : 0;
    s.loopStart = loopActive_ ? loopStart_ : 0;
}

bool CpuCore::validState(const CpuState& s) {
    // The version and the model are checked by Cpu::loadState(), the only caller
    if ((s.flagX | s.flagN | s.flagZ | s.flagV | s.flagC) > 1) return false;
    if (s.imask < 0 || s.imask > 7 || s.ipl < 0 || s.ipl > 7 || s.lastIpl < 0 || s.lastIpl > 7) return false;
    if (s.sfc > 7 || s.dfc > 7) return false;
    if (s.model == Model::M68000 && (s.vbr | s.sfc | s.dfc) != 0) return false; // the 68000 has none
    if (s.version == 4) return true; // without the fields below
    bool m68020 = s.model == Model::M68020 || s.model == Model::M68EC020;
    if (!m68020 && (s.t0flag || s.mflag || (s.otherSsp | s.cacr | s.caar) != 0)) return false; // 68020 only
    if ((s.cacr & ~CACR_BITS) != 0) return false;
    // Loop mode: the 68010 only (the loop state comes from saveState(); not checked against the instruction words)
    if (s.model != Model::M68010 && (s.loopArmed || s.loopActive || s.loopOp != 0 || s.loopStart != 0)) return false;
    return true;
}

void CpuCore::assignState(const CpuState& s) {
    for (int i = 0; i < 8; i++) {
        d_[i] = s.d[i];
        a_[i] = s.a[i];
    }
    inactiveSp_ = s.inactiveSp;
    pc_ = s.pc;
    ird_ = s.ird;
    irc_ = s.irc;
    flagX_ = s.flagX;
    flagN_ = s.flagN;
    flagZ_ = s.flagZ;
    flagV_ = s.flagV;
    flagC_ = s.flagC;
    sflag_ = s.sflag;
    tflag_ = s.tflag;
    imask_ = s.imask;
    cycles_ = s.cycles;
    ipl_ = s.ipl;
    lastIpl_ = s.lastIpl;
    nmiPending_ = s.nmiPending;
    halted_ = s.halted;
    stopped_ = s.stopped;
    updateAttention();
    inGroup0_ = false; // only true inside step() / run() / reset()
    faultPc_ = s.faultPc;
    faultPcSet_ = s.faultPc != NO_FAULT_PC;
    faultNotInstr_ = s.faultNotInstr;
    noTrace_ = s.noTrace;
    inIack_ = false; // only true inside step() / run() / reset(); its jmp_buf is not part of the state
    curOp_ = s.curOp;
    vbr_ = s.vbr;
    sfc_ = s.sfc;
    dfc_ = s.dfc;
    bool v5 = s.version != 4; // version 4 has no fields of the 68020: 0
    t0flag_ = v5 && s.t0flag;
    mflag_ = v5 && s.mflag;
    otherSsp_ = v5 ? s.otherSsp : 0;
    cacr_ = v5 ? s.cacr : 0;
    caar_ = v5 ? s.caar : 0;
    loopArmed_ = v5 && s.loopArmed;
    loopActive_ = v5 && s.loopActive;
    loopOp_ = v5 ? s.loopOp : 0;
    loopStart_ = v5 ? s.loopStart : 0;
    loopEnding_ = false;
    // model_ and addrMask_ are set by Cpu, which constructs the core of that model
}

#if __cplusplus < 201703L
// Before C++17, odr-used static constexpr members need a definition outside the class
constexpr int CpuCore::FAST_PAGES;
constexpr uint32_t CpuCore::NO_FAULT_PC;
constexpr uint32_t CpuCore::CACR_BITS;
#endif

} // namespace detail

#if __cplusplus < 201703L
constexpr uint32_t CpuState::VERSION;
constexpr int Cpu::FAST_PAGES;
#endif

} // namespace m68k
