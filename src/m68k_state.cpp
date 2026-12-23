// yac68k: saving and restoring the CPU state (CpuState)
#include "yac68k/m68k.h"

namespace m68k {

void Cpu::saveState(CpuState& s) const {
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
}

bool Cpu::loadState(const CpuState& s) {
    if (s.version != CpuState::VERSION) return false;
    if ((s.flagX | s.flagN | s.flagZ | s.flagV | s.flagC) > 1) return false;
    if (s.imask < 0 || s.imask > 7 || s.ipl < 0 || s.ipl > 7 || s.lastIpl < 0 || s.lastIpl > 7) return false;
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
    inGroup0_ = false; // only true inside step() / run() / reset()
    faultPc_ = s.faultPc;
    faultPcSet_ = s.faultPc != NO_FAULT_PC;
    faultNotInstr_ = s.faultNotInstr;
    noTrace_ = s.noTrace;
    inIack_ = false; // only true inside step() / run() / reset(); its jmp_buf is not part of the state
    curOp_ = s.curOp;
    return true;
}

#if __cplusplus < 201703L
// Before C++17, odr-used static constexpr members need a definition outside the class
constexpr uint32_t CpuState::VERSION;
constexpr int Cpu::FAST_PAGES;
constexpr int Cpu::MAX_HANDLERS;
constexpr uint32_t Cpu::NO_FAULT_PC;
constexpr uint64_t Cpu::RUN_SLACK;
#endif

} // namespace m68k
