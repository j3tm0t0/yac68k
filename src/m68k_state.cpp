// yac68k: the functions of CpuCore that only read or write the state (registers, CpuState, fast pages)

#include "yac68k/m68k.h"

#include "yac68k/m68040.h"
#include "yac68k/m68060.h"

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
    startCache(); // the active member of the union from here on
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
    r.pc = pc(); // the address of the STOP (or LPSTOP) while stopped
    r.prefetch[0] = ird_;
    r.prefetch[1] = copState_ ? copIrc_ : irc_; // a coprocessor instruction that waits: the words at its address
}

// The models whose failed fetches are the 68020's marks (pfMark_, src/m68020_fault.inc), not failedFetch_ (68040)
static bool marksModel(Model m) { return CpuCore::hasMarks(m); }

// 68040: whether a failed fetch (failedFetch_) is that of a long word with the opcode at pc or the word after it
static bool prefetched(uint32_t failed, uint32_t pc) {
    return !((failed ^ pc) & ~3u) || !((failed ^ (pc + 2)) & ~3u);
}

void CpuCore::setRegisters(const Registers& r) {
    // 68020 and 68030: the failed fetches (the marks) stay if the PC, the two words and S are those of getRegisters()
    const bool same = r.pc == pc_ && r.prefetch[0] == ird_ && r.prefetch[1] == irc_ && ((r.sr & 0x2000) != 0) == sflag_;
    const uint32_t mark0 = same ? pfMark_[0] : 0, mark1 = same ? pfMark_[1] : 0;
    const uint8_t low = same ? pfLow_ : (uint8_t)0;
    for (int i = 0; i < 8; i++) d_[i] = r.d[i];
    for (int i = 0; i < 7; i++) a_[i] = r.a[i];
    tflag_ = (r.sr & 0x8000) != 0;
    if (oneSsp()) { // the 68060: M without a second stack, and no T0
        mflag_ = (r.sr & 0x1000) != 0;
    } else if (hasMaster()) {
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
    // saveState() shows inIack_. What else a callback may have left (writeFaults_, clearRerun()) ends with the next step(),
    // run() or reset(): in Core::enter(), and on the 68020 and later in leftUnit(), if it left a unit that was running. In
    // every other case nothing of it is pending
    inIack_ = false;
    // 68040: a failed fetch of these two words stays, if they are those of getRegisters()
    if (r.pc != pc_ || r.prefetch[0] != ird_ || r.prefetch[1] != irc_ || !prefetched(failedFetch_, pc_)) {
        failedFetch_ = 0;
        failedFetchAtc_ = false;
        updateSlow040();
    }
    pc_ = r.pc;
    ird_ = r.prefetch[0];
    irc_ = r.prefetch[1];
    holdKey_ = 0; // the next fetch comes from the new PC
    clearFaults020(); // no odd target or failed fetch of the old PC is left
    pfMark_[0] = mark0;
    pfMark_[1] = mark1;
    pfLow_ = low;
    fetchHook_ = pipeFault_ = mark0 != 0;
    forgetXlat();     // to be safe: no register here changes a translation
    halted_ = stopped_ = false;
    loopActive_ = false; // the next pass of a loop reads its words again
    copState_ = COP_NONE; // a coprocessor instruction that waited is given up: the registers say what runs next
    t020_.carry = 0;      // 68020: a new instruction stream, so no write of the old one overlaps the next instruction
    clearTiming060();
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
    if (oneSsp()) {
        r.msp = 0;
        r.isp = sflag_ ? a_[7] : inactiveSp_;
    } else if (hasMaster()) {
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
    if (is040(model_) && r.caar != 0) return false; // it has no CAAR
    if (oneSsp() && (r.caar | r.msp) != 0) return false;   // nor has the 68060, nor an MSP
    vbr_ = r.vbr;
    sfc_ = r.sfc;
    dfc_ = r.dfc;
    if (oneSsp()) {
        writeCacr(r.cacr);
        updateSlow040();
        (sflag_ ? a_[7] : inactiveSp_) = r.isp;
    } else if (hasMaster()) {
        caar_ = r.caar; // first: CE clears the entry that the new CAAR selects
        writeCacr(r.cacr);
        updateSlow040();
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
    forgetXlat();
    mapChanged(page | (supervisor ? 256 : 0));
}

void CpuCore::clearFastPages() {
    forgetXlat();
    mapChanged();
    for (int s = 0; s < 2; s++) {
        for (int i = 0; i < FAST_PAGES; i++) {
            fastRead_[s][i] = nullptr;
            fastWrite_[s][i] = nullptr;
        }
    }
    if (extMem_) {
        for (int b = 0; b < ext()->used; b++) {
            ExtDetail* d = extDetail(b);
            for (int s = 0; s < 2; s++) {
                for (int i = 0; i < 256; i++) {
                    d->fastRead[s][i] = nullptr;
                    d->fastWrite[s][i] = nullptr;
                }
            }
        }
    }
}

// ---- the extension block (68020): bus classes and fast pages above 16 MB

bool CpuCore::setExtension(void* memory, size_t size) {
    if (!memory) {
        if (size != 0) return false;
        extMem_ = nullptr;
        forgetXlat();
        mapChanged();
        return true;
    }
    if ((uintptr_t)memory % alignof(ExtDetail) != 0 || size < EXT_HEADER_SIZE) return false;
    ExtHeader* e = new (memory) ExtHeader; // default-initialized: the loops below give the values
    for (int c = 0; c < ExtHeader::CLASSES; c++) {
        e->classWidth[c] = e->classCache[c] = 0;
        for (int w = 0; w < 8; w++) e->classWaits[c][w] = 0;
    }
    for (int i = 0; i < 256; i++) e->lowClass[i] = e->area[i] = 0;
    size_t blocks = (size - EXT_HEADER_SIZE) / sizeof(ExtDetail);
    e->blocks = (uint8_t)(blocks > (size_t)EXT_MAX_BLOCKS ? EXT_MAX_BLOCKS : blocks);
    e->used = 0;
    extMem_ = static_cast<unsigned char*>(memory);
    forgetXlat();
    mapChanged();
    return true;
}

bool CpuCore::setBusClass(int n, const BusClass& c) {
    if (!extMem_ || n < 0 || n >= ExtHeader::CLASSES) return false;
    if (c.portWidth != 0 && c.portWidth != 8 && c.portWidth != 16 && c.portWidth != 32) return false;
    if (c.cacheInhibit > 2 || c.termination > 2 || (c.termination != 0 && c.portWidth != 32)) return false;
    ext()->classWidth[n] = c.portWidth;
    const WaitStates& w = c.waits;
    uint8_t* d = ext()->classWaits[n];
    d[0] = w.read8;
    d[1] = w.read16;
    d[2] = w.read32;
    d[3] = w.write8;
    d[4] = w.write16;
    d[5] = w.write32;
    d[6] = c.burstRead == BusClass::SAME_WAITS ? w.read32 : c.burstRead;
    d[7] = c.burstWrite == BusClass::SAME_WAITS ? w.write32 : c.burstWrite;
    ext()->classCache[n] = (uint8_t)(c.cacheInhibit | c.termination << 2);
    forgetXlat();
    mapChanged();
    return true;
}

// The detail block of a 16 MB area above the first (area 1 to 255); a new one has the area's class on every page and
// no fast pages. nullptr if none is left
ExtDetail* CpuCore::takeDetail(int area) {
    uint8_t a = ext()->area[area];
    if (a & ExtHeader::AREA_DETAIL) return extDetail(a & 0x7f);
    if (ext()->used >= ext()->blocks) return nullptr;
    int b = ext()->used++;
    ExtDetail* d = new (extMem_ + EXT_HEADER_SIZE + (size_t)b * sizeof(ExtDetail)) ExtDetail;
    for (int i = 0; i < 256; i++) {
        d->pageClass[i] = a;
        for (int s = 0; s < 2; s++) {
            d->fastRead[s][i] = nullptr;
            d->fastWrite[s][i] = nullptr;
        }
    }
    ext()->area[area] = (uint8_t)(ExtHeader::AREA_DETAIL | b);
    return d;
}

bool CpuCore::setPageClass(uint32_t firstPage, uint32_t count, int n) {
    if (!extMem_ || n < 0 || n >= ExtHeader::CLASSES || firstPage > 0xffff || count > 0x10000 - firstPage) return false;
    if (count == 0) return true;
    uint32_t last = firstPage + count - 1;
    // First count the detail blocks that are needed, so that nothing changes if there are not enough
    int needed = 0;
    for (uint32_t area = firstPage >> 8 ? firstPage >> 8 : 1; area <= last >> 8; area++) {
        uint8_t a = ext()->area[area];
        bool whole = firstPage <= area << 8 && last >= (area << 8) + 255;
        if (!(a & ExtHeader::AREA_DETAIL) && !whole && a != n) needed++;
    }
    if (needed > ext()->blocks - ext()->used) return false;
    forgetXlat();
    mapChanged();
    for (uint32_t page = firstPage; page <= last;) {
        uint32_t area = page >> 8, end = (area << 8) + 255 < last ? (area << 8) + 255 : last;
        if (area == 0) {
            for (; page <= end; page++) ext()->lowClass[page] = (uint8_t)n;
            continue;
        }
        uint8_t a = ext()->area[area];
        bool whole = page == area << 8 && end == (area << 8) + 255;
        if (!(a & ExtHeader::AREA_DETAIL) && (whole || a == n)) {
            if (whole) ext()->area[area] = (uint8_t)n;
            page = end + 1;
            continue;
        }
        ExtDetail* d = takeDetail((int)area); // counted above: not nullptr
        for (; page <= end; page++) d->pageClass[page & 255] = (uint8_t)n;
    }
    return true;
}

bool CpuCore::setFastPage32(bool supervisor, uint32_t page, const uint8_t* read, uint8_t* write) {
    if (page < (uint32_t)FAST_PAGES) {
        setFastPage(supervisor, (int)page, read, write);
        return true;
    }
    if (page > 0xffff || !extMem_) return false;
    // Unmapping a page of an area without a detail block changes nothing: no block is taken for it
    if (!read && !write && !(ext()->area[page >> 8] & ExtHeader::AREA_DETAIL)) return true;
    ExtDetail* d = takeDetail((int)(page >> 8));
    if (!d) return false;
    d->fastRead[supervisor ? 1 : 0][page & 255] = read;
    d->fastWrite[supervisor ? 1 : 0][page & 255] = write;
    forgetXlat();
    return true;
}

// The coprocessor instructions whose dialog can wait between two steps (src/m68020_cop.inc, UM20 7.2): cpGEN (type
// 0, any ea field), cpBcc (2, 3), and of type 1 cpDBcc (mode 1), cpTRAPcc (mode 7, register 2 to 4) and cpScc (data
// alterable modes)
bool CpuCore::copResumable(uint16_t op, uint16_t internal) {
    if ((op & 0xf000) != 0xf000 || (internal & ~COP_INTERNAL_BITS) != 0) return false;
    const int type = (op >> 6) & 7, mode = (op >> 3) & 7, reg = op & 7;
    if (type == 0) return true;
    if (internal & COP_FLOW) return false; // only cpGEN takes a transfer status register and scanPC primitive
    if (type == 2 || type == 3) return true;
    if (type != 1) return false;
    return mode != 7 || reg <= 4; // 1 is cpDBcc; 7 with 0, 1 (absolute) cpScc, 2 to 4 cpTRAPcc
}

// FRESTORE (type 5) with a control mode or (An)+
bool CpuCore::copRestoreOp(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    if ((op & 0xf1c0) != 0xf140) return false;
    return mode == 2 || mode == 3 || mode == 5 || mode == 6 || (mode == 7 && reg <= 3);
}

bool CpuCore::copWaitValid(Model model, int state, uint16_t op, uint16_t internal, uint16_t format, bool interrupts) {
    if (state != COP_RESPONSE && state != COP_RESTORE) return false;
    // The 68030's coprocessor ID 0 is its MMU, not a coprocessor (UM 1-13, 10-4)
    if (is030(model) && (op & 0x0e00) == 0) return false;
    if (state == COP_RESPONSE) return copResumable(op, internal) && format == 0;
    // cpRESTORE waits without interrupts, and with no evaluated address of a primitive. Also in user mode: S is checked
    // at its start only, and RTE of $B kind 7 may continue it with S cleared in the frame's SR
    return copRestoreOp(op) && !interrupts && (internal & ~(COP_T1 | COP_T0)) == 0;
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
    s.faultPc = leftOperand() ? blocks_->faultPc(this) : faultPcSet_ ? faultPc_ : NO_FAULT_PC;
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
    s.loopActive = loopActive_;
    s.loopOp = loopActive_ ? loopOp_ : 0;
    s.loopStart = loopActive_ ? loopStart_ : 0;
    s.holdAddr = holdKey_ & ~HOLD_VALID;
    s.holdData = holdData_;
    s.holdValid = (holdKey_ & HOLD_VALID) != 0;
    s.cacheDisabled = cacheDisabled_;
    s.overlap = model_ >= Model::M68020 ? t020_.carry : 0; // a change of model clears it
    const bool cop = copState_ != COP_NONE; // the other fields only matter while it waits
    s.copState = copState_;
    s.copInterrupts = cop && copInterrupts_;
    s.copOp = cop ? copOp_ : 0;
    s.copIrc = cop ? copIrc_ : 0;
    s.copInternal = cop ? copInternal_ : 0;
    s.copFormat = copState_ == COP_RESTORE ? copFormat_ : 0; // only FRESTORE uses it
    s.copPc = cop ? copPc_ : 0;
    s.copEa = cop ? copEa_ : 0;
    s.failedFetch = marksModel(model_) ? pfMark_[0] : failedFetch_; // (the other one is 0 on each model)
    s.failedFetchNext = pfMark_[1];
    s.failedFetchLow = pfLow_;
    s.failedFetchAtc = failedFetchAtc_;
    s.interruptHeld = interruptHeld_;
}

// Table A-1: MOVE between (Ay), (Ay)+, -(Ay) or Ry and (Ax), (Ax)+, -(Ax), but Ry to -(Ax); ADD, AND, CMP, OR, SUB
// <ea>,Dx; ADDA, CMPA, SUBA <ea>,Ax; ADD, AND, EOR, OR, SUB Dx,<ea>; ABCD, SBCD, ADDX, SUBX -(Ay),-(Ax); CMPM; CLR,
// NEG, NEGX, NOT, TST, NBCD <ea>; the shifts and rotates of a memory word. <ea> is (An), (An)+ or -(An)
bool CpuCore::loopable(uint16_t op) {
    const int hi = op >> 12, mode = (op >> 3) & 7, size = (op >> 6) & 3, opmode = (op >> 6) & 7;
    const bool mem = mode >= 2 && mode <= 4;
    if (hi >= 1 && hi <= 3) // MOVE (not MOVEA; MOVE.B has no An source)
        return opmode >= 2 && opmode <= 4 && (mem || ((mode == 0 || (mode == 1 && hi != 1)) && opmode != 4));
    if (hi == 4) // NEGX, CLR, NEG, NOT, TST; NBCD
        return mem && ((((op & 0x0900) == 0 || (op & 0x0f00) == 0x0a00) && size != 3) || (op & 0x0fc0) == 0x0800);
    if (hi == 14) return mem && (op & 0x08c0) == 0x00c0; // a memory word shifted or rotated by one
    if (hi != 8 && hi != 9 && hi != 11 && hi != 12 && hi != 13) return false;
    if ((op & 0x0138) == 0x0108) // ADDX, SUBX, CMPM; ABCD, SBCD (other sizes: EXG and PACK, UNPK)
        return (hi == 12 || hi == 8) ? size == 0 : size != 3;
    if (!mem) return false;
    if (opmode == 3 || opmode == 7) return hi == 9 || hi == 11 || hi == 13; // SUBA, CMPA, ADDA (not MULx, DIVx)
    return true;                                                            // to Dx, or Dx to <ea> (EOR for CMP)
}

bool CpuCore::validState(const CpuState& s) {
    // The version and the model are checked by Cpu::loadState(), the only caller
    if ((s.flagX | s.flagN | s.flagZ | s.flagV | s.flagC) > 1) return false;
    if (s.imask < 0 || s.imask > 7 || s.ipl < 0 || s.ipl > 7 || s.lastIpl < 0 || s.lastIpl > 7) return false;
    if (s.sfc > 7 || s.dfc > 7) return false;
    if (s.model == Model::M68000 && (s.vbr | s.sfc | s.dfc) != 0) return false; // the 68000 has none
    if (s.version == 4) return true; // without the fields below
    bool m68020 = s.model >= Model::M68020; // and later models
    // A coprocessor instruction waits on the 68020 and 68030 only. The 68040 has no coprocessor interface and no CAAR
    if ((!m68020 || is040(s.model)) && s.copState != COP_NONE) return false;
    if (is040(s.model) && s.caar != 0) return false;
    // Nor has the 68060 (68LC060, 68EC060), nor T0 or a second supervisor stack. Only it holds interrupts back after an
    // exception
    if (is060(s.model) && (s.copState != COP_NONE || s.t0flag || (s.caar | s.otherSsp) != 0)) return false;
    if (s.version >= 6 && s.interruptHeld && !is060(s.model)) return false;
    // Bit 0 is set in every value but 0. 68040 and 68060: bits 31-2 are those of the opcode or of the word after it;
    // after a double fault, of any word of the instruction. The 68000 and 68010 have it after a change from the 68040,
    // until their next step. 68020 and 68030 (their marks, which may be ahead in the stream): failedFetchNext only
    // after failedFetch, and no failedFetchAtc
    const bool marks = marksModel(s.model);
    if (s.version >= 6 && !marks) {
        if (s.failedFetch != 0 && !(s.failedFetch & 1)) return false;
        if (s.failedFetch != 0 && !s.halted && !prefetched(s.failedFetch, s.pc)) return false;
        // failedFetchAtc also on the 68EC060, which has no table search: setModel() from the 68060 keeps a failed fetch
        if (s.failedFetch == 0 && s.failedFetchAtc) return false;
    }
    if (s.version >= 6 && marks && ((s.failedFetch != 0 && !(s.failedFetch & 1)) || s.failedFetchAtc)) return false;
    if (s.version >= 6) {
        const int lowBits = !marks || !s.failedFetch ? 0 : s.failedFetchNext ? 3 : 1;
        if ((s.failedFetchLow & ~lowBits) != 0) return false;
    }
    if (s.version >= 6 && s.failedFetchNext != 0 && (!marks || !(s.failedFetchNext & 1) || !s.failedFetch))
        return false;
    if (!m68020 && (s.t0flag || s.mflag || (s.otherSsp | s.cacr | s.caar) != 0)) return false; // 68020 and later
    if (!m68020 && (s.holdValid || (s.holdAddr | s.holdData | s.overlap) != 0)) return false;
    if (s.cacheDisabled && !cacheDisableOf(s.model)) return false; // as setCacheDisabled()
    if ((s.cacr & ~cacrBits(s.model)) != 0 || (s.holdAddr & HOLD_VALID) != 0) return false;
    // A coprocessor instruction that waits: with copState 0 the other fields are 0, as saveState() writes
    // them. Its operation word and internal word are checked as RTE checks frame $9 (src/m68020_cop.inc)
    if (s.copState == COP_NONE) {
        if (s.copInterrupts) return false;
        if ((s.copOp | s.copIrc | s.copInternal | s.copFormat | s.copPc | s.copEa) != 0) return false;
    } else {
        if (s.halted || s.stopped || s.ird != s.copOp) return false;
        if (!copWaitValid(s.model, s.copState, s.copOp, s.copInternal, s.copFormat, s.copInterrupts)) return false;
    }
    // Loop mode: the 68010 only, the fields 0 outside it; in it, a loopable instruction, and IRD holds the DBcc, or the
    // instruction with the DBcc in IRC
    if (s.model != Model::M68010 || !s.loopActive) {
        if (s.loopActive || s.loopOp != 0 || s.loopStart != 0) return false;
    } else if (!loopable(s.loopOp) || (s.ird == s.loopOp ? (s.irc & 0xf0f8) != 0x50c8 : (s.ird & 0xf0f8) != 0x50c8)) {
        return false;
    }
    return true;
}

void CpuCore::assignState(const CpuState& s) {
    clearFaults020(); // the failed fetches are set below; nothing else of a fault is pending between instructions
    clearRerun();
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
    clockSet();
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
    inWalk_ = walkLocked_ = inFill_ = false;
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
    loopActive_ = v5 && s.loopActive;
    loopOp_ = v5 ? s.loopOp : 0;
    loopStart_ = v5 ? s.loopStart : 0;
    loopEnding_ = false;
    holdKey_ = v5 && s.holdValid ? s.holdAddr | HOLD_VALID : 0;
    holdData_ = v5 ? s.holdData : 0;
    cacheDisabled_ = v5 && s.cacheDisabled;
    const bool v6 = s.version >= 6, marks = marksModel(s.model); // version 5 has no failed fetch
    pfMark_[0] = v6 && marks ? s.failedFetch : 0;
    pfMark_[1] = v6 && marks ? s.failedFetchNext : 0;
    pfLow_ = v6 && marks ? s.failedFetchLow : 0;
    fetchHook_ = pipeFault_ = pfMark_[0] != 0;
    t020_.carry = v5 ? s.overlap : 0;
    t020_.counting = false;
    t020_.data = 0; // of a step() that a callback has left: faultTiming020() keeps it on the 68060
    clearTiming060(); // the 68060: loadCache060State() has it
    copState_ = v5 ? s.copState : (uint8_t)COP_NONE;
    copInterrupts_ = v5 && s.copInterrupts;
    copOp_ = v5 ? s.copOp : 0;
    copIrc_ = v5 ? s.copIrc : 0;
    copInternal_ = v5 ? s.copInternal : 0;
    copFormat_ = v5 ? s.copFormat : 0;
    copPc_ = v5 ? s.copPc : 0;
    copEa_ = v5 ? s.copEa : 0;
    failedFetch_ = v6 && !marks ? s.failedFetch : 0;
    failedFetchAtc_ = v6 && !marks && s.failedFetchAtc;
    writeFaults_ = 0; // as in Core::leftUnit()
    if (unit060_) unit060_->fetchFault_ = 0; // not in the state: loadMmu060State() has it. Without: faultStatus060()
    interruptHeld_ = s.version >= 6 && s.interruptHeld;
    forgetXlat(); // to be safe, as in setRegisters()
    // The caches of the 68030, 68040 and 68060 are not in the state: empty, so that nothing reads data from after the
    // state was saved. Dirty lines are dropped, not written. The 68020's cache keeps its entries, as in 1.1.0
    if (is030(model_)) clear030(CACR_CD | CACR_CI);
#ifdef YAC68K_WITH_68040
    if (is040(model_)) {
        unit040_->clearCaches();
        unit040_->busFree_ = unit040_->fpFree_ = cycles_; // nor are these in the state
    }
#endif
#ifdef YAC68K_WITH_68060
    if (is060(model_)) unit060_->clearCaches(), unit060_->clearBranches(), unit060_->branchCounter_ = 0;
#endif
    updateSlow040();
    updateAttention();
    // model_ and addrMask_ are set by Cpu, which constructs the core of that model
}

void CpuCore::moveBusy040(uint64_t cycles) {
#ifdef YAC68K_WITH_68040
    unit040_->busFree_ += cycles - cycles_;
    unit040_->fpFree_ += cycles - cycles_;
#else
    (void)cycles;
#endif
}

// ---- the instruction caches (the fetches: src/m68020_cache.inc, src/m68030_cache.inc). The 68030's member of the
// union only in builds with it

// CI and CEI of the 68030's instruction cache, CD and CED of its data cache (writeCacr(), invalidateCache())
void CpuCore::clear030(uint32_t v) {
#ifdef YAC68K_WITH_68030
    const uint64_t entry = (uint64_t)1 << ((caar_ >> 2) & 63);
    if (blocks_ && (v & (CACR_CI | CACR_CEI))) blocks_->cacheChanged = true;
    if (v & CACR_CI) cache_.c030.inst.valid = 0;
    if (v & CACR_CEI) cache_.c030.inst.valid &= ~entry;
    if (v & CACR_CD) cache_.c030.data.valid = 0;
    if (v & CACR_CED) cache_.c030.data.valid &= ~entry;
#else
    (void)v;
#endif
}

void CpuCore::startCache() {
    if (blocks_) blocks_->cacheChanged = true;
#ifdef YAC68K_WITH_68030
    if (is030(model_)) {
        new (&cache_.c030) Caches030;
        cache_.c030.inst.clear();
        cache_.c030.data.clear();
        holdKey_ = holdData_ = 0;
        return;
    }
#endif
    new (&cache_.inst020) DirectCache<64, 1>;
    cache_.inst020.clear();
    holdKey_ = holdData_ = 0;
}

// The contents of the 68020's cache. Only in builds with the 68020: the other models never reach these functions
#ifdef YAC68K_WITH_68020

void CpuCore::saveCacheState(CacheState& s) const {
    s.version = CacheState::VERSION;
    s.model = model_;
    for (int i = 0; i < 64; i++) {
        s.instTag[i] = cache_.inst020.tag[i];
        s.instData[i] = cache_.inst020.data[i];
    }
    s.instValid = cache_.inst020.valid;
}

bool CpuCore::validCacheState(const CacheState& s) {
    if (s.version != CacheState::VERSION) return false;
    for (int i = 0; i < 64; i++)
        if (s.instTag[i] & 0xfe) return false;
    return true;
}

void CpuCore::assignCacheState(const CacheState& s) {
    for (int i = 0; i < 64; i++) {
        cache_.inst020.tag[i] = s.instTag[i];
        cache_.inst020.data[i] = s.instData[i];
    }
    cache_.inst020.valid = s.instValid;
}
#endif

// The MMU and the caches of the 68030. What is not valid is saved as 0, so that equal states give equal structs
#ifdef YAC68K_WITH_68030

void CpuCore::saveMmuState(MmuState& s) const {
    s.version = MmuState::VERSION;
    s.model = model_;
    getMmuRegisters(s.registers);
    for (int i = 0; i < ATC_ENTRIES; i++) {
        s.atcTag[i] = atcTag_[i]; // 0 if it is not valid
        s.atcData[i] = atcTag_[i] ? atcData_[i] : 0;
    }
    s.atcUsed = atcUsed_;
    s.atcNext = atcNext_;
}

// Only what no program can reach is refused. Two entries for one address can exist: PMOVEFD changes the page size without
// a flush. A CRP or SRP with DT = 0 too, after a change of model or a PMOVE with the configuration exception
bool CpuCore::validMmuState(const MmuState& s) {
    const MmuRegisters& r = s.registers;
    if (s.version != MmuState::VERSION || s.atcNext >= ATC_ENTRIES || (s.atcUsed >> ATC_ENTRIES) != 0) return false;
    if ((r.tc & ~TC_BITS) != 0 || ((r.tt0 | r.tt1) & ~TT_BITS) != 0 || (r.mmusr & ~MMUSR_BITS) != 0) return false;
    if (s.model == Model::M68EC030 && ((r.tc | r.crp | r.srp) != 0 || s.atcNext != 0)) return false;
    if (((r.crp | r.srp) & ~RP_BITS) != 0 || ((r.tc & TC_E) != 0 && !tcValid(r.tc))) return false;
    uint32_t valid = 0;
    for (int i = 0; i < ATC_ENTRIES; i++) {
        const uint32_t tag = s.atcTag[i];
        if (!(tag & ATC_V)) continue; // the program may have left out its data: not even read
        if (s.model == Model::M68EC030) return false; // it has no ATC
        const uint32_t data = s.atcData[i];
        if ((tag & 0xf0) != 0 || (data & 0xf0) != 0) return false;
        if ((data & ATC_B) != 0 && data != ATC_B) return false;
        valid |= (uint32_t)1 << i;
    }
    // The last entry that was loaded has its history bit, until a flush or the next one
    return valid != ((uint32_t)1 << ATC_ENTRIES) - 1 || s.atcUsed != 0;
}

void CpuCore::assignMmuState(const MmuState& s) {
    tc_ = s.registers.tc;
    crp_ = s.registers.crp;
    srp_ = s.registers.srp;
    tt0_ = s.registers.tt0;
    tt1_ = s.registers.tt1;
    mmusr_ = s.registers.mmusr;
    flushAtc();
    for (int i = 0; i < ATC_ENTRIES; i++) {
        if (!(s.atcTag[i] & ATC_V)) continue;
        const uint32_t bit = (uint32_t)1 << i;
        atcTag_[i] = s.atcTag[i];
        atcData_[i] = s.atcData[i];
        atcUsed_ |= s.atcUsed & bit;
        if (s.atcData[i] & ATC_B) atcBad_ |= bit;
    }
    atcNext_ = s.atcNext;
}

void CpuCore::saveCache030State(Cache030State& s) const {
    s.version = Cache030State::VERSION;
    s.model = model_;
    const DirectCache<16, 4>* const from[2] = {&cache_.c030.inst, &cache_.c030.data};
    Cache030State::Lines* const to[2] = {&s.inst, &s.data};
    for (int c = 0; c < 2; c++) {
        const uint64_t valid = to[c]->valid = from[c]->valid;
        for (int i = 0; i < 16; i++) to[c]->tag[i] = (valid >> (4 * i)) & 15 ? from[c]->tag[i] : 0;
        for (int i = 0; i < 64; i++) to[c]->data[i] = (valid >> i) & 1 ? from[c]->data[i] : 0;
    }
}

bool CpuCore::validCache030State(const Cache030State& s) {
    if (s.version != Cache030State::VERSION) return false;
    for (int i = 0; i < 16; i++) {
        if (((s.inst.valid >> (4 * i)) & 15) != 0 && (s.inst.tag[i] & 0xfe) != 0) return false;
        if (((s.data.valid >> (4 * i)) & 15) != 0 && ((s.data.tag[i] & 0xf8) != 0 || (s.data.tag[i] & 7) == 7))
            return false; // CPU space is never cached
    }
    return true;
}

void CpuCore::assignCache030State(const Cache030State& s) {
    if (blocks_) blocks_->cacheChanged = true;
    const Cache030State::Lines* const from[2] = {&s.inst, &s.data};
    DirectCache<16, 4>* const to[2] = {&cache_.c030.inst, &cache_.c030.data};
    for (int c = 0; c < 2; c++) {
        // The program may have left out what is not valid: not even read
        const uint64_t valid = to[c]->valid = from[c]->valid;
        for (int i = 0; i < 16; i++)
            if ((valid >> (4 * i)) & 15) to[c]->tag[i] = from[c]->tag[i];
        for (int i = 0; i < 64; i++)
            if ((valid >> i) & 1) to[c]->data[i] = from[c]->data[i];
    }
}
#endif

// The consistency check of TC with E = 1 (UM 9-54, 9-56): PS is 8 or more, and PS, IS and the TIx fields up to the
// first one that is 0 add up to 32
bool CpuCore::tcValid(uint32_t tc) {
    const unsigned ps = (tc >> 20) & 15, is = (tc >> 16) & 15;
    if (ps < 8) return false;
    unsigned sum = ps + is;
    for (int shift = 12; shift >= 0; shift -= 4) {
        const unsigned ti = (tc >> shift) & 15;
        if (ti == 0) break;
        sum += ti;
    }
    return sum == 32;
}

void CpuCore::getMmuRegisters(MmuRegisters& r) const {
    r.tc = tc_;
    r.crp = crp_;
    r.srp = srp_;
    r.tt0 = tt0_;
    r.tt1 = tt1_;
    r.mmusr = mmusr_;
}

// Everything is checked before anything changes. A changed register is checked as PMOVE checks it (UM 9-53, 9-54);
// an unchanged one is not, so that the values after reset (CRP and SRP with DT = 0) can be written back. PMOVE without
// FD also flushes the ATC, and so does this, whatever changed
bool CpuCore::setMmuRegisters(const MmuRegisters& r) {
    if (!hasMmu()) return false;
    if ((r.tc & ~TC_BITS) != 0 || ((r.tt0 | r.tt1) & ~TT_BITS) != 0 || (r.mmusr & ~MMUSR_BITS) != 0) return false;
    if (((r.crp | r.srp) & ~(RP_BITS | 15)) != 0) return false;
    if (model_ == Model::M68EC030 && (r.tc | r.crp | r.srp) != 0) return false; // it does not have them
    if (r.tc != tc_ && (r.tc & TC_E) != 0 && !tcValid(r.tc)) return false;
    const uint64_t crp = r.crp & RP_BITS, srp = r.srp & RP_BITS;
    if (crp != crp_ && ((crp >> 32) & 3) == 0) return false;
    if (srp != srp_ && ((srp >> 32) & 3) == 0) return false;
    tc_ = r.tc;
    crp_ = crp;
    srp_ = srp;
    tt0_ = r.tt0;
    tt1_ = r.tt1;
    mmusr_ = r.mmusr;
    flushAtc(); // as PMOVE to TC, CRP, SRP, TT0 or TT1 without FD (UM 9-61)
    return true;
}

void CpuCore::getMmu040Registers(Mmu040Registers& r) const {
    r = is040(model_) ? unit040_->mmu_ : Mmu040Registers();
}

bool CpuCore::validMmu040Registers(const Mmu040Registers& r) {
    if ((r.tc & ~TC040_BITS) != 0 || ((r.urp | r.srp) & ~RP040_BITS) != 0) return false;
    return ((r.itt0 | r.itt1 | r.dtt0 | r.dtt1) & ~TT040_BITS) == 0 && (r.mmusr & ~MMUSR040_BITS) == 0;
}

// Everything is checked before anything changes: every bit has to exist in its register
bool CpuCore::setMmu040Registers(const Mmu040Registers& r) {
    if (!is040(model_) || !validMmu040Registers(r)) return false;
    unit040_->mmu_ = r;
    unit040_->flushAtcs();
    updateTranslate040();
    return true;
}

// Both ATCs, for Mmu040State and Mmu060State. What is not valid is saved as 0, so that equal states give equal structs
#if defined(YAC68K_WITH_68040) || defined(YAC68K_WITH_68060)
template <class STATE> static void saveAtcs(const Unit040& u, STATE& s) {
    typename STATE::Atc* const to[2] = {&s.data, &s.inst};
    for (int unit = 0; unit < 2; unit++) {
        for (int i = 0; i < 64; i++) {
            to[unit]->tag[i] = u.atcTag_[unit][i]; // 0 if it is not valid
            to[unit]->data[i] = u.atcTag_[unit][i] ? u.atcData_[unit][i] : 0;
        }
        to[unit]->counter = u.atcCounter_[unit];
    }
}

template <class STATE> static void assignAtcs(Unit040& u, const STATE& s) {
    const typename STATE::Atc* const from[2] = {&s.data, &s.inst};
    for (int unit = 0; unit < 2; unit++) {
        for (int i = 0; i < 64; i++) {
            const bool valid = (from[unit]->tag[i] & 1) != 0; // if not, the data may be missing: it is not read
            u.atcTag_[unit][i] = valid ? from[unit]->tag[i] : 0, u.atcGen_++;
            if (valid) u.atcData_[unit][i] = from[unit]->data[i];
        }
        u.atcCounter_[unit] = from[unit]->counter;
    }
}

// An entry, or a counter that has moved: the MC68EC040 and MC68EC060 have no paged translation, and nothing does either
template <class STATE> static bool usedAtcs(const STATE& s) {
    for (int i = 0; i < 64; i++)
        if ((s.inst.tag[i] | s.data.tag[i]) & 1) return true;
    return (s.inst.counter | s.data.counter) != 0;
}

// Whether a program can reach this ATC, but for what validData(tag, data) says about an entry. MOVEC to TC does not
// flush: an entry can be from a time with the other page size, or with half of the sets on the 68060 (halfSets), and
// then its set has the number of other address bits
template <class ATC> static bool validAtc(const ATC& atc, bool halfSets, bool (*validData)(uint32_t, uint32_t)) {
    if (atc.counter > 3) return false;
    for (uint32_t i = 0; i < 64; i++) {
        const uint32_t tag = atc.tag[i], set = i / 4;
        if (!(tag & 1)) continue; // the program may have left out its data: not even read
        const uint32_t data = atc.data[i];
        if ((tag & 0xffc) != 0 || !validData(tag, data)) return false;
        // The set of a page of 4 Kbytes, or of 8 Kbytes, whose addresses have bit 12 = 0
        const uint32_t bits = halfSets && set < 8 ? 7 : 15;
        if (((tag >> 12) & bits) != set && (((tag | data) & 0x1000) != 0 || ((tag >> 13) & bits) != set)) return false;
        for (uint32_t k = set * 4; k < i; k++)
            if (atc.tag[k] == tag) return false;
    }
    return true;
}

// Both caches, for Cache040State and Cache060State. Lines that are not valid are saved as 0
template <int SETS, class STATE> static void saveLines(const CacheUnit040<SETS>& u, STATE& s) {
    typename STATE::Lines* const to[2] = {&s.data, &s.inst};
    for (int cache = 0; cache < 2; cache++) {
        for (int i = 0; i < 4 * SETS; i++) {
            const uint32_t tag = to[cache]->tag[i] = u.cacheTag_[cache][i]; // 0 if it is not valid
            for (int n = 0; n < 4; n++) to[cache]->data[i][n] = tag ? u.cacheData_[cache][i][n] : 0;
        }
        to[cache]->counter = u.cacheCounter_[cache] & 3;
    }
}

template <int SETS, class STATE> static void assignLines(CacheUnit040<SETS>& u, const STATE& s) {
    const typename STATE::Lines* const from[2] = {&s.data, &s.inst};
    for (int cache = 0; cache < 2; cache++) {
        for (int i = 0; i < 4 * SETS; i++) {
            const bool valid = (from[cache]->tag[i] & CacheUnit040<SETS>::LINE_VALID) != 0;
            u.cacheTag_[cache][i] = valid ? from[cache]->tag[i] : 0, u.dropNear(i), u.dropCode(i);
            for (int n = 0; n < 4 && valid; n++) u.cacheData_[cache][i][n] = from[cache]->data[i][n];
        }
        u.cacheCounter_[cache] = from[cache]->counter;
    }
}

// Whether a program can reach these lines
template <int SETS, class STATE> static bool validLines(const STATE& s) {
    typedef CacheUnit040<SETS> Unit;
    if (s.inst.counter > 3 || s.data.counter > 3) return false;
    for (int i = 0; i < Unit::LINES; i++) {
        const uint32_t inst = s.inst.tag[i], data = s.data.tag[i];
        if (inst & Unit::LINE_DIRTY) return false;
        if ((data & Unit::LINE_DIRTY) && !(data & Unit::LINE_VALID)) return false;
        if (((inst & Unit::LINE_VALID) && (inst & 0x3e0)) || ((data & Unit::LINE_VALID) && (data & 0x3e0)))
            return false;
        // Bit 10 of the address is in the tag and the number of the set, on the 68060 (128 sets). With FOC or FIC, or if
        // the line is from a time with it, the set is one of the first 64 whatever the bit is
        if (i >= 4 * 64 && (inst & Unit::LINE_VALID) && !(inst & 0x400)) return false;
        if (i >= 4 * 64 && (data & Unit::LINE_VALID) && !(data & 0x400)) return false;
        for (int k = i & ~3; k < i; k++) {
            if ((inst & Unit::LINE_VALID) && s.inst.tag[k] == inst) return false;
            if ((data & Unit::LINE_VALID) && !((s.data.tag[k] ^ data) & ~(uint32_t)Unit::LINE_DIRTY))
                return false;
        }
    }
    return true;
}
#endif

// The MMUs and the caches of the 68040
#ifdef YAC68K_WITH_68040

void CpuCore::saveMmu040State(Mmu040State& s) const {
    const M68040Unit& u = *unit040_;
    s.version = Mmu040State::VERSION;
    s.model = model_;
    s.registers.tc = u.mmu_.tc; // (field by field, as everywhere: a copy of a struct writes its unused bytes too)
    s.registers.urp = u.mmu_.urp;
    s.registers.srp = u.mmu_.srp;
    s.registers.itt0 = u.mmu_.itt0;
    s.registers.itt1 = u.mmu_.itt1;
    s.registers.dtt0 = u.mmu_.dtt0;
    s.registers.dtt1 = u.mmu_.dtt1;
    s.registers.mmusr = u.mmu_.mmusr;
    saveAtcs(static_cast<const Unit040&>(u), s);
}

// The bits are those of the MMUSR; T and U are never in an entry. A search that failed has only W, or only B
static bool validData040(uint32_t, uint32_t data) {
    enum : uint32_t { R = 1, W = 4, B = 0x800, NEVER = 0xa };
    if ((data & NEVER) != 0) return false;
    return data & R ? (data & B) == 0 : (data & ~(uint32_t)W) == 0 || data == B;
}

bool CpuCore::validMmu040State(const Mmu040State& s) {
    if (s.model == Model::M68EC040 && usedAtcs(s)) return false;
    return s.version == Mmu040State::VERSION && validMmu040Registers(s.registers) &&
           validAtc(s.inst, false, &validData040) && validAtc(s.data, false, &validData040);
}

void CpuCore::assignMmu040State(const Mmu040State& s) {
    M68040Unit& u = *unit040_;
    u.mmu_ = s.registers;
    assignAtcs(static_cast<Unit040&>(u), s);
    updateTranslate040();
}

void CpuCore::saveCache040State(Cache040State& s) const {
    const M68040Unit& u = *unit040_;
    s.version = Cache040State::VERSION;
    s.model = model_;
    saveLines(static_cast<const CacheUnit040<64>&>(u), s);
    // A time that is over is a large difference, also when cycles_ wraps
    const uint64_t bus = u.busFree_ - cycles_, fpu = u.fpFree_ - cycles_;
    s.busBusy = bus <= BUS_AHEAD040 ? (uint8_t)bus : 0;
    s.fpuBusy = fpu <= 255 ? (uint8_t)fpu : 0;
}

bool CpuCore::validCache040State(const Cache040State& s) {
    if (s.version != Cache040State::VERSION) return false;
    if (s.busBusy > BUS_AHEAD040 || (s.fpuBusy != 0 && s.model != Model::M68040)) return false;
    return validLines<64>(s);
}

void CpuCore::assignCache040State(const Cache040State& s) {
    M68040Unit& u = *unit040_;
    assignLines(static_cast<CacheUnit040<64>&>(u), s);
    u.busFree_ = cycles_ + s.busBusy;
    u.fpFree_ = cycles_ + s.fpuBusy;
}
#endif

// ---- the 68060's registers outside CpuState

uint32_t CpuCore::pcr060() const {
    return (hasFp060() ? PCR060_MC68060 : PCR060_MC68LC060) | (uint32_t)unit060_->revision_ << 8 | unit060_->pcr_;
}

void CpuCore::getMmu060Registers(Mmu060Registers& r) const {
    r = is060(model_) ? unit060_->mmu_ : Mmu060Registers();
}

bool CpuCore::validMmu060Registers(const Mmu060Registers& r) {
    if ((r.tc & ~TC060_BITS) != 0 || ((r.urp | r.srp) & ~RP040_BITS) != 0) return false;
    return ((r.itt0 | r.itt1 | r.dtt0 | r.dtt1) & ~TT040_BITS) == 0;
}

// Everything is checked before anything changes: every bit has to exist in its register
bool CpuCore::setMmu060Registers(const Mmu060Registers& r) {
    if (!is060(model_) || !validMmu060Registers(r)) return false;
    unit060_->mmu_ = r;
    unit060_->flushAtcs();
    updateTranslate060();
    return true;
}

void CpuCore::getControl060Registers(Control060Registers& r) const {
    if (!is060(model_)) {
        r = Control060Registers();
        return;
    }
    r.buscr = unit060_->buscr_;
    r.pcr = pcr060();
}

bool CpuCore::validControl060Registers(const Control060Registers& r) const {
    if ((r.buscr & ~BUSCR_BITS) != 0 || (r.pcr & ~(PCR060_ID | PCR060_BITS)) != 0) return false;
    return (r.pcr & PCR060_ID) == (pcr060() & PCR060_ID); // identification and revision are the chip's
}

bool CpuCore::setControl060Registers(const Control060Registers& r) {
    if (!is060(model_) || !validControl060Registers(r)) return false;
    writeBuscr060(r.buscr);
    unit060_->pcr_ = r.pcr & PCR060_BITS;
    return true;
}

// LOCK of BUSCR (UM60 7-4, 7-5). Bus::busLock() hears of the changes of the pin; TAS and CAS (busLocked_) inside a
// sequence of BUSCR keep it asserted, and their own lock ends it only after the sequence has ended (Core::lockBus())
void CpuCore::setLock060(uint8_t state) {
    M68060Unit& u = *unit060_;
    const bool before = u.lock_ == LOCK_ON, after = state == LOCK_ON;
    u.lock_ = state;
    lock060_ = state == LOCK_ARMED || state == LOCK_ON;
    updateSlow040();
    if (before != after && !busLocked_) bus_->busLock(after); // (last: the callback can leave step() for good)
}

// A write of BUSCR (MOVEC, setControl060Registers()). L = 1 arms LOCK for the next operand access unless it is
// asserted, also after a sequence that LE has ended; L = 0 negates it (choices: 7-5 speaks only of "setting the L-bit")
void CpuCore::writeBuscr060(uint32_t v) {
    unit060_->buscr_ = v;
    lockHeld060_ = false; // of a bit field that a bus error has ended
    if (!(v & BUSCR_L)) setLock060(LOCK_NONE);
    else if (unit060_->lock_ != LOCK_ON) setLock060(LOCK_ARMED);
}

// Every exception copies L to SL and LE to SLE, clears L and LE and negates LOCK (UM60 7-5), before its frame. SLE is a
// copy, although Figure 7-5 gives it the opposite sense ("0 = LOCKE asserted")
void CpuCore::exceptionBuscr060() {
    M68060Unit& u = *unit060_;
    u.buscr_ = (u.buscr_ & (BUSCR_L | BUSCR_LE)) >> 1;
    lockHeld060_ = false;
    setLock060(LOCK_NONE);
}

// The bus lock that a callback has left by leaving step() (longjmp, a C++ exception) inside TAS, CAS, CAS2 or a table
// search, and LOCK of BUSCR, end with one busLock(false): Core::leftUnit(), loadState(), a change of model. With L set,
// LOCK of BUSCR that was waiting or asserted waits for the next operand again; one that the write with LE has ended
// stays so
void CpuCore::endBusLock() {
    bool on = busLocked_ | walkLocked_; // (| for no branches that the tests cannot reach: walkLocked_ is the 68030's)
    busLocked_ = walkLocked_ = false;
    if (is060(model_) && lock060_) {
        M68060Unit& u = *unit060_;
        on |= u.lock_ == LOCK_ON;
        u.lock_ = LOCK_NONE; // no call from setLock060(): the one below
        lockHeld060_ = false;
        setLock060(LOCK_ARMED); // lock060_: L is set
    }
    if (on) bus_->busLock(false);
}

#ifdef YAC68K_WITH_68060
// The MMUs and the caches of the 68060
void CpuCore::saveMmu060State(Mmu060State& s) const {
    const M68060Unit& u = *unit060_;
    s.version = Mmu060State::VERSION;
    s.model = model_;
    s.registers.tc = u.mmu_.tc;
    s.registers.urp = u.mmu_.urp;
    s.registers.srp = u.mmu_.srp;
    s.registers.itt0 = u.mmu_.itt0;
    s.registers.itt1 = u.mmu_.itt1;
    s.registers.dtt0 = u.mmu_.dtt0;
    s.registers.dtt1 = u.mmu_.dtt1;
    getControl060Registers(s.control);
    saveAtcs(static_cast<const Unit040&>(u), s);
    s.fetchFault = failedFetch_ ? u.fetchFault_ : 0;
    s.lock = u.lock_;
}

// A search that fails makes no entry, and that of a user access fails if it finds S
static bool validData060(uint32_t tag, uint32_t data) {
    enum : uint32_t { R = 1, S = 0x80, ENTRY = 0xfffff7f5u };
    return !(data & ~(uint32_t)ENTRY) && (data & R) && (!(data & S) || (tag & 2));
}

// The bits of the FSLW that an instruction fetch leaves (Core::noteFetch060(), UM60 8-22 to 8-24): those of a fault of
// the MMU, of which there is one, or RE, with TTR if a transparent translation register matched.
// LK: BUSCR.L was set then, or it was the locked read of a table search
static bool validFetchFault060(uint32_t v, bool atc, bool supervisor) {
    enum : uint32_t { LK = 0x02000000, PTA = 0x1000, PTB = 0x800, IL = 0x400, PF = 0x200, SP = 0x100, TWE = 0x40,
                      RE = 0x20, TTR = 8 };
    if (v == 0) return true; // not known
    v &= ~(uint32_t)LK;
    if (!atc) return (v & ~(uint32_t)TTR) == RE;
    return v == PTA || v == PTB || v == IL || v == PF || (v == SP && !supervisor) || v == TWE;
}

bool CpuCore::validMmu060State(const Mmu060State& s) const {
    if (s.version != Mmu060State::VERSION || s.model != model_) return false;
    if (!validMmu060Registers(s.registers) || !validControl060Registers(s.control)) return false;
    // Not 0 exactly with L; ended only with LE, whose write ends it
    if (s.lock > LOCK_ENDED || (s.lock != LOCK_NONE) != ((s.control.buscr & BUSCR_L) != 0)) return false;
    if (s.lock == LOCK_ENDED && !(s.control.buscr & BUSCR_LE)) return false;
    if (s.model == Model::M68EC060 && usedAtcs(s)) return false;
    if (s.model == Model::M68EC060 && failedFetchAtc_ && s.fetchFault != 0) return false; // nor does a search fail there
    const bool supervisor = (failedFetch_ & 2) != 0; // FC2 of the fetch: SP is only for a user access
    if (failedFetch_ ? !validFetchFault060(s.fetchFault, failedFetchAtc_, supervisor) : s.fetchFault != 0) return false;
    return validAtc(s.inst, true, &validData060) && validAtc(s.data, true, &validData060);
}

void CpuCore::assignMmu060State(const Mmu060State& s) {
    M68060Unit& u = *unit060_;
    u.mmu_ = s.registers;
    u.buscr_ = s.control.buscr;
    u.pcr_ = s.control.pcr & PCR060_BITS;
    assignAtcs(static_cast<Unit040&>(u), s);
    u.fetchFault_ = s.fetchFault;
    updateTranslate060();
    lockHeld060_ = false;
    setLock060(s.lock); // last: the Bus hears of LOCK if it changes, and sees the whole state then
}

void CpuCore::saveCache060State(Cache060State& s) const {
    s.version = Cache060State::VERSION;
    s.model = model_;
    saveLines(static_cast<const CacheUnit040<128>&>(*unit060_), s);
    // Timing060: every other field is set or cleared before the next instruction uses it
    const Timing060& m = unit060_->time_;
    Cache060State::Timing& t = s.timing;
    const uint64_t bus = m.busFree - cycles_, line = m.lineFree - cycles_, fpu = m.fpFree - cycles_;
    t.busBusy = bus <= M68060Unit::BUS_AHEAD ? (uint16_t)bus : 0;
    t.lineBusy = line <= t.busBusy ? (uint16_t)line : 0;
    t.fpuBusy = fpu <= M68060Unit::FPU_AHEAD ? (uint8_t)fpu : 0;
    t.changed = m.changed;
    t.quick = m.quick & m.changed; // an exception clears only changed
    t.loaded = m.loaded & m.changed;
    const bool p = m.pairable;
    t.pairable = p;
    t.prevChanged = p ? m.prevChanged : 0;
    t.prevQuick = p ? m.prevQuick & m.prevChanged : 0;
    t.prevLoaded = p ? m.prevLoaded & m.prevChanged : 0;
    t.lastExec = p ? m.lastExec : 0;
    t.lastAddr = p ? m.lastAddr : 0;
    t.lastStall = p ? m.lastStall : 0;
    t.lastMem = p && m.lastMem;
    t.lastMoveL = p ? m.lastMoveL : 0;
    t.lastOpL = p ? m.lastOpL : 0;
    for (uint32_t i = 0; i < M68060Unit::BRANCHES; i++) s.branches.entry[i] = unit060_->branches_[i];
    s.branches.counter = unit060_->branchCounter_;
}

// Registers loaded from memory are An, and quick and loaded are among those that changed
static bool validRegisters060(uint16_t changed, uint16_t quick, uint16_t loaded) {
    return !((quick | loaded) & ~changed) && !(loaded & 0xff);
}

static bool validTiming060(const Cache060State::Timing& t, bool fpu) {
    if (t.lineBusy > t.busBusy || (t.fpuBusy != 0 && !fpu)) return false;
    if (t.pairable > 1 || !validRegisters060(t.changed, t.quick, t.loaded)) return false;
    if (!t.pairable) return true;
    if (!validRegisters060(t.prevChanged, t.prevQuick, t.prevLoaded) || (t.lastAddr & 0xff) || t.lastMem > 1)
        return false;
    // The last instruction went alone (dispatch060()): what changed is its registers, and an An that its addresses
    // changed is always in quick
    if (t.changed != (t.lastExec | t.lastAddr) || (t.lastAddr & ~t.quick)) return false;
    // It is a MOVE.L to Rx, an <op>.L to Dx, or neither; that register is its one result
    if (t.lastMoveL != 0xff && t.lastOpL != 0xff) return false;
    if (t.lastMoveL != 0xff) return t.lastMoveL < 16 && t.lastExec == 1u << t.lastMoveL;
    return t.lastOpL == 0xff || (t.lastOpL < 8 && t.lastExec == 1u << t.lastOpL);
}

// A line of the 68060 has one D bit
// Whether a program can reach these entries of the branch cache
static bool validBranches060(const Cache060State::Branches& b) {
    if (b.counter > 3) return false;
    for (uint32_t i = 0; i < 256; i++) {
        const uint32_t e = b.entry[i];
        if (e && ((e & 0x38) || !(e & 4))) return false;
        for (uint32_t k = i & ~3u; k < i; k++)
            if (e && !((b.entry[k] ^ e) & ~3u)) return false;
    }
    return true;
}

bool CpuCore::validCache060State(const Cache060State& s) {
    if (s.version != Cache060State::VERSION && s.version != 1) return false;
    for (int i = 0; i < M68060Unit::LINES; i++) {
        const uint32_t dirty = s.data.tag[i] & M68060Unit::LINE_DIRTY;
        if (dirty != 0 && dirty != M68060Unit::LINE_DIRTY) return false;
    }
    if (s.timing.busBusy > M68060Unit::BUS_AHEAD) return false;
    if (s.timing.fpuBusy > M68060Unit::FPU_AHEAD) return false;
    return validLines<128>(s) && validTiming060(s.timing, s.model == Model::M68060) && (s.version == 1 || validBranches060(s.branches));
}

void CpuCore::assignCache060State(const Cache060State& s) {
    assignLines(static_cast<CacheUnit040<128>&>(*unit060_), s);
    const bool branches = s.version != 1;
    for (uint32_t i = 0; i < M68060Unit::BRANCHES; i++) unit060_->branches_[i] = branches ? s.branches.entry[i] : 0;
    unit060_->branchCounter_ = branches ? s.branches.counter : 0;
    clearTiming060();
    Timing060& m = unit060_->time_;
    const Cache060State::Timing& t = s.timing;
    m.busFree = cycles_ + t.busBusy;
    m.lineFree = cycles_ + t.lineBusy;
    m.fpFree = cycles_ + t.fpuBusy;
    m.changed = t.changed;
    m.quick = t.quick;
    m.loaded = t.loaded;
    if (!t.pairable) return; // the rest may have any value, or none
    m.pairable = true;
    m.prevChanged = t.prevChanged;
    m.prevQuick = t.prevQuick;
    m.prevLoaded = t.prevLoaded;
    m.lastExec = t.lastExec;
    m.lastAddr = t.lastAddr;
    m.lastStall = t.lastStall;
    m.lastMem = t.lastMem != 0;
    m.lastMoveL = t.lastMoveL;
    m.lastOpL = t.lastOpL;
}
#endif

bool CpuCore::dirtyLines040() const {
    const uint32_t* tags = is040(model_)   ? unit040_->cacheTag_[0]
                           : is060(model_) ? unit060_->cacheTag_[0]
                                           : nullptr;
    const int n = is060(model_) ? (int)M68060Unit::LINES : (int)M68040Unit::LINES;
    for (int i = 0; tags && i < n; i++)
        if (tags[i] & M68040Unit::LINE_DIRTY) return true;
    return false;
}

// With E = 0 the default attributes of TC count: they translate too, if one of DCO, DWO and DCI is not 0
void CpuCore::updateTranslate060() {
    forgetXlat(); // TC or a TTR may have changed
    const Mmu060Registers& m = unit060_->mmu_;
    const uint32_t enable = model_ == Model::M68EC060 ? 0u : (uint32_t)TC040_E; // no table search there (UM60 B-1)
    translate040_ = (m.tc & (enable | 0x0338)) || ((m.itt0 | m.itt1 | m.dtt0 | m.dtt1) & TT040_E);
    updateSlow040();
}

// size: the bytes from the aligned start on. Nothing else is written before the first run() of a 68030. endCall() reads and
// writes the old memory: it is the Cpu's until this returns
bool CpuCore::setBlockMemory(void* memory, size_t size, size_t least) {
    endCall();
    blocks_ = nullptr;
    if (!memory) return true;
    if (size < least) return false;
    const uintptr_t at = (uintptr_t)memory, start = (at + 63) & ~(uintptr_t)63;
    // (an array of unsigned char has an object of a type that is trivial to make where it is first written: P0593)
    blocks_ = reinterpret_cast<BlockHead*>(start);
#ifdef YAC68K_WITH_68030
    blocks_->run = &goBlocks030;
    blocks_->faultPc = &faultPc030;
#endif
    const size_t most = (size_t)1 << 31; // the blocks have offsets of 32 bits
    blocks_->size = (size < most ? size : most) - (size_t)(start - at);
    blocks_->cacheChanged = true;
    blocks_->made = false;
    blocks_->changes = BlockHead::ALL;
    blocks_->fault = nullptr;
    blocks_->slow = nullptr;
    return true;
}

void CpuCore::forgetXlat() {
    forgetEntries(0xffffffffu);
#ifdef YAC68K_WITH_68040
    if (is040(model_)) unit040_->forgetXlat();
#endif
#ifdef YAC68K_WITH_68060
    if (is060(model_)) unit060_->forgetXlat();
#endif
}

void CpuCore::updateTranslate040() {
    forgetXlat(); // TC or a TTR may have changed
    const Mmu040Registers& m = unit040_->mmu_;
    unit040_->tc_ = model_ == Model::M68EC040 ? 0 : m.tc; // no table search there, and pages of 4 KB (UM40 B-7, B-12)
    translate040_ = (unit040_->tc_ & TC040_E) || ((m.itt0 | m.itt1 | m.dtt0 | m.dtt1) & TT040_E);
    updateSlow040();
}

#if __cplusplus < 201703L
// Before C++17, odr-used static constexpr members need a definition outside the class
constexpr int CpuCore::FAST_PAGES;
constexpr uint32_t CpuCore::NO_FAULT_PC;
constexpr uint32_t CpuCore::HOLD_VALID;
constexpr uint64_t CpuCore::RP_BITS;
constexpr int CpuCore::ATC_ENTRIES;
constexpr int CpuCore::ATC_HINTS;
#endif

} // namespace detail

#if __cplusplus < 201703L
constexpr uint32_t CpuState::VERSION;
constexpr uint32_t CacheState::VERSION;
constexpr uint32_t MmuState::VERSION;
constexpr uint32_t Cache030State::VERSION;
constexpr uint32_t Mmu040State::VERSION;
constexpr uint32_t Mmu060State::VERSION;
constexpr uint32_t Cache040State::VERSION;
constexpr uint32_t Cache060State::VERSION;
constexpr int Cpu::FAST_PAGES;
constexpr size_t Cpu::MIN_BLOCK_MEMORY;
constexpr uint8_t BusClass::SAME_WAITS;
constexpr size_t M68060Unit::MIN_BLOCK_MEMORY;
#endif

bool M68060Unit::setBlockMemory(void* memory, size_t size) {
    const bool enough = memory && size >= MIN_BLOCK_MEMORY;
    blocks_ = enough ? memory : nullptr;
    blockSize_ = enough ? size : 0;
    near_ = nullptr;
    goBlocks_ = nullptr;
#ifdef YAC68K_WITH_68060
    if (enough) goBlocks_ = &detail::CpuCore::goBlocks060;
#endif
    return enough || !memory;
}

void detail::CpuCore::clearTiming060() {
#ifdef YAC68K_WITH_68060
    if (!unit060_) return;
    detail::Timing060& m = unit060_->time_;
    m = detail::Timing060();
    m.busFree = m.lineFree = m.lineWait = m.fpFree = cycles_; // not 0, which can be ahead of a counter near its end
#endif
}

void detail::CpuCore::moveTiming060(uint64_t by) {
#ifdef YAC68K_WITH_68060
    unit060_->time_.busFree += by;
    unit060_->time_.lineFree += by;
    unit060_->time_.lineWait += by;
    unit060_->time_.fpFree += by;
#else
    (void)by;
#endif
}

} // namespace m68k
