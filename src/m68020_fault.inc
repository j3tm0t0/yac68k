// MC68020 bus and address errors: Core<MODEL> with MODEL >= 2 (included from m68k_core.inc). Frames $A (short bus
// fault) and $B (long bus fault), and RTE of them. read<S>(), write<S>(), group0(), jump(), attend(), execOne() and
// rte020() call into this file for the 68020; the 68000 and 68010 do not use it. The choices are in the README ("Bus
// and address errors"); in short:
// - Every data fault is $B, stacked PC the instruction (UM 6-28). RTE runs the instruction again from its start: the
//   operands it had completed are replayed from a log in the frame, one entry per operand (not per bus cycle, so that
//   an 8-bit port does not fill the log); reads give the logged value, writes are not made again. The faulted operand:
//   DF set, its remaining bytes are made again at the frame's fault address; DF clear, they count as done (UM 6-25).
// - The frame goes below what the instruction has pushed with -(A7) (fault020()).
// - A read-modify-write sequence (TAS, CAS, CAS2) runs again whole with DF set (UM 6-26), the bus locked again; with
//   DF clear the handler emulated the whole instruction (UM 6-25).
// - Instruction fetches are not logged. A failed fetch is deferred (deferFetch020()): the long word is marked, the
//   instruction runs again with it, and the fault is taken only where a marked word is used (UM 5-55).
// - The internal words of $B are this library's own; version 1 in bits 15-12 of +$36.
//
// Sources: MC68020 User's Manual (UM) 5.5, 6.1.2, 6.1.3, 6.2 (Figure 6-8, the SSW) and 6.4 (Table 6-5); the 68010's
// continuation (src/m68k_core.inc), whose snapshot and log this reuses.

namespace m68k {
namespace detail {

// ---------------------------------------------------------------- data operands

static inline uint32_t bytesMask(int n) { return n >= 4 ? 0xffffffffu : (1u << (8 * n)) - 1; }

template <int MODEL> void Core<MODEL>::noteRead020(uint32_t v) {
    const uint32_t st = istate_;
    const uint32_t n = (st >> 8) & 31;
    readLog_[2 * n] = (uint16_t)(v >> 16);
    readLog_[2 * n + 1] = (uint16_t)v;
    istate_ = st + (IS_CYCLE | IS_READ);
}

template <int MODEL> template <int S, bool FAST> YAC68K_HOT uint32_t Core<MODEL>::readOp020(uint32_t addr, int fc) {
    if (!FAULT020) return readCycles<S, FAST>(addr, fc); // the 68040: no log (its frames are its own)
    uint32_t v;
    if (replaying()) return gateRead020<FAST>(S, addr, fc);
    opAddr_ = addr;
    opSize_ = S;
    opDone_ = 0; // (opPart_: only with bytes done)
    opWrite_ = false;
    opActive_ = true;
    opFc_ = (uint8_t)fc;
    v = readCycles<S, FAST>(addr, fc);
    opActive_ = false;
    noteRead020(v);
    return v;
}

template <int MODEL> template <int S, bool FAST> YAC68K_HOT void Core<MODEL>::writeOp020(uint32_t addr, uint32_t v, int fc) {
    if (!FAULT020) return writeCycles<S, FAST>(addr, v, fc);
    if (replaying()) return gateWrite020<FAST>(addr, fc);
    opAddr_ = addr;
    opSize_ = S;
    opDone_ = 0;
    opWrite_ = true;
    opActive_ = true;
    opFc_ = (uint8_t)fc;
    opValue_ = v;
    writeCycles<S, FAST>(addr, v, fc);
    opActive_ = false;
    istate_ += IS_CYCLE;
}

template <int MODEL> uint32_t Core<MODEL>::cpuRead020(uint32_t addr, int size) {
    if (!FAULT020) return readRest020(size, addr, 7);
    uint32_t v;
    if (replaying()) return gateRead020(size, addr, 7);
    opAddr_ = addr;
    opSize_ = (uint8_t)size;
    opDone_ = 0;
    opPart_ = 0;
    opFc_ = 7;
    opWrite_ = false;
    opActive_ = true;
    v = readRest020(size, addr, 7);
    opActive_ = false;
    noteRead020(v);
    return v;
}

template <int MODEL> void Core<MODEL>::cpuWrite020(uint32_t addr, int size, uint32_t v) {
    if (!FAULT020) return writeRest020(size, addr, v, 7);
    if (replaying()) return gateWrite020(addr, 7);
    opAddr_ = addr;
    opSize_ = (uint8_t)size;
    opDone_ = 0;
    opPart_ = 0; // (the frame's +$30: nothing read)
    opValue_ = v;
    opFc_ = 7;
    opWrite_ = true;
    opActive_ = true;
    writeRest020(size, addr, v, 7);
    opActive_ = false;
    istate_ += IS_CYCLE;
}

// The rest of an operand, n bytes (1 to 4) at addr
template <int MODEL> template <bool FAST> uint32_t Core<MODEL>::readRest020(int n, uint32_t addr, int fc) {
    if (fc == 7) { // CPU space: one call, the whole operand (n is its size: CPU space has no partial operand)
        uint32_t v = 0;
        plainCycle(false);
        if (!bus_->cpuSpaceRead(addr & busMask(), n, v)) busError(addr & busMask(), false, 7);
        return v & bytesMask(n);
    }
    switch (n) {
    case 1:
        return readCycles<1, FAST>(addr, fc);
    case 2:
        return readCycles<2, FAST>(addr, fc);
    case 3:
        return readCycles<3, FAST>(addr, fc);
    default:
        return readCycles<4, FAST>(addr, fc);
    }
}

template <int MODEL> template <bool FAST> void Core<MODEL>::writeRest020(int n, uint32_t addr, uint32_t v, int fc) {
    if (fc == 7) {
        plainCycle(true);
        if (!bus_->cpuSpaceWrite(addr & busMask(), n, v & bytesMask(n))) busError(addr & busMask(), true, 7);
        return;
    }
    switch (n) {
    case 1:
        writeCycles<1, FAST>(addr, v, fc);
        return;
    case 2:
        writeCycles<2, FAST>(addr, v, fc);
        return;
    case 3:
        writeCycles<3, FAST>(addr, v, fc);
        return;
    default:
        writeCycles<4, FAST>(addr, v, fc);
    }
}

// The operand made again at the frame's fault address: its address as the instruction has it (all 32 bits, also on the
// 68EC020), unless the handler moved the fault address elsewhere
template <int MODEL> uint32_t Core<MODEL>::operandAddr020(uint32_t addr, int skip) const {
    const uint32_t frame = faultAddr_ - (uint32_t)skip;
    return ((frame ^ addr) & busMask()) == 0 ? addr : frame;
}

// A register that says which operands an instruction has (the offset and width of a bit field): in the log as a read
// that is completed, so that a rerun has the same operands, and in the same number, as the run that the frame is of,
// also if the handler has changed the register
template <int MODEL> uint32_t Core<MODEL>::latch020(uint32_t v) {
    if (!FAULT020) return v;
    if (replayLeft_) {
        replayLeft_--;
        const int p = replayPos_++;
        v = p < replayN_ ? (uint32_t)replayLog_[2 * p] << 16 | replayLog_[2 * p + 1] : 0;
    }
    noteRead020(v);
    return v;
}

// The gates of a rerun, before each data operand: an operand replayed from the log, done by the handler, or the faulted
// one made again at the frame's fault address; a read returns its value. The values are the frame's, which a handler
// may have changed: only the bytes of the operand count, as a program could not have read more
template <int MODEL> template <bool FAST> uint32_t Core<MODEL>::gateRead020(int size, uint32_t addr, int fc) {
    uint32_t v;
    if (replayLeft_) {
        replayLeft_--;
        const int p = replayPos_++;
        v = (p < replayN_ ? (uint32_t)replayLog_[2 * p] << 16 | replayLog_[2 * p + 1] : 0) & bytesMask(size);
        noteRead020(v);
        return v;
    }
    const uint8_t mode = faultMode_;
    faultMode_ = FAULT_NONE;
    const int skip = faultSkip_ < size ? faultSkip_ : 0, rest = size - skip;
    uint32_t low;
    if (mode == FAULT_DONE) {
        low = faultData_ & bytesMask(rest); // the data input buffer, right-justified (UM 6-25)
    } else {                                // FAULT_RERUN: the rest of the operand at the frame's fault address
        if (MODEL == 3) fc = faultSsw_ & 7; // the SSW's space: a handler may have changed SFC (UM30 8-29)
        opAddr_ = operandAddr020(addr, skip);
        opSize_ = (uint8_t)size;
        opDone_ = (uint8_t)skip;
        opPart_ = faultPart_;
        opFc_ = (uint8_t)fc;
        opWrite_ = false;
        opActive_ = true;
        low = readRest020<FAST>(rest, faultAddr_, fc);
        opActive_ = false;
    }
    v = (skip ? faultPart_ << (8 * rest) | low : low) & bytesMask(size);
    noteRead020(v);
    return v;
}

// The faulted write made again sends the frame's data output buffer (the bytes still to do, right-justified), not the
// value that the instruction has in this run: RTE runs the faulted access again (UM30 8-29, 8-31), and the handler may
// have changed a register, or the buffer (UM30 8-30 advises against the latter; README). Its size is the frame's too
template <int MODEL> template <bool FAST> void Core<MODEL>::gateWrite020(uint32_t addr, int fc) {
    if (replayLeft_) {
        replayLeft_--;
        istate_ += IS_CYCLE;
        return;
    }
    const uint8_t mode = faultMode_;
    faultMode_ = FAULT_NONE;
    if (mode == FAULT_RERUN) {
        const int skip = faultSkip_, rest = faultSize_ - skip; // (checked in rteB020(): 1 to 4)
        if (MODEL == 3) fc = faultSsw_ & 7; // the SSW's space: a handler may have changed DFC (UM30 8-29)
        opAddr_ = operandAddr020(addr, skip);
        opSize_ = faultSize_;
        opDone_ = (uint8_t)skip;
        opPart_ = 0;
        opValue_ = faultOut_;
        opFc_ = (uint8_t)fc;
        opWrite_ = true;
        opActive_ = true;
        writeRest020<FAST>(rest, faultAddr_, faultOut_, fc); // (its bus cycles take rest bytes of it)
        opActive_ = false;
    }
    istate_ += IS_CYCLE;
}

// A read-modify-write sequence (TAS) on the 68020: the operand for a fault in it, and where the sequence began. True
// if a rerun finds it completed: its read is in v, and the sequence is not made again
template <int MODEL> bool Core<MODEL>::lockBegin020(uint32_t addr, uint8_t& v) {
    if (replayLeft_) { // the read and the write were completed (a fault after them)
        replayLeft_ = (uint8_t)(replayLeft_ - (replayLeft_ >= 2 ? 2 : replayLeft_));
        const int p = replayPos_++;
        v = (uint8_t)(p < replayN_ ? replayLog_[2 * p + 1] : 0);
        noteRead020(v);
        istate_ += IS_CYCLE;
        return true;
    }
    opLock_ = (uint16_t)istate_;
    opAddr_ = addr;
    opSize_ = 1;
    opDone_ = 0;
    opPart_ = 0;
    opFc_ = (uint8_t)fcData();
    opWrite_ = false;
    opActive_ = true;
    return false;
}

template <int MODEL> void Core<MODEL>::lockWrite020(uint32_t v) {
    opDone_ = 0;
    opPart_ = 0; // (the frame's +$30: nothing read)
    opValue_ = v;
    opWrite_ = true;
}

// The sequence is complete: in the log as a read and a write, so that a fault after it does not make it again
template <int MODEL> void Core<MODEL>::lockEnd020(uint8_t v) {
    opActive_ = false;
    opLock_ = 0xffff;
    noteRead020(v);
    istate_ += IS_CYCLE;
}

// CAS and CAS2: the locked sequence. lockStart020() is true if a rerun finds it completed (a fault after it): its
// reads then come from the log, its writes are not made, and the bus is not locked again. A fault in it runs it again
// whole (fault020() cuts the log back to opLock_)
template <int MODEL> bool Core<MODEL>::lockStart020() {
    if (!FAULT020) return false;
    if (replayLeft_) return true;
    opLock_ = (uint16_t)istate_;
    return false;
}

template <int MODEL> template <int S> uint32_t Core<MODEL>::lockedRead020(uint32_t addr) {
    if (!FAULT020) return readCycles<S, false>(addr, fcData());
    uint32_t v;
    if (replayLeft_) {
        replayLeft_--;
        const int p = replayPos_++;
        v = (p < replayN_ ? (uint32_t)replayLog_[2 * p] << 16 | replayLog_[2 * p + 1] : 0) & bytesMask(S);
    } else {
        opAddr_ = addr;
        opSize_ = S;
        opDone_ = 0;
        opPart_ = 0;
        opFc_ = (uint8_t)fcData();
        opWrite_ = false;
        opActive_ = true;
        v = readCycles<S, false>(addr, fcData());
        opActive_ = false;
    }
    noteRead020(v);
    return v;
}

template <int MODEL> template <int S> void Core<MODEL>::lockedWrite020(uint32_t addr, uint32_t v) {
    if (!FAULT020) return writeCycles<S, false>(addr, v, fcData());
    if (replayLeft_) {
        replayLeft_--;
    } else {
        opAddr_ = addr;
        opSize_ = S;
        opDone_ = 0;
        opPart_ = 0; // (the frame's +$30: nothing read)
        opValue_ = v;
        opFc_ = (uint8_t)fcData();
        opWrite_ = true;
        opActive_ = true;
        writeCycles<S, false>(addr, v, fcData());
        opActive_ = false;
    }
    istate_ += IS_CYCLE;
}

// ---------------------------------------------------------------- instruction words, $A

// A jump to an odd address: no bus cycle. The address error is taken before the next instruction (attend())
template <int MODEL> void Core<MODEL>::oddTarget020(uint32_t addr) {
    if (inGroup0_) addressError(addr, false, true); // in reset or a bus error's processing: the CPU halts (UM 6-6)
    pc_ = addr;
    ird_ = irc_ = 0;
    flowChanged();
    noTrace_ = true; // the address error comes first (UM 6.1.3: exception processing begins immediately)
    pipeOdd_ = true;
    pipeFault_ = true;
    updateAttention();
}

// Deferred prefetch faults (UM 5-55, 6-22): a long word of the instruction stream whose fetch had a bus error is marked
// (pfMark_: its address | 1 | FC2 << 1); fetching it again makes no bus cycle. The fault is taken when one of its words
// is used: as an extension word ($B, useWord020()) or as the next opcode ($A, pipeBoundary020())
template <int MODEL> bool Core<MODEL>::pfMarked020(uint32_t addr, int fc) const {
    const uint32_t key = (addr & busMask() & ~3u) | 1 | (uint32_t)((fc >> 2) & 1) << 1;
    // (pfLow_: only the second word of that long word failed)
    return (pfMark_[0] == key && (!(pfLow_ & 1) || (addr & 2))) || (pfMark_[1] == key && (!(pfLow_ & 2) || (addr & 2)));
}

// The word at addr is in the holding register, beside one whose fetch failed: it came from an image
template <int MODEL> bool Core<MODEL>::heldImage020(uint32_t addr) const {
    const int fc = fcProg();
    return holdKey_ == ((addr & ~3u) | HOLD_VALID | (uint32_t)(fc >> 2)) && pfMarked020(addr | 2, fc);
}

// The instruction uses the word at addr (an extension word, or one that it fetches and uses at once)
template <int MODEL> void Core<MODEL>::useWord020(uint32_t addr) {
    if (!pfMarked020(addr, fcProg())) return;
    pfUsed_ = true;
    pfWord_ = addr;
    group0(2, addr, false, fcProg());
}

// An image of the word at addr, from the frame of the RTE that runs
template <int MODEL> bool Core<MODEL>::image020(uint32_t addr, uint16_t& v) const {
    for (int i = 0; i < 2; i++) {
        if (imgKey_[i] != ((addr & busMask()) | 1)) continue;
        v = imgVal_[i];
        return true;
    }
    return false;
}

// The fetch of the long word at addr when fetchHook_ is set: a marked one gives 0 without a bus cycle; one with
// images from a $B frame takes them in place of its words (a word without an image is read from the Bus: the whole
// long word, which can fault again). Neither goes into the cache
template <int MODEL> bool Core<MODEL>::fetchSpecial020(uint32_t addr, int fc, uint32_t& v) {
    if (pfMark_[0] && pfMarked020(addr, fc)) {
        v = 0;
        return true;
    }
    const bool noLow = pfMark_[0] && pfMarked020(addr + 2, fc); // the first word of this long word has not failed
    uint16_t first = 0, second = 0;
    const bool hi = image020(addr, first), lo = image020(addr + 2, second);
    if (!hi && !lo) return false;
    v = hi && (lo || noLow) ? 0 : busFetch020(addr, fc); // a prefetch, past the caches
    if (hi) v = (v & 0xffff) | (uint32_t)first << 16;
    if (lo) v = (v & 0xffff0000u) | second;
    return true;
}

// At an instruction boundary with marks: an odd PC (vector 3) or a marked opcode (vector 2), the $A frame. No marked
// word left in the pipe (the opcode and the word after it): the marks go, and the next fetch of those words makes a
// bus cycle again
template <int MODEL> bool Core<MODEL>::pipeBoundary020() {
    if (pipeOdd_) {
        frameA020(3, 0x3000); // an odd PC: RC, RB
        return true;
    }
    const int fc = fcProg();
    if (pfMarked020(pc_, fc)) {
        if (MODEL == 3 && (pc_ & 2)) {
            frameOpcode030(); // $B: stage C of $A is in another long word (src/m68030_fault.inc)
            return true;
        }
        frameA020(2, 0xb000); // FC, RC, RB: the opcode is not in the frame (no stage D); RTE fetches it again
        return true;
    }
    if (!pfMarked020(pc_ + 2, fc) && !heldImage020(pc_ + 4)) {
        pfMark_[0] = pfMark_[1] = 0;
        pfLow_ = 0;
        fetchHook_ = false; // (no images: those of a $B frame end with the run again, or with an exception in it)
        holdKey_ = 0;
        pipeFault_ = false;
        updateAttention();
    }
    return false;
}

// The 12 bits of an SR (T1 T0 S M, I2-I0, X N Z V C) in 12 bits, for the internal word at +$36
template <int MODEL> uint16_t Core<MODEL>::packSR020(uint16_t sr) {
    return (uint16_t)((sr >> 12) << 8 | ((sr >> 8) & 7) << 5 | (sr & 0x1f));
}
template <int MODEL> uint16_t Core<MODEL>::unpackSR020(uint16_t w) {
    return (uint16_t)(((w >> 8) & 0xf) << 12 | ((w >> 5) & 7) << 8 | (w & 0x1f));
}

// MOVEM to registers run by RTE of $B (or after a deferred fetch fault) that faults before it has taken its resume state
// (an extension word, the fetch of the next long word): that state stays, as if the fault were in its transfers. The
// registers it had loaded are not loaded again, and their completed reads are still counted
template <int MODEL> void Core<MODEL>::keepMovem020() {
    if (!movemResume_) return;
    movemResume_ = false;
    movemDone_ = movemSkip_;
    movemA7_ = false; // (A7 is the same at the start: in that run it had been loaded already)
    movemFirst_ = movemReg_ = (uint8_t)readNo(); // no transfer of this run
    istate_ |= IS_MOVEM;
}

// A bus error on an instruction fetch (fault020()): mark the long word and go on without the exception. In an
// instruction, the instruction runs again from its start (rerunFetch020(): completed operands from the log, the marked
// long word without a bus cycle). In exception processing, which ends with the fetch of the handler, it is done. Returns
// if the fault is taken now (two marks already, or a log that does not fit)
template <int MODEL> void Core<MODEL>::deferFetch020(uint32_t addr, int fc) {
    const uint32_t key = (addr & busMask() & ~3u) | 1 | (uint32_t)((fc >> 2) & 1) << 1;
    // Every deferral marks something new: a long word in a free mark, or the first word of one whose mark was for the
    // second word only (fetched without an image). So there are at most four of them until a fault is taken, and step()
    // returns, whatever fails. A long word that is marked whole makes no bus cycle; its fetch can fail again only with
    // an address error (a frame changed by a handler), which is taken now
    auto usable = [&](int n) { return !pfMark_[n] || (pfMark_[n] == key && (pfLow_ & (1 << n))); };
    // (the second is not used before the first)
    const int slot = usable(0) ? 0 : pfMark_[0] != key && usable(1) ? 1 : -1;
    if (slot < 0) return;
    const uint32_t la = addr & busMask() & ~3u;
    // The first word is good if it comes from an image, or if the instruction has it in the pipe since its start (IRC;
    // after a change of flow or refetch() it is wanted from memory). But not a second time for the same long word
    const bool again = pfMark_[slot] == key;
    const bool pipe = ((istate_ >> 16) & 0xff) == 1 && !flow_ && !(istate_ & IS_REFETCH) &&
                      la == ((instrPc_ + 2) & busMask());
    const bool low = !again && (pipe || imgKey_[0] == (la | 1) || imgKey_[1] == (la | 1));
    keepMovem020();
    const uint32_t st = istate_;
    if (MODEL == 3 && deferMmu030()) { // an MMU instruction that is done (src/m68030_fault.inc)
    } else if (((st >> 16) & 0xff) == 1) {
        const bool inMovem = (st & IS_MOVEM) != 0;
        // The operands completed: those of this run, and those a replay (RTE of $B) had not given yet, in order
        const int n = (int)(st & 0xff) + replayLeft_, reads = (int)((st >> 8) & 0xff);
        uint16_t log[REPLAY_LOG];
        int logN = 0, all = 0; // all: the long words to log, also those past its end
        auto add = [&](uint16_t hi, uint16_t lo) {
            if (2 * logN < REPLAY_LOG) log[2 * logN] = hi, log[2 * logN + 1] = lo, logN++;
            all++;
        };
        for (int c = 0; c < reads; c++)
            if (!inMovem || c < movemFirst_ || c >= movemReg_) add(readLog_[(2 * c) & 63], readLog_[(2 * c + 1) & 63]);
        for (int p = replayLeft_ ? replayPos_ : replayN_; p < replayN_; p++) add(replayLog_[2 * p], replayLog_[2 * p + 1]);
        if (all > logN) return;
        for (int i = 0; i < 2 * logN; i++) replayLog_[i] = log[i];
        if (!inMovem) { // the registers, the SR and the three stack pointers as at the start
            const uint16_t sr = startSR();
            const bool s = (sr & 0x2000) != 0, m = (sr & 0x1000) != 0;
            const uint32_t usp = s ? snapInactiveSp_ : snapA_[7], sel = s ? snapA_[7] : snapInactiveSp_;
            for (int i = 0; i < 8; i++) d_[i] = snapD_[i];
            for (int i = 0; i < 7; i++) a_[i] = snapA_[i];
            setSR(sr);
            a_[7] = s ? sel : usp;
            inactiveSp_ = s ? usp : sel;
            otherSsp_ = snapOtherSsp_;
            (void)m;
        }
        replayLeft_ = (uint8_t)n;
        replayN_ = (uint8_t)logN;
        replayPos_ = 0;
        // faultMode_ stays: in a run by RTE of $B, an operand that it has not reached yet is still the faulted one
        movemResume_ = inMovem;
        if (rerunDepth_) endRteUnit020(); // RTE of $B ends here, with its time: the run again is a unit of its own
        rerunDepth_ = 0; // out of any RTE that was running it: the instruction runs from run() or step()
        movemSkip_ = movemDone_;
        pc_ = instrPc_;
        ird_ = instrOp_;
        irc_ = snapIrc_;
        prefetchRerun_ = true;
    } else { // exception processing: the fetches of jump() to the handler, its last step
        if ((addr & busMask() & ~3u) == (pc_ & busMask() & ~3u)) ird_ = 0; // the opcode's long word (pc_: the handler)
        irc_ = 0;
    }
    pfMark_[slot] = key;
    pfLow_ = (uint8_t)((pfLow_ & ~(1 << slot)) | (low ? 1 << slot : 0));
    fetchHook_ = true;
    holdKey_ = 0;
    opLock_ = 0xffff;
    istate_ = 0;
    pipeFault_ = true;
    updateAttention();
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// The instruction run again after deferFetch020() (from run() and step(), after their setjmp)
// The time: a unit of its own, as in execOne(); that of the run the fault ended is not counted, but its wait states
template <int MODEL> void Core<MODEL>::rerunFetch020() {
    prefetchRerun_ = false;
    if (MODEL == 3 && endMmu030()) return; // src/m68030_fault.inc
    const uint16_t op = ird_;
    const bool trace = tflag_ || t0flag_;
    curOp_ = op;
    noTrace_ = false;
    faultPcSet_ = false;
    beginInstr020(op);
    beginTiming020();
    t020_.op = op;
    handlers_[index_[op]](this, op);
    endInstr020();
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    movemResume_ = false;
    dropImages020(); // those of a $B frame were for this run only, not for a trace handler
    if (trace && !noTrace_ && traced020()) {
        beginTrace020();
        exception(9, pc_, 4);
        finishTiming020();
    }
} // (aborted() ends the step: endStep020())

// RTE of $B around the instruction it runs again: its timing record kept, and put back in one place (the counts of
// bus cycles go on: the run again is part of RTE's unit). The step's unit is the outermost RTE's: whatever ends it
// before that RTE returns (a trace, a deferred fetch fault, a longjmp out of the run again) goes through
// endRteUnit020(), with the outermost record; then no RTE puts its record back
template <int MODEL> void Core<MODEL>::saveRteTiming020(int depth) {
    const Timing020& t = t020_;
    TimeCase020& c = rteCase_[depth & 7];
    c.op = t.op;
    c.n = t.n;
    c.exc = t.exc;
    c.row = t.row;
    c.var = t.var;
    c.bkpt = t.bkpt;
    c.special = t.special;
}
template <int MODEL> void Core<MODEL>::rteTiming020(int depth) {
    Timing020& t = t020_;
    const TimeCase020& c = rteCase_[depth & 7];
    t.op = c.op;
    t.n = c.n;
    t.exc = c.exc;
    t.row = c.row;
    t.var = c.var;
    t.bkpt = c.bkpt;
    t.special = c.special;
}

// The run again by RTE of $B (or after a deferred fetch fault) finds that the instruction is not one to execute: a
// reserved extension word (perhaps from a stage image), illegal, privileged, line A or F. What the frame had for that
// run (the operands to replay, the faulted operand, the stage images) is for it only: the exception's accesses are
// not those, and the instruction, when it runs again from memory after the handler, has none of them. (A trap that
// the instruction makes, TRAP or CHK, is part of it: its frame and vector are replayed as its other accesses)
template <int MODEL> void Core<MODEL>::dropRerun020() {
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    movemResume_ = false;
    dropImages020();
}

template <int MODEL> void Core<MODEL>::endRteUnit020() {
    if (!rteUnitDone_) { // (a trace in a nested run has ended it, then a fetch of the trace handler fails)
        rteTiming020(0);
        finishTiming020();
        rteUnitDone_ = true;
    }
}

// The trace exception at the end of RTE of $B (in its handler): the time of the RTE, then the trace as a unit of its
// own, as in execOne()
template <int MODEL> void Core<MODEL>::trace020() {
    if (rerunDepth_)
        endRteUnit020();
    else
        finishTiming020();
    beginTrace020();
    exception(9, pc_, 4); // execOne() ends the trace's unit
}

// The time: Bus Cycle Fault (Short), UM 8-40, a unit of its own (after the instruction's, if it has not ended)
// The $A frame at the instruction boundary (vector 2 or 3), stacked PC the next instruction. An odd PC: RC and RB set
// (UM 6-22: "either RB and RC are set, or only RC"), FC and FB clear (address errors set no fault bit)
template <int MODEL> void Core<MODEL>::frameA020(int vector, uint16_t ssw) {
    faultTiming020(vector, false);
    clearFaults020();
    updateAttention();
    istate_ = 0;
    instrPc_ = pc_;
    inGroup0_ = true; // a fault on this frame halts (UM 6-6)
    const uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(4);
    a_[7] -= FRAME_A_SIZE;
    const uint32_t sp = a_[7];
    uint16_t w[FRAME_A_SIZE / 2] = {};
    w[0] = old;
    w[1] = (uint16_t)(pc_ >> 16);
    w[2] = (uint16_t)pc_;
    w[3] = formatWord(0xa, vector);
    w[5] = ssw;
    w[8] = (uint16_t)(pc_ >> 16); // data cycle fault address: no data cycle; the PC (a choice)
    w[9] = (uint16_t)pc_;
    for (int i = 0; i < FRAME_A_SIZE / 2; i += 2) write<4>(sp + 2 * (uint32_t)i, (uint32_t)w[i] << 16 | w[i + 1]);
    jumpVector(read<4>(vectorAddress(vector)));
    inGroup0_ = false;
    finishTiming020();
}

// ---------------------------------------------------------------- $B

// A bus error (group0() with MODEL >= 2). Kinds (bits 2-0 of +$08): 0 an instruction, run again with its log; 1
// exception processing between instructions (nothing to run again: RTE goes to the instruction it was for); 2 the log
// does not fit (RTE takes the format error); 3 an instruction that has changed nothing yet; 4 MOVEM to registers (goes
// on after the registers it has loaded); 5 a read-modify-write sequence; 6 the 68030's failed opcode at 4n + 2, with
// nothing to run again (src/m68030_fault.inc)
template <int MODEL> void Core<MODEL>::fault020(int vector, uint32_t addr, bool write, int fc, uint16_t old) {
    (void)write;
    const bool data = opActive_, used = pfUsed_;
    opActive_ = pfUsed_ = false;
    if (data && !opDone_) opPart_ = 0; // readOp020() leaves that of an earlier operand
    // In the dialog of a coprocessor instruction (after its first access) a fault is taken at once: $B of kind 7, which
    // holds the position in the dialog, and whose RTE goes on there (src/m68020_cop.inc)
    const bool dialog = copDialog_;
    copDialog_ = false;
    const bool cir = dialog && !data && fc == 7; // an access to the coprocessor's interface registers
    // A fetch marks its logical address: the Bus of the 68030 has seen the physical one
    const uint32_t fetchAddr = t020_.fetching ? fetchLa_ : addr;
    if (!data && !used && !dialog) deferFetch020(fetchAddr, fc); // returns if taken now
    // Taken now in copTake() (the fetch of the handler, two long words marked already): its RTE goes back to the
    // instruction, which is traced when it ends then, so aborted() does not stack the trace on this frame
    if (HAS_COP) copTraceTake_ = false;
    if (HAS_COP && dialog && t020_.row < 0) copPass(0); // the memory cycles of the dialog so far, the failed one too
    faultTiming020(vector, true); // the unit becomes the exception processing: Bus Cycle Fault (Long), UM 8-40
    const bool locked = data && opLock_ != 0xffff;
    const uint16_t lock = opLock_;
    keepMovem020();
    // Stage C, the word after the first, of a long word whose fetch failed, and not used yet: RC without FC
    // (UM30 8-28: "a fault occurred during a prefetch for the corresponding stage"), so that RTE fetches it again
    // Kind 7: the stages after the PC of the step, whose IRC is the stage C image (snapIrc_, copMark()), as RTE fetches
    // them first
    const uint32_t stagePc = dialog ? (copPhase_ == COPP_RESPONSE ? pc_ : copStepPc_) : instrPc_;
    const bool noStageC = !used && pfMarked020(stagePc + 2, (startSR() & 0x2000) ? 6 : 2);
    clearFaults020();
    updateAttention();
    // Operands of a replay (RTE of $B) not given yet: completed, after those of this run
    const int leftOps = locked ? 0 : replayLeft_, leftFrom = replayPos_, leftTo = replayN_;
    replayLeft_ = 0;
    const uint8_t pending = data ? (uint8_t)FAULT_NONE : faultMode_; // a faulted operand of an earlier frame, not reached yet
    faultMode_ = FAULT_NONE;
    copResend_ = false;
    const uint32_t st = istate_;
    const bool inInstr = ((st >> 16) & 0xff) == 1, inTrace = ((st >> 16) & 0xff) == 2;
    const bool restart = (st & IS_RESTART) != 0, inMovem = (st & IS_MOVEM) != 0;
    // Completed operands and reads (a locked sequence: those before it; the whole sequence runs again)
    int n = locked ? (lock & 0xff) : (int)(st & 0xff);
    const int reads = locked ? (lock >> 8) : (int)((st >> 8) & 0xff);
    uint32_t log[FRAME_B_LOG];
    const int room = inMovem ? FRAME_B_LOG - 1 : FRAME_B_LOG; // (MOVEM: +$54 holds its resume state)
    int logN = 0, all = 0; // all: the long words to log, also those past its end
    auto add = [&](uint32_t v) {
        if (logN < room) log[logN++] = v;
        all++;
    };
    // The reads of this run, but not MOVEM's transfers before the current one (after the last: a failed fetch that is
    // taken at once, with two marks)
    for (int c = 0; c < reads; c++)
        if (!inMovem || c < movemFirst_ || c >= movemReg_) add((uint32_t)readLog_[(2 * c) & 63] << 16 | readLog_[(2 * c + 1) & 63]);
    n += leftOps;
    for (int p = leftOps ? leftFrom : leftTo; p < leftTo; p++) add((uint32_t)replayLog_[2 * p] << 16 | replayLog_[2 * p + 1]);
    bool fits = all == logN;
    // An instruction that may run again from its start (RTE: IS_RESTART) does so when its log does not fit
    const bool again = restart && !fits;
    if (again) {
        n = 0;
        logN = 0;
    }
    if (dialog) {
        fits = false;
        logN = 0;
    }
    const int kind = dialog ? 7 : !inInstr ? 1 : again ? 3 : !fits ? 2 : inMovem ? 4 : locked ? 5 : 0;
    const uint16_t snapSr = startSR();
    // The stack pointers at the start (S and M from the SR then) and now: USP, the SSP that M selects now (the frame
    // goes there: a fault does not change M), and the other SSP
    const bool wasSuper = (snapSr & 0x2000) != 0, superNow = sflag_;
    const bool sameM = ((snapSr & 0x1000) != 0) == mflag_;
    const uint32_t startUsp = wasSuper ? snapInactiveSp_ : snapA_[7];
    const uint32_t startSel = wasSuper ? snapA_[7] : snapInactiveSp_; // the SSP that M selected at the start
    const uint32_t startHere = sameM ? startSel : snapOtherSsp_, startOther = sameM ? snapOtherSsp_ : startSel;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    const uint32_t here = a_[7]; // MOVEM to registers that has loaded A7 in supervisor mode goes on with it
    // The registers go back to their values at the start (MOVEM to registers keeps those it has loaded). The frame goes
    // below the SSP at the start, or as it is if lower (an (A7)+ operand above it is not overwritten), and below the
    // bytes that the instruction pushes with -(A7) from there (predecA7Bytes(): MOVEM to -(A7) moves A7 at its end; a
    // run by RTE has the same start SSP and pushes the same): so it overwrites neither what was pushed, by the
    // instruction or by the handler, nor what is still to be pushed. Other data below the SP is not kept, as with an
    // interrupt (the UM puts the frame at SP). Distances from the start SSP, modulo 2^32: the SSP can wrap
    if ((int32_t)(a_[7] - startHere) > 0) a_[7] = startHere;
    if (wasSuper && superNow && sameM && !dialog) { // (kind 7 goes on from the step: what it pushed stays pushed)
        const uint32_t pushed = predecA7Bytes(instrOp_, snapIrc_, true);
        if (startHere - a_[7] < pushed) a_[7] = startHere - pushed;
    }
    if (kind != 4) {
        for (int i = 0; i < 8; i++) d_[i] = snapD_[i];
        for (int i = 0; i < 7; i++) a_[i] = snapA_[i];
        inactiveSp_ = startUsp;
        otherSsp_ = startOther;
    }
    // (MOVEM loads A7 last: after it only a failed fetch that is taken at once, a third mark, comes here)
    const uint32_t delta = (kind == 4 && wasSuper && movemA7_ ? here : startHere) - a_[7];
    // The faulted operand: the bytes still to do (SIZE), where they start, and those done
    const int rest = data ? opSize_ - opDone_ : cir ? opSize_ : 0;
    const uint32_t faultAddr = data ? (opAddr_ + opDone_) & busMask() : cir ? opAddr_ : 0;
    uint16_t ssw = 0x1000; // RB: stage B is not modelled (its image is 0)
    if (data) {
        ssw |= (uint16_t)(0x0100 | (locked ? 0x80 : 0) | (opWrite_ ? 0 : 0x40) | (rest & 3) << 4 | opFc_);
    } else if (cir) {
        ssw |= (uint16_t)(0x0100 | (write ? 0 : 0x40) | (rest & 3) << 4 | 7); // DF, RW, SIZE, FC 7
    } else if (inInstr) {
        ssw |= 0xa000; // FC, RC: an instruction fetch (run again by the rerun)
        // 68030: FB too if stage B, the word after stage C, is in the long word that failed: neither has its word
        // (stage C is at 4n + 2 for example when DBcc ends its loop: it reads the word after its displacement)
        if (MODEL == 3 && !(used && (pfWord_ & 2))) ssw |= 0x4000;
    }
    if (noStageC) ssw |= 0x2000;
    uint32_t out = (data || cir) && opWrite_ ? opValue_ & bytesMask(rest) : 0;
    // An instruction fetch in a run by RTE of $B that had not reached the faulted operand of that frame: the new frame
    // keeps it (DF set: it is made again; clear: the handler did it), so that RTE of this one does the same
    // (pending: a fault that is no data access, in a run by RTE that has read only what the log gave: kind 0 or 4)
    const bool carry = pending != FAULT_NONE;
    if (carry) {
        ssw = (uint16_t)((ssw & ~0x01ffu) | (faultSsw_ & ~0x0100u) | (pending == FAULT_RERUN ? 0x0100 : 0));
        out = faultOut_;
    }
    const uint32_t instr = dialog ? copPc_ : instrPc_;
    uint16_t w[FRAME_B_SIZE / 2] = {};
    w[0x00 / 2] = old;
    w[0x02 / 2] = (uint16_t)(instr >> 16);
    w[0x04 / 2] = (uint16_t)instr;
    w[0x06 / 2] = formatWord(0xb, vector);
    // Bit 9: kind 1, the trace exception, taken again by RTE (+$30: the address of the traced instruction)
    w[0x08 / 2] = (uint16_t)(kind | (data || carry ? 8 : 0) | (kind == 4 ? movemDone_ << 4 : 0) | (inTrace ? 0x200 : 0));
    w[0x0a / 2] = ssw;
    w[0x0c / 2] = used || noStageC ? 0 : snapIrc_; // stage C: the word after the first, as at the start; failed: 0
    w[0x10 / 2] = (uint16_t)((carry ? faultAddr_ : faultAddr) >> 16);
    w[0x12 / 2] = (uint16_t)(carry ? faultAddr_ : faultAddr);
    w[0x14 / 2] = (uint16_t)(instr >> 16);
    w[0x16 / 2] = (uint16_t)instr;
    w[0x18 / 2] = (uint16_t)(out >> 16);
    w[0x1a / 2] = (uint16_t)out;
    w[0x1c / 2] = snapSr;
    w[0x1e / 2] = dialog ? copOp_ : instrOp_;
    w[0x20 / 2] = (uint16_t)(delta >> 16);
    w[0x22 / 2] = (uint16_t)delta;
    uint32_t stageB = used ? pfWord_ + 2 : (dialog ? stagePc : instr) + 4; // stage B address (UM 6-22); C is before it
    if (MODEL == 3 && !data && !cir && !used && inInstr) { // a fetch fault taken at once: the long word that failed
        stageB = (fetchAddr & ~3u) + 2;
        w[0x0c / 2] = 0;
    }
    w[0x24 / 2] = (uint16_t)(stageB >> 16);
    w[0x26 / 2] = (uint16_t)stageB;
    w[0x28 / 2] = (uint16_t)((fits ? logN : 0) << 8 | (n & 0xff));
    w[0x2a / 2] = (uint16_t)(data ? (opDone_ & 7) | (opSize_ & 7) << 4 : carry ? faultSkip_ | faultSize_ << 4 : 0);
    if (carry) {
        w[0x2c / 2] = (uint16_t)(faultData_ >> 16);
        w[0x2e / 2] = (uint16_t)faultData_;
    }
    // The bytes of a read done: opPart_, set to 0 above when no byte of a data operand is done. For a write it can hold
    // what is left of an earlier operand, which is not stacked: it is no part of the state that saveState() keeps
    const uint32_t part = inTrace ? frameInstr_ : carry ? faultPart_ : (data || cir) && !opWrite_ ? opPart_ : 0;
    w[0x30 / 2] = (uint16_t)(part >> 16);
    w[0x32 / 2] = (uint16_t)part;
    w[0x34 / 2] = (uint16_t)(pc_ + 2 - instr); // kind 5: the length of the instruction (its extension words read)
    w[0x36 / 2] = (uint16_t)(FRAME_B_VERSION << 12 | packSR020(old)); // the SR at +$00 as stacked: what RTE sees changed
    int k = 0x38 / 2;
    if (dialog) { // kind 7: the position in the dialog (copMark(), src/m68020_cop.inc)
        const uint32_t stepPc = copPhase_ == COPP_RESPONSE ? pc_ : copStepPc_;
        const uint32_t v[] = {(uint32_t)copIrc_ << 16 | copInternal_,
                              (uint32_t)(copPhase_ | (copExc_ ? 0x100 : 0)) << 16 | copResp_,
                              (uint32_t)copStep_ << 16 | copFormat_, stepPc, copEa_, copSel_, copHeld_,
                              (uint32_t)(copPhase_ == COPP_RESPONSE ? ird_ : copStepIrd_) << 16 | copCirWord(cir)};
        for (uint32_t x : v) {
            w[k++] = (uint16_t)(x >> 16);
            w[k++] = (uint16_t)x;
        }
    }
    if (kind == 4) {
        w[k++] = (uint16_t)(movemBase_ >> 16);
        w[k++] = (uint16_t)movemBase_;
    }
    for (int i = 0; i < (fits ? logN : 0); i++) {
        w[k++] = (uint16_t)(log[i] >> 16);
        w[k++] = (uint16_t)log[i];
    }
    istate_ = 0;
    movemResume_ = false;
    rerunDepth_ = 0;
    idle(4);
    a_[7] -= FRAME_B_SIZE;
    const uint32_t sp = a_[7];
    for (int i = 0; i < FRAME_B_SIZE / 2; i += 2) this->write<4>(sp + 2 * (uint32_t)i, (uint32_t)w[i] << 16 | w[i + 1]);
    jumpVector(read<4>(vectorAddress(vector)));
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// The images of stages C and B in a frame, for the words at stageB - 2 and stageB: taken in place of a fetch where the
// handler has cleared RC and RB (it may have filled them)
template <int MODEL> void Core<MODEL>::setImages020(uint32_t stageB, uint16_t ssw, uint16_t c, uint16_t b) {
    imgKey_[0] = (ssw & 0x2000) ? 0 : ((stageB - 2) & busMask()) | 1;
    imgKey_[1] = (ssw & 0x1000) ? 0 : (stageB & busMask()) | 1;
    imgVal_[0] = c;
    imgVal_[1] = b;
    fetchHook_ = pfMark_[0] || imgKey_[0] || imgKey_[1];
}

template <int MODEL> void Core<MODEL>::dropImages020() {
    imgKey_[0] = imgKey_[1] = 0;
    fetchHook_ = pfMark_[0] != 0;
}

// RTE goes on at pc with the images set. One of the word at pc + 4 goes to the holding register, in its long word: at
// pc = 4n + 2 it is there already, with the word at pc + 2
template <int MODEL> void Core<MODEL>::jumpImages020(uint32_t pc) {
    jump(pc);
    if (!(pc & 3) && imgKey_[1] == (((pc + 4) & busMask()) | 1)) (void)fetch(pc + 4);
    dropImages020();
}

// RTE of a $A frame (32 bytes at sp; the first two long words read). RC and RB (not FC
// and FB: UM30 8-28, 8-29) say what happens to stage C, the word at PC + 2, and stage B, that at PC + 4: set, it is
// fetched again; clear, it is taken from the frame. The opcode at PC is always fetched (the frame has no stage D)
template <int MODEL> void Core<MODEL>::rteA020(uint32_t sp, uint32_t hi, uint32_t lo) {
    uint16_t w[FRAME_A_SIZE / 2];
    w[0] = (uint16_t)(hi >> 16);
    w[1] = (uint16_t)hi;
    w[2] = (uint16_t)(lo >> 16);
    w[3] = (uint16_t)lo;
    int end = FRAME_A_SIZE / 2;
    if (MODEL == 3) { // both ends first, then a bus error halts, as for $B (UM30 8-8, 8-26)
        (void)read<4>(sp + FRAME_A_SIZE - 4); // (an internal word: not used)
        end -= 2;
        inGroup0_ = true;
    }
    for (int i = 4; i < end; i += 2) {
        const uint32_t v = read<4>(sp + 2 * (uint32_t)i);
        w[i] = (uint16_t)(v >> 16);
        w[i + 1] = (uint16_t)v;
    }
    if (MODEL == 3) inGroup0_ = false;
    const uint32_t pc = (uint32_t)w[1] << 16 | w[2];
    const uint16_t ssw = w[5];
    a_[7] = sp + FRAME_A_SIZE;
    setSR(w[0]);
    if (pc & 1) return oddTarget020(pc);
    setImages020(pc + 4, ssw, w[6], w[7]);
    jumpImages020(pc);
}

// Kind 7: a position in the dialog that the instruction can go on from (a handler may have changed the frame)
template <int MODEL> bool Core<MODEL>::copFrameValid(const uint16_t* w) const {
    const uint16_t op = w[0x1e / 2], internal = w[0x3a / 2];
    const int phase = w[0x3c / 2] & 0xff;
    if (w[0x3c / 2] & 0xfe00) return false;
    if (MODEL == 3 && (op & 0x0e00) == 0) return false; // the 68030's MMU has no dialog
    // +$56: a failed access to an interface register (copCirWord()), only in a fault that was not on an operand
    const uint16_t cirWord = w[0x56 / 2];
    if (cirWord & ~(COP_CIR_FAILED | COP_CIR_WRITE | 0x071f)) return false;
    const int cirSize = (cirWord >> 8) & 7;
    if ((cirWord & COP_CIR_FAILED) ? (w[0x08 / 2] & 8) || cirSize < 1 || cirSize > 4 : cirWord != 0) return false;
    // The steps done: at most those that the phase can have (all of them when the fault was on an exception's frame)
    // (fewer when the fault was on a step's own access: the last step done is followed by something that can fail only
    // where an exception follows, or the response read)
    const uint32_t sel = (uint32_t)w[0x4c / 2] << 16 | w[0x4e / 2];
    const int limit = phase > COPP_RESTORE ? -1 : copStepLimit(phase, op, w[0x3e / 2], sel, w[0x42 / 2]);
    const bool exc = (w[0x3c / 2] & 0x100) != 0;
    if (phase > COPP_RESTORE || w[0x40 / 2] > limit || (w[0x40 / 2] == limit && !exc && phase != COPP_RESPONSE))
        return false;
    // The opcode of the step (+$54) is the instruction's, except after the last step of an end, of cpSAVE and of
    // cpRESTORE (the prefetch of the next instruction: an exception after it)
    const bool prefetched = w[0x40 / 2] == limit && (phase == COPP_END || phase == COPP_SAVE || phase == COPP_RESTORE);
    if (!prefetched && w[0x54 / 2] != op) return false;
    // The end of a conditional instruction has its condition in bits 1-0 of the selector, a general one nothing
    if (phase == COPP_END && sel != (((op >> 6) & 7) ? (sel & 1) | 2 : 0)) return false;
    if (phase == COPP_SAVE) { // cpSAVE with a control alterable mode or -(An)
        const int mode = (op >> 3) & 7, reg = op & 7;
        const bool ea = mode == 2 || mode == 4 || mode == 5 || mode == 6 || (mode == 7 && reg <= 1);
        return (op & 0xf1c0) == 0xf100 && ea && (internal & ~(COP_T1 | COP_T0)) == 0;
    }
    if (phase == COPP_RESTORE) return copRestoreOp(op) && (internal & ~(COP_T1 | COP_T0)) == 0;
    return copResumable(op, internal);
}

// RTE of a $B frame (92 bytes at sp; the first two long words read). The version and the last long word are read
// first: up to there a bus error is an ordinary one (the faulty frame stays). After it, one is a double fault
template <int MODEL> void Core<MODEL>::rteB020(uint32_t sp, uint32_t hi, uint32_t lo) {
    if (rerunDepth_ >= 8) {
        noTrace_ = true;
        exception(14, frameInstr_, 4);
        return;
    }
    uint16_t w[FRAME_B_SIZE / 2];
    w[0] = (uint16_t)(hi >> 16);
    w[1] = (uint16_t)hi;
    w[2] = (uint16_t)(lo >> 16);
    w[3] = (uint16_t)lo;
    uint32_t v = read<4>(sp + 0x34);
    w[0x34 / 2] = (uint16_t)(v >> 16);
    w[0x36 / 2] = (uint16_t)v;
    if ((w[0x36 / 2] >> 12) != FRAME_B_VERSION) {
        noTrace_ = true;
        exception(14, frameInstr_, 4);
        return;
    }
    v = read<4>(sp + 0x58);
    w[0x58 / 2] = (uint16_t)(v >> 16);
    w[0x5a / 2] = (uint16_t)v;
    inGroup0_ = true;
    for (int i = 4; i < 0x34 / 2; i += 2) {
        v = read<4>(sp + 2 * (uint32_t)i);
        w[i] = (uint16_t)(v >> 16);
        w[i + 1] = (uint16_t)v;
    }
    for (int i = 0x38 / 2; i < 0x58 / 2; i += 2) {
        v = read<4>(sp + 2 * (uint32_t)i);
        w[i] = (uint16_t)(v >> 16);
        w[i + 1] = (uint16_t)v;
    }
    inGroup0_ = false;
    istate_ &= ~IS_RESTART;
    const int kind = w[0x08 / 2] & 7, movemDone = (w[0x08 / 2] >> 4) & 31;
    const bool data = (w[0x08 / 2] & 8) != 0;
    const uint16_t ssw = w[0x0a / 2];
    const int n = w[0x28 / 2] & 0xff, logN = w[0x28 / 2] >> 8;
    const int skip = w[0x2a / 2] & 7, size = (w[0x2a / 2] >> 4) & 7;
    const int first = kind == 4 ? 2 : 0;
    if (kind == 2 || (kind == 6 && MODEL != 3) || logN * 2 + first > FRAME_B_LOG * 2 || movemDone > 16 ||
        (data && (size < 1 || size > 4 || skip >= size)) || (kind == 7 && !copFrameValid(w))) {
        noTrace_ = true;
        exception(14, frameInstr_, 4);
        return;
    }
    idle(4);
    if (MODEL == 3 && kind == 6) {
        a_[7] = sp + FRAME_B_SIZE;
        return rteOpcode030(w);
    }
    const uint32_t instr = (uint32_t)w[0x14 / 2] << 16 | w[0x16 / 2];
    // The SR at the start, with the bits that the handler changed in the stacked SR (+$00) taken from there: RTE
    // restores the state from the frame (UM 6.4)
    const uint16_t changed = (uint16_t)((w[0] ^ unpackSR020(w[0x36 / 2])) & 0xf71f);
    const uint16_t startSr = (uint16_t)((w[0x1c / 2] & ~changed) | (w[0] & changed));
    a_[7] = sp + FRAME_B_SIZE + ((uint32_t)w[0x20 / 2] << 16 | w[0x22 / 2]);
    const bool df = (ssw & 0x0100) != 0;
    const uint32_t stageB = (uint32_t)w[0x24 / 2] << 16 | w[0x26 / 2];
    if (kind == 5 && !df) { // the handler did the whole read-modify-write instruction: go on after it
        setSR(w[0]);
        setImages020(stageB, ssw, w[0x0c / 2], w[0x0e / 2]);
        jumpImages020(instr + w[0x34 / 2]);
        if (startSr & 0x8000) { // traced with T1 (it is not a change of flow for T0)
            frameInstr_ = instr;
            traceFlow_ = false;
            trace020();
        }
        return;
    }
    setSR(startSr);
    bool gate = data && kind != 5 && kind != 3;
    // The pipe: stage C and B from their images where RC / RB are clear, else fetched again. The rerun reads its
    // extension words from there; kind 7 goes on from its step, whose words may be among them
    setImages020(stageB, ssw, w[0x0c / 2], w[0x0e / 2]);
    if (kind == 7) { // the dialog of a coprocessor instruction goes on at the step that failed (src/m68020_cop.inc)
        const uint16_t* c = &w[0x38 / 2];
        copOp_ = w[0x1e / 2];
        copPc_ = instr;
        copIrc_ = c[0];
        copInternal_ = c[1];
        copPhase_ = (uint8_t)c[2];
        gate = data && !(c[2] & 0x100); // not when it was on the frame or vector of an exception: written again
        copResp_ = c[3];
        copSkip_ = c[4];
        copFormat_ = c[5];
        const uint32_t stepPc = (uint32_t)c[6] << 16 | c[7];
        copEa_ = (uint32_t)c[8] << 16 | c[9];
        copSel_ = (uint32_t)c[10] << 16 | c[11];
        copHeld_ = (uint32_t)c[12] << 16 | c[13];
        const uint16_t stepIrd = c[14];
        holdKey_ = 0;
        replayLeft_ = replayN_ = 0;
        movemResume_ = false;
        faultMode_ = FAULT_NONE;
        pc_ = stepPc;
        ird_ = stepIrd;
        irc_ = imgKey_[0] == (((stepPc + 2) & busMask()) | 1) ? imgVal_[0] : fetch(stepPc + 2);
        // The failed access to an interface register (+$56, written by fault020(); the fault address and the SSW's RW
        // and FC, which a handler may change, do not say which): DF clear, the handler made it, so it is not made
        // again; DF set, it is, a write with what the frame's data output buffer holds, not the value of now
        const uint16_t cirWord = c[15];
        const bool cirFailed = (cirWord & COP_CIR_FAILED) != 0, cirWrite = (cirWord & COP_CIR_WRITE) != 0;
        copHandlerDid_ = cirFailed && !df;
        copHandlerValue_ = (uint32_t)w[0x2c / 2] << 16 | w[0x2e / 2];
        copResend_ = cirFailed && df && cirWrite;
        copResendValue_ = (uint32_t)w[0x18 / 2] << 16 | w[0x1a / 2];
        copPendingWrite_ = cirWrite;
        copPendingCir_ = (uint8_t)(cirWord & 0x1f);
        copPendingSize_ = (uint8_t)((cirWord >> 8) & 7);
    } else if (kind == 1) { // exception processing: back to the instruction it was for, or the trace exception again
        jumpImages020(instr);
        if (w[0x08 / 2] & 0x200) {
            frameInstr_ = (uint32_t)w[0x30 / 2] << 16 | w[0x32 / 2];
            traceFlow_ = false; // it was taken
            trace020();
        }
        return;
    }
    if (kind != 7) {
        holdKey_ = 0;
        pc_ = instr;
        ird_ = w[0x1e / 2];
        irc_ = imgKey_[0] == (((instr + 2) & busMask()) | 1) ? imgVal_[0] : fetch(instr + 2);
        replayLeft_ = (uint8_t)(kind == 3 ? 0 : n); // 3: nothing had changed, it runs from its start
        replayN_ = (uint8_t)logN;
        replayPos_ = 0;
        for (int i = 0; i < 2 * logN; i++) replayLog_[i] = w[0x38 / 2 + first + i];
        movemResume_ = kind == 4;
        movemBase_ = (uint32_t)w[0x38 / 2] << 16 | w[0x3a / 2];
        movemSkip_ = (uint8_t)movemDone;
    }
    faultMode_ = FAULT_NONE;
    if (gate) {
        faultMode_ = df ? FAULT_RERUN : FAULT_DONE;
        faultAddr_ = (uint32_t)w[0x10 / 2] << 16 | w[0x12 / 2];
        faultData_ = (uint32_t)w[0x2c / 2] << 16 | w[0x2e / 2];
        faultPart_ = (uint32_t)w[0x30 / 2] << 16 | w[0x32 / 2];
        faultSkip_ = (uint8_t)skip;
        faultSize_ = (uint8_t)size;
        faultSsw_ = (uint16_t)(ssw & 0x01ff);
        faultOut_ = (uint32_t)w[0x18 / 2] << 16 | w[0x1a / 2];
    }
    if (!rerunDepth_) rteUnitDone_ = false; // the outermost RTE: the step's unit is its own
    rerunDepth_++;
    noTrace_ = false;
    const uint16_t op = ird_;
    bool traced;
    if (kind == 7) {
        // RTE's time passes before the dialog goes on, whose clocks are a unit of their own (src/m68020_cop.inc)
        saveRteTiming020(rerunDepth_ - 1);
        endRteUnit020();
        beginTiming020();
        t020_.op = copOp_;
        traced = copContinue();
        copHandlerDid_ = copResend_ = false;
    } else {
        beginInstr020(op);
        saveRteTiming020(rerunDepth_ - 1); // RTE's timing record: the handler below sets that of the instruction
        // A coprocessor instruction (a fault before its first access to the coprocessor) counts its own cycles
        if (HAS_COP && op >= 0xf000 && (MODEL == 2 || (op & 0x0e00))) {
            endRteUnit020();
            beginTiming020();
        }
        t020_.op = op; // (twoHits030())
        handlers_[index_[op]](this, op);
        traced = (startSr & 0xc000) && !noTrace_ && traced020(); // traced as it was at its start
    }
    if (!rteUnitDone_) rteTiming020(rerunDepth_ - 1);
    rerunDepth_--;
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    movemResume_ = false;
    dropImages020();
    if (traced) trace020();
    noTrace_ = true; // (execOne() ends the step: endStep020())
}

} // namespace detail
} // namespace m68k
