// MC68040: bus errors, Core<MODEL> with MODEL == 4 (included from m68k_core.inc): the bus cycles of its operands and
// instruction fetches, the access error with frame $7, and RTE of that frame.
//
// Sources: M68040 User's Manual (UM40) 8-6 to 8-8, 8-19 to 8-31, and Tables 5-2 to 5-4 for the transfer type and
// modifier. The choices are in the README ("MC68040").
//
// RTE of frame $7 repeats no access. So an instruction either starts again or is complete:
// - A read that fails: the registers go back to what they were, and the instruction starts again after RTE.
// - A write that fails: the bus cycle ends here (a setjmp around the call of the Bus), the instruction goes on, and the
//   access error follows at its end, with the address of the next instruction. The write is in the frame as
//   write-back 1, for the handler to do. A second write of the instruction is not tried; it is write-back 3.
// - The instructions with more writes (MOVEM, MOVEP, the FP instructions) and the frames of exceptions write with
//   writeRestart(): there a failed write is as a failed read.
// - An instruction fetch that fails is only noted (failedFetch_). It counts when the word is used (needWord040()).

namespace m68k {
namespace detail {

// ---------------------------------------------------------------- what an instruction has changed

// undo040_, cleared when an instruction starts: bits 1-0 how many address registers are in undoA_, bits 6-4 and 10-8
// which; UNDO_CCR and UNDO_SYSTEM: undoCcr_, or the SR and the stack pointers are saved; UNDO_TRACE: the exception
// being taken is a trace; UNDO_INTERRUPT: it is an interrupt; UNDO_FIELD: fieldAddr_ is the address of a bit field
// of 5 bytes that is being read; UNDO_MOVEM: the address of a MOVEM is in movemEa_; UNDO_RESUME: that came from a frame
// $7; UNDO_DOUBLE (68060): fieldAddr_ is the address of a double precision operand

// Before An changes in an instruction that can still start again. At most two registers do so
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::remember040(int reg) {
    if (MODEL != 4) return;
    const uint32_t n = undo040_ & UNDO_COUNT;
    unit040_->undoA_[n] = a_[reg];
    undo040_ += 1 + ((uint32_t)reg << (4 + 4 * n));
}

// Before the condition codes change in an instruction that then takes an exception
template <int MODEL> void Core<MODEL>::rememberCcr040() {
    if (MODEL != 4) return;
    unit040_->undoCcr_ = (uint8_t)getSR();
    undo040_ |= UNDO_CCR;
}

// Before exception processing or RTE changes the SR and the stack pointers. pc is the address for the frame of an
// access error on the way. RTE and the exception that it may take keep the first copy
template <int MODEL> void Core<MODEL>::rememberSystem040(uint32_t pc) {
    if (undo040_ & UNDO_SYSTEM) return;
    Unit& u = unit();
    u.undoSr_ = getSR();
    u.undoSp_[0] = a_[7];
    u.undoSp_[1] = inactiveSp_;
    u.undoSp_[2] = otherSsp_;
    u.undoPc_ = pc;
    undo040_ |= UNDO_SYSTEM;
}

// The registers as before the instruction or the exception
template <int MODEL> void Core<MODEL>::undoInstr040() {
    Unit& u = unit();
    if (hasFp040() && fpu040_->undo_) undoFp040(); // src/m68040_fp.inc
    if (MODEL == 6) fpUndo060();                   // src/m68060_fp.inc
    if (undo040_ & UNDO_SYSTEM) {
        const uint16_t sr = u.undoSr_;
        tflag_ = (sr & 0x8000) != 0;
        t0flag_ = (sr & 0x4000) != 0;
        sflag_ = (sr & 0x2000) != 0;
        mflag_ = (sr & 0x1000) != 0;
        imask_ = (sr >> 8) & 7;
        setCCR((uint8_t)sr);
        a_[7] = u.undoSp_[0];
        inactiveSp_ = u.undoSp_[1];
        otherSsp_ = u.undoSp_[2];
        updateAttention();
    }
    if (MODEL == 6) return undoRegisters060(); // src/m68060_fault.inc
    if (undo040_ & UNDO_CCR) setCCR(unit040_->undoCcr_);
    for (uint32_t n = undo040_ & UNDO_COUNT; n > 0; n--) a_[(undo040_ >> (4 * n)) & 7] = unit040_->undoA_[n - 1];
}

// ---------------------------------------------------------------- bus cycles

// The operand whose bus cycle comes next, for a frame $7
template <int MODEL> void Core<MODEL>::noteAccess040(uint32_t addr, int size, uint32_t v, int fc, bool write) {
    M68040Unit::Access& a = unit().access_;
    a.addr = addr;
    a.value = v;
    a.size = (uint8_t)size;
    a.fc = (uint8_t)fc;
    a.write = write; // why is 0 here: accessError040() clears it
}

template <int MODEL> template <int S, bool FAST> uint32_t Core<MODEL>::readCycles040(uint32_t addr, int fc) {
    if (MODEL == 6) operand060(); // every operand, on every path (src/m68060_timing.inc)
    if (slow040_) return readTranslated040(addr, S, fc, FAST); // src/m68040_mmu.inc
    uint32_t v = 0;
    uint32_t at = addr;
    for (int left = S; left > 0;) {
        CycleClass c;
        const uint8_t* p = cyclePage(at, fc, false, c);
        if (!FAST) p = nullptr;
        const int n = pieceBytes040(at, left);
        chargeCycle(c, n, false);
        uint32_t part;
        if (p) {
            p += at & 0xffff;
            part = p[0];
            for (int i = 1; i < n; i++) part = part << 8 | p[i];
        } else {
            if (S == 3 && MODEL != 6)
                noteAccess040(at, n, 0, fc, false); // of a bit field: there is no operand of 3 bytes
            else
                noteAccess040(addr, S, 0, fc, false);
            if (MODEL == 6) unit060_->cycleAddr_ = at;
            part = busReadCycle(at, n, fc);
        }
        v = n == 4 ? part : v << (8 * n) | part;
        at += (uint32_t)n;
        left -= n;
    }
    return v;
}

// The last left bytes of an operand, at addr
template <int MODEL> void Core<MODEL>::writeRest040(uint32_t addr, uint32_t v, int left, int fc, bool fast) {
    lockOperand060();
    while (left > 0) {
        CycleClass c;
        uint8_t* p = cyclePage(addr, fc, true, c);
        const int n = pieceBytes040(addr, left);
        chargeCycle(c, n, true);
        uint32_t part = v >> (8 * (left - n));
        if (n < 4) part &= (1u << (8 * n)) - 1;
        const bool fails = failsAgain060(addr, true);
        if (p && fast && !fails) {
            p += addr & 0xffff;
            for (int i = n - 1; i >= 0; i--, part >>= 8) p[i] = (uint8_t)part;
        } else {
            unit().cycleAddr_ = addr;
            if (fails) failAgain060(addr, fc); // src/m68060_fault.inc
            busWriteCycle(addr, n, part, fc);
        }
        addr += (uint32_t)n;
        left -= n;
    }
    lockWritten060();
}

// The same, but a bus error comes back here: false
template <int MODEL>
YAC68K_NOINLINE bool Core<MODEL>::tryWrite040(uint32_t addr, uint32_t v, int left, int fc, bool fast) {
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        writeRest040(addr, v, left, fc, fast);
        inIack_ = false;
        return true;
    }
}

// A write of the instruction that did not happen. No instruction has more than two. With a push before them that makes
// three: the two bytes of UNPK, or a bit field of 3 or 5 bytes whose page became noncachable between its read and its
// write
template <int MODEL> void Core<MODEL>::addWrite040(uint32_t addr, int size, uint32_t v, int fc, uint8_t why) {
    M68040Unit& u = *unit040_;
    M68040Unit::Access& a = u.writes_[writeFaults_ & 3];
    a.addr = addr;
    a.value = size >= 4 ? v : v & ((1u << (8 * size)) - 1);
    a.size = (uint8_t)size;
    a.fc = (uint8_t)fc;
    a.write = true;
    a.why = why;
    if (!writeFaults_) u.writeLocked_ = busLocked_;
    writeFaults_++;
    slow040_ = true;
}

template <int MODEL> template <int S, bool FAST> void Core<MODEL>::writeCycles040(uint32_t addr, uint32_t v, int fc) {
    if (MODEL == 6) operand060(); // every operand, on every path (src/m68060_timing.inc)
    if (slow040_) return writeSlow040(addr, v, S, fc, FAST); // src/m68040_mmu.inc
    CycleClass c;
    uint8_t* p = FAST ? cyclePage(addr, fc, true, c) : nullptr;
    if (p && (addr & 0xffff) + S <= 0x10000) { // all of it in a fast page: nothing can fail
        for (int left = S, n; left > 0; left -= n) {
            n = pieceBytes040(addr + (uint32_t)(S - left), left);
            chargeCycle(c, n, true);
        }
        p += addr & 0xffff;
        for (int i = S - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
        return;
    }
    if (MODEL == 6) { // the instruction starts again after RTE
        noteAccess040(addr, S, v, fc, true);
        if (buffered060(fc, 0)) return writeBuffered060(addr, v, S, fc, FAST); // src/m68060_fault.inc
        unit060_->time_.kind = Timing060::PRECISE; // the instruction waits for it (src/m68060_timing.inc)
        writeRest040(addr, v, S, fc, FAST);
        unit060_->time_.kind = Timing060::NONE;
        return;
    }
    if (!tryWrite040(addr, v, S, fc, FAST)) addWrite040(addr, S, v, fc);
}

// A write of an instruction that starts again if it fails, or of the frame of an exception
template <int MODEL> template <int S> void Core<MODEL>::writeRestart(uint32_t addr, uint32_t v) {
    if (MODEL != 4) return write<S>(addr, v);
    v &= Mask<S>::v;
    noteAccess040(addr, S, v, fcData(), true);
    if (slow040_) return writeRestartTranslated040();
    writeRest040(addr, v, S, fcData(), true);
}

// Before the bus cycles of TAS: the physical address of its operand. (68060: no operand060(). It is the only operand,
// and TAS has waited for the bus, so for any fill of a line too: sync060())
template <int MODEL> uint32_t Core<MODEL>::tasTranslate040(uint32_t addr) {
    noteAccess040(addr, 1, 0, fcData(), false);
    if (MODEL != 6 && !translate040_) return addr;
    checkLocked040(addr, 1);
    return unit().physical_[0];
}

// The write cycle of TAS, at the physical address pa
template <int MODEL> void Core<MODEL>::tasWrite040(uint32_t addr, uint32_t pa, uint8_t v) {
    if (MODEL == 6) {
        noteAccess040(addr, 1, v, fcData(), true);
        bus_->tasWrite(pa, v, fcData());
        return lockWritten060();
    }
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        addWrite040(addr, 1, v, fcData());
    } else {
        inIack_ = true;
        bus_->tasWrite(pa, v, fcData());
        inIack_ = false;
    }
}

// A part of a bit field of 5 bytes, inside a long word. False: it is not written, for a bus error or a push that failed
template <int MODEL> bool Core<MODEL>::writeField040(uint32_t pa, uint32_t v, int n, uint8_t mode) {
    unit040_->cycleAddr_ = pa; // if the line fill of a copyback write fails
    const Written w = writeData040(pa, v, n, fcData(), true, mode);
    if (w == Written::PUSHED || w == Written::PUSH_FIRST) addPush040();
    return w == Written::DONE || w == Written::PUSHED;
}

// The n = 1 to 5 bytes of a bit field, in the cycles of bfWrite(). For a frame $7, 3 bytes are a word and a byte, or a
// byte and a word if the address is odd, and 5 bytes a long word and a byte (a choice)
template <int MODEL> void Core<MODEL>::bfWrite040(uint32_t addr, int n, uint64_t v) {
    const uint32_t lo = (uint32_t)v;
    const int fc = fcData();
    switch (n) {
    case 1: return writeCycles040<1, true>(addr, lo, fc);
    case 2: return writeCycles040<2, true>(addr, lo, fc);
    case 3:
        if (addr & 1) {
            writeCycles040<1, true>(addr, lo >> 16, fc);
            return writeCycles040<2, true>(addr + 1, lo & 0xffff, fc);
        }
        writeCycles040<2, true>(addr, lo >> 8, fc);
        return writeCycles040<1, true>(addr + 2, lo & 0xff, fc);
    case 4: return writeCycles040<4, true>(addr, lo, fc);
    default: break;
    }
    const int first = 4 - (int)(addr & 3); // split at the long word boundary
    const uint32_t second = addr + (uint32_t)first;
    uint32_t pa[2] = {addr, second};
    uint8_t mode[2] = {};
    uint8_t why = 0, whyByte = 0; // of the long word, of the byte
    if (slow040_) {
        if (!translate040(addr, fc, true, pa[0], mode[0])) {
            why = M68040Unit::ATC_FAULT;
        } else if (!translate040(second, fc, true, pa[1], mode[1])) {
            if (first < 4)
                why = M68040Unit::ATC_FAULT | M68040Unit::SECOND_PAGE;
            else
                whyByte = M68040Unit::ATC_FAULT;
        }
    }
    const uint32_t high = (uint32_t)(v >> (8 * (5 - first)));
    if (whyByte) { // the long word is written
        if (!writeField040(pa[0], high, first, mode[0])) addWrite040(addr, 4, high, fc);
        addWrite040(second, 1, lo & 0xff, fc, writeFaults_ ? (uint8_t)0 : whyByte);
        return;
    }
    const bool firstDone = !why && writeField040(pa[0], high, first, mode[0]);
    if (firstDone && writeFaults_) { // a push failed: the rest is write-back 3; 3 bytes with the one before them
        const int size = first == 2 ? 4 : 5 - first;
        return addWrite040(addr + (uint32_t)(5 - size), size, lo, fc);
    }
    if (!firstDone || !writeField040(pa[1], lo, 5 - first, mode[1])) {
        const bool longDone = !why && !((unit040_->cycleAddr_ ^ (addr + 4)) & 0xfff);
        if (!longDone) addWrite040(addr, 4, (uint32_t)(v >> 8), fc, why);
        addWrite040(addr + 4, 1, lo & 0xff, fc);
    }
}

// The long word of the instruction stream at addr (a multiple of 4) into holdData_. False if there is a bus error, now
// or in an earlier one that has not been used yet: then nothing further is fetched, as no word after it can be used.
// In a reset, an access error or an address error the CPU halts instead
template <int MODEL> bool Core<MODEL>::fetchLong040(uint32_t addr, int fc) {
    if (slow040_) return fetchSlow040(addr, fc); // src/m68040_mmu.inc
    return fetchPhysical040(addr, fc);
}

// Its bus cycle, at the physical address pa. If it fails, failedFetch_ has pa
template <int MODEL> YAC68K_ALWAYS_INLINE bool Core<MODEL>::fetchPhysical040(uint32_t pa, int fc) {
    CycleClass c;
    const uint8_t* p = cyclePage(pa, fc, false, c);
    t020_.fetching = true; // for the timing (src/m68040_timing.inc)
    chargeCycle(c, 4, false);
    t020_.fetching = false;
    if (p) {
        p += pa & 0xffff;
        holdData_ = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
        return true;
    }
    if (inGroup0_ && !deferred060(pa)) {
        holdData_ = bus_->read32(pa, fc);
        return true;
    }
    return tryFetch040(pa, fc);
}

template <int MODEL> void Core<MODEL>::failFetch040(uint32_t addr, int fc, bool atc) {
    failedFetch_ = addr | 1 | (uint32_t)(fc >> 2) << 1;
    failedFetchAtc_ = atc;
    if (MODEL == 6) noteFetch060(atc); // src/m68060_fault.inc
    slow040_ = true;
    updateAttention();
}

template <int MODEL> YAC68K_NOINLINE bool Core<MODEL>::tryFetch040(uint32_t pa, int fc) {
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        failFetch040(pa, fc, false);
        return false;
    } else {
        inIack_ = true;
        holdData_ = bus_->read32(pa, fc);
        inIack_ = false;
        return true;
    }
}

// Before the word at addr is used, with failedFetch_ set: if its fetch failed, the access error. The instruction that
// needs the word starts again after RTE
template <int MODEL> void Core<MODEL>::needWord040(uint32_t addr) {
    if ((addr ^ failedFetch_) & ~3u) return;
    noteAccess040(addr & ~3u, 4, 0, failedFetch_ & 2 ? FC_SUPER_PROG : FC_USER_PROG, false);
    if (failedFetchAtc_) unit().access_.why = M68040Unit::ATC_FAULT;
    if (MODEL == 6) unit060_->extensionWord_ = addr != frameInstr_;
    restart040();
}

// Before the exception of a line A, line F, illegal or unimplemented instruction, or of CHK: if the word after it is on
// a page that is not there, the access error comes instead, with the address of this instruction, which starts again
// after RTE (UM40 3-30, 3-31). Not after a bus error, which counts only when the word is used (UM40 4-12)
template <int MODEL> void Core<MODEL>::pageEnd040() {
    if (MODEL == 4 && failedFetchAtc_) needWord040(failedFetch_);
}

// needWord040() for the opcode at pc_, between two instructions
template <int MODEL> void Core<MODEL>::needOpcode040() {
    undo040_ = 0; // of the instruction before
    frameInstr_ = pc_;
    needWord040(pc_);
}

// ---------------------------------------------------------------- the access error

// SIZE, TT and TM of the SSW and of a write-back status (UM40 8-26, Tables 5-2 to 5-4). MOVES makes the function codes
// 0, 3, 4 and 7 alternate accesses. Operands are data also in program space (UM40 8-28)
template <int MODEL> uint32_t Core<MODEL>::transfer040(const M68040Unit::Access& a) {
    if (a.why & M68040Unit::PUSH) return a.size == 4 ? 0 : 0x60; // TT and TM 0 (UM40 8-29)
    if (a.why & M68040Unit::LINE) return 0x68 | a.fc; // a line, TT = 1 (Table 5-2)
    const uint32_t size = a.size == 4 ? 0 : a.size;
    const bool alternate = (a.fc & 3) == 0 || (a.fc & 3) == 3;
    return size << 5 | (alternate ? 0x10u : 0) | a.fc;
}

// Frame $7 and the handler (UM40 8-7, 8-24 to 8-27). a is the access that failed, w1 and w3 the write-backs or nullptr
template <int MODEL>
void Core<MODEL>::accessError040(uint32_t pc, uint32_t flags, uint32_t ea, const M68040Unit::Access& a,
                                 const M68040Unit::Access* w1, const M68040Unit::Access* w3) {
    inGroup0_ = true; // a bus error or an odd vector from here on halts
    faultTiming020(2);
    const uint32_t old = getSR();
    stopped_ = false;
    updateAttention();
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(8);
    if (a.why & M68040Unit::ATC_FAULT) flags |= SSW_ATC;
    if (a.why & M68040Unit::SECOND_PAGE) flags |= SSW_MA;
    uint32_t frame[15];
    for (int i = 0; i < 15; i++) frame[i] = 0;
    frame[0] = old << 16 | pc >> 16;
    frame[1] = pc << 16 | formatWord(7, 2);
    frame[2] = ea;
    frame[3] = (flags | (a.write ? 0 : SSW_RW) | transfer040(a)) << 16; // and WB3S
    frame[5] = a.addr;
    if (w3) {
        frame[3] |= 0x80 | transfer040(*w3);
        frame[6] = w3->addr;
        frame[7] = w3->value;
    }
    if (w1 && ((w1->why & M68040Unit::ATC_FAULT) || (a.why & M68040Unit::PUSH))) {
        // Of a page fault, or the first of two after a push: write-back 2, its data not aligned (UM40 8-27, 8-29)
        frame[4] = (0x80 | transfer040(*w1)) << 16;
        frame[8] = w1->addr;
        frame[9] = w1->value;
    } else if (w1 && w1->why) { // MOVE16: write-back 1, its data below (UM40 8-29; 8-26 has no write-back 1: a choice)
        frame[4] = 0x80 | transfer040(*w1);
        frame[10] = w1->addr;
    } else if (w1) { // write-back 1, its data on the byte lanes of the bus (Table 8-5)
        const uint32_t left = w1->value << (32 - 8 * w1->size);
        const int lane = 8 * (int)(w1->addr & 3);
        frame[4] = 0x80 | transfer040(*w1);
        frame[10] = w1->addr;
        frame[11] = lane ? left >> lane | left << (32 - lane) : left;
    }
    if ((a.why & M68040Unit::PUSH) || (a.write && (a.why & M68040Unit::LINE))) { // PD0 to PD3
        if (a.why & M68040Unit::PUSH) frame[10] = a.addr; // the address again as WB1A (UM40 8-26)
        for (int i = 0; i < 4; i++) frame[11 + i] = unit040_->failedPush_[i];
    }
    unit040_->access_.why = 0;
    const uint32_t sp = a_[7] -= 60;
    for (int i = 0; i < 15; i++) writeRestart<4>(sp + 4 * (uint32_t)i, frame[i]);
    jumpVector(readVector(2));
    faultPcSet_ = false;
    inGroup0_ = false;
}

// The access in access_ failed, and the instruction starts again after RTE, or the exception comes again
template <int MODEL> void Core<MODEL>::restart040() {
    if (MODEL == 6) restart060(); // src/m68060_fault.inc
    M68040Unit& u = *unit040_;
    uint32_t flags = busLocked_ || (u.access_.why & M68040Unit::LOCKED) ? SSW_LK : 0, ea = 0, pc = frameInstr_;
    if (busLocked_) lockBus(false);
    const int level = undo040_ & UNDO_INTERRUPT ? imask_ : 0;
    undoInstr040();
    const bool system = (undo040_ & UNDO_SYSTEM) != 0;
    if (system) pc = u.undoPc_;
    if (undo040_ & UNDO_TRACE) { // the traced instruction is complete
        flags |= SSW_CT;
        ea = frameInstr_;
    } else if (undo040_ & UNDO_MOVEM) {
        flags |= SSW_CM;
        ea = u.movemEa_;
    }
    const bool push = (u.access_.why & M68040Unit::PUSH) != 0;
    if ((undo040_ & UNDO_FIELD) && !push && u.access_.addr != u.fieldAddr_ + 4) { // as in bfWrite040()
        if (u.access_.why && u.access_.addr != u.fieldAddr_) u.access_.why |= M68040Unit::SECOND_PAGE;
        u.access_.addr = u.fieldAddr_;
        u.access_.size = 4;
    }
    // The failed write is in the frame, although the instruction repeats it; but not that of an exception's frame, and
    // not a write to where frame $7 goes now, as by MOVEM to -(A7): the handler would overwrite the frame (a choice)
    const uint32_t ssp = sflag_ ? a_[7] : inactiveSp_;
    const bool writeBack = u.access_.write && !system && !push && !(u.access_.why & M68040Unit::ONLY_CHECKED) &&
                           ssp - 1 - u.access_.addr >= 59u + u.access_.size;
    const bool move16 = u.access_.write && (u.access_.why & M68040Unit::LINE); // not to be written (UM40 8-30)
    accessError040(pc, flags, ea, u.access_, writeBack || move16 ? &u.access_ : nullptr, nullptr);
    if (level) { // the mask of the interrupt stays for the handler, so that the interrupt comes again only after RTE;
                 // but one of level 7 that came with mask 7 would be lost then: it comes at once (a choice)
        if (level == 7 && imask_ == 7) nmiPending_ = true;
        imask_ = level;
        updateAttention();
    }
    YAC68K_LONGJMP(abort_, 1);
}

// The end of an instruction with a write that failed. trace: a trace exception should follow
template <int MODEL> void Core<MODEL>::finishWrites040(bool trace) {
    M68040Unit& u = *unit040_;
    const int n = writeFaults_;
    const bool push = (u.writes_[0].why & M68040Unit::PUSH) != 0;
    writeFaults_ = 0;
    updateSlow040();
    accessError040(pc_, (u.writeLocked_ ? SSW_LK : 0) | (trace ? SSW_CT : 0), trace ? frameInstr_ : 0, u.writes_[0],
                   !push ? &u.writes_[0] : n > 2 ? &u.writes_[1] : nullptr, n > 1 ? &u.writes_[(n - 1) & 3] : nullptr);
    finishTiming020();
}

// An odd target of BSR or JSR after the push failed: the instruction starts again, so that the address error comes then
template <int MODEL> void Core<MODEL>::restartPush040() {
    writeFaults_ = 0;
    updateSlow040();
    unit040_->access_ = unit040_->writes_[0];
    restart040();
}

// ---------------------------------------------------------------- RTE

// RTE of frame $7 at sp, whose first two long words are hi and lo (UM40 8-25, 8-27, 8-30). More than one continuation
// bit is undefined; here the first of CP, CU, CT and CM counts (a choice). Without the FPU nothing is pending for CP,
// and CU gives frame $4, whose address of the faulted instruction is not in frame $7: it gets the stacked PC (a choice)
template <int MODEL> void Core<MODEL>::rteAccess040(uint32_t sp, uint32_t hi, uint32_t lo) {
    const uint32_t ea = read<4>(sp + 8);
    const uint32_t ssw = read<2>(sp + 12);
    int vector = 0, format = 2;
    if (ssw & SSW_CP) {
        if (hasFp040()) vector = fpu040_->calls_->pendingPostInstruction(*fpu040_);
        format = 3;
    } else if (ssw & SSW_CU) {
        vector = 11;
        if (!hasFp040()) format = 4;
    } else if (ssw & SSW_CT) {
        vector = 9;
    }
    a_[7] = sp + 60;
    setSR((uint16_t)(hi >> 16));
    if (vector) { // its frame goes where the last words of this one are, if the SR has the same S and M
        fpException040(format, vector, hi << 16 | lo >> 16, ea, hi << 16 | lo >> 16);
        return;
    }
    const bool movem = (ssw & (SSW_CP | SSW_CU | SSW_CT | SSW_CM)) == SSW_CM;
    jump(hi << 16 | lo >> 16);
    if (movem) resumeMovem040(ea);
}

// After RTE of a frame with CM: the MOVEM at pc_ with the address ea, in the same step, so that nothing comes between.
// Another instruction there runs as usual, in the next step (a choice)
template <int MODEL> void Core<MODEL>::resumeMovem040(uint32_t ea) {
    if (failedFetch_ && !((pc_ ^ failedFetch_) & ~3u)) { // the opcode cannot be read: keep the address
        undo040_ = UNDO_MOVEM;
        unit040_->movemEa_ = ea;
        frameInstr_ = pc_;
        needWord040(pc_);
    }
    const uint16_t op = ird_;
    // From the decoder, not from the table: a test may replace the table's entries (tests/coverage/opcode_recorder.cpp)
    const Handler h = decode(op);
    if (h != &Core::template thunk<&Core::template opMovemToMem<2>> &&
        h != &Core::template thunk<&Core::template opMovemToMem<4>> &&
        h != &Core::template thunk<&Core::template opMovemToReg<2>> &&
        h != &Core::template thunk<&Core::template opMovemToReg<4>>)
        return;
    noTrace_ = true; // of the RTE (a choice)
    const bool trace = tflag_ || t0flag_;
    endInstr020(); // the time of the RTE
    beginTiming020();
    t020_.op = curOp_ = op;
    beginInstr020(op);
    undo040_ = UNDO_MOVEM | UNDO_RESUME;
    unit040_->movemEa_ = ea;
    faultPcSet_ = false;
    h(this, op);
    if (trace && traced020()) {
        endInstr020();
        beginTrace020();
        exception(9, pc_, 4);
    }
}

// The address where the transfers of a MOVEM start: An for (An)+ and -(An) (a choice)
template <int MODEL> template <int S> uint32_t Core<MODEL>::movemEa040(int mode, int reg) {
    M68040Unit& u = *unit040_;
    if (undo040_ & UNDO_RESUME) {
        skipEa040(mode, reg);
    } else {
        u.movemEa_ = mode == 3 || mode == 4 ? a_[reg] : ea<S>(mode, reg);
        undo040_ |= UNDO_MOVEM;
    }
    if (mode == 3) remember040(reg);
    return u.movemEa_;
}

// The extension words of an addressing mode, without its address
template <int MODEL> void Core<MODEL>::skipEa040(int mode, int reg) {
    if (mode < 5) return;
    const uint16_t ext = readExt();
    if (mode == 7 && reg == 1) readExt();
    const bool pc = mode == 7 && reg == 3;
    if (mode == 6 || pc) noteIndexed040(ext, pc); // for the timing, as indexed020()
    if ((mode == 6 || pc) && (ext & 0x0100)) {
        const int base = (ext >> 4) & 3, outer = ext & 3; // 0, 1: none, 2: a word, 3: a long word
        for (int n = (base > 1 ? base - 1 : 0) + (outer > 1 ? outer - 1 : 0); n > 0; n--) readExt();
    }
}

} // namespace detail
} // namespace m68k
