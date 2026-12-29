// MC68000 CPU core: registers, bus access, exceptions, effective addresses, execution loop (included from m68k.cpp)
#include "m68k_core.h"

#ifdef YAC68K_CHECK_ATTENTION
#include <stdio.h>
#include <stdlib.h>
#endif

namespace m68k {
namespace detail {

template <int MODEL> uint16_t Core<MODEL>::index_[65536];
template <int MODEL> typename Core<MODEL>::Handler Core<MODEL>::handlers_[Core<MODEL>::MAX_HANDLERS];
template <int MODEL> int Core<MODEL>::handlerCount_ = 0;
template <int MODEL> uint16_t Core<MODEL>::timeRows_[MODEL >= 2 ? MAX_HANDLERS : 1];
template <int MODEL> uint64_t Core<MODEL>::timeEntry_[MODEL >= 2 && MODEL != 6 ? MAX_HANDLERS : 1];
template <int MODEL> uint16_t Core<MODEL>::factIndex060_[MODEL == 6 ? 65536 : 1];
template <int MODEL> Fact060 Core<MODEL>::facts060_[Core<MODEL>::MAX_FACTS060];
template <int MODEL> int Core<MODEL>::factCount060_ = 0;
#if __cplusplus < 201703L
template <int MODEL> constexpr int Core<MODEL>::MAX_HANDLERS;
template <int MODEL> constexpr int Core<MODEL>::MAX_FACTS060;
template <int MODEL> constexpr uint64_t Core<MODEL>::RUN_SLACK;
template <int MODEL> constexpr bool Core<MODEL>::HAS_COP;
#endif

// ---------------------------------------------------------------- bus access

// Pages in the table (setFastPage) are read and written directly in host memory, without calling the Bus.
// Bit 2 of fc tells supervisor (5, 6) from user (1, 2). The 68000 and 68010 only: the 68020 has its own bus cycles
// (src/m68020_bus.inc)
template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::readWordRaw(uint32_t addr, int fc) {
    uint16_t v;
    if (replaying() && gateRead(addr, v, true)) return v;
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        v = (uint16_t)((p[0] << 8) | p[1]);
    } else {
        v = bus_->read16(addr, fc);
    }
    noteRead(v);
    return v;
}

template <int MODEL> YAC68K_HOT void Core<MODEL>::writeWordRaw(uint32_t addr, uint16_t v, int fc) {
    if (MODEL == 1) cycleValue_ = v;
    if (replaying() && gateWrite(addr, true)) return;
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        p[0] = (uint8_t)(v >> 8);
        p[1] = (uint8_t)v;
    } else {
        bus_->write16(addr, v, fc);
    }
    noteWrite();
}

// A long word of the 68000, high word first. If a fast page has both words, one lookup is enough. Otherwise the second
// word is looked up on its own, after the first cycle: a callback can change the pages
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::readLongRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    const uint32_t a = addr & 0xffffff;
    uint32_t hi;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][a >> 16]) {
        p += a & 0xffff;
        if ((a & 0xffff) != 0xfffe) {
            cycles_ += 4;
            return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
        }
        hi = (uint32_t)(p[0] << 8 | p[1]);
    } else {
        hi = bus_->read16(a, fc);
    }
    return hi << 16 | readWordRaw(addr + 2, fc);
}

template <int MODEL> YAC68K_HOT void Core<MODEL>::writeLongRaw(uint32_t addr, uint32_t v, int fc) {
    cycles_ += 4;
    const uint32_t a = addr & 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][a >> 16]) {
        p += a & 0xffff;
        p[0] = (uint8_t)(v >> 24);
        p[1] = (uint8_t)(v >> 16);
        if ((a & 0xffff) != 0xfffe) {
            cycles_ += 4;
            p[2] = (uint8_t)(v >> 8);
            p[3] = (uint8_t)v;
            return;
        }
    } else {
        bus_->write16(a, (uint16_t)(v >> 16), fc);
    }
    writeWordRaw(addr + 2, (uint16_t)v, fc);
}

template <int MODEL> YAC68K_HOT uint8_t Core<MODEL>::readByteRaw(uint32_t addr, int fc) {
    uint16_t g;
    if (replaying() && gateRead(addr, g, false)) return (uint8_t)g;
    cycles_ += 4;
    addr &= 0xffffff;
    const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16];
    const uint8_t v = p ? p[addr & 0xffff] : bus_->read8(addr, fc);
    noteRead(v);
    return v;
}

template <int MODEL> YAC68K_HOT void Core<MODEL>::writeByteRaw(uint32_t addr, uint8_t v, int fc) {
    if (MODEL == 1) cycleValue_ = v;
    if (replaying() && gateWrite(addr, false)) return;
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16])
        p[addr & 0xffff] = v;
    else
        bus_->write8(addr, v, fc);
    noteWrite();
}

// prog = true: a PC-relative operand read (with the program space FC)
template <int MODEL> template <int S> YAC68K_HOT uint32_t Core<MODEL>::read(uint32_t addr, bool prog) {
    if (MODEL == 1) cycleKind_ = (uint8_t)(CYCLE_DATA | (S == 1 ? CYCLE_BYTE : 0) | (prog ? CYCLE_PROG : 0));
    // 68040 and 68060: operands are data references (UM40 8-28; UM60 4-2: the instruction MMU is for prefetches)
    int fc = prog && MODEL < 4 ? fcProg() : fcData();
    if (MODEL >= 2) return readOp020<S>(addr, fc); // src/m68020_fault.inc (the 68040, 68060: readCycles())
    if (S == 1) return readByteRaw(addr, fc);
    // 68010: a replayed word, or one run again at the frame's fault address (checked there), is not checked here
    if ((addr & 1) && !replaying()) addressError(addr, false, prog);
    if (S == 2) return readWordRaw(addr, fc);
    if (MODEL == 0) return readLongRaw(addr, fc);
    uint32_t hi = readWordRaw(addr, fc);
    // 68010: a word done by the handler at an odd address (RR set); the next one faults in its turn
    if (MODEL == 1 && (addr & 1) && !replaying()) addressError(addr + 2, false, prog);
    return (hi << 16) | readWordRaw(addr + 2, fc);
}

template <int MODEL> template <int S> YAC68K_HOT void Core<MODEL>::write(uint32_t addr, uint32_t v) {
    if (MODEL == 1) {
        cycleKind_ = S == 1 ? CYCLE_BYTE : 0;
        cycleValue_ = (uint16_t)(S == 4 ? v >> 16 : v); // for an address error
    }
    if (MODEL >= 2) {
        writeOp020<S>(addr, v, fcData()); // src/m68020_fault.inc
        return;
    }
    if (S == 1) {
        writeByteRaw(addr, (uint8_t)v, fcData());
        return;
    }
    if ((addr & 1) && !replaying()) addressError(addr, true, false);
    if (S == 2) {
        writeWordRaw(addr, (uint16_t)v, fcData());
        return;
    }
    if (MODEL == 0) {
        writeLongRaw(addr, v, fcData());
        return;
    }
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    if (MODEL == 1 && (addr & 1) && !replaying()) {
        cycleValue_ = (uint16_t)v;
        addressError(addr + 2, true, false);
    }
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
}

// The 68020 writes every long in ascending order
template <int MODEL> template <int S> void Core<MODEL>::writeLongLowFirst(uint32_t addr, uint32_t v) {
    if (MODEL >= 2) {
        write<4>(addr, v);
        return;
    }
    if (MODEL == 1) {
        cycleKind_ = 0;
        cycleValue_ = (uint16_t)v;
    }
    // reported at the address of the low word, written first
    if ((addr & 1) && !replaying()) addressError(addr + 2, true, false);
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
    if (MODEL == 1 && (addr & 1) && !replaying()) {
        cycleValue_ = (uint16_t)(v >> 16);
        addressError(addr, true, false);
    }
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
}

// Write a modified value back to the address it was read from. 68000: a long word low word first, and that read has
// already checked that the address is even. 68010: the same with the check (the handler of an address error can have
// done the read word by word, RR set). 68020: as write<S>()
template <int MODEL> template <int S> YAC68K_HOT void Core<MODEL>::writeBack(uint32_t addr, uint32_t v) {
    if (S == 4 && MODEL == 1) {
        writeLongLowFirst<4>(addr, v);
    } else if (S == 4 && MODEL < 2) {
        writeWordRaw(addr + 2, (uint16_t)v, fcData());
        writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    } else {
        write<S>(addr, v);
    }
}

template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::fetch(uint32_t addr) {
    if (MODEL == 1) cycleKind_ = 0; // an instruction fetch
    if (addr & 1) addressError(addr, false, true);
    if (MODEL >= 2) return fetch020(addr); // the holding register and the cache (src/m68020_cache.inc)
    return readWordRaw(addr, fcProg());
}

// Take the extension word in IRC and read the next word into IRC
template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::readExt() {
    useWord(pc_ + 2);
    uint16_t v = irc_;
    pc_ += 2;
    irc_ = fetch(pc_ + 2);
    return v;
}

template <int MODEL> uint32_t Core<MODEL>::readExtLong() {
    uint32_t hi = readExt();
    return (hi << 16) | readExt();
}

// The prefetch at the end of an instruction: the next instruction into IRD, the word after it into IRC
template <int MODEL> YAC68K_HOT void Core<MODEL>::prefetch() {
    pc_ += 2;
    ird_ = irc_;
    // 68010 loop mode: the looped instruction's prefetch, of the DBcc's displacement, makes no bus cycle
    if (MODEL == 1 && loopActive_) {
        irc_ = 0xfffc;
        return;
    }
    irc_ = fetch(pc_ + 2);
}

// Read again from the next instruction (after an instruction that changed SR, for example). The 68020 refills its pipe
// from the space that the new SR selects (UM 2-3), so its holding register is emptied
template <int MODEL> void Core<MODEL>::refetch() {
    if (MODEL >= 2) holdKey_ = 0;
    if (MODEL >= 4) forgetFetch040();
    if (FAULT020) istate_ |= IS_REFETCH;
    pc_ += 2;
    ird_ = fetch(pc_);
    irc_ = fetch(pc_ + 2);
}

// An odd branch target gives an address error. The stacked PC is faultPc_ (set per instruction; by default pc_ + 2
// before the branch), with I/N = 0. A bus error on the fetch at the branch target stacks the same PC, though pc_ has
// already changed
template <int MODEL> void Core<MODEL>::jump(uint32_t addr, int gap) {
    if (!faultPcSet_) setFaultPc(pc_ + 2);
    if (FAULT020 && (addr & 1)) return oddTarget020(addr); // src/m68020_fault.inc
    noteCycle(0); // an instruction fetch
    if (addr & 1) addressError(addr, false, true);
    flowChanged(); // 68020: empties the holding register (README: our choice), T0 traces
    pc_ = addr;
    ird_ = fetch(addr);
    idle(gap);
    irc_ = fetch(addr + 2);
}

// Branch to a vector's address in exception processing. An odd address causes an address error that stacks the
// target - 4 with I/N = 1 (not an instruction). If even and the first fetch of the handler gives a bus error, the
// stacked PC is the target (not the PC set during the exception processing)
template <int MODEL> void Core<MODEL>::jumpVector(uint32_t addr) {
    if ((addr & 1) && (!FAULT020 || inGroup0_)) { // 68020: taken at the boundary, unless a bus or address error halts
        setFaultPc(addr - 4);
        faultNotInstr_ = true;
        noteCycle(0); // an instruction fetch
        addressError(addr, false, true);
    }
    setFaultPc(addr);
    if (MODEL == 3 && inGroup0_) return handlerFetch030(addr); // src/m68030_fault.inc
    jump(addr, 2);
    if (MODEL == 6) { // no interrupt before the handler's first instruction (src/m68060_core.inc)
        interruptHeld_ = true;
        updateAttention();
    }
}

// High word (lower address) first, unlike the frame of an exception
template <int MODEL> void Core<MODEL>::push32(uint32_t v) {
    a_[7] -= 4;
    write<4>(a_[7], v);
}

template <int MODEL> uint32_t Core<MODEL>::readPredecLong(int reg) {
    if (MODEL >= 2) {
        remember040(reg);
        a_[reg] -= 4;
        return read<4>(a_[reg]);
    }
    noteCycle(CYCLE_DATA);
    if (a_[reg] & 1) addressError(a_[reg] - 2, false, false); // An unchanged
    a_[reg] -= 2;
    uint32_t lo = read<2>(a_[reg]);
    a_[reg] -= 2;
    uint32_t hi = read<2>(a_[reg]);
    return (hi << 16) | lo;
}

template <int MODEL> uint32_t Core<MODEL>::pop32() {
    uint32_t v = read<4>(a_[7]);
    a_[7] += 4;
    return v;
}

// ---------------------------------------------------------------- exceptions

// Group 1 / 2 exceptions (traps, illegal instructions; interrupts have their own)
template <int MODEL> void Core<MODEL>::exception(int vector, uint32_t pushPc, int idleBefore) {
    if (MODEL == 1) endLoop();
    if (MODEL >= 2) return exception020(vector, pushPc, idleBefore, format020(vector)); // src/m68020_exc.inc
    stopped_ = false; // exception processing ends the stopped state (e.g. a trace during STOP)
    updateAttention();
    setFaultPc(pc_);   // PC stacked by an address or bus error on the stack writes (not the value the instruction left)
    uint16_t old = getSR();
    if (MODEL == 1) saveSys();
    setSupervisor(true);
    tflag_ = false;
    idle(idleBefore);
    if (MODEL >= 1) {
        // 68010: the 4-word format $0 frame, with the format / vector offset word at SP + 6. The manuals do not give
        // the order of the writes; the extra word is written first, then the 68000's order (inferred)
        a_[7] -= 8;
        write<2>(a_[7] + 6, formatWord(0, vector));
    } else {
        a_[7] -= 6;
    }
    write<2>(a_[7] + 4, pushPc & 0xffff);
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pushPc >> 16);
    uint32_t v = read<4>(vectorAddress(vector));
    jumpVector(v);
}

template <int MODEL> void Core<MODEL>::privilegeViolation() {
    noTrace_ = true;
    if (FAULT020) dropRerun020(); // src/m68020_fault.inc
    exception(8, pc_, 4);
}
template <int MODEL> void Core<MODEL>::illegal(uint16_t) {
    pageEnd040();
    if (FAULT020) dropRerun020();
    exception(4, pc_, 4);
}

template <int MODEL> void Core<MODEL>::interrupt(int level) {
    if (MODEL == 1) endLoop();
    if (MODEL >= 2) return interrupt020(level); // src/m68020_exc.inc
    setFaultPc(pc_);
    uint16_t old = getSR();
    if (MODEL == 1) saveSys();
    setSupervisor(true);
    tflag_ = false;
    imask_ = level;
    updateAttention();
    idle(MODEL >= 1 ? 4 : 6); // 68010: 46 with the extra write of the format word (UM Table 9-19)
    a_[7] -= MODEL >= 1 ? 8 : 6; // 68010: format $0 frame, its format word written once the vector is known
    write<2>(a_[7] + 4, pc_ & 0xffff);
    plainCycle(false); // IACK cycle
    int vec;
    if (YAC68K_SETJMP(iackAbort_)) {
        vec = 24; // bus error during IACK: spurious interrupt
    } else {
        inIack_ = true;
        vec = bus_->interruptAck(level);
    }
    inIack_ = false;
    idle(4); // matches the manual's 44 cycles (counting IACK as 4 cycles)
    if (vec == -1) {
        vec = 24 + level;
        idle(4); // VPA synchronisation (approximate)
    } else if (vec < 0) {
        vec = 24;
    }
    if (MODEL >= 1) write<2>(a_[7] + 6, formatWord(0, vec));
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pc_ >> 16);
    uint32_t v = read<4>(vectorAddress(vec));
    jumpVector(v);
}

// Group 0 (bus error, address error). Abort the instruction with longjmp
template <int MODEL> void Core<MODEL>::group0(int vector, uint32_t addr, bool write, int fc) {
    if (MODEL >= 4 && !inGroup0_) restart040(); // frame $7 or $4 (src/m68040_fault.inc, src/m68060_fault.inc)
    if (MODEL >= 2 && busLocked_) lockBus(false); // a bus error in CAS, CAS2 or TAS ends the locked sequence
    if (inGroup0_) {
        // Another one during exception processing is a double fault: the CPU halts
        halted_ = true;
        updateAttention();
        faultPcSet_ = false;
        faultNotInstr_ = false;
        if (MODEL >= 2) {
            // 68040: the exception that did not come to its end (src/m68040_timing.inc); before the first one and in a
            // reset, the clocks are there already
            if (MODEL == 4 && t020_.counting) cycles_ += 16;
            if ((MODEL == 2 || MODEL == 3) && t020_.counting) endHalted020(); // src/m68020_timing.inc
            if (MODEL == 6 && t020_.counting) endHalted060(); // src/m68060_timing.inc
            t020_.counting = false; // a halted CPU's time is that of attend()
            t020_.carry = 0;
            if (MODEL == 6) clearTiming060();
        }
        if (MODEL >= 1) endContinuation();
        YAC68K_LONGJMP(abort_, 1);
    }
    inGroup0_ = true;
    uint16_t old = getSR();
    if (MODEL == 1) frame8(vector, addr, write, fc, old); // does not return
    if (FAULT020) fault020(vector, addr, write, fc, old); // src/m68020_fault.inc; does not return (its timing there)
    if (MODEL >= 2) faultTiming020(vector); // the 68040: the 68000's frame until its own (src/m68040_core.inc)
    uint16_t status = (uint16_t)((curOp_ & 0xffe0) | (write ? 0 : 0x10) | (faultNotInstr_ ? 0x08 : 0) | fc);
    // The stacked PC is pc_ + 2 by default (instruction start + 2 + extension words read). Where effective address
    // calculation and the like change it, the value is in faultPc_
    uint32_t pushPc = faultPcSet_ ? faultPc_ : pc_ + 2;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    setSupervisor(true);
    tflag_ = false;
    if (MODEL >= 2) t0flag_ = false;
    idle(8);
    a_[7] -= 14;
    this->write<2>(a_[7] + 12, pushPc & 0xffff);
    this->write<2>(a_[7] + 8, old);
    this->write<2>(a_[7] + 10, pushPc >> 16);
    this->write<2>(a_[7] + 6, curOp_);
    this->write<2>(a_[7] + 4, addr & 0xffff);
    this->write<2>(a_[7] + 0, status);
    this->write<2>(a_[7] + 2, addr >> 16);
    uint32_t v = read<4>(vectorAddress(vector));
    jumpVector(v);
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// The 68010's bus and address error frame, format $8 (UM 6.3.9.2 and Figures 6-8 and 6-9): 29 words, of which 26 are
// written. The three "reserved" words (+14, +18, +22) are the ones not written (Figure 6-8; an inference). The order
// of the writes is not documented: from the top of the frame down. The stacked PC follows the 68000's rules, which
// the manual allows ("advanced by as many as five words"). The version number is in bits 13-10 of the word at +26;
// the internal information (+28 to +56) is this library's own (docs/m68010.md). 126 cycles after the faulting access: 26
// writes, 4 reads and 6 internal (UM Table 9-19)
template <int MODEL> void Core<MODEL>::frame8(int vector, uint32_t addr, bool write, int fc, uint16_t old) {
    // Loop mode as at the start of the instruction: only the DBcc changes it, before its words are read
    const int loopState = loopActive_ || loopEnding_;
    endLoop();
    loopEnding_ = false;
    const uint8_t kind = cycleKind_;
    uint16_t ssw = (uint16_t)(fc | (write ? 0 : 0x0100) | (kind & CYCLE_BYTE ? 0x0200 : 0) |
                              (kind & CYCLE_HB ? 0x0400 : 0) | (kind & CYCLE_RMW ? 0x0800 : 0));
    if (!write) ssw |= (kind & CYCLE_DATA) ? 0x1000 : 0x2000; // DF: data read, IF: instruction fetch
    // Data output buffer: a byte is in the low half, unless HB (MOVEP) puts it in the high half
    const uint16_t out = write ? (kind & CYCLE_HB ? (uint16_t)(cycleValue_ << 8) : cycleValue_) : 0;
    uint32_t pushPc = faultPcSet_ ? faultPc_ : pc_ + 2;
    // The 68000's default, start + 2 per word fetched + 2, gives 6 words for a fault in the last prefetch of a 5-word
    // instruction; the manual allows at most five (UM 6.3.9.2). A PC set by the instruction (a branch target) stays
    if (!faultPcSet_ && pushPc - instrPc_ > 10) pushPc = instrPc_ + 10;
    // What RTE needs to run the instruction again (docs/m68010.md). Nothing is replayed while the frame is
    // written: the cycles of the instruction end here
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    const uint32_t start = instrPc_;
    const uint16_t op = instrOp_;
    const bool restart = (istate_ & IS_RESTART) != 0, inMovem = (istate_ & IS_MOVEM) != 0;
    const int n = restart ? 0 : cycleNo();
    // The data of the completed reads, but those of MOVEM's transfers before the current one
    uint16_t reads[64];
    int logN = 0;
    // (at most about 40 reads between two beginInstruction(): the log of 64 does not wrap; & 63 keeps it in bounds)
    for (int c = 0, all = restart ? 0 : readNo(); c < all; c++)
        if (!(inMovem && c >= movemFirst_ && c < movemReg_)) reads[logN++ & 63] = readLog_[c & 63];
    // Kind: 0 an instruction, 1 between instructions (exception processing: nothing to run again), 2 the log does not
    // fit (RTE takes the format error), 3 an instruction that has changed nothing yet (run again from the start)
    // 4 MOVEM to registers (it goes on after the registers it has loaded; the log starts with the address of its first
    // transfer)
    // tests/m68010_continuation_test shows that the log of an instruction always fits: kind 2 is a safeguard. RTE's own
    // reads do not count: a fault while RTE takes the format error for a frame is kind 3
    const bool fits = logN <= (inMovem ? FRAME8_LOG - 2 : FRAME8_LOG);
    const int kept = fits ? logN : 0;
    const int frameKind = inInstr() != 1 ? 1 : restart ? 3 : !fits ? 2 : inMovem ? 4 : 0;
    const bool traceAgain = inInstr() == 2;               // kind 1: RTE takes the trace exception again (bit 3 of +26)
    const bool fromStop = (istate_ & IS_FROM_STOP) != 0; // kind 1: RTE reads the instruction at the PC (bit 9)
    const bool nmi = (istate_ & IS_NMI) != 0;            // kind 1: RTE makes the NMI pending again (bit 4)
    // The registers go back to their values at the start of the instruction. The supervisor stack cannot: the frame
    // goes below where it is, and the frame keeps the difference
    const uint32_t sys = istate_ & ISTATE_SYS ? snapSys_ : sysBits();
    const uint16_t snapSr = (uint16_t)(sys | snapFlags_[0] << 4 | snapFlags_[1] << 3 | snapFlags_[2] << 2 |
                                       snapFlags_[3] << 1 | snapFlags_[4]);
    const bool wasSuper = (snapSr & 0x2000) != 0;
    const uint32_t startSsp = wasSuper ? snapA_[7] : snapInactiveSp_;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    const bool superNow = sflag_;
    const uint32_t movemSsp = a_[7]; // A7 before the frame goes below it
    setSupervisor(true);
    tflag_ = false;
    // In supervisor mode throughout, the frame goes below both: an (A7)+ operand above it is not overwritten. And an
    // instruction that pushes onto its own stack with -(A7) (and MOVEM to -(A7), which moves A7 at its end): the
    // frame goes below the operands, so that it overwrites neither what the instruction has pushed nor what it has
    // still to push or read there (4 bytes for each -(A7), whatever the size). Other data below SP is not kept, as
    // with an interrupt (on the chip the frame always goes below SP; the manuals say nothing). Distances from the
    // start SSP, modulo 2^32: SSP can wrap
    if (wasSuper && superNow) {
        if ((int32_t)(a_[7] - startSsp) > 0) a_[7] = startSsp;
        const uint32_t pushed = predecA7Bytes(op, snapIrc_, false);
        if (startSsp - a_[7] < pushed) a_[7] = startSsp - pushed;
    }
    if (frameKind != 4) {
        for (int i = 0; i < 8; i++) d_[i] = snapD_[i];
        for (int i = 0; i < 7; i++) a_[i] = snapA_[i];
        inactiveSp_ = wasSuper ? snapInactiveSp_ : snapA_[7]; // USP
    }
    uint16_t data[FRAME8_LOG] = {};
    int k = 0;
    if (frameKind == 4) {
        data[k++] = (uint16_t)(movemBase_ >> 16);
        data[k++] = (uint16_t)movemBase_;
    }
    for (int i = 0; i < kept; i++) data[k++] = reads[i];
    // Loop mode: an instruction that RTE runs again, or that runs again whole, goes on in it. For the DBcc, the last
    // word of the log holds the looped instruction (it has read at most one word before)
    const int loopMarks = (frameKind == 0 || frameKind == 3) ? loopState : 0;
    if ((loopMarks & 1) && (op & 0xf0f8) == 0x50c8) data[FRAME8_LOG - 1] = loopOp_;
    istate_ = 0;
    movemResume_ = false;
    rerunDepth_ = 0; // a fault in an instruction that RTE ran again ends it
    // MOVEM to registers that has loaded A7 in supervisor mode goes on with that SSP
    const uint32_t delta = (frameKind == 4 && wasSuper && movemA7_ ? movemSsp : startSsp) - a_[7];
    idle(4); // with the 2 between the fetches of the handler: the 6 internal cycles of Table 9-19
    a_[7] -= 58;
    const uint32_t sp = a_[7];
    // Internal information, version 1 (this library's own): +28 the address of the instruction, +32 its first word,
    // +34 IRC at its start, +36 SR at its start, +38 the start SSP minus this frame's end, +42 bits 7-0 the bus cycles
    // completed, bits 15-8 the reads among them, +44 to +56 the data of those reads (kind 4: after the address of the
    // first transfer; bits 8-4 of +26 are the registers loaded)
    for (int i = FRAME8_LOG - 1; i >= 0; i--) this->write<2>(sp + 44 + 2 * (uint32_t)i, data[i]);
    this->write<2>(sp + 42, (uint16_t)(kept << 8 | (n & 0xff)));
    this->write<2>(sp + 40, delta & 0xffff);
    this->write<2>(sp + 38, delta >> 16);
    this->write<2>(sp + 36, snapSr);
    this->write<2>(sp + 34, snapIrc_);
    this->write<2>(sp + 32, op);
    this->write<2>(sp + 30, start & 0xffff);
    this->write<2>(sp + 28, start >> 16);
    // Kind 1: bit 9 out of STOP, RTE reads the instruction at the PC (IRD and IRC are STOP's); bit 4 an NMI, RTE makes
    // it pending again
    const int marks = (frameKind == 4 ? movemDone_ << 4 : 0) | (traceAgain ? 8 : 0) |
                      (frameKind == 1 && fromStop ? 0x200 : 0) | (frameKind == 1 && nmi ? 0x10 : 0) | loopMarks << 14;
    this->write<2>(sp + 26, (uint16_t)(FRAME8_VERSION << 10 | marks | frameKind));
    this->write<2>(sp + 24, irc_);  // instruction input buffer
    this->write<2>(sp + 20, 0);     // data input buffer
    this->write<2>(sp + 16, out);   // data output buffer
    this->write<2>(sp + 12, addr & 0xffff);
    this->write<2>(sp + 10, addr >> 16); // all 32 bits (the bus has 24)
    this->write<2>(sp + 8, ssw);
    this->write<2>(sp + 6, formatWord(8, vector));
    this->write<2>(sp + 4, pushPc & 0xffff);
    this->write<2>(sp + 2, pushPc >> 16);
    this->write<2>(sp, old);
    uint32_t v = read<4>(vectorAddress(vector));
    jumpVector(v);
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

// ---------------------------------------------------------------- 68010: continuation after RTE

// The faulted cycle run again at the frame's fault address. A handler may have changed it: a word at an odd address is
// an address error, as it would be for the instruction itself
template <int MODEL> uint32_t Core<MODEL>::rerunAddress(bool word, bool write) {
    faultMode_ = FAULT_NONE;
    // A read in program space: an instruction fetch, or a PC-relative operand (FC 6 or 2 again)
    if (word && (faultAddr_ & 1))
        addressError(faultAddr_, write, !write && (!(cycleKind_ & CYCLE_DATA) || (cycleKind_ & CYCLE_PROG)));
    return faultAddr_;
}

template <int MODEL> bool Core<MODEL>::gateRead(uint32_t& addr, uint16_t& v, bool word) {
    if (replayLeft_) {
        replayLeft_--;
        v = replayPos_ < replayN_ ? replayLog_[replayPos_++] : 0;
        noteRead(v);
        return true;
    }
    if (faultMode_ == FAULT_DONE) { // the handler did the read: its data is in the frame; 2 internal cycles (9-18)
        idle(2);
        v = faultValue_;
        noteRead(v);
        faultMode_ = rmwDone_ ? FAULT_SKIP_WRITE : FAULT_NONE;
        return true;
    }
    // FAULT_RERUN. FAULT_SKIP_WRITE before a read: RM on an instruction that is not TAS (a frame made up), so the read is
    // the instruction's own, at its own address (checked for odd there, as the gate skipped the check)
    if (faultMode_ == FAULT_SKIP_WRITE) faultAddr_ = addr;
    addr = rerunAddress(word, false);
    return false;
}

template <int MODEL> bool Core<MODEL>::gateWrite(uint32_t& addr, bool word) {
    if (replayLeft_) {
        replayLeft_--;
        noteWrite();
        return true;
    }
    const uint8_t mode = faultMode_;
    if (mode == FAULT_RERUN) {
        addr = rerunAddress(word, true);
        return false;
    }
    faultMode_ = FAULT_NONE;
    if (mode == FAULT_DONE) idle(2); // done by the handler (FAULT_SKIP_WRITE: with the read of TAS, counted there)
    noteWrite();
    return true;
}

// 68010 to 68030: the start of an instruction, or of the exception processing between two. The 68060: only what it
// needs (beginSnap020())
template <int MODEL> void Core<MODEL>::beginInstruction() {
    // A plain copy measures as well as keeping only the registers an instruction can change, or those it writes
    for (int i = 0; i < 8; i++) {
        snapD_[i] = d_[i];
        snapA_[i] = a_[i];
    }
    if (MODEL != 6) snapInactiveSp_ = inactiveSp_;
    instrPc_ = pc_;
    if (MODEL != 6) {
        instrOp_ = ird_;
        snapIrc_ = irc_;
    }
    snapFlags_[0] = flagX_;
    snapFlags_[1] = flagN_;
    snapFlags_[2] = flagZ_;
    snapFlags_[3] = flagV_;
    snapFlags_[4] = flagC_;
    if (MODEL != 6) istate_ = 0;
}

// RTE of a format $8 frame at sp (UM 6.4). The format word has been read. The manuals do not give the order of the
// reads: SR, PC, the special status word, the fault address and the version word (8 reads with the format word, as
// the 70(12/4) of an illegal revision in Table 9-19 counts), then the test read of the last word (SP + 56). Up to
// there nothing has changed, and a bus error is an ordinary one: its RTE runs this RTE again. After it, a bus error
// is a double fault. Then the other words, 26 reads in all
template <int MODEL> void Core<MODEL>::rteLong(uint32_t sp) {
    // A frame's instruction can be an RTE (its format word could not be read), whose frame can be the same again: at
    // most 8 of them, one in the other; then the format error
    if (rerunDepth_ >= 8) {
        noTrace_ = true;
        exception(14, pc_, 4);
        return;
    }
    istate_ |= IS_RESTART;
    (void)read<2>(sp);
    (void)read<4>(sp + 2);
    const uint16_t ssw = (uint16_t)read<2>(sp + 8);
    const uint32_t fault = read<4>(sp + 10);
    const uint16_t version = (uint16_t)read<2>(sp + 26);
    if (((version >> 10) & 15) != FRAME8_VERSION) {
        noTrace_ = true;
        exception(14, pc_, 4); // 70 clocks: SP unchanged
        return;
    }
    uint16_t w[15]; // +28 to +56
    w[14] = (uint16_t)read<2>(sp + 56);
    inGroup0_ = true; // a fault from here on halts
    const uint16_t inBuf = (uint16_t)read<2>(sp + 20);
    const uint16_t insBuf = (uint16_t)read<2>(sp + 24);
    (void)read<2>(sp + 16);
    for (int i = 0; i < 14; i++) w[i] = (uint16_t)read<2>(sp + 28 + 2 * (uint32_t)i);
    inGroup0_ = false;
    idle(4);
    const int frameKind = version & 7;
    const bool traceAgain = (version & 8) != 0, fromStop = (version & 0x200) != 0;
    const int n = w[7] & 0xff, logN = w[7] >> 8, movemDone = (version >> 4) & 31;
    const int first = frameKind == 4 ? 2 : 0; // the log after the address of MOVEM's first transfer
    // Loop mode (bit 14 in it; bit 15 is 0): of a loopable instruction, or of the DBcc after one
    const int loopMarks = version >> 14;
    const uint16_t looped = (w[2] & 0xf0f8) == 0x50c8 ? w[14] : w[2];
    const bool loopBad = loopMarks && (loopMarks != 1 || (frameKind != 0 && frameKind != 3) || !loopable(looped) ||
                                       (looped == w[2] && (w[3] & 0xf0f8) != 0x50c8)); // IRC: the DBcc
    if (frameKind == 2 || frameKind > 4 || logN > FRAME8_LOG - first || movemDone > 16 ||
        ((traceAgain || fromStop) && frameKind != 1) || loopBad) {
        // not a frame this library can continue: SP unchanged. The RTE has changed nothing, so a fault while the
        // format error is stacked runs it again whole (kind 3)
        noTrace_ = true;
        exception(14, pc_, 4);
        return;
    }
    istate_ &= ~IS_RESTART;
    // The state at the start of the instruction. D0-D7, A0-A6 and USP are those the handler leaves: the fault put
    // them back to their start values
    a_[7] = sp + 58 + ((uint32_t)w[5] << 16 | w[6]);
    setSR(w[4]);
    pc_ = (uint32_t)w[0] << 16 | w[1];
    ird_ = w[2];
    irc_ = w[3];
    // Kind 1, exception processing between instructions: it starts again, if still due. Kind 3, an instruction that had
    // changed nothing: the next step runs it again whole
    const bool nmi = frameKind == 1 && (version & 0x10) != 0;
    if (fromStop) { // the next instruction (STOP has ended). A fault on its fetch gives the same frame again
        beginInstruction();
        istate_ |= IS_FROM_STOP | (nmi ? (uint32_t)IS_NMI : 0u);
        jump(pc_);
    }
    if (nmi) { // taken again after the RTE
        nmiPending_ = true;
        updateAttention();
    }
    if (frameKind == 1 && traceAgain) { // the trace exception of the instruction before
        beginInstruction();
        setInInstr(IS_TRACE);
        exception(9, pc_, 4);
    }
    if (loopMarks) {
        loopActive_ = true;
        loopOp_ = looped;
        loopStart_ = cycles_; // the pass's clocks count from here
    }
    if (frameKind == 1 || frameKind == 3) return;
    // Run the instruction again: its first n bus cycles are replayed, then the faulted one is run again (RR clear) at
    // the address in the frame, or taken as done by the handler (RR set), with the data from the input buffer (a data
    // read) or the instruction input buffer (a fetch). A read-modify-write cycle is run again whole: a failed write
    // with RR clear runs the read again too; RR set on the read means both are done
    const bool rr = (ssw & 0x8000) != 0, rm = (ssw & 0x0800) != 0, read = (ssw & 0x0100) != 0;
    beginInstruction();
    replayLeft_ = (uint8_t)n;
    replayN_ = (uint8_t)logN;
    replayPos_ = 0;
    for (int i = 0; i < logN; i++) replayLog_[i] = w[8 + first + i];
    movemResume_ = frameKind == 4;
    movemBase_ = (uint32_t)w[8] << 16 | w[9];
    movemSkip_ = (uint8_t)movemDone;
    rmwDone_ = false;
    if (!rr) {
        faultMode_ = FAULT_RERUN;
        faultAddr_ = fault; // the raw accesses put 24 bits on the bus
        if (rm && !read && n > 0) {
            replayLeft_--;
            if (replayN_) replayN_--;
        }
    } else {
        faultMode_ = FAULT_DONE;
        const uint16_t data = (ssw & 0x2000) ? insBuf : inBuf;
        faultValue_ = (ssw & 0x0200) ? (uint16_t)((ssw & 0x0400) ? data >> 8 : data & 0xff) : data;
        rmwDone_ = rm && read;
    }
    setInInstr(IS_INSTR);
    rerunDepth_++;
    noTrace_ = false;
    const uint16_t op = ird_;
    handlers_[index_[op]](this, op);
    rerunDepth_--;
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    movemResume_ = false;
    // Traced if it was (T in its SR at the start); the RTE itself is not
    if ((w[4] & 0x8000) && !noTrace_) {
        beginInstruction();
        setInInstr(IS_TRACE);
        exception(9, pc_, 4);
    }
    noTrace_ = true;
}

template <int MODEL> void Core<MODEL>::addressError(uint32_t addr, bool write, bool prog) {
    if (MODEL == 4 && !inGroup0_) addressError040(addr); // src/m68040_core.inc
    if (MODEL == 6 && !inGroup0_) addressError060(addr); // src/m68060_core.inc
    idle(4); // a bus cycle to an odd address takes 4 cycles too, without asserting AS (68020: in the fault's time)
    group0(3, addr, write, prog ? fcProg() : fcData());
}

template <int MODEL> void Core<MODEL>::busError(uint32_t addr, bool write, int fc) {
    if (MODEL >= 4 && inSnoop_) YAC68K_LONGJMP(*static_cast<jmp_buf*>(unit().snoopAbort_), 1);
    // (a table search and the end of a data cache fill share the jmp_buf)
    if (inIack_ || (MODEL == 3 && (inWalk_ || inFill_))) YAC68K_LONGJMP(iackAbort_, 1);
    if (MODEL == 3) endCall();
    group0(2, addr, write, fc);
}

// ---------------------------------------------------------------- execution

// enter() after a callback has left an instruction or exception processing of the 68020 and later: what is set only
// inside one. The rest stays as it was then, such as failed fetches (pfMark_) or a coprocessor instruction that waits
template <int MODEL> void Core<MODEL>::leftUnit() {
    t020_.counting = false;
    if (FAULT020) {
        clearRerun();
        opActive_ = mmuDone_ = false;
        opLock_ = 0xffff;
    }
    if (HAS_COP) copTraceTake_ = false;
    if (MODEL == 6) lockHeld060_ = false; // (a lock of BUSCR goes on, as between any two instructions)
    if (MODEL >= 4 && writeFaults_) {
        writeFaults_ = 0;
        updateSlow040();
    }
    if (MODEL == 6 && unit060_->lock_ == LOCK_ON) busLocked_ = false; // TAS and CAS inside a lock of BUSCR
    if (busLocked_ | walkLocked_) endBusLock(); // (last: it calls the Bus)
}

template <int MODEL> void Core<MODEL>::reset() {
    enter();
    if (MODEL >= 2) leftUnit(); // also of a CPU that has halted, whose unit has ended. LOCK of BUSCR: reset060()
    vbr_ = 0; // the vectors are read from address 0 (68010 and later; on the 68000 it is always 0. SFC and DFC: the
              // manuals say nothing, they keep their values)
    halted_ = stopped_ = false;
    running_ = endRequest_ = false; // of a run() that a callback has left
    failedFetch_ = 0;
    failedFetchAtc_ = false;
    if (MODEL >= 1) endContinuation();
    if (MODEL >= 2) {
        clearFaults020();
    }
    faultPcSet_ = false;
    faultNotInstr_ = false;
    tflag_ = false;
    if (MODEL >= 2) {
        t020_.counting = false;
        t020_.carry = 0;
        if (MODEL == 6) clearTiming060();
        // 68020 (UM 6-4): T0 and M cleared, so that A7 is the ISP, which vector 0 loads; CACR E and F cleared. CAAR
        // and MSP keep their values (the manual says nothing)
        t0flag_ = false;
        setMaster(false);
        cacr_ = 0;
        invalidateCache(); // UM 4-3: all valid bits cleared; and the holding register
        copState_ = COP_NONE; // a coprocessor instruction that waited is given up
    }
    if (MODEL == 4) reset040(); // src/m68040_core.inc
    if (MODEL == 6) {
        updateAttention(); // a busLock(false) in reset060() can leave
        reset060();        // src/m68060_core.inc
    }
    if (MODEL == 3) {
        // 68030 (UM 9-61, 9-57): E of TC, TT0 and TT1 cleared, so that addresses are not translated. CACR's enable,
        // freeze, burst and write allocate bits are cleared above (UM 6-20). The other MMU fields keep their values,
        // and the ATC is not flushed (UM 9-61)
        tc_ &= ~(uint32_t)TC_E;
        tt0_ &= ~(uint32_t)TT_E;
        tt1_ &= ~(uint32_t)TT_E;
        forgetXlat();
    }
    setSupervisor(true);
    imask_ = 7;
    updateAttention();
    if (YAC68K_SETJMP(abort_)) {
        inGroup0_ = false;
        halted_ = true;
        updateAttention();
        return;
    }
    // A bus or address error during reset halts without stacking (as a double fault)
    inGroup0_ = true;
    idle(MODEL == 6 ? 39 : 16); // 68060: 45 clocks with the two reads (UM60 Table 10-26)
    uint32_t sp, pc;
    if (MODEL >= 2) { // two long reads; on the 68040 and 68060 of data, as for the other vectors (UM40 8-4, UM60 8-3)
        const int fc = MODEL >= 4 ? FC_SUPER_DATA : FC_SUPER_PROG;
        sp = readCycles<4>(0, fc);
        pc = readCycles<4>(4, fc);
    } else {
        uint32_t hi = readWordRaw(0, FC_SUPER_PROG);
        sp = (hi << 16) | readWordRaw(2, FC_SUPER_PROG);
        hi = readWordRaw(4, FC_SUPER_PROG);
        pc = (hi << 16) | readWordRaw(6, FC_SUPER_PROG);
    }
    a_[7] = sp;
    jump(pc, 0);
    inGroup0_ = false;
    faultPcSet_ = false; // drop the value jump() set (the saved state must not depend on the PC before the reset)
}

#ifdef YAC68K_CHECK_ATTENTION
// A debug check (hosted builds): attention_ differs from what its inputs give, so some change of them did not call
// updateAttention()
template <int MODEL> void Core<MODEL>::attentionMismatch() {
    fprintf(stderr, "yac68k: attention_ does not match the state (YAC68K_CHECK_ATTENTION)\n");
    abort();
}
#endif

// What execOne() does when attention_ is set. Returns ATTEND_EXECUTE to go on with the instruction, ATTEND_DONE when
// this round was used otherwise (an interrupt), ATTEND_IDLE after 4 clocks of a halted or stopped CPU, ATTEND_END_RUN
// to end run() (endRun()).
template <int MODEL> YAC68K_NOINLINE int Core<MODEL>::attend() {
    if (MODEL == 0) enter(); // (step() does not)
    if (endRequest_) return ATTEND_END_RUN;
    if (halted_) {
        cycles_ += 4;
        return ATTEND_IDLE;
    }
    // 68040: an opcode whose fetch failed comes before an interrupt (UM40 Table 8-4); 68060: Table 8-3
    if (MODEL >= 4 && failedFetch_ && !stopped_) needOpcode040(); // src/m68040_fault.inc
    // A fetch that failed on the 68040 or 68060, before a change to the 68000 or 68010: that model fetches the
    // instruction again (the 68020 and 68030 take it as their mark: clearMissing(), src/m68k.cpp)
    if (MODEL < 2 && failedFetch_) {
        failedFetch_ = 0;
        failedFetchAtc_ = false;
        updateAttention();
        if (!stopped_) {
            setFaultPc(pc_);
            pc_ -= 2;
            refetch();
        }
    }
    // Interrupts: level 7 is taken on the edge (NMI)
    if (ipl_ != lastIpl_) {
        if (ipl_ == 7) nmiPending_ = true;
        lastIpl_ = ipl_;
    }
    bool ranDbcc = false;
    // 68060: the first instruction of a handler runs before any interrupt (src/m68060_core.inc)
    const bool held = MODEL == 6 && interruptHeld_;
    if (held) {
        interruptHeld_ = false;
        updateAttention();
    }
    // 68020: a coprocessor instruction that waits with IA = 0 takes no interrupt before it goes on
    if (!held && (ipl_ > imask_ || nmiPending_) && !(HAS_COP && copState_ && !copInterrupts_)) {
        // 68010 loop mode: not between the looped instruction and the DBcc (UM appendix A); the DBcc runs first, in
        // the same step. Before loop mode the two are ordinary instructions
        if (MODEL == 1 && loopActive_ && (ird_ & 0xf0f8) == 0x50c8) {
            const uint16_t op = ird_;
            curOp_ = op;
            noTrace_ = false;
            faultPcSet_ = false;
            setInInstr(IS_INSTR);
            handlers_[index_[op]](this, op);
            beginInstruction();
            ranDbcc = true;
        }
        // An NMI whose request has gone (68010: made pending again by RTE) is lost. 68020: it stays pending while a
        // coprocessor instruction holds interrupts back (as before the merge with the 68010's rule). 68060: lost also
        // when it went while the first instruction of a handler held it back (a choice: UM60 8-13 asks for the level
        // to stay until the acknowledge)
        if (MODEL < 2 || MODEL == 6 || ipl_ == 7) nmiPending_ = false;
        if (ipl_ > imask_ || ipl_ == 7) {
            if (MODEL == 1 && stopped_) istate_ |= IS_FROM_STOP;
            if (MODEL == 1 && ipl_ == 7) istate_ |= IS_NMI;
            stopped_ = false;
            updateAttention(); // before interrupt(), which may end with a longjmp (a bus error on the stack)
            if (MODEL >= 2) beginInterrupt020();
            interrupt(ipl_);
            if (MODEL >= 2) finishTiming020();
            return ATTEND_DONE;
        }
    }
    updateAttention();
    if (MODEL == 1 && ranDbcc) return ATTEND_DONE; // an NMI whose request had gone: the step was the DBcc
    if (stopped_) {
        idle(4);
        return ATTEND_IDLE;
    }
    if (HAS_COP && copState_) { // the next step of a coprocessor instruction (src/m68020_cop.inc)
        beginTiming020(); // a unit without a row (src/m68020_timing.inc)
        t020_.op = copOp_;
        copResume();
        if (t020_.counting) finishTiming020(); // (a trace in it has ended this unit and begun its own)
        return ATTEND_DONE;
    }
    if (FAULT020 && pipeFault_ && pipeBoundary020()) return ATTEND_DONE; // src/m68020_fault.inc
    return ATTEND_EXECUTE;
}

// Execute one instruction (or one round of exception processing). The caller has done the setjmp. Returns false when
// run() is to end (endRun()), and after 4 clocks of a halted or stopped CPU: runsOn() tells which
template <int MODEL> YAC68K_ALWAYS_INLINE bool Core<MODEL>::execOne() {
#ifdef YAC68K_CHECK_ATTENTION
    if (attention_ != computeAttention() && !(MODEL == 6 && unit060_->failed_)) attentionMismatch(); // (Blocks::step())
    if (FAULT020 && pipeOdd_) attentionMismatch(); // endStep020() takes an odd target in the step that made it
#endif
    // 68010: the frame of a fault records the instruction (or, for an interrupt taken before it, where it is)
    if (MODEL == 1) beginInstruction();
    if (attention_) {
        int r = attend();
        if (r != ATTEND_EXECUTE) {
            endStep020();
            return r == ATTEND_DONE;
        }
    }
    bool trace = MODEL >= 2 ? tflag_ || t0flag_ : tflag_; // 68020: T1 or T0 (beginInstr020())
    uint16_t op = ird_;
    curOp_ = op;
    if (MODEL >= 2) beginInstr020(op);
    noTrace_ = false;
    faultPcSet_ = false;
    if (MODEL == 0) inGroup0_ = inIack_ = false; // as in enter(): one store with the two before
    if (MODEL == 1) setInInstr(IS_INSTR);
    if (MODEL >= 2) {
        beginTiming020();
        t020_.op = op;
    }
    const Fact060* fact = MODEL == 6 ? &beginInstr060(op) : nullptr; // src/m68060_timing.inc
    handlers_[index_[op]](this, op);
    if (MODEL == 6)
        endInstr060(*fact);
    else if (MODEL >= 2)
        endInstr020();
    if (MODEL == 4 && writeFaults_) { // the access error, before the trace (src/m68040_fault.inc)
        finishWrites040(trace && traced020());
        return true;
    }
    if (MODEL == 6 && writeFaults_) { // src/m68060_fault.inc
        finishWrites060();
        return true;
    }
    if (trace && !noTrace_ && (MODEL < 2 || traced020())) { // 68020: T0 traces only a change of flow
        if (MODEL == 1) {
            beginInstruction(); // a fault in it: the instruction is done; RTE goes on after it, with the trace
            setInInstr(IS_TRACE);
        }
        if (MODEL >= 2) beginTrace020();
        exception(9, pc_, 4); // the trace exception takes 34 cycles (68000)
        if (MODEL >= 2) finishTiming020();
    }
    endStep020();
    return true;
}

template <int MODEL> int64_t Core<MODEL>::run(int64_t cycles) {
    if (cycles <= 0) return 0;
    const uint64_t start = cycles_;
    const uint64_t n = (uint64_t)cycles;
    running_ = true; // endRun() works from here on
    enter();         // (it can call the Bus)
    // When a group 0 exception aborts an instruction, execution comes back here and continues
    if (YAC68K_SETJMP(abort_)) aborted();
    // If the last instruction's overrun past the end (less than RUN_SLACK, with addCycles()) cannot wrap the counter,
    // the fast loop compares with the end value. If it can wrap, the elapsed cycles are compared. (The rare case
    // first: after the setjmp the coverage counts the first branch once more for each return through it, and derives
    // that of the second)
    if (start > ~(uint64_t)0 - RUN_SLACK - n)
        runElapsed(start, n);
    else
        (MODEL == 6 && unit060_->goBlocks_) ? unit060_->goBlocks_(this, start + n)
        : (MODEL == 3 && blocks_)           ? blocks_->run(this, start + n)
                                            : runUntil(start + n);
    running_ = false;
    if (endRequest_) { // the only input of attention_ that changes here
        endRequest_ = false;
        updateAttention();
    }
    return (int64_t)(cycles_ - start);
}

// After execOne() has returned false, with so many clocks left: whether run() goes on. A halted CPU, and a stopped one
// with nothing to attend to, passes the rest at once, in steps of 4: nothing changes that before run() returns
template <int MODEL> YAC68K_NOINLINE bool Core<MODEL>::runsOn(int64_t left) {
    if (left <= 0 || endRequest_) return false;
    if (halted_ || !otherAttention()) cycles_ += (uint64_t)(left + 3) & ~(uint64_t)3;
    return true;
}

// The instruction loop of run(). Kept apart from the setjmp: in the same function, `this` and other values cannot stay
// in registers and are read from memory each time
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::runUntil(uint64_t end) {
    do {
        while (cycles_ < end && execOne()) {
        }
    } while (runsOn((int64_t)(end - cycles_)));
}

// The loop for when the counter can wrap: compares the elapsed cycles
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::runElapsed(uint64_t start, uint64_t n) {
    do {
        while (cycles_ - start < n && execOne()) {
        }
    } while (runsOn((int64_t)(n - (cycles_ - start))));
}

// ---------------------------------------------------------------- effective addresses

template <int MODEL> uint32_t Core<MODEL>::indexValue(uint16_t ext) {
    int r = (ext >> 12) & 7;
    uint32_t x = (ext & 0x8000) ? a_[r] : d_[r];
    if (!(ext & 0x0800)) x = (uint32_t)(int32_t)(int16_t)x;
    return x + (uint32_t)(int32_t)(int8_t)(ext & 0xff);
}

// pdIdle: idle cycles of -(An). idxIdle: idle cycles after the extension word of the indexed modes (LEA / PEA only)
// Only the modes and registers that the decode table allows for each instruction come here. Modes 0, 1 and immediate
// are handled by the caller
template <int MODEL> template <int S> uint32_t Core<MODEL>::ea(int mode, int reg, int pdIdle, int idxIdle) {
    switch (mode) {
    case 2:
        return a_[reg];
    case 3: {
        uint32_t a = a_[reg];
        remember040(reg);
        // Long (An)+ with an odd address: An is not advanced, and the access that follows gives an address error
        if (S == 4 && oddFault(a)) return a;
        a_[reg] += (S == 1 && reg == 7) ? 2 : S;
        return a;
    }
    case 4:
        idle(pdIdle);
        remember040(reg);
        a_[reg] -= (S == 1 && reg == 7) ? 2 : S;
        if (S != 4) setFaultPc(pc_ + 4); // byte / word -(An): PC advances while An decrements (bytes: bus errors only)
        return a_[reg];
    default:
        return eaExtension(mode, reg, idxIdle);
    }
}

// Modes that consume extension words share the fetch and indexing code.
template <int MODEL> uint32_t Core<MODEL>::eaExtension(int mode, int reg, int idxIdle) {
    switch (mode) {
    case 5: {
        uint32_t base = a_[reg];
        uint32_t a = base + (uint32_t)(int32_t)(int16_t)readExt();
        setFaultPc(pc_); // modes with a displacement: PC has not advanced yet
        return a;
    }
    case 6: {
        idle(2);
        uint32_t base = a_[reg];
        uint32_t a = MODEL >= 2 ? indexed020(base, false) : base + indexValue(readExt());
        setFaultPc(pc_);
        idle(idxIdle);
        return a;
    }
    default: // 7
        switch (reg) {
        case 0:
            return (uint32_t)(int32_t)(int16_t)readExt();
        case 1:
            return readExtLong();
        case 2: {
            uint32_t base = pc_ + 2;
            uint32_t a = base + (uint32_t)(int32_t)(int16_t)readExt();
            setFaultPc(pc_);
            return a;
        }
        default: { // 3
            idle(2);
            uint32_t base = pc_ + 2;
            uint32_t a = MODEL >= 2 ? indexed020(base, true) : base + indexValue(readExt());
            setFaultPc(pc_);
            idle(idxIdle);
            return a;
        }
        }
    }
}

// JMP/JSR of the 68000 and 68010 (the 68020 and later read the words as ea() does): the first extension word is taken
// from IRC without the refill read ((xxx).L fetches its second word)
template <int MODEL> uint32_t Core<MODEL>::eaControlJump(int mode, int reg) {
    if (mode != 2) useIrc();
    switch (mode) {
    case 2:
        return a_[reg];
    case 5:
        idle(2);
        return a_[reg] + (uint32_t)(int32_t)(int16_t)irc_;
    case 6:
        idle(6);
        return a_[reg] + indexValue(irc_);
    default: // 7
        switch (reg) {
        case 0:
            idle(2);
            return (uint32_t)(int32_t)(int16_t)irc_;
        case 1: {
            uint32_t hi = irc_;
            const uint32_t lo = fetch(pc_ + 4);
            return (hi << 16) | lo;
        }
        case 2:
            idle(2);
            return pc_ + 2 + (uint32_t)(int32_t)(int16_t)irc_;
        default: // 3
            idle(6);
            return pc_ + 2 + indexValue(irc_);
        }
    }
}

template <int MODEL> template <int S> uint32_t Core<MODEL>::readImm() {
    if (S == 1) return readExt() & 0xff;
    if (S == 2) return readExt();
    return readExtLong();
}

template <int MODEL> template <int S> YAC68K_HOT uint32_t Core<MODEL>::readOperand(int mode, int reg, uint32_t& addr) {
    if (mode == 0) return d_[reg] & Mask<S>::v;
    if (mode == 1) return a_[reg] & Mask<S>::v;
    return readNonRegister<S>(mode, reg, addr);
}

// Keep the register cases in the handler without duplicating the memory access in every instruction.
template <int MODEL> template <int S> uint32_t Core<MODEL>::readNonRegister(int mode, int reg, uint32_t& addr) {
    if (mode == 7 && reg == 4) return readImm<S>();
    addr = ea<S>(mode, reg);
    return read<S>(addr, mode == 7 && (reg == 2 || reg == 3));
}

template <int MODEL> template <int S> void Core<MODEL>::writeOperand(int mode, int reg, uint32_t addr, uint32_t v) {
    if (mode == 0)
        setD<S>(reg, v);
    else if (mode == 1)
        a_[reg] = v;
    else
        write<S>(addr, v);
}

template <int MODEL> template <int S> void Core<MODEL>::setD(int r, uint32_t v) {
    d_[r] = (d_[r] & ~Mask<S>::v) | (v & Mask<S>::v);
}

// Whether condition cc holds. For each cc, a 16-bit table of which of the 16 NZVC combinations satisfy it
template <int MODEL> bool Core<MODEL>::cond(int cc) const {
    // Conditions T and F (0 and 1) need no flags, including BRA, DBRA, ST and SF.
    if ((cc & 15) < 2) return (cc & 1) == 0;
    static const uint16_t kTable[16] = {
        0xffff, 0x0000, // T, F
        0x0505, 0xfafa, // HI (!C && !Z), LS (C || Z)
        0x5555, 0xaaaa, // CC, CS
        0x0f0f, 0xf0f0, // NE, EQ
        0x3333, 0xcccc, // VC, VS
        0x00ff, 0xff00, // PL, MI
        0xcc33, 0x33cc, // GE (N == V), LT
        0x0c03, 0xf3fc, // GT (!Z && N == V), LE
    };
    uint32_t nzvc = (flagN_ << 3) | (flagZ_ << 2) | (flagV_ << 1) | flagC_;
    return (kTable[cc & 15] >> nzvc) & 1;
}

template <int MODEL> template <int S> void Core<MODEL>::setNZ(uint32_t v) {
    flagN_ = (v & Msb<S>::v) ? 1 : 0;
    flagZ_ = (v & Mask<S>::v) ? 0 : 1;
}

// ---------------------------------------------------------------- arithmetic

template <int MODEL> template <int S> uint32_t Core<MODEL>::add(uint32_t s, uint32_t d, uint32_t x, bool addx) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint64_t wide = (uint64_t)s + d + x;
    uint32_t r = (uint32_t)wide & m;
    flagC_ = flagX_ = (uint32_t)((wide >> (S * 8)) & 1);
    flagV_ = ((s ^ r) & (d ^ r) & Msb<S>::v) ? 1 : 0;
    flagN_ = (r & Msb<S>::v) ? 1 : 0;
    if (addx) {
        if (r) flagZ_ = 0;
    } else {
        flagZ_ = r ? 0 : 1;
    }
    return r;
}

template <int MODEL> template <int S> uint32_t Core<MODEL>::sub(uint32_t s, uint32_t d, uint32_t x, bool subx) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint32_t r = (d - s - x) & m;
    flagC_ = flagX_ = ((uint64_t)s + x > d) ? 1 : 0;
    flagV_ = ((s ^ d) & (r ^ d) & Msb<S>::v) ? 1 : 0;
    flagN_ = (r & Msb<S>::v) ? 1 : 0;
    if (subx) {
        if (r) flagZ_ = 0;
    } else {
        flagZ_ = r ? 0 : 1;
    }
    return r;
}

template <int MODEL> template <int S> void Core<MODEL>::cmp(uint32_t s, uint32_t d) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint32_t r = (d - s) & m;
    flagC_ = (s > d) ? 1 : 0;
    flagV_ = ((s ^ d) & (r ^ d) & Msb<S>::v) ? 1 : 0;
    setNZ<S>(r);
}

template <int MODEL> template <int S> uint32_t Core<MODEL>::logic(uint32_t v) {
    setNZ<S>(v);
    flagV_ = flagC_ = 0;
    return v & Mask<S>::v;
}

// The core of ABCD / SBCD / NBCD. s is the source, d the destination.
// The rules come from each instruction's page of the PRM (X = C, Z cleared if the result is nonzero, N and V undefined)
// and from 68000 test data for register direct. They match the register-direct cases of SingleStepTests/m68000.
// The undefined N is bit 7 of the result; V is determined by the direction in which the decimal correction changed
// bit 7.
template <int MODEL> uint8_t Core<MODEL>::abcd(uint8_t s, uint8_t d) {
    unsigned x = flagX_;
    unsigned sum = s + d + x;                    // binary sum
    unsigned fixed = sum;
    if ((s & 15u) + (d & 15u) + x > 9) fixed += 6; // low digit carries in decimal
    // High digit carries in decimal. For 8-bit inputs, the same as "above 0x9f after correcting the low digit"
    bool carry = sum > 0x99;
    if (carry) fixed += 0x60;
    uint8_t r = (uint8_t)fixed;
    flagX_ = flagC_ = carry ? 1 : 0;
    flagN_ = r >> 7;
    flagV_ = (r & ~sum & 0x80) ? 1 : 0; // the correction changed bit 7 from 0 to 1
    if (r) flagZ_ = 0;
    return r;
}

template <int MODEL> uint8_t Core<MODEL>::sbcd(uint8_t s, uint8_t d) {
    int x = (int)flagX_;
    int diff = d - s - x; // binary difference
    int fixed = diff;
    if ((d & 15) - (s & 15) - x < 0) fixed -= 6; // low digit borrows in decimal
    bool borrow = fixed < 0;                     // C is the sign after correcting the low digit
    if (diff < 0) fixed -= 0x60;                 // the high digit is corrected only if the binary difference is < 0
    uint8_t r = (uint8_t)fixed;
    flagX_ = flagC_ = borrow ? 1 : 0;
    flagN_ = r >> 7;
    flagV_ = (diff & ~r & 0x80) ? 1 : 0; // the correction changed bit 7 from 1 to 0
    if (r) flagZ_ = 0;
    return r;
}

} // namespace detail
} // namespace m68k

#include "m68020_bus.inc"
#include "m68020_cache.inc"
#include "m68030_cache.inc"
#include "m68020_ea.inc"
#include "m68020_exc.inc"
#include "m68020_fault.inc"
#include "m68030_fault.inc"
#include "m68020_cop.inc"
#include "m68020_timing.inc"
#include "m68040_timing.inc"
#include "m68060_timing.inc"
#include "m68030_timing.inc"
#include "m68030_mmu.inc"
#include "m68040_core.inc"
#include "m68040_fault.inc"
#include "m68040_mmu.inc"
#include "m68040_cache.inc"
#include "m68060_core.inc"
#include "m68060_fault.inc"
#include "m68060_mmu.inc"
#include "m68060_blocks.inc"
#include "m68030_blocks.inc"
#include "m68k_ops.inc"
#include "m68k_decode.inc"
