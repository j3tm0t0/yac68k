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
#if __cplusplus < 201703L
template <int MODEL> constexpr int Core<MODEL>::MAX_HANDLERS;
template <int MODEL> constexpr uint64_t Core<MODEL>::RUN_SLACK;
template <int MODEL> constexpr bool Core<MODEL>::HAS_COP;
#endif

// ---------------------------------------------------------------- bus access

// Pages in the table (setFastPage) are read and written directly in host memory, without calling the Bus.
// Bit 2 of fc tells supervisor (5, 6) from user (1, 2). The 68000 and 68010 only: the 68020 has its own bus cycles
// (src/m68020_bus.inc)
template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::readWordRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        return (uint16_t)((p[0] << 8) | p[1]);
    }
    return bus_->read16(addr, fc);
}

template <int MODEL> YAC68K_HOT void Core<MODEL>::writeWordRaw(uint32_t addr, uint16_t v, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        p[0] = (uint8_t)(v >> 8);
        p[1] = (uint8_t)v;
        return;
    }
    bus_->write16(addr, v, fc);
}

template <int MODEL> YAC68K_HOT uint8_t Core<MODEL>::readByteRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) return p[addr & 0xffff];
    return bus_->read8(addr, fc);
}

template <int MODEL> YAC68K_HOT void Core<MODEL>::writeByteRaw(uint32_t addr, uint8_t v, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p[addr & 0xffff] = v;
        return;
    }
    bus_->write8(addr, v, fc);
}

// prog = true: a PC-relative operand read (with the program space FC)
template <int MODEL> template <int S> YAC68K_HOT uint32_t Core<MODEL>::read(uint32_t addr, bool prog) {
    int fc = prog && MODEL != 4 ? fcProg() : fcData(); // 68040: operands are data references (UM40 8-28)
    if (MODEL >= 2) return readCycles<S>(addr, fc);
    if (S == 1) return readByteRaw(addr, fc);
    if (addr & 1) addressError(addr, false, prog);
    if (S == 2) return readWordRaw(addr, fc);
    uint32_t hi = readWordRaw(addr, fc);
    return (hi << 16) | readWordRaw(addr + 2, fc);
}

template <int MODEL> template <int S> YAC68K_HOT void Core<MODEL>::write(uint32_t addr, uint32_t v) {
    if (MODEL >= 2) {
        writeCycles<S>(addr, v, fcData());
        return;
    }
    if (S == 1) {
        writeByteRaw(addr, (uint8_t)v, fcData());
        return;
    }
    if (addr & 1) addressError(addr, true, false);
    if (S == 2) {
        writeWordRaw(addr, (uint16_t)v, fcData());
        return;
    }
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
}

// The 68020 writes every long in ascending order
template <int MODEL> template <int S> void Core<MODEL>::writeLongLowFirst(uint32_t addr, uint32_t v) {
    if (MODEL >= 2) {
        write<4>(addr, v);
        return;
    }
    if (addr & 1) addressError(addr + 2, true, false); // reported at the address of the low word, written first
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
}

// Write a modified value back to the address it was read from. 68000 and 68010: a long word low word first, and that
// read has already checked that the address is even. 68020: as write<S>()
template <int MODEL> template <int S> YAC68K_HOT void Core<MODEL>::writeBack(uint32_t addr, uint32_t v) {
    if (S == 4 && MODEL < 2) {
        writeWordRaw(addr + 2, (uint16_t)v, fcData());
        writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    } else {
        write<S>(addr, v);
    }
}

template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::fetch(uint32_t addr) {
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
    irc_ = fetch(pc_ + 2);
}

// Read again from the next instruction (after an instruction that changed SR, for example). The 68020 refills its pipe
// from the space that the new SR selects (UM 2-3), so its holding register is emptied
template <int MODEL> void Core<MODEL>::refetch() {
    if (MODEL >= 2) holdKey_ = 0;
    if (MODEL == 4) forgetFetch040();
    pc_ += 2;
    ird_ = fetch(pc_);
    irc_ = fetch(pc_ + 2);
}

// An odd branch target gives an address error. The stacked PC is faultPc_ (set per instruction; by default pc_ + 2
// before the branch), with I/N = 0. A bus error on the fetch at the branch target stacks the same PC, though pc_ has
// already changed
template <int MODEL> void Core<MODEL>::jump(uint32_t addr, int gap) {
    if (!faultPcSet_) setFaultPc(pc_ + 2);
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
    if (addr & 1) {
        setFaultPc(addr - 4);
        faultNotInstr_ = true;
        addressError(addr, false, true);
    }
    setFaultPc(addr);
    jump(addr, 2);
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
    if (MODEL >= 2) return exception020(vector, pushPc, idleBefore, format020(vector)); // src/m68020_exc.inc
    stopped_ = false; // exception processing ends the stopped state (e.g. a trace during STOP)
    updateAttention();
    setFaultPc(pc_);   // PC stacked by an address or bus error on the stack writes (not the value the instruction left)
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    if (MODEL >= 2) t0flag_ = false;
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
    exception(8, pc_, 4);
}
template <int MODEL> void Core<MODEL>::illegal(uint16_t) {
    pageEnd040();
    exception(4, pc_, 4);
}

template <int MODEL> void Core<MODEL>::interrupt(int level) {
    if (MODEL >= 2) return interrupt020(level); // src/m68020_exc.inc
    setFaultPc(pc_);
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    if (MODEL >= 2) t0flag_ = false; // the M bit and the throwaway frame: M10.7
    imask_ = level;
    updateAttention();
    idle(MODEL >= 1 ? 4 : 6); // 68010: 46 with the extra write of the format word (UM Table 9-19)
    a_[7] -= MODEL >= 1 ? 8 : 6; // 68010: format $0 frame, its format word written once the vector is known
    write<2>(a_[7] + 4, pc_ & 0xffff);
    cycles_ += 4; // IACK cycle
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
    if (MODEL == 4 && !inGroup0_) restart040(); // frame $7 (src/m68040_fault.inc)
    if (MODEL >= 2 && busLocked_) lockBus(false); // a bus error in CAS or CAS2 ends the locked sequence
    if (inGroup0_) {
        // Another one during exception processing is a double fault: the CPU halts
        halted_ = true;
        updateAttention();
        faultPcSet_ = false;
        faultNotInstr_ = false;
        YAC68K_LONGJMP(abort_, 1);
    }
    inGroup0_ = true;
    uint16_t old = getSR();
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

template <int MODEL> void Core<MODEL>::addressError(uint32_t addr, bool write, bool prog) {
    if (MODEL == 4 && !inGroup0_) addressError040(addr); // src/m68040_core.inc
    cycles_ += 4; // a bus cycle to an odd address takes 4 cycles too, without asserting AS
    group0(3, addr, write, prog ? fcProg() : fcData());
}

template <int MODEL> void Core<MODEL>::busError(uint32_t addr, bool write, int fc) {
    if (inIack_) YAC68K_LONGJMP(iackAbort_, 1);
    group0(2, addr, write, fc);
}

// ---------------------------------------------------------------- execution

template <int MODEL> void Core<MODEL>::reset() {
    vbr_ = 0; // the vectors are read from address 0 (68010 and later; on the 68000 it is always 0. SFC and DFC: the
              // manuals say nothing, they keep their values)
    halted_ = stopped_ = false;
    failedFetch_ = 0;
    failedFetchAtc_ = false;
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    tflag_ = false;
    if (MODEL >= 2) {
        // 68020 (UM 6-4): T0 and M cleared, so that A7 is the ISP, which vector 0 loads; CACR E and F cleared. CAAR
        // and MSP keep their values (the manual says nothing)
        t0flag_ = false;
        setMaster(false);
        cacr_ = 0;
        invalidateCache(); // UM 4-3: all valid bits cleared; and the holding register
        copState_ = COP_NONE; // a coprocessor instruction that waited is given up
    }
    if (MODEL == 4) reset040(); // src/m68040_core.inc
    if (MODEL == 3) {
        // 68030 (UM 9-61, 9-57): E of TC, TT0 and TT1 cleared, so that addresses are not translated. CACR's enable,
        // freeze, burst and write allocate bits are cleared above (UM 6-20). The other MMU fields keep their values,
        // and the ATC is not flushed (UM 9-61)
        tc_ &= ~(uint32_t)TC_E;
        tt0_ &= ~(uint32_t)TT_E;
        tt1_ &= ~(uint32_t)TT_E;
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
    idle(16);
    uint32_t sp, pc;
    if (MODEL >= 2) { // two long reads; on the 68040 of data, as for the other vectors (UM40 8-4)
        const int fc = MODEL == 4 ? FC_SUPER_DATA : FC_SUPER_PROG;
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
// this round was used otherwise (halted, stopped, an interrupt), ATTEND_END_RUN to end run() (endRun()).
template <int MODEL> YAC68K_NOINLINE int Core<MODEL>::attend() {
    if (endRequest_) return ATTEND_END_RUN;
    if (halted_) {
        cycles_ += 4;
        return ATTEND_DONE;
    }
    // 68040: an opcode whose fetch failed comes before an interrupt (UM40 Table 8-4)
    if (MODEL == 4 && failedFetch_ && !stopped_) needOpcode040(); // src/m68040_fault.inc
    // A fetch that failed on the 68040, before a change of the model: the new model fetches the instruction again
    if (MODEL != 4 && failedFetch_) {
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
    // 68020: a coprocessor instruction that waits with IA = 0 takes no interrupt before it goes on
    if ((ipl_ > imask_ || nmiPending_) && !(HAS_COP && copState_ && !copInterrupts_)) {
        if (ipl_ == 7) nmiPending_ = false;
        if (ipl_ > imask_ || ipl_ == 7) {
            stopped_ = false;
            updateAttention(); // before interrupt(), which may end with a longjmp (a bus error on the stack)
            interrupt(ipl_);
            return ATTEND_DONE;
        }
    }
    updateAttention();
    if (stopped_) {
        idle(4);
        return ATTEND_DONE;
    }
    if (HAS_COP && copState_) { // the next step of a coprocessor instruction (src/m68020_cop.inc)
        copResume();
        return ATTEND_DONE;
    }
    return ATTEND_EXECUTE;
}

// Execute one instruction (or one round of exception processing). The caller has done the setjmp. Returns false when
// run() is to end (endRun())
template <int MODEL> YAC68K_ALWAYS_INLINE bool Core<MODEL>::execOne() {
#ifdef YAC68K_CHECK_ATTENTION
    if (attention_ != computeAttention()) attentionMismatch();
#endif
    if (attention_) {
        int r = attend();
        if (r != ATTEND_EXECUTE) return r == ATTEND_DONE;
    }
    bool trace = MODEL >= 2 ? tflag_ || t0flag_ : tflag_; // 68020: T1 or T0 (beginInstr020())
    uint16_t op = ird_;
    curOp_ = op;
    if (MODEL >= 2) beginInstr020(op);
    noTrace_ = false;
    faultPcSet_ = false;
    const uint64_t start = MODEL >= 2 ? cycles_ : 0;
    handlers_[index_[op]](this, op);
    // 68020, until its timing (M10.10): at least 2 clocks, the shortest time in the cache case column of UM section 8
    // (MOVEQ, NOP). Without it, a loop served by the cache would take no time and run() would not return
    if (MODEL >= 2 && cycles_ - start < 2) cycles_ = start + 2;
    if (MODEL == 4 && writeFaults_) { // the access error, before the trace (src/m68040_fault.inc)
        finishWrites040(trace && !noTrace_ && traced020());
        return true;
    }
    if (trace && !noTrace_) exception(9, pc_, 4); // the trace exception takes 34 cycles
    return true;
}

template <int MODEL> int64_t Core<MODEL>::run(int64_t cycles) {
    if (cycles <= 0) return 0;
    const uint64_t start = cycles_;
    const uint64_t n = (uint64_t)cycles;
    running_ = true; // endRun() works from here on
    // When a group 0 exception aborts an instruction, execution comes back here and continues
    if (YAC68K_SETJMP(abort_)) inGroup0_ = false;
    // If the last instruction's overrun past the end (less than RUN_SLACK, with addCycles()) cannot wrap the counter,
    // the fast loop compares with the end value. If it can wrap, the elapsed cycles are compared
    if (start <= ~(uint64_t)0 - RUN_SLACK - n)
        runUntil(start + n);
    else
        runElapsed(start, n);
    running_ = endRequest_ = false;
    updateAttention();
    return (int64_t)(cycles_ - start);
}

// The instruction loop of run(). Kept apart from the setjmp: in the same function, `this` and other values cannot stay
// in registers and are read from memory each time
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::runUntil(uint64_t end) {
    while (cycles_ < end && execOne()) {
    }
}

// The loop for when the counter can wrap: compares the elapsed cycles
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::runElapsed(uint64_t start, uint64_t n) {
    while (cycles_ - start < n && execOne()) {
    }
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

// JMP/JSR: the first extension word is taken from IRC without the refill read ((xxx).L fetches its second word)
template <int MODEL> uint32_t Core<MODEL>::eaControlJump(int mode, int reg) {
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
            return (hi << 16) | fetch(pc_ + 4);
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

template <int MODEL> template <int S> uint32_t Core<MODEL>::readOperand(int mode, int reg, uint32_t& addr) {
    if (mode == 0) return d_[reg] & Mask<S>::v;
    if (mode == 1) return a_[reg] & Mask<S>::v;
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
#include "m68020_ea.inc"
#include "m68020_exc.inc"
#include "m68020_cop.inc"
#include "m68030_mmu.inc"
#include "m68040_core.inc"
#include "m68040_fault.inc"
#include "m68040_mmu.inc"
#include "m68040_cache.inc"
#include "m68k_ops.inc"
#include "m68k_decode.inc"
