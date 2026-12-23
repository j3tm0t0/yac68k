// MC68000 CPU core: registers, bus access, exceptions, effective addresses, execution loop
#include "yac68k/m68k.h"

#include "yac68k/m68k_internal.h"

// Compiler-specific function attributes. MSVC (cl) has no __attribute__; clang-cl defines _MSC_VER too, but
// understands the GCC form.
#if defined(_MSC_VER) && !defined(__clang__)
#define YAC68K_ALWAYS_INLINE __forceinline
#define YAC68K_NOINLINE __declspec(noinline)
#else
#define YAC68K_ALWAYS_INLINE inline __attribute__((always_inline))
#define YAC68K_NOINLINE __attribute__((noinline))
#endif

// Small functions used by every instruction are always inlined into the instruction handlers (the call overhead is
// a large part of an instruction's run time otherwise)
#define YAC68K_HOT YAC68K_ALWAYS_INLINE

namespace m68k {

uint16_t Cpu::index_[65536];
Cpu::Handler Cpu::handlers_[Cpu::MAX_HANDLERS];
int Cpu::handlerCount_ = 0;
bool Cpu::tableReady_ = false;

Cpu::Cpu(Bus* bus) : bus_(bus) {
    clearFastPages();
    if (!tableReady_) {
        buildTable();
        tableReady_ = true;
    }
    for (int i = 0; i < 8; i++) d_[i] = a_[i] = 0;
    inactiveSp_ = 0;
    pc_ = 0;
    ird_ = irc_ = 0;
    flagX_ = flagN_ = flagZ_ = flagV_ = flagC_ = 0;
    sflag_ = true;
    tflag_ = false;
    imask_ = 7;
}

// ---------------------------------------------------------------- SR

uint16_t Cpu::getSR() const {
    return (uint16_t)((tflag_ ? 0x8000 : 0) | (sflag_ ? 0x2000 : 0) | (imask_ << 8) | (flagX_ << 4) |
                      (flagN_ << 3) | (flagZ_ << 2) | (flagV_ << 1) | flagC_);
}

void Cpu::setCCR(uint8_t ccr) {
    flagX_ = (ccr >> 4) & 1;
    flagN_ = (ccr >> 3) & 1;
    flagZ_ = (ccr >> 2) & 1;
    flagV_ = (ccr >> 1) & 1;
    flagC_ = ccr & 1;
}

void Cpu::setSR(uint16_t sr) {
    tflag_ = (sr & 0x8000) != 0;
    setSupervisor((sr & 0x2000) != 0);
    imask_ = (sr >> 8) & 7;
    setCCR((uint8_t)sr);
}

void Cpu::setSupervisor(bool s) {
    if (s != sflag_) {
        uint32_t t = a_[7];
        a_[7] = inactiveSp_;
        inactiveSp_ = t;
        sflag_ = s;
    }
}

void Cpu::getRegisters(Registers& r) const {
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
    // While stopped by STOP, pc_ points at the next instruction and IRD / IRC still hold STOP and its immediate.
    // Return the address of the STOP as PC, so that PC and the two prefetch words agree (setRegisters() with them runs
    // STOP again)
    r.pc = stopped_ ? pc_ - 4 : pc_;
    r.prefetch[0] = ird_;
    r.prefetch[1] = irc_;
}

void Cpu::setRegisters(const Registers& r) {
    for (int i = 0; i < 8; i++) d_[i] = r.d[i];
    for (int i = 0; i < 7; i++) a_[i] = r.a[i];
    tflag_ = (r.sr & 0x8000) != 0;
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
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
}

// ---------------------------------------------------------------- bus access

// Pages in the table (setFastPage) are read and written directly in host memory, without calling the Bus.
// Bit 2 of fc tells supervisor (5, 6) from user (1, 2)
YAC68K_HOT uint16_t Cpu::readWordRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        return (uint16_t)((p[0] << 8) | p[1]);
    }
    return bus_->read16(addr, fc);
}

YAC68K_HOT void Cpu::writeWordRaw(uint32_t addr, uint16_t v, int fc) {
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

YAC68K_HOT uint8_t Cpu::readByteRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) return p[addr & 0xffff];
    return bus_->read8(addr, fc);
}

YAC68K_HOT void Cpu::writeByteRaw(uint32_t addr, uint8_t v, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p[addr & 0xffff] = v;
        return;
    }
    bus_->write8(addr, v, fc);
}

void Cpu::setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write) {
    page &= FAST_PAGES - 1;
    fastRead_[supervisor ? 1 : 0][page] = read;
    fastWrite_[supervisor ? 1 : 0][page] = write;
}

void Cpu::clearFastPages() {
    for (int s = 0; s < 2; s++) {
        for (int i = 0; i < FAST_PAGES; i++) {
            fastRead_[s][i] = nullptr;
            fastWrite_[s][i] = nullptr;
        }
    }
}

// prog = true: a PC-relative operand read (with the program space FC)
template <int S> YAC68K_HOT uint32_t Cpu::read(uint32_t addr, bool prog) {
    int fc = prog ? fcProg() : fcData();
    if (S == 1) return readByteRaw(addr, fc);
    if (addr & 1) addressError(addr, false, prog);
    if (S == 2) return readWordRaw(addr, fc);
    uint32_t hi = readWordRaw(addr, fc);
    return (hi << 16) | readWordRaw(addr + 2, fc);
}

template <int S> YAC68K_HOT void Cpu::write(uint32_t addr, uint32_t v) {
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

template <int S> void Cpu::writeLongLowFirst(uint32_t addr, uint32_t v) {
    if (addr & 1) addressError(addr + 2, true, false); // reported at the address of the low word, written first
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
}

// Write a modified value back to the address it was read from, a long word low word first.
// That read has already checked that the address is even
template <int S> YAC68K_HOT void Cpu::writeBack(uint32_t addr, uint32_t v) {
    if (S == 4) {
        writeWordRaw(addr + 2, (uint16_t)v, fcData());
        writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    } else {
        write<S>(addr, v);
    }
}

YAC68K_HOT uint16_t Cpu::fetch(uint32_t addr) {
    if (addr & 1) addressError(addr, false, true);
    return readWordRaw(addr, fcProg());
}

// Take the extension word in IRC and read the next word into IRC
YAC68K_HOT uint16_t Cpu::readExt() {
    uint16_t v = irc_;
    pc_ += 2;
    irc_ = fetch(pc_ + 2);
    return v;
}

uint32_t Cpu::readExtLong() {
    uint32_t hi = readExt();
    return (hi << 16) | readExt();
}

// The prefetch at the end of an instruction: the next instruction into IRD, the word after it into IRC
YAC68K_HOT void Cpu::prefetch() {
    pc_ += 2;
    ird_ = irc_;
    irc_ = fetch(pc_ + 2);
}

// Read again from the next instruction (after an instruction that changed SR, for example)
void Cpu::refetch() {
    pc_ += 2;
    ird_ = fetch(pc_);
    irc_ = fetch(pc_ + 2);
}

// An odd branch target gives an address error. The stacked PC is faultPc_ (set per instruction; by default pc_ + 2
// before the branch), with I/N = 0. A bus error on the fetch at the branch target stacks the same PC, though pc_ has
// already changed
void Cpu::jump(uint32_t addr, int gap) {
    if (!faultPcSet_) setFaultPc(pc_ + 2);
    if (addr & 1) addressError(addr, false, true);
    pc_ = addr;
    ird_ = fetch(addr);
    idle(gap);
    irc_ = fetch(addr + 2);
}

// Branch to a vector's address in exception processing. An odd address causes an address error that stacks the
// target - 4 with I/N = 1 (not an instruction). If even and the first fetch of the handler gives a bus error, the
// stacked PC is the target (not the PC set during the exception processing)
void Cpu::jumpVector(uint32_t addr) {
    if (addr & 1) {
        setFaultPc(addr - 4);
        faultNotInstr_ = true;
        addressError(addr, false, true);
    }
    setFaultPc(addr);
    jump(addr, 2);
}

// High word (lower address) first, unlike the frame of an exception
void Cpu::push32(uint32_t v) {
    a_[7] -= 4;
    write<4>(a_[7], v);
}

uint32_t Cpu::readPredecLong(int reg) {
    if (a_[reg] & 1) addressError(a_[reg] - 2, false, false); // An unchanged
    a_[reg] -= 2;
    uint32_t lo = read<2>(a_[reg]);
    a_[reg] -= 2;
    uint32_t hi = read<2>(a_[reg]);
    return (hi << 16) | lo;
}

uint32_t Cpu::pop32() {
    uint32_t v = read<4>(a_[7]);
    a_[7] += 4;
    return v;
}

// ---------------------------------------------------------------- exceptions

// Group 1 / 2 exceptions (traps, illegal instructions; interrupts have their own)
void Cpu::exception(int vector, uint32_t pushPc, int idleBefore) {
    stopped_ = false; // exception processing ends the stopped state (e.g. a trace during STOP)
    setFaultPc(pc_);   // PC stacked by an address or bus error on the stack writes (not the value the instruction left)
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    idle(idleBefore);
    a_[7] -= 6;
    write<2>(a_[7] + 4, pushPc & 0xffff);
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pushPc >> 16);
    uint32_t v = read<4>(vector * 4);
    jumpVector(v);
}

void Cpu::privilegeViolation() {
    noTrace_ = true;
    exception(8, pc_, 4);
}
void Cpu::illegal(uint16_t) { exception(4, pc_, 4); }

void Cpu::interrupt(int level) {
    setFaultPc(pc_);
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    imask_ = level;
    idle(6);
    a_[7] -= 6;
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
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pc_ >> 16);
    uint32_t v = read<4>(vec * 4);
    jumpVector(v);
}

// Group 0 (bus error, address error). Abort the instruction with longjmp
void Cpu::group0(int vector, uint32_t addr, bool write, int fc) {
    if (inGroup0_) {
        // Another one during exception processing is a double fault: the CPU halts
        halted_ = true;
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
    idle(8);
    a_[7] -= 14;
    this->write<2>(a_[7] + 12, pushPc & 0xffff);
    this->write<2>(a_[7] + 8, old);
    this->write<2>(a_[7] + 10, pushPc >> 16);
    this->write<2>(a_[7] + 6, curOp_);
    this->write<2>(a_[7] + 4, addr & 0xffff);
    this->write<2>(a_[7] + 0, status);
    this->write<2>(a_[7] + 2, addr >> 16);
    uint32_t v = read<4>(vector * 4);
    jumpVector(v);
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

void Cpu::addressError(uint32_t addr, bool write, bool prog) {
    cycles_ += 4; // a bus cycle to an odd address takes 4 cycles too, without asserting AS
    group0(3, addr, write, prog ? fcProg() : fcData());
}

void Cpu::busError(uint32_t addr, bool write, int fc) {
    if (inIack_) YAC68K_LONGJMP(iackAbort_, 1);
    group0(2, addr, write, fc);
}

// ---------------------------------------------------------------- execution

void Cpu::reset() {
    halted_ = stopped_ = false;
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    tflag_ = false;
    setSupervisor(true);
    imask_ = 7;
    if (YAC68K_SETJMP(abort_)) {
        inGroup0_ = false;
        halted_ = true;
        return;
    }
    // A bus or address error during reset halts without stacking (as a double fault)
    inGroup0_ = true;
    idle(16);
    uint32_t hi = readWordRaw(0, FC_SUPER_PROG);
    uint32_t sp = (hi << 16) | readWordRaw(2, FC_SUPER_PROG);
    hi = readWordRaw(4, FC_SUPER_PROG);
    uint32_t pc = (hi << 16) | readWordRaw(6, FC_SUPER_PROG);
    a_[7] = sp;
    jump(pc, 0);
    inGroup0_ = false;
    faultPcSet_ = false; // drop the value jump() set (the saved state must not depend on the PC before the reset)
}

// Execute one instruction (or one round of exception processing). The caller has done the setjmp
inline void Cpu::execOne() {
    if (halted_) {
        cycles_ += 4;
        return;
    }
    // Interrupts: level 7 is taken on the edge (NMI)
    if (ipl_ != lastIpl_) {
        if (ipl_ == 7) nmiPending_ = true;
        lastIpl_ = ipl_;
    }
    if (ipl_ > imask_ || nmiPending_) {
        if (ipl_ == 7) nmiPending_ = false;
        if (ipl_ > imask_ || ipl_ == 7) {
            stopped_ = false;
            interrupt(ipl_);
            return;
        }
    }
    if (stopped_) {
        idle(4);
        return;
    }
    bool trace = tflag_;
    uint16_t op = ird_;
    curOp_ = op;
    noTrace_ = false;
    faultPcSet_ = false;
    handlers_[index_[op]](this, op);
    if (trace && !noTrace_) exception(9, pc_, 4); // the trace exception takes 34 cycles
}

int Cpu::step() {
    uint64_t start = cycles_;
    if (YAC68K_SETJMP(abort_)) {
        inGroup0_ = false;
        return (int)(cycles_ - start);
    }
    execOne();
    return (int)(cycles_ - start);
}

int64_t Cpu::run(int64_t cycles) {
    if (cycles <= 0) return 0;
    const uint64_t start = cycles_;
    const uint64_t n = (uint64_t)cycles;
    // When a group 0 exception aborts an instruction, execution comes back here and continues
    if (YAC68K_SETJMP(abort_)) inGroup0_ = false;
    // If the last instruction's overrun past the end (less than RUN_SLACK, with addCycles()) cannot wrap the counter,
    // the fast loop compares with the end value. If it can wrap, the elapsed cycles are compared
    if (start <= ~(uint64_t)0 - RUN_SLACK - n)
        runUntil(start + n);
    else
        runElapsed(start, n);
    return (int64_t)(cycles_ - start);
}

// The instruction loop of run(). Kept apart from the setjmp: in the same function, `this` and other values cannot stay
// in registers and are read from memory each time
YAC68K_NOINLINE void Cpu::runUntil(uint64_t end) {
    while (cycles_ < end) execOne();
}

// The loop for when the counter can wrap: compares the elapsed cycles
YAC68K_NOINLINE void Cpu::runElapsed(uint64_t start, uint64_t n) {
    while (cycles_ - start < n) execOne();
}

// ---------------------------------------------------------------- effective addresses

uint32_t Cpu::indexValue(uint16_t ext) {
    int r = (ext >> 12) & 7;
    uint32_t x = (ext & 0x8000) ? a_[r] : d_[r];
    if (!(ext & 0x0800)) x = (uint32_t)(int32_t)(int16_t)x;
    return x + (uint32_t)(int32_t)(int8_t)(ext & 0xff);
}

// pdIdle: idle cycles of -(An). idxIdle: idle cycles after the extension word of the indexed modes (LEA / PEA only)
// Only the modes and registers that the decode table allows for each instruction come here. Modes 0, 1 and immediate
// are handled by the caller
template <int S> uint32_t Cpu::ea(int mode, int reg, int pdIdle, int idxIdle) {
    switch (mode) {
    case 2:
        return a_[reg];
    case 3: {
        uint32_t a = a_[reg];
        // Long (An)+ with an odd address: An is not advanced, and the read that follows gives an address error with An
        // unchanged
        if (S == 4 && (a & 1)) return a;
        a_[reg] += (S == 1 && reg == 7) ? 2 : S;
        return a;
    }
    case 4:
        idle(pdIdle);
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
        uint32_t a = base + indexValue(readExt());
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
            uint32_t a = base + indexValue(readExt());
            setFaultPc(pc_);
            idle(idxIdle);
            return a;
        }
        }
    }
}

// JMP/JSR: the first extension word is taken from IRC without the refill read ((xxx).L fetches its second word)
uint32_t Cpu::eaControlJump(int mode, int reg) {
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

template <int S> uint32_t Cpu::readImm() {
    if (S == 1) return readExt() & 0xff;
    if (S == 2) return readExt();
    return readExtLong();
}

template <int S> uint32_t Cpu::readOperand(int mode, int reg, uint32_t& addr) {
    if (mode == 0) return d_[reg] & Mask<S>::v;
    if (mode == 1) return a_[reg] & Mask<S>::v;
    if (mode == 7 && reg == 4) return readImm<S>();
    addr = ea<S>(mode, reg);
    return read<S>(addr, mode == 7 && (reg == 2 || reg == 3));
}

template <int S> void Cpu::writeOperand(int mode, int reg, uint32_t addr, uint32_t v) {
    if (mode == 0)
        setD<S>(reg, v);
    else if (mode == 1)
        a_[reg] = v;
    else
        write<S>(addr, v);
}

template <int S> void Cpu::setD(int r, uint32_t v) {
    d_[r] = (d_[r] & ~Mask<S>::v) | (v & Mask<S>::v);
}

// Whether condition cc holds. For each cc, a 16-bit table of which of the 16 NZVC combinations satisfy it
bool Cpu::cond(int cc) const {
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

template <int S> void Cpu::setNZ(uint32_t v) {
    flagN_ = (v & Msb<S>::v) ? 1 : 0;
    flagZ_ = (v & Mask<S>::v) ? 0 : 1;
}

// ---------------------------------------------------------------- arithmetic

template <int S> uint32_t Cpu::add(uint32_t s, uint32_t d, uint32_t x, bool addx) {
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

template <int S> uint32_t Cpu::sub(uint32_t s, uint32_t d, uint32_t x, bool subx) {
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

template <int S> void Cpu::cmp(uint32_t s, uint32_t d) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint32_t r = (d - s) & m;
    flagC_ = (s > d) ? 1 : 0;
    flagV_ = ((s ^ d) & (r ^ d) & Msb<S>::v) ? 1 : 0;
    setNZ<S>(r);
}

template <int S> uint32_t Cpu::logic(uint32_t v) {
    setNZ<S>(v);
    flagV_ = flagC_ = 0;
    return v & Mask<S>::v;
}

// The core of ABCD / SBCD / NBCD. s is the source, d the destination.
// The rules come from each instruction's page of the PRM (X = C, Z cleared if the result is nonzero, N and V undefined)
// and from 68000 test data for register direct. They match the register-direct cases of SingleStepTests/m68000.
// The undefined N is bit 7 of the result; V is determined by the direction in which the decimal correction changed
// bit 7.
uint8_t Cpu::abcd(uint8_t s, uint8_t d) {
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

uint8_t Cpu::sbcd(uint8_t s, uint8_t d) {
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

} // namespace m68k

#include "m68k_ops.inc"
#include "m68k_decode.inc"
