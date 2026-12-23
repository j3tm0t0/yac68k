// yac68k: MC68000 CPU core
//
// The core builds both on hosted systems and on bare metal without a libc, so it does not use C++ exceptions,
// RTTI, iostream or heap allocation. An address or bus error in the middle of an instruction aborts the
// instruction with setjmp/longjmp.
#pragma once

#include <stdint.h>

#ifdef YAC68K_SETJMP_HEADER
// Without a libc: name a header that declares jmp_buf, setjmp and longjmp (e.g. -DYAC68K_SETJMP_HEADER='"my_setjmp.h"')
#include YAC68K_SETJMP_HEADER
#else
#include <setjmp.h>
#endif

// The setjmp/longjmp pair the core uses. To use other functions, define both YAC68K_SETJMP(buf) and
// YAC68K_LONGJMP(buf, value) before including this header. With YAC68K_SETJMP_HEADER, setjmp/longjmp from that
// header are used. Otherwise _setjmp/_longjmp on Unix systems (POSIX setjmp may save the signal mask with a
// system call), and setjmp/longjmp elsewhere.
// jmp_buf is a member of Cpu, so the library and every file that includes this header must see the same definitions.
#if defined(YAC68K_SETJMP) && defined(YAC68K_LONGJMP)
#elif defined(YAC68K_SETJMP) || defined(YAC68K_LONGJMP)
#error "define both YAC68K_SETJMP and YAC68K_LONGJMP"
#elif defined(YAC68K_SETJMP_HEADER)
#define YAC68K_SETJMP(b) setjmp(b)
#define YAC68K_LONGJMP(b, v) longjmp(b, v)
#elif defined(__APPLE__) || defined(__unix__)
#define YAC68K_SETJMP(b) _setjmp(b)
#define YAC68K_LONGJMP(b, v) _longjmp(b, v)
#else
#define YAC68K_SETJMP(b) setjmp(b)
#define YAC68K_LONGJMP(b, v) longjmp(b, v)
#endif

namespace m68k {

// Function codes (FC2..FC0)
enum : int {
    FC_USER_DATA = 1,
    FC_USER_PROG = 2,
    FC_SUPER_DATA = 5,
    FC_SUPER_PROG = 6,
    FC_IACK = 7,
};

// The bus as the CPU sees it. Addresses are masked to 24 bits.
// The CPU adds 4 cycles per access. To add wait states, call Cpu::addCycles(). To signal a bus error, call
// Cpu::busError() (it does not return).
// Notes:
// - Call busError() only inside a bus access made from Cpu::step() / run() / reset()
//   (calling it from outside, e.g. from a debugger reading memory, longjmps into a function that has returned)
// - busError() leaves the Bus function with longjmp. Do not call it while holding locks or local variables
//   with destructors
// - Do not call step() / run() / reset() from a Bus callback while the CPU is running
class Bus {
public:
    virtual ~Bus() {}
    virtual uint8_t read8(uint32_t addr, int fc) = 0;
    virtual uint16_t read16(uint32_t addr, int fc) = 0;
    virtual void write8(uint32_t addr, uint8_t value, int fc) = 0;
    virtual void write16(uint32_t addr, uint16_t value, int fc) = 0;
    // The read-modify-write cycle of TAS. By default read8 then write8.
    virtual uint8_t tasRead(uint32_t addr, int fc) { return read8(addr, fc); }
    virtual void tasWrite(uint32_t addr, uint8_t value, int fc) { write8(addr, value, fc); }
    // Interrupt acknowledge. Return the vector number (0..255), -1 for an autovector or -2 for a spurious
    // interrupt (vector 24). Calling Cpu::busError() here also gives a spurious interrupt.
    virtual int interruptAck(int level) { (void)level; return -1; }
    // The RESET instruction asserted the RESET line
    virtual void resetDevices() {}
};

struct Registers {
    uint32_t d[8];
    uint32_t a[7];
    uint32_t usp, ssp;
    uint16_t sr;
    uint32_t pc;          // address of the next instruction
    uint16_t prefetch[2]; // [0] = IRD (the word at pc), [1] = IRC (the word at pc + 2)
};

// The whole CPU state (Cpu::saveState() / loadState()): the registers and the internal state needed to continue
// exactly. Use it outside step() / run() / reset(). The fast page tables and the Bus are not included.
// The byte layout in a file is up to the user (writing the struct as raw memory depends on the compiler).
struct CpuState {
    static constexpr uint32_t VERSION = 2; // changes when fields are added or their meaning changes
    uint32_t version;                  // saveState() writes VERSION; loadState() rejects other values
    uint32_t d[8];
    uint32_t a[8];       // a[7] is the active SP (SSP if sflag, else USP)
    uint32_t inactiveSp; // USP if sflag, else SSP
    uint32_t pc;
    uint16_t ird, irc;
    uint32_t flagX, flagN, flagZ, flagV, flagC; // 0 or 1 (flagZ = 1 means zero)
    bool sflag, tflag;
    int imask; // 0..7
    uint64_t cycles;
    int ipl, lastIpl; // 0..7
    bool nmiPending;
    bool halted, stopped;
    bool inGroup0; // always false outside step() / run() / reset(); loadState() ignores it
    // PC that a bus or address error would stack, as set by the last instruction or exception processing; cleared
    // when the next instruction starts and by reset() / setRegisters(). 0xffffffff = none set (the default rule)
    uint32_t faultPc;
    bool faultNotInstr;
    bool noTrace;
    bool inIack; // always false outside step() / run() / reset(); loadState() ignores it
    uint16_t curOp;
};

class Cpu {
public:
    // Save and restore the state. loadState() returns false and changes nothing if the version or a value is out
    // of range (flags other than 0 / 1, imask / ipl / lastIpl outside 0..7).
    void saveState(CpuState& s) const;
    bool loadState(const CpuState& s);
    explicit Cpu(Bus* bus);

    // Power-on / reset: read SSP and PC from vectors 0 and 1
    void reset();
    // Execute one instruction (or one exception) and return the cycles used (correct while that is below 2^31)
    int step();
    // Run until at least `cycles` cycles have passed and return the cycles used (usually a little more than asked).
    // Returns 0 without running for cycles <= 0. The cycle counter may wrap around.
    int64_t run(int64_t cycles);

    // Interrupt request level (0..7). Set it whenever it changes.
    // The rising edge to level 7 (NMI) is sampled only between instructions; going 7 -> 0 within one instruction
    // loses it.
    void setIPL(int level) { ipl_ = level & 7; }

    void getRegisters(Registers& r) const;
    void setRegisters(const Registers& r);

    uint64_t cycles() const { return cycles_; }
    // Add wait states (n >= 0). run() stops correctly as long as one instruction, with its exception processing and
    // all waits, takes less than 2^62 cycles.
    void addCycles(int n) { cycles_ += n; }
    // Replace the cycle counter (e.g. to convert to the host's time base when the CPU clock changes)
    void setCycles(uint64_t c) { cycles_ = c; }
    bool halted() const { return halted_; }
    bool stopped() const { return stopped_; }
    // Stopped by STOP and the current interrupt request does not wake it (the next step() only waits 4 cycles).
    // Same condition as interrupt acceptance: a level above the mask, or a rising edge to level 7 (NMI), wakes it.
    bool waitingInStop() const {
        return stopped_ && !halted_ && !(ipl_ > imask_ || (ipl_ == 7 && (nmiPending_ || lastIpl_ != 7)));
    }

    [[noreturn]] void busError(uint32_t addr, bool write, int fc);

    // Fast memory pages. The 24-bit space is split into 64 KB pages. For a page that points to host memory (the
    // byte at the page's first address; big-endian like the 68000), the CPU reads and writes it directly without
    // calling the Bus. nullptr pages (the default) go through the Bus.
    // Use it only for memory without side effects that never gives a bus error (RAM, ROM reads).
    // TAS never uses the pages and always calls the Bus.
    // supervisor: separate tables for supervisor (FC 5, 6) and user (FC 1, 2) accesses.
    // The tables may be changed inside a Bus callback (in the middle of an instruction).
    static constexpr int FAST_PAGES = 256;
    void setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write);
    void clearFastPages();

    // Everything below is internal (used by the instruction handlers) and may change between 0.x versions.
    uint32_t d_[8];
    uint32_t a_[8];       // a_[7] is the active SP
    uint32_t inactiveSp_; // USP if S = 1, else SSP
    uint32_t pc_;
    uint16_t ird_, irc_;
    // SR, split into fields
    uint32_t flagX_, flagN_, flagZ_, flagV_, flagC_; // 0 or 1 (flagZ_ = 1 means zero)
    bool sflag_, tflag_;
    int imask_;

    // Instruction handler. Cheaper to call than a pointer to member function, and the table is half the size
    using Handler = void (*)(Cpu*, uint16_t);
    template <void (Cpu::*M)(uint16_t)> static void thunk(Cpu* c, uint16_t op) { (c->*M)(op); }

public: // internal
    Bus* bus_;
    uint64_t cycles_ = 0;
    int ipl_ = 0;
    int lastIpl_ = 0;
    bool nmiPending_ = false;
    bool halted_ = false;
    bool stopped_ = false;
    bool inGroup0_ = false;
    static constexpr uint32_t NO_FAULT_PC = 0xffffffff;
    uint32_t faultPc_ = 0;     // PC pushed by a group 0 exception if faultPcSet_ (else pc_ + 2)
    bool faultPcSet_ = false;  // reset per instruction
    void setFaultPc(uint32_t pc) {
        faultPc_ = pc;
        faultPcSet_ = true;
    }
    bool faultNotInstr_ = false;
    bool noTrace_ = false;
    bool inIack_ = false; // in interrupt acknowledge (a bus error here gives a spurious interrupt)
    jmp_buf iackAbort_;
    uint16_t curOp_ = 0;        // opcode being executed (pushed in a group 0 exception frame)
    bool traceAtStart_ = false; // not used by the core
    jmp_buf abort_;

    // Opcode table: a 16-bit index per opcode into the distinct handlers (128 KB and a small array, instead of 65536
    // pointers). The 68000 has fewer than 200 distinct handlers; MAX_HANDLERS leaves room for later models.
    static constexpr int MAX_HANDLERS = 512;
    static uint16_t index_[65536];
    static Handler handlers_[MAX_HANDLERS];
    static int handlerCount_;
    static bool tableReady_;
    static void buildTable();
    static Handler decode(uint16_t op);
    void execOne();
    void runUntil(uint64_t end);
    void runElapsed(uint64_t start, uint64_t n);
    // Bound on how far one instruction (with its exception processing and addCycles() calls) can run past the end
    // of run(). Below 2^64 - RUN_SLACK the end is compared directly; closer to the wrap, the elapsed cycles are.
    static constexpr uint64_t RUN_SLACK = (uint64_t)1 << 62;

    // ---- SR ----
public: // internal (use getRegisters() / setRegisters())
    uint16_t getSR() const;
    void setSR(uint16_t sr);
    void setCCR(uint8_t ccr);
public: // internal
    void setSupervisor(bool s);
    int fcData() const { return sflag_ ? FC_SUPER_DATA : FC_USER_DATA; }
    int fcProg() const { return sflag_ ? FC_SUPER_PROG : FC_USER_PROG; }

    // ---- bus access ----
    void idle(int n) { cycles_ += n; }
    const uint8_t* fastRead_[2][FAST_PAGES]; // [0] user, [1] supervisor
    uint8_t* fastWrite_[2][FAST_PAGES];
    uint16_t readWordRaw(uint32_t addr, int fc);
    void writeWordRaw(uint32_t addr, uint16_t v, int fc);
    uint8_t readByteRaw(uint32_t addr, int fc);
    void writeByteRaw(uint32_t addr, uint8_t v, int fc);
    template <int S> uint32_t read(uint32_t addr, bool prog = false);
    template <int S> void write(uint32_t addr, uint32_t v);
    template <int S> void writeLongLowFirst(uint32_t addr, uint32_t v);
    template <int S> void writeBack(uint32_t addr, uint32_t v);
    uint16_t fetch(uint32_t addr);
    uint16_t readExt();
    uint32_t readExtLong();
    void prefetch();
    void refetch();
    void jump(uint32_t addr, int gap = 0);
    void jumpVector(uint32_t addr);
    void push32(uint32_t v);
    uint32_t pop32();
    uint32_t readPredecLong(int reg);

    // ---- exceptions ----
    void exception(int vector, uint32_t pushPc, int idleBefore);
    [[noreturn]] void addressError(uint32_t addr, bool write, bool prog);
    [[noreturn]] void group0(int vector, uint32_t addr, bool write, int fc);
    void interrupt(int level);
    void privilegeViolation();
    void illegal(uint16_t op);

    // ---- effective addresses ----
    uint32_t indexValue(uint16_t ext);
    template <int S> uint32_t ea(int mode, int reg, int pdIdle = 2, int idxIdle = 0);
    uint32_t eaControlJump(int mode, int reg);
    template <int S> uint32_t readOperand(int mode, int reg, uint32_t& addr);
    template <int S> void writeOperand(int mode, int reg, uint32_t addr, uint32_t v);
    template <int S> uint32_t readImm();
    template <int S> void setD(int r, uint32_t v);
    bool cond(int cc) const;
    template <int S> void setNZ(uint32_t v);

    // ---- arithmetic ----
    template <int S> uint32_t add(uint32_t s, uint32_t d, uint32_t x, bool addx);
    template <int S> uint32_t sub(uint32_t s, uint32_t d, uint32_t x, bool subx);
    template <int S> void cmp(uint32_t s, uint32_t d);
    template <int S> uint32_t logic(uint32_t v);

    // ---- instructions ----
    template <int S, int OP> void opArithEaDn(uint16_t op);
    template <int S, int OP> void opArithDnEa(uint16_t op);
    template <int S, bool SUB> void opAddxSubx(uint16_t op);
    template <int S, bool SUB> void opAdda(uint16_t op);
    template <int S> void opCmpa(uint16_t op);
    template <int S> void opCmpm(uint16_t op);
    template <int S, int OP> void opImm(uint16_t op);
    template <int OP> void opImmSr(uint16_t op);
    template <int S> void opAddq(uint16_t op);
    template <int S> void opSubq(uint16_t op);
    template <int S> void opMove(uint16_t op);
    [[noreturn]] void moveLongWriteFault(uint32_t addr, uint32_t v, int smode, int sreg, int dmode, bool absLongMem);
    template <int S> void opMovea(uint16_t op);
    void opMoveq(uint16_t op);
    template <int S, int OP> void opUnary(uint16_t op);
    template <int S> void opTst(uint16_t op);
    void opTas(uint16_t op);
    void opScc(uint16_t op);
    void opDbcc(uint16_t op);
    void opBcc(uint16_t op);
    void opLea(uint16_t op);
    void opPea(uint16_t op);
    void opJmp(uint16_t op);
    void opJsr(uint16_t op);
    void opRts(uint16_t op);
    void opRtr(uint16_t op);
    void opRte(uint16_t op);
    void opTrap(uint16_t op);
    void opTrapv(uint16_t op);
    void opLink(uint16_t op);
    void opUnlk(uint16_t op);
    void opMoveUsp(uint16_t op);
    void opNop(uint16_t op);
    void opReset(uint16_t op);
    void opStop(uint16_t op);
    void opIllegal(uint16_t op);
    void opLineA(uint16_t op);
    void opLineF(uint16_t op);
    void opSwap(uint16_t op);
    template <int S> void opExt(uint16_t op);
    void opExg(uint16_t op);
    void opMoveFromSr(uint16_t op);
    void opMoveToCcr(uint16_t op);
    void opMoveToSr(uint16_t op);
    template <int S> void opMovemToMem(uint16_t op);
    template <int S> void opMovemToReg(uint16_t op);
    template <int S> void opMovep(uint16_t op);
    template <int OP> void opBitDyn(uint16_t op);
    template <int OP> void opBitImm(uint16_t op);
    template <int S, int TYPE, bool LEFT> void opShiftReg(uint16_t op);
    template <int TYPE, bool LEFT> void opShiftMem(uint16_t op);
    template <int S, int TYPE, bool LEFT> uint32_t shift(uint32_t v, int count);
    template <bool SIGNED> void opMul(uint16_t op);
    template <bool SIGNED> void opDiv(uint16_t op);
    void opChk(uint16_t op);
    template <bool SUB> void opBcd(uint16_t op);
    void opNbcd(uint16_t op);
    uint8_t abcd(uint8_t s, uint8_t d);
    uint8_t sbcd(uint8_t s, uint8_t d);
};

} // namespace m68k
