// yac68k internal: the instruction code of one CPU model, as a class template over the model
#pragma once

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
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
namespace detail {

namespace mmu060 { // the bits of the fault status long word that a translation gives (UM60 8-22 to 8-24)
static constexpr uint32_t PTA = 0x1000, PTB = 0x800, IL = 0x400, PF = 0x200, SP = 0x100, WP = 0x80, TWE = 0x40, TTR = 8;
} // namespace mmu060

struct Given060; // src/m68060_timing.inc

// What an opcode of the 68060 says about its instruction's time and resources (Core::fact060()), as masks of registers
// (bit 0-7 Dn, 8-15 An; see Res060 in src/m68060_timing.inc)
struct Fact060 {
    // flags: it may go to the secondary pipeline (but for its registers); it may have one beside it; it has an operand
    // in memory; exec is an An loaded from memory; it is a Bcc, which may have one beside it if it falls through
    enum : uint8_t { SECOND = 1, FIRST = 2, MEMORY = 4, LOADED = 8, BCC = 16 };
    // varies: what decides besides the opcode. BRANCH: about the time whether it branched; TIME: about the time what
    // it did; EXTENSION: about all its first extension word
    enum : uint8_t { BRANCH = 1, TIME = 2, EXTENSION = 4 };
    uint16_t ab, exec;  // used in the integer unit; changed there
    uint16_t quick;     // changed registers that an address can use without a stall
    uint8_t base, addr; // the An used for addresses, and changed by them
    uint16_t clocks;    // the time of its row; BRANCH, TIME: the number of the row
    uint8_t row;        // Row060::flags
    uint8_t flags, varies;
    uint8_t moveL, opL, moveDx; // as in Res060
};
static_assert(sizeof(Fact060) == 16, "no padding");

// The object with the units of the 68040 or the 68060. Not std::conditional: bare metal builds have no <type_traits>
template <int MODEL> struct UnitOf {
    typedef M68040Unit type;
};
template <> struct UnitOf<6> {
    typedef M68060Unit type;
};

// MODEL: 0 for the MC68000, 1 for the MC68010, 2 for the MC68020 and MC68EC020, 3 for the MC68030, 4 for the MC68040,
// MC68LC040 and MC68EC040, 6 for the MC68060. Core<MODEL> adds no data members to CpuCore, so that Cpu can hold any
// model's core in the same storage. MODEL >= 1 is code for the 68010 and later; where the 68020 differs from the
// 68010, the code tests MODEL == 1 or MODEL >= 2.
template <int MODEL> class Core : public CpuCore {
public:
    explicit Core(Bus* bus) : CpuCore(bus) {}
    explicit Core(const CpuCore& state) : CpuCore(state) {} // another model's state (Cpu::setModel())

    // Address of exception vector v: from address 0 on the 68000, from VBR on the 68010 and later
    uint32_t vectorAddress(int v) const { return (MODEL >= 1 ? vbr_ : 0) + (uint32_t)v * 4; }
    // The handler's address, for the 68020 and later. 68040, 68060: a miss makes no line in the data cache (UM40 4-7)
    uint32_t readVector(int v) {
        if (MODEL >= 4 && slow040_) return readTranslated040(vectorAddress(v), 4, fcData(), true, false);
        return read<4>(vectorAddress(v));
    }
    // 68010 and later: the format / vector offset word of an exception stack frame (format in bits 15-12, then the
    // vector offset, 4 * vector)
    static uint16_t formatWord(int format, int v) { return (uint16_t)((format << 12) | (((uint32_t)v * 4) & 0x0fff)); }

    // SR: T0 and M exist on the 68020 and later only (CpuCore::getSR() / setSR() decide at run time, for the state
    // functions). The 68060 has no T0, and stores M without a second stack (UM60 3-4, 11-1)
    uint16_t getSR() const { return MODEL >= 2 ? CpuCore::getSR() : getSR68000(); }
    void setSR(uint16_t sr) {
        if (MODEL == 6) {
            mflag_ = (sr & 0x1000) != 0;
        } else if (MODEL >= 2) {
            saveSys(); // before T0 and M change (setSR68000() saves too late for them)
            setSR68020(sr);
        }
        setSR68000(sr);
    }
    void setMaster(bool m) {
        if (MODEL == 6)
            mflag_ = m;
        else
            CpuCore::setMaster(m);
    }

    // Address bits on the bus: 24 on the 68000 and 68010 (a constant), 32 on the 68020, 24 on the 68EC020
    uint32_t busMask() const { return MODEL >= 2 ? addrMask_ : 0xffffff; }

    // Instruction handler. Cheaper to call than a pointer to member function, and the table is half the size
    using Handler = void (*)(Core*, uint16_t);
    template <void (Core::*M)(uint16_t)> static void thunk(Core* c, uint16_t op) { (c->*M)(op); }

    // Opcode table: a 16-bit index per opcode into the distinct handlers (128 KB and a small array, instead of 65536
    // pointers). The 68000 has fewer than 200 distinct handlers; MAX_HANDLERS leaves room for later models.
    static constexpr int MAX_HANDLERS = 512;
    static uint16_t index_[65536];
    static Handler handlers_[MAX_HANDLERS];
    static int handlerCount_;
    // 68020: the row of the timing tables of each handler (src/m68020_timing.inc). Opcodes with the same handler and
    // different rows have separate entries in handlers_
    static uint16_t timeRows_[MODEL >= 2 ? MAX_HANDLERS : 1];
    // 68020: what the end of an instruction needs of an entry without looking at the row (quickTime020()): the time of
    // its row, and in bits 63-56 which effective address table it adds, or how its time is found
    static uint64_t timeEntry_[MODEL >= 2 && MODEL != 6 ? MAX_HANDLERS : 1];
    // 68060: for each opcode the number of its record, each distinct record once (src/m68060_timing.inc): with 16
    // bytes for each opcode it would take 1 MB, for a gain of 1 to 2%
    static constexpr int MAX_FACTS060 = MODEL == 6 ? 4352 : 1;
    static uint16_t factIndex060_[MODEL == 6 ? 65536 : 1];
    static Fact060 facts060_[MAX_FACTS060];
    static int factCount060_;
    static void buildTable(); // once, before the first Core of this model (Cpu::Cpu())
    static Handler decode(uint16_t op);
    YAC68K_ALWAYS_INLINE bool execOne();
    enum { ATTEND_EXECUTE, ATTEND_DONE, ATTEND_END_RUN, ATTEND_IDLE };
    YAC68K_NOINLINE int attend(); // the slow path of execOne(), kept out of the instruction loop
#ifdef YAC68K_CHECK_ATTENTION
    static void attentionMismatch();
#endif
    struct Blocks; // src/m68060_blocks.inc
    void runBlocks(uint64_t end);
    struct Blocks030; // src/m68030_blocks.inc
    YAC68K_NOINLINE void runBlocks030(uint64_t end);
    YAC68K_NOINLINE bool runsOn(int64_t left);
    YAC68K_NOINLINE void runUntil(uint64_t end);
    YAC68K_NOINLINE void runElapsed(uint64_t start, uint64_t n);
    // Bound on how far one instruction (with its exception processing and addCycles() calls) can run past the end
    // of run(). Below 2^64 - RUN_SLACK the end is compared directly; closer to the wrap, the elapsed cycles are.
    static constexpr uint64_t RUN_SLACK = (uint64_t)1 << 62;

    void reset();
    // step() is Cpu::step() (src/m68k.cpp): the setjmp has to be in the function that the caller calls, which
    // cannot be inlined
    int64_t run(int64_t cycles);
    [[noreturn]] void busError(uint32_t addr, bool write, int fc);

    // ---- bus access ----
    YAC68K_HOT uint16_t readWordRaw(uint32_t addr, int fc);
    YAC68K_HOT void writeWordRaw(uint32_t addr, uint16_t v, int fc);
    YAC68K_HOT uint32_t readLongRaw(uint32_t addr, int fc);
    YAC68K_HOT void writeLongRaw(uint32_t addr, uint32_t v, int fc);
    YAC68K_HOT uint8_t readByteRaw(uint32_t addr, int fc);
    YAC68K_HOT void writeByteRaw(uint32_t addr, uint8_t v, int fc);
    template <int S> YAC68K_HOT uint32_t read(uint32_t addr, bool prog = false);
    template <int S> YAC68K_HOT void write(uint32_t addr, uint32_t v);
    template <int S> void writeLongLowFirst(uint32_t addr, uint32_t v);
    template <int S> YAC68K_HOT void writeBack(uint32_t addr, uint32_t v);
    YAC68K_HOT uint16_t fetch(uint32_t addr);
    uint16_t fetch020(uint32_t addr);
    YAC68K_NOINLINE uint16_t fetchMiss020(uint32_t addr, uint32_t key);
    YAC68K_NOINLINE uint16_t fetchUncached020(uint32_t addr, uint32_t key);
    YAC68K_NOINLINE uint16_t fetchFill020(uint32_t addr, uint32_t key);
    YAC68K_NOINLINE uint16_t fetchHooked020(uint32_t addr, uint32_t key);
    YAC68K_HOT uint16_t hold020(uint32_t addr, uint32_t key, uint32_t v);
    YAC68K_HOT uint32_t fetchLong020(uint32_t addr, int fc);
    YAC68K_HOT uint32_t busFetch020(uint32_t addr, int fc);
    YAC68K_NOINLINE uint32_t fetchLong030(uint32_t addr, int fc);
    // The 68030's data cache (src/m68030_cache.inc)
    bool dataCacheOn() const { return (cacr_ & CACR_ED) && !cacheDisabled_; }
    YAC68K_NOINLINE uint32_t dcRead(uint32_t addr, int size, int fc, bool fast);
    uint32_t dcReadPart(uint32_t la, int n, int fc, bool fast, bool more, bool& kept, uint32_t& held, bool& noCbreq);
    static bool burstLine(const DirectCache<16, 4>& c, uint32_t addr, uint32_t tag);
    bool burst(DirectCache<16, 4>& c, uint32_t la, uint32_t pa, int fc, bool fast, uint32_t* held);
    void dcDone(int s, uint32_t la, int k, uint8_t done, uint32_t part);
    uint32_t chunkRead(uint32_t la, int off, int fc, bool fast, uint8_t& got);
    bool fillRest(uint32_t la, int fc, bool fast, uint8_t got);
    YAC68K_NOINLINE void dcWrite(uint32_t addr, int size, uint32_t v, int fc, bool fast);
    uint8_t dcTasRead(uint32_t la, uint32_t pa, int fc);
    void dcTas(uint32_t la, uint8_t v, int fc);
    uint32_t plainRead(uint32_t addr, int n, int fc, bool fast);
    void plainWrite(uint32_t addr, int n, uint32_t v, int fc, bool fast);
    // 68020 bus cycles (src/m68020_bus.inc)
    struct CycleClass {
        int width;           // 8, 16, 32, or 0: no class width
        const uint8_t* waits; // the class's 8 wait states (ExtHeader::classWaits), or nullptr without an extension block
        int inhibit;          // BusClass::cacheInhibit, 0 without an extension block
        int termination;      // BusClass::termination, 0 without an extension block
    };
    bool cachable(uint32_t pa, int fc, bool fast); // src/m68030_cache.inc
    uint8_t* cyclePage(uint32_t addr, int fc, bool write, CycleClass& c) const;
    YAC68K_HOT bool plainBus() const;
    uint8_t* hostCycle(uint32_t pa, int n, int fc, bool write, int& waits, unsigned& cache) const;
    template <int S, bool FAST> YAC68K_NOINLINE uint32_t dcReadOne(uint32_t addr, int fc); // src/m68030_cache.inc
    template <int S, bool FAST> YAC68K_NOINLINE void dcWriteOne(uint32_t addr, uint32_t v, int fc);
    template <int S> YAC68K_NOINLINE uint32_t dcReadPort(uint32_t addr, int fc);
    template <int S> YAC68K_NOINLINE void dcWritePort(uint32_t addr, uint32_t v, int fc);
    template <int S> void dcWriteEntry(uint32_t la, uint32_t v, int fc);
    static bool twoWords(const CycleClass& c, uint32_t a);
    template <bool FAST> bool secondWord(uint32_t a, int fc, bool write);
    template <bool FAST, bool XLATE> YAC68K_NOINLINE uint32_t readWords(uint32_t a, int fc, const uint8_t* waits);
    template <bool FAST, bool XLATE> YAC68K_NOINLINE void writeWords(uint32_t a, uint32_t v, int fc, const uint8_t* waits);
    template <int S, bool FAST, bool XLATE> YAC68K_NOINLINE uint32_t readLoop(uint32_t addr, int fc, int width);
    template <int S, bool FAST, bool XLATE>
    YAC68K_NOINLINE void writeLoop(uint32_t addr, uint32_t v, int fc, int width);
    int cycleBytes(uint32_t addr, int fc, bool fast, int width);
    void chargeCycle(const CycleClass& c, int n, bool write);
    void tasWaits(uint32_t addr, bool write);
    uint32_t busReadCycle(uint32_t addr, int n, int fc);
    void busWriteCycle(uint32_t addr, int n, uint32_t v, int fc);
    // FAST = false: never through a fast page (MOVES, whose space need not be the one of the page)
    // XLATE = false: a physical address, not translated by the 68030's MMU (its table searches)
    // DATA: a data access, which the 68030's data cache sees (not instruction fetches; XLATE = false: table searches)
    template <int S, bool FAST, bool XLATE, bool DATA> YAC68K_HOT uint32_t readCycles020(uint32_t addr, int fc);
    template <int S, bool FAST = true, bool XLATE = true, bool DATA = true> uint32_t readCycles(uint32_t addr, int fc);
    template <int S, bool FAST = true, bool XLATE = true, bool DATA = true>
    void writeCycles(uint32_t addr, uint32_t v, int fc);
    // A word or long access at an odd address is an address error on the 68000 and 68010, but not on the 68020
    // (UM 5-14). An odd instruction fetch is one on all models
    static bool oddFault(uint32_t addr) { return MODEL < 2 && (addr & 1); }
    YAC68K_HOT uint16_t readExt();
    uint32_t readExtLong();
    YAC68K_HOT void prefetch();
    void refetch();
    void jump(uint32_t addr, int gap = 0);
    // 68020 and later: every load of the PC other than the sequential advance calls this first: jump() (branches,
    // returns, exceptions) and JSR, which loads the PC itself to keep its order of accesses. It empties the holding
    // register (src/m68020_cache.inc) and marks the instruction for the T0 trace of a change of flow
    // (src/m68020_exc.inc); later models' needs belong here too
    void flowChanged() {
        if (MODEL >= 2) {
            holdKey_ = 0;
            flow_ = true;
        }
        if (MODEL == 4) t020_.carryNext = 1; // for the time of the next fetch (src/m68040_timing.inc)
        if (MODEL >= 4) forgetFetch040();
    }
    void jumpVector(uint32_t addr);
    void push32(uint32_t v);
    uint32_t pop32();
    uint32_t readPredecLong(int reg);

    // ---- 68020 timing (src/m68020_timing.inc) ----
    // Internal clocks. On the 68020 during a unit they are in the unit's time from the tables, so they add nothing
    void idle(int n) {
        if (MODEL >= 2 && t020_.counting) return;
        cycles_ += n;
    }
    void busCycle020(int waits, bool write); // one bus cycle: its time, or during a unit its count and wait states
    // A bus cycle that the Bus answers outside readCycles / writeCycles (TAS, CPU space, IACK): 4 clocks
    void plainCycle(bool write) {
        if (MODEL == 6) return; // the 68060's are in units (an interrupt, BKPT, LPSTOP): in their rows
        if (MODEL >= 2)
            busCycle020(0, write);
        else
            cycles_ += 4;
    }
    void noteIndexed020(uint16_t ext, bool pc);
    void beginTiming020();
    void beginInterrupt020();
    void beginTrace020();
    void finishTiming020();
    YAC68K_ALWAYS_INLINE void endInstr020();
    void chargeUnit020(uint64_t v);
    void endHalted020();
    void faultTiming020(int vector, bool frameB = false);
    int eaKind020(int f, int slot, bool immLong) const;
    uint64_t exceptionTime020(int vector, uint16_t op);
    uint64_t rowTime020(uint16_t op);
    bool quickTime020(uint16_t op, uint64_t& v);
    void chargeRow020(uint64_t v);
    void endUnit020(int64_t total);
    static void noteEntry020(int entry, uint16_t code);
    uint64_t specialTime020(uint16_t op, uint16_t code);
    static uint16_t classify020(uint16_t op);
    // The 68040's (src/m68040_timing.inc)
    static uint16_t classify040(uint16_t op);
    static void noteEntry040(int entry, uint16_t code);
    void noteIndexed040(uint16_t ext, bool pc);
    void busCycle040(int waits, bool write, int clocks, bool tail);
    void lineCycle040(const CycleClass& c, bool write, bool first);
    int column040(int f, int slot) const;
    uint32_t groupTime040(int g, int column) const;
    uint32_t rowTime040(uint16_t op, unsigned& flags, unsigned& fpClocks) const;
    YAC68K_ALWAYS_INLINE void charge040(uint32_t cell, unsigned flags, unsigned fpClocks);
    YAC68K_ALWAYS_INLINE void endInstr040();
    void finishTiming040();
    // The 68060's (src/m68060_timing.inc)
    static uint16_t classify060(uint16_t op);
    static Fact060 fact060(uint16_t op, int code, const Given060& g);
    static int eaWords060(int f, int immediate);
    static int words060(uint16_t op, uint16_t ext);
    static void noteFact060(uint16_t op, int code, bool instruction);
    static const Fact060& factOf060(uint16_t op);
    Given060 given060() const;
    void noteIndexed060(uint16_t ext);
    uint64_t now060() const;
    bool waitUntil060(uint64_t end, unsigned limit);
    void operand060();
    void readAgain060(int parts);
    void sync060(unsigned flags);
    void busWait060();
    void busBeside060(int clocks);
    void bufferWait060(int clocks);
    int stallUnit060(int stall);
    void busCycle060(int waits, bool write);
    void walk060(int unit);
    void misaligned060(uint32_t addr, int size, uint8_t mode, bool write);
    void beginUnit060();
    const Fact060& beginInstr060(uint16_t op);
    int exceptionTime060(int vector, uint16_t op);
    void fpOperand060(uint32_t addr, int len);
    void charge060(int clocks, unsigned flags, int rest = 0);
    YAC68K_ALWAYS_INLINE void endInstr060(const Fact060& f);
    void endBranch060(const Fact060& known);
    void endVaries060(const Fact060& known);
    struct Ended060 {
        int clocks, rest;     // of its row; those that an FP instruction goes on beside the next ones
        unsigned flags, uses; // Row060::flags; the registers used for addresses
    };
    void predict060(uint32_t pc, bool taken);
    YAC68K_ALWAYS_INLINE int decideBranch060(const Fact060& known, Ended060& e);
    YAC68K_ALWAYS_INLINE int decideVaries060(const Fact060& known, Ended060& e);
    int decide060(const Fact060& f, Ended060& e) { return f.varies == Fact060::BRANCH ? decideBranch060(f, e) : decideVaries060(f, e); }
    void finishTiming060();
    void endHalted060();
    void timedCycle060(const CycleClass& c, int n, bool write, uint8_t kind);
    int dispatch060(const Fact060& f, unsigned index, unsigned slow, int clocks, int allows = 0);
    // The 68030's (src/m68030_timing.inc). Parts030: the rows of a unit (see charge030()), op 0 for none
    struct Parts030 {
        uint64_t ea = 0, op = 0;
        unsigned how = 0;
    };
    static uint16_t classify030(uint16_t op);
    static void noteEntry030(int entry, uint16_t code);
    void noteIndexed030(uint16_t ext);
    void cycle030(const CycleClass& c, int n, bool write);
    void burstCycle030(const CycleClass& c);
    void busCycle030(int waits, bool write);
    void noteRead030(int waits);
    void hitRead030();
    void twoHits030(uint8_t hits);
    void walkTime030(int what);
    void walkAbort030();
    void begin030();
    void charge030(uint64_t pre, uint64_t ea, uint64_t op, unsigned how);
    YAC68K_HOT void chargeAlone030(uint64_t op);
    YAC68K_HOT int64_t prefetchTime030(int extra, int fetches) const;
    void chargeUnknown030();
    YAC68K_ALWAYS_INLINE void endInstr030();
    void finishTiming030();
    Parts030 exceptionTime030(int vector, uint16_t op);
    int eaKind030(int f, int slot, bool immLong) const;
    Parts030 moveParts030(int src, int dst) const;
    YAC68K_ALWAYS_INLINE bool quickTime030(uint16_t op, uint64_t& ea, uint64_t& v, unsigned& how);
    Parts030 withEa030(uint16_t op, uint16_t code, int row) const;
    Parts030 rowTime030(uint16_t op);
    // The start of step(), run() and reset(). A Bus callback may have left the last call for good, with longjmp() or a
    // C++ exception of the program (README, "Leaving a callback"). Then no access, exception processing or run again by
    // RTE is in progress any more, and above all the jmp_buf of a function that was left is not used again: iackAbort_
    // (inIack_, inWalk_, inFill_), snoopAbort_ (inSnoop_). step() of the 68000 has no enter(): execOne() does the same
    YAC68K_ALWAYS_INLINE void enter() {
        if (MODEL == 3) endCall(); // (first: it makes the state of an operand that was left in a block)
        inGroup0_ = inIack_ = false;
        if (MODEL >= 2) inWalk_ = inSnoop_ = false;
        if (MODEL == 3) inFill_ = false;
        if (MODEL == 1) clearRerun();
        if (MODEL >= 2 && t020_.counting) leftUnit(); // (no unit runs between two calls)
    }
    YAC68K_NOINLINE void leftUnit();
    // After a longjmp to abort_: the unit that a group 0 exception or reservedEa() ended
    // 68020: or an instruction to run again after a deferred fetch fault, a unit of its own (src/m68020_fault.inc)
    void aborted() {
        inGroup0_ = false;
        if (HAS_COP) { // a continuation of a coprocessor dialog (RTE of $B kind 7) that the exception has ended
            copSkip_ = 0;
            copResuming_ = copHandlerDid_ = copResend_ = false;
        }
        if (FAULT020 && prefetchRerun_) {
            rerunFetch020();
        } else if (MODEL >= 2) {
            if (FAULT020 && rerunDepth_) endRteUnit020(); // a longjmp out of the run again by RTE of $B (reservedEa())
            rerunDepth_ = 0;
            if (t020_.counting) finishTiming020();
        }
        // The fetch of a coprocessor's post-instruction exception handler failed and is marked (deferFetch020(): no
        // frame is written, so no double fault). A fault taken at once clears copTraceTake_ in fault020() before its
        // frame
        if (HAS_COP && copTraceTake_) {
            copTraceTake_ = false;
            beginTrace020();
            exception(9, pc_, 4);
            finishTiming020();
        }
        endStep020();
    }
    // 68020: the end of every step, the one place for it (execOne(), both ways out, and aborted() after a longjmp to
    // abort_): an odd target, or the next opcode whose fetch failed, takes its $A now (UM 6.1.3), as a unit of its
    // own. Not while a coprocessor instruction waits (pc_ is then inside it), nor when halted. pipeOdd_ is not in
    // CpuState: no step ends with it set
    void endStep020() {
        if (FAULT020 && pipeFault_ && !copState_ && !halted_) pipeBoundary020();
    }

    // ---- exceptions ----
    void exception(int vector, uint32_t pushPc, int idleBefore);
    [[noreturn]] void addressError(uint32_t addr, bool write, bool prog);
    [[noreturn]] void group0(int vector, uint32_t addr, bool write, int fc);
    [[noreturn]] void frame8(int vector, uint32_t addr, bool write, int fc, uint16_t sr);
    // 68010: continuation (docs/m68010.md). The gates come before each bus cycle: true if the cycle is not run
    // (replayed, or done by the handler), with a read's value in v. Otherwise addr may be the frame's fault address
    // (the two bytes as one number: a compiler can load them at once)
    bool replaying() const { return MODEL >= 1 && (replayLeft_ | faultMode_ << 8) != 0; }
    bool gateRead(uint32_t& addr, uint16_t& v, bool word);
    bool gateWrite(uint32_t& addr, bool word);
    uint32_t rerunAddress(bool word, bool write);
    enum : uint32_t { IS_CYCLE = 1, IS_READ = 0x100, IS_INSTR = 0x10000, IS_TRACE = 0x20000, IS_RESTART = 1u << 24,
                      IS_MOVEM = 1u << 25,
                      IS_FROM_STOP = 1u << 27, IS_NMI = 1u << 28,
                      IS_REFETCH = 1u << 29 }; // refetch(): the word in IRC is read again
    void noteRead(uint16_t v) {
        if (MODEL == 1) {
            const uint32_t st = istate_;
            readLog_[(st >> 8) & 63] = v;
            istate_ = st + (IS_CYCLE | IS_READ);
        }
    }
    // The bytes that an instruction pushes with -(A7) below SP at most (4 for each, whatever the size; MOVEM: its
    // transfers, the mask is the extension word). Also counts a few opcodes whose bits only look like it, such as Bcc
    // with displacement $27: their frame then goes a little lower, which RTE undoes. 68010 and 68020; pushes (the
    // 68020's frame): also MOVE to -(A7) and the pushes of PEA, JSR, BSR and LINK, which a run again by RTE makes from
    // the start SSP (on the 68010 they are made when its address error comes, and A7 is below them already)
    static uint32_t predecA7Bytes(uint16_t op, uint16_t ext, bool pushes) {
        if ((op & 0xffbf) == 0x48a7) { // MOVEM regs,-(A7)
            uint32_t n = 0;
            for (uint16_t m = ext; m; m &= (uint16_t)(m - 1)) n++;
            return n * ((op & 0x40) ? 4 : 2);
        }
        // The effective address field, and MOVE's destination
        uint32_t bytes = (op & 0x3f) == 0x27 ? 4 : 0;
        if (pushes && (op & 0xc000) == 0 && (op & 0x3000) != 0 && (op & 0x0fc0) == 0x0f00) bytes += 4;
        // PEA, JSR, BSR, LINK.W, LINK.L: the return address or An
        if (pushes && ((op & 0xffc0) == 0x4840 || (op & 0xffc0) == 0x4e80 || (op & 0xff00) == 0x6100 ||
                       (op & 0xfff0) == 0x4e50 || (op & 0xfff8) == 0x4808))
            bytes += 4;
        // ADDX, SUBX, ABCD, SBCD -(Ay),-(Ax)
        if ((op & 0xa000) == 0x8000 && (op & 0x0138) == 0x0108 && (op & 0xc0) != 0xc0) {
            if ((op & 7) == 7) bytes += 4;
            if ((op & 0x0e00) == 0x0e00) bytes += 4;
        }
        return bytes;
    }
    void noteWrite() {
        if (MODEL == 1) istate_ += IS_CYCLE;
    }
    int cycleNo() const { return (int)(istate_ & 0xff); }
    int readNo() const { return (int)((istate_ >> 8) & 0xff); }
    int inInstr() const { return (int)((istate_ >> 16) & 0xff); }
    void setInInstr(uint32_t v) { istate_ = (istate_ & ~0xff0000u) | v; }
    void beginInstruction();
    void rteLong(uint32_t sp);
    // 68010: no instruction is being continued (a halt or a reset in the middle of one)
    // 68010 loop mode (UM appendix A; loopable() is in CpuCore): the clocks of a pass, the instruction and the DBcc
    // together (Tables 9-3, 9-5, 9-7, 9-11, 9-13, 9-17); its end
    static int loopClocks(uint16_t op, int end); // end: 0 the loop goes on, 1 terminated by cc true, 2 count expired
    void endLoop() { loopActive_ = loopEnding_ = false; }
    // The rest of the pass's clocks (none after an RTE that took longer). Waits added with addCycles() have moved
    // loopStart_ on. A difference, so that the cycle counter may wrap
    void loopIdle(int end) {
        const int64_t left = (int64_t)(loopStart_ + (uint64_t)loopClocks(loopOp_, end) - cycles_);
        if (left > 0) idle((int)left);
    }
    void opDbccLoop(uint16_t op);
    void dbccBack(uint16_t op, uint32_t target);
    void endContinuation() {
        endLoop();
        rerunDepth_ = 0;
        replayLeft_ = 0;
        faultMode_ = FAULT_NONE;
        movemResume_ = false;
        istate_ = 0;
    }
    // 68010: the kind of the bus cycle about to be made (CYCLE_*, 0 for a write or an instruction fetch) and the value
    // written, for the frame of a fault found before the cycle starts
    void noteCycle(uint8_t kind, uint16_t value = 0) {
        if (MODEL == 1) {
            cycleKind_ = kind;
            cycleValue_ = value;
        }
    }
    static constexpr uint16_t FRAME8_VERSION = 1; // bits 13-10 of the word at +26 of a format $8 frame
    void interrupt(int level);
    void privilegeViolation();
    void illegal(uint16_t op);

    // ---- effective addresses ----
    uint32_t indexValue(uint16_t ext);
    uint32_t indexed020(uint32_t base, bool pc); // src/m68020_ea.inc
    [[noreturn]] void reservedEa();
    uint32_t eaExtension(int mode, int reg, int idxIdle);
    template <int S> uint32_t ea(int mode, int reg, int pdIdle = 2, int idxIdle = 0);
    uint32_t eaControlJump(int mode, int reg);
    template <int S> uint32_t readNonRegister(int mode, int reg, uint32_t& addr);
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
    void moveLongWriteFault(uint32_t addr, uint32_t v, int smode, int sreg, int dmode, bool absLongMem);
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
    void opRtd(uint16_t op);
    void opRte(uint16_t op);
    void opTrap(uint16_t op);
    void opTrapv(uint16_t op);
    void opLink(uint16_t op);
    void opUnlk(uint16_t op);
    void opMoveUsp(uint16_t op);
    void opMovec(uint16_t op);
    template <int S> void opMoves(uint16_t op);
    void opBkpt(uint16_t op);
    uint16_t movesRead(uint32_t addr, int size, int fc);
    template <int S> void moves020(uint32_t addr, uint16_t ext, bool toMem, int fc);
    // src/m68020_ops.inc
    void opMulL(uint16_t op);
    void opDivL(uint16_t op);
    void opChkL(uint16_t op);
    template <int S> void opChk2(uint16_t op);
    void chk2Flags030(uint32_t lo, uint32_t hi, uint32_t v);
    template <int S> void opCas(uint16_t op);
    template <int S> void opCas2(uint16_t op);
    void lockBus(bool locked);
    void opLinkL(uint16_t op);
    void opExtb(uint16_t op);
    void opTrapcc(uint16_t op);
    void bccLong(uint16_t op);
    void opBitField(uint16_t op);
    uint32_t bfReadPart(uint32_t addr, int n, int fc);
    void bfWritePart(uint32_t addr, int n, uint32_t v, int fc);
    uint64_t bfRead(uint32_t addr, int n, int fc);
    void bfWrite(uint32_t addr, int n, uint64_t v);
    template <bool UNPK> void opPack(uint16_t op);
    void movesWrite(uint32_t addr, int size, uint16_t v, int fc);
    // src/m68020_module.inc
    void opCallm(uint16_t op);
    void opRtm(uint16_t op);
    YAC68K_NOINLINE bool moduleAccess(uint32_t reg, int size, bool write, uint32_t& v);
    void moduleFormatError();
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
    void opMoveFromCcr(uint16_t op);
    void moveFromStatus(uint16_t op, uint16_t v);
    // 68010: the internal cycles of the "no fetch" address calculation (UM Table 9-1) beyond those of ea(), by mode
    static int noFetchIdle(int mode) {
        static const int8_t kIdle[8] = {0, 0, 2, 4, 2, 0, 2, 0};
        return kIdle[mode];
    }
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

    // ---- 68020 exceptions (src/m68020_exc.inc) ----
    // 68020 bus and address errors (src/m68020_fault.inc)
    static constexpr int FRAME_A_SIZE = 32, FRAME_B_SIZE = 92, FRAME_B_LOG = 9; // FRAME_B_LOG: long words of reads
    static constexpr uint16_t FRAME_B_VERSION = MODEL == 3 ? 2 : 1; // each model refuses the frame of the other
    void noteRead020(uint32_t v);
    template <int S, bool FAST = true> uint32_t readOp020(uint32_t addr, int fc);
    template <int S, bool FAST = true> void writeOp020(uint32_t addr, uint32_t v, int fc);
    // A data operand in CPU space (fc 7): one Bus::cpuSpaceRead / cpuSpaceWrite call of size 1, 2 or 4, which a bus
    // error continues as any other operand (MOVES; the coprocessor interface)
    uint32_t cpuRead020(uint32_t addr, int size);
    void cpuWrite020(uint32_t addr, int size, uint32_t v);
    // FAST as for readOp020(): the operand made again by RTE goes where the first try went (MOVES: always the Bus)
    template <bool FAST = true> uint32_t readRest020(int n, uint32_t addr, int fc);
    template <bool FAST = true> void writeRest020(int n, uint32_t addr, uint32_t v, int fc);
    template <bool FAST = true> uint32_t gateRead020(int size, uint32_t addr, int fc);
    template <bool FAST = true> void gateWrite020(uint32_t addr, int fc);
    uint32_t latch020(uint32_t v);
    bool lockBegin020(uint32_t addr, uint8_t& v);
    void lockWrite020(uint32_t v);
    bool lockStart020();
    template <int S> uint32_t lockedRead020(uint32_t addr);
    template <int S> void lockedWrite020(uint32_t addr, uint32_t v);
    void lockEnd020(uint8_t v);
    void oddTarget020(uint32_t addr);
    bool pfMarked020(uint32_t addr, int fc) const;
    void useWord020(uint32_t addr);
    bool heldImage020(uint32_t addr) const;
    bool image020(uint32_t addr, uint16_t& v) const;
    void setImages020(uint32_t stageB, uint16_t ssw, uint16_t c, uint16_t b);
    void dropImages020();
    void jumpImages020(uint32_t pc);
    bool pipeBoundary020();
    // 68020 and 68030: the instruction takes the word in IRC as data without readExt() (src/m68020_fault.inc: its
    // fetch may have failed); where the 68040 does not check it (useWord() checks on both)
    void useIrc() {
        if (FAULT020 && pipeFault_) useWord020(pc_ + 2);
    }
    bool fetchSpecial020(uint32_t addr, int fc, uint32_t& v);
    void deferFetch020(uint32_t addr, int fc);
    void rerunFetch020();
    void saveRteTiming020(int depth);
    void endRteUnit020();
    void dropRerun020();
    void rteTiming020(int depth);
    void trace020(); // the trace exception at the end of a run of an instruction by RTE: a unit of its own
    void keepMovem020();
    static uint16_t packSR020(uint16_t sr);
    static uint16_t unpackSR020(uint16_t w);
    uint32_t operandAddr020(uint32_t addr, int skip) const;
    void frameA020(int vector, uint16_t ssw);
    [[noreturn]] void fault020(int vector, uint32_t addr, bool write, int fc, uint16_t old);
    void rteA020(uint32_t sp, uint32_t hi, uint32_t lo);
    void rteB020(uint32_t sp, uint32_t hi, uint32_t lo);
    // The 68030's differences (src/m68030_fault.inc)
    void frameOpcode030();
    void rteOpcode030(const uint16_t* w);
    void handlerFetch030(uint32_t addr);
    void prefetchMmu();
    bool deferMmu030();
    bool endMmu030();
    YAC68K_ALWAYS_INLINE void beginInstr020(uint16_t op);
    void beginSnap020();
    static bool srWrite020(uint16_t op);
    YAC68K_NOINLINE bool flowTraced020(uint16_t op) const;
    bool traced020() const;
    static int format020(int vector);
    void writeFrame020(int format, int vector, uint16_t sr, uint32_t pc);
    void exception020(int vector, uint32_t pushPc, int idleBefore, int format);
    void interrupt020(int level);
    void rte020();

    // ---- 68020 coprocessor interface (src/m68020_cop.inc) ----
    static constexpr bool HAS_COP = MODEL == 2 || MODEL == 3; // the 68040 has none
    // The 68020's bus and address errors, $A and $B frames and their continuation (src/m68020_fault.inc): the 68020
    // and, with the differences of src/m68030_fault.inc, the 68030. The 68040 has its own (src/m68040_core.inc)
    static constexpr bool FAULT020 = MODEL == 2 || MODEL == 3;
    void opCpGen(uint16_t op);
    void opCpBcc(uint16_t op);
    void opCpScc(uint16_t op);
    void opCpDbcc(uint16_t op);
    void opCpTrapcc(uint16_t op);
    void opCpSave(uint16_t op);
    void opCpRestore(uint16_t op);
    // 68030 MMU (src/m68030_mmu.inc)
    // What PTEST with a level of 1 to 7 asks of a table search, and what it gets: the search reads only and stops
    // after `level` descriptors. Kept by the caller of searchCaught(), outside its setjmp
    struct MmuProbe {
        int level;
        int tables;      // N of the MMUSR: the descriptors read, also one whose read ended with a bus error
        uint16_t status; // B, L, S, W, I and M of the MMUSR
        uint32_t last;   // the address of the last descriptor read completely (0: none, or a root pointer with DT 1)
        bool supervisor; // S of a descriptor read so far, whatever the function code is
    };
    void opMmu(uint16_t op);
    bool mmuSupported(uint16_t op, uint16_t w) const;
    int mmuFc(uint16_t w) const;
    void opPmove(uint16_t op, uint16_t w);
    void opPflush(uint16_t op, uint16_t w);
    void opPload(uint16_t op, uint16_t w);
    void opPtest(uint16_t op, uint16_t w);
    int atcFind(uint32_t la, int fc) const;
    YAC68K_NOINLINE bool atcBlocks(uint32_t la, int fc) const;
    YAC68K_HOT uint32_t translate(uint32_t la, int fc, bool write, bool rmw);
    YAC68K_NOINLINE uint32_t translateSlow(uint32_t la, int fc, bool write, bool rmw);
    static bool ttMatch(uint32_t tt, uint32_t la, int fc, bool write, bool rmw);
    // The fast path of translated accesses
    YAC68K_HOT int knownEntry(uint32_t la, int fc, uint32_t entries) const;
    void learnEntry(int i, uint32_t la, int fc);
    uint8_t classOf(const CycleClass& c) const;
    template <int S> YAC68K_HOT uint8_t* hostOperand(uint32_t addr, int fc, bool write);
    int atcVictim();
    int atcLoad(uint32_t la, int fc, bool wr, int slot);
    YAC68K_NOINLINE uint32_t searchCaught(uint32_t la, int fc, bool wr, MmuProbe* probe = nullptr);
    // The accesses of searchTables(): size 4 or 8, d the long word with DT, lo the one with the address. false: end the
    // search with B. A bus error on the bus does not return
    struct BusWalk {
        Core* core;
        bool read(uint32_t pa, int size, uint32_t& d, uint32_t& lo) const {
            d = core->walkRead(pa);
            core->t020_.walkFirst030 = core->t020_.walkClocks030; // its long words can be on different ports
            lo = size == 8 ? core->walkRead(pa + 4) : d;
            return true;
        }
        void write(uint32_t pa, uint32_t v) const { core->walkWrite(pa, v); }
        void time(int what) const { core->walkTime030(what); } // src/m68030_timing.inc
    };
    struct PeekWalk { // for a search with a probe, which writes nothing
        const Core* core;
        bool read(uint32_t pa, int size, uint32_t& d, uint32_t& lo) const {
            if (!core->peekLong(pa, d)) return false;
            lo = d;
            return size != 8 || core->peekLong(pa + 4, lo);
        }
        void write(uint32_t, uint32_t) const {}
        void time(int) const {}
    };
    template <class WALK>
    YAC68K_NOINLINE uint32_t searchTables(WALK walk, uint32_t la, int fc, bool wr, MmuProbe* probe) const;
    bool peekLong(uint32_t pa, uint32_t& v) const; // src/m68020_bus.inc
    void translateOnly030(uint32_t la, int fc, bool write, Translation& t) const;
    static uint32_t atcBits(uint32_t pd, bool wp);
    // The accesses of a table search. The first one takes the bus lock unless TAS, CAS or CAS2 holds it
    void walkLock() {
        if (!busLocked_ && !walkLocked_) walkLocked_ = true, bus_->busLock(true);
    }
    uint32_t walkRead(uint32_t pa) {
        walkLock();
        return readCycles<4, true, false>(pa, FC_SUPER_DATA);
    }
    void walkWrite(uint32_t pa, uint32_t v) {
        walkLock();
        writeCycles<4, true, false>(pa, v, FC_SUPER_DATA);
    }
    // 68040, the integer part (src/m68040_core.inc, src/m68040_ops.inc)
    static int pieceBytes040(uint32_t addr, int left);
    static bool syncTraced040(uint16_t op);
    [[noreturn]] void addressError040(uint32_t addr);
    void powerOn040();
    void reset040();
    void movec040(uint16_t op);
    void bkpt040(uint16_t op);
    void dbcc040(uint16_t op);
    bool snoop040(uint32_t addr, uint32_t length, bool write);
    bool snoopPush040(int i);
    void writeDirty040(int i);
    void opCache040(uint16_t op);
    void opMove16(uint16_t op);
    void copyLine040(uint32_t from, uint32_t to);
    void opPflush040(uint16_t op);
    void opPtest040(uint16_t op);
    // 68060 (src/m68060_core.inc, src/m68060_ops.inc, src/m68060_mmu.inc, src/m68060_fault.inc)
    void powerOn060();
    void reset060();
    bool translate060(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode);
    void opPlpa060(uint16_t op);
    void writeField060(uint32_t addr, uint64_t v);
    void undoRegisters060();
    bool modified060(uint32_t addr) const;
    void writeSlow060(uint32_t addr, uint32_t v, int size, int fc, bool fast);
    bool buffered060(int fc, uint8_t mode) const { // every mode but noncachable precise and BYPASS
        return (cacr_ & CACR060_ESB) && (mode <= 1 || mode == 3) && (fc & 3) == 1 && !locked040() && !inGroup0_ &&
               !(undo040_ & UNDO_SYSTEM);
    }
    void writePart060(int page, uint32_t pa, uint32_t v, int n, int fc, bool fast);
    void writeBuffered060(uint32_t pa, uint32_t v, int left, int fc, bool fast);
    YAC68K_NOINLINE bool busStore060(uint32_t pa, uint32_t v, int size);
    void failAgain060(uint32_t pa, int fc);
    // Whether this bus cycle is the one that has failed, whatever there is now
    YAC68K_ALWAYS_INLINE bool failsAgain060(bool write) const {
        return MODEL == 6 && unit060_->failed_ == (write ? M68060Unit::FAILED_WRITE : M68060Unit::FAILED_READ);
    }
    YAC68K_NOINLINE bool busLoad060(uint32_t pa, uint32_t& v, int size);
    void readAgain060(uint32_t pa, int fc);
    // LOCK of BUSCR (src/m68k_state.cpp): asserted before the first bus cycle of an operand, after a line push and the
    // table search; negated after the bus cycles of a write with LE set. Not by the accesses of a table search
    // (inIack_)
    void lockOperand060() {
        if (MODEL == 6 && lock060_ && unit060_->lock_ == LOCK_ARMED && !inIack_) setLock060(LOCK_ON);
    }
    // LE ends the lock only after the whole operand, not after its part of a line or a page: holdLock060() before its
    // parts, endOperand060(held) after them
    bool holdLock060() {
        const bool held = lockHeld060_;
        lockHeld060_ = true;
        return held;
    }
    void endOperand060(bool held) {
        lockHeld060_ = held;
        lockWritten060();
    }
    void lockWritten060() {
        if (MODEL == 6 && lock060_ && (unit060_->buscr_ & BUSCR_LE) && unit060_->lock_ == LOCK_ON && !inIack_ &&
            !lockHeld060_)
            setLock060(LOCK_ENDED);
    }
    void finishWrites060();
    void noteFetch060(bool atc);
    // Whether a failed fetch of the long word at a (logical or physical), in the processing of an access error, an
    // address error or a reset, waits until one of its words is used, as any other prefetch (UM60 8-5). The one with
    // the first word of the handler halts the CPU (Figure 8-1)
    bool deferred060(uint32_t a) const { return MODEL == 6 && ((a ^ pc_) & 0xffc); }
    uint32_t faultStatus060() const;
    void beginDouble060(uint32_t addr);
    void accessError060(uint32_t pc, uint32_t addr, uint32_t fslw);
    [[noreturn]] void restart060();
    bool writeMemory040(uint32_t pa, uint32_t v, int left, int fc, bool fast, uint8_t mode);
    void lose060(uint32_t fslw, uint32_t addr);
    void latePush060();
    void moveLine060(int fc, uint8_t mode);
    [[noreturn]] void fillFault060(uint32_t pa);
    // Bits of the FSLW (UM60 Figure 8-6); those of the translation are in mmu060
    static constexpr uint32_t FSLW_MA = 0x08000000, FSLW_LK = 0x02000000, FSLW_READ = 0x01000000,
                              FSLW_WRITE = 0x00800000, FSLW_LONG = 0x00400000, FSLW_WORD = 0x00200000,
                              FSLW_ALTERNATE = 0x00100000, FSLW_IO = 0x8000, FSLW_SBE = 0x2000, FSLW_PBE = 0x4000,
                              FSLW_LINE = 0x00080000, FSLW_RE = 0x20, FSLW_WE = 0x10;
    [[noreturn]] void addressError060(uint32_t addr);
    void rte060();
    void movec060(uint16_t op);
    static bool privileged060(uint16_t op);
    void opPrivileged060(uint16_t op);
    void opUnimplemented060(uint16_t op);
    void unimplemented060();
    void opLpstop060(uint16_t op);
    void opHalt060(uint16_t op);
    // 68060, the FP instructions (src/m68060_fp.inc)
    void fpException060(int format, int vector, uint32_t pc, uint32_t address);
    void fpOwnException060(int format, int vector, uint32_t address);
    bool fpRte060(uint32_t sp, uint16_t sr, uint32_t pc);
    void fpUndo060();
    bool fpDisabled060() const;
    uint32_t fpEaOnly060(uint16_t op, int len, bool disabled, bool extended);
    void fpDisabledTrap060(uint16_t op, int len, bool extended);
    void fpDisabledGeneral060(uint16_t op);
    bool fpPending060();
    void opFpGeneral060(uint16_t op);
    void fpMovem060(uint16_t op, uint16_t word);
    void opFpBcc060(uint16_t op);
    void opFpCondition060(uint16_t op);
    void opFsave060(uint16_t op);
    void opFrestore060(uint16_t op);
    // 68040, bus errors (src/m68040_fault.inc)
    static constexpr uint32_t UNDO_COUNT = 3, UNDO_CCR = 0x1000, UNDO_SYSTEM = 0x2000, UNDO_TRACE = 0x4000,
                              UNDO_INTERRUPT = 0x8000, UNDO_FIELD = 0x10000, UNDO_MOVEM = 0x20000,
                              UNDO_RESUME = 0x40000, UNDO_REGISTERS = 0x80000, UNDO_POINTER = 0x100000,
                              UNDO_DOUBLE = 0x200000;
    static constexpr uint32_t SSW_CP = 0x8000, SSW_CU = 0x4000, SSW_CT = 0x2000, SSW_CM = 0x1000, SSW_MA = 0x800,
                              SSW_ATC = 0x400, SSW_LK = 0x200, SSW_RW = 0x100;
    void remember040(int reg);
    void rememberCcr040();
    void rememberSystem040(uint32_t pc);
    void undoInstr040();
    void noteAccess040(uint32_t addr, int size, uint32_t v, int fc, bool write);
    template <int S, bool FAST> uint32_t readCycles040(uint32_t addr, int fc);
    template <int S, bool FAST> void writeCycles040(uint32_t addr, uint32_t v, int fc);
    void writeRest040(uint32_t addr, uint32_t v, int left, int fc, bool fast);
    bool tryWrite040(uint32_t addr, uint32_t v, int left, int fc, bool fast);
    void addWrite040(uint32_t addr, int size, uint32_t v, int fc, uint8_t why = 0);
    template <int S> void writeRestart(uint32_t addr, uint32_t v);
    uint32_t tasTranslate040(uint32_t addr);
    void tasWrite040(uint32_t addr, uint32_t pa, uint8_t v);
    bool writeField040(uint32_t pa, uint32_t v, int n, uint8_t mode);
    void bfWrite040(uint32_t addr, int n, uint64_t v);
    bool fetchLong040(uint32_t addr, int fc);
    bool fetchPhysical040(uint32_t pa, int fc);
    bool tryFetch040(uint32_t pa, int fc);
    void failFetch040(uint32_t addr, int fc, bool atc);
    // The word at addr is used next (a word that is taken from IRC): its fetch may have failed (68020 and 68030:
    // src/m68020_fault.inc; 68040: src/m68040_fault.inc). Nothing on the 68000 and 68010
    void useWord(uint32_t addr) {
        if (FAULT020 && pipeFault_) useWord020(addr);
        if (MODEL >= 4 && failedFetch_) needWord040(addr);
    }
    void needWord040(uint32_t addr);
    void needOpcode040();
    void pageEnd040();
    void forgetFetch040() {
        if (!failedFetch_) return;
        failedFetch_ = 0;
        failedFetchAtc_ = false;
        updateSlow040();
        updateAttention();
    }
    // The object of the model with what the 68040 and the 68060 share
    using Unit = typename UnitOf<MODEL>::type;
    M68040Unit* unitOf(const M68040Unit*) const { return unit040_; }
    M68060Unit* unitOf(const M68060Unit*) const { return unit060_; }
    Unit& unit() const { return *unitOf(static_cast<const Unit*>(nullptr)); }
    // The number of the set for pa in a cache (0: data, 1: instructions). 68060: with FOC or FIC only half of the sets;
    // as with atcSets040(), the number loses its highest bit, and a change flushes nothing
    int cacheSet040(int cache, uint32_t pa) const {
        const bool half = MODEL != 6 || (cacr_ & (cache ? CACR060_FIC : CACR060_FOC));
        return (int)((pa >> 4) & (half ? 63 : 127));
    }
    // The operand is locked: it goes past the data cache. 68060: also with BUSCR.L (UM60 5-5)
    bool locked040() const { return busLocked_ || (MODEL == 6 && (unit060_->buscr_ & BUSCR_L)); }
    bool exception040() const { return inGroup0_ || (undo040_ & UNDO_SYSTEM); } // writes the frame of an exception
    // 68040, address translation (src/m68040_mmu.inc)
    static uint32_t tcOf(const M68040Unit& u) { return u.tc_; }
    // MC68EC060: E and P have no effect (UM60 B-1), so no search is made and nothing makes an entry in an ATC
    uint32_t tcOf(const M68060Unit& u) const { return model_ == Model::M68EC060 ? u.mmu_.tc & ~0xc000u : u.mmu_.tc; }
    uint32_t pageSize040() const { return tcOf(unit()) & 0x4000 ? 0x2000 : 0x1000; }
    // The bits of the number of a set. 68060: half of the sets with FOTC (data, unit 0) or FITC (UM60 4-4). The manual
    // does not say which 32 entries stay: here the number loses its highest bit, and a change flushes nothing
    uint32_t atcSets040(int unit) const { return MODEL == 6 && (unit060_->mmu_.tc & (0x800u >> unit)) ? 7 : 15; }
    uint32_t atcTag040(uint32_t la, int fc) const {
        return (la & (0u - pageSize040())) | (uint32_t)(fc >> 2) << 1 | 1;
    }
    uint32_t matchTtr040(uint32_t la, int fc) const;
    int slot040(uint32_t la, int fc, bool& hit) const;
    YAC68K_HOT int knownEntry040(uint32_t la, int fc, uint8_t need);
    void learnEntry040(int i, uint32_t la, int fc);
    YAC68K_HOT uint8_t* hostOperand040(uint32_t addr, int size, int fc, uint8_t need);
    uint32_t loadAtc040(int i, uint32_t la, int fc, bool write);
    bool translate040(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode);
    // The accesses of searchTables040(). false: a bus error, or for PeekWalk040 a descriptor that cannot be read
    struct BusWalk040 {
        static constexpr bool ANY_PAGE = false;
        Core* core;
        bool read(uint32_t pa, uint32_t& d) const { return core->walkRead040(pa, d); }
        bool write(uint32_t pa, uint32_t d) const { return core->walkWrite040(pa, d); }
        bool setUsed(uint32_t pa, uint32_t& d) const { return core->walkSetUsed040(pa, d); }
    };
    template <bool ANY> struct ReadWalk040 { // writes nothing
        static constexpr bool ANY_PAGE = ANY; // 68060: finds a supervisor page for a user access too
        const Core* core;
        bool read(uint32_t pa, uint32_t& d) const { return core->peek040(pa, d, false); }
        bool write(uint32_t, uint32_t) const { return true; }
        bool setUsed(uint32_t pa, uint32_t& d) const { return core->peek040(pa, d, true); }
    };
    typedef ReadWalk040<false> PeekWalk040;
    typedef ReadWalk040<true> PageWalk060;
    template <class WALK> uint32_t searchTables040(WALK walk, uint32_t la, int fc, bool write) const;
    bool walkSetUsed040(uint32_t at, uint32_t& d);
    void translateOnly040(uint32_t la, int fc, bool write, Translation& t) const;
    bool tryRead040(uint32_t pa, uint32_t& d);
    uint32_t readPart040(uint32_t pa, int left, int fc, bool fast);
    uint8_t locate040(uint32_t addr, int size, int fc, bool write);
    [[noreturn]] void atcFault040(uint8_t why);
    YAC68K_NOINLINE uint32_t readTranslated040(uint32_t addr, int size, int fc, bool fast, bool allocate = true);
    YAC68K_NOINLINE void writeSlow040(uint32_t addr, uint32_t v, int size, int fc, bool fast);
    bool fetchFault040(uint32_t addr, int fc, bool atc);
    YAC68K_NOINLINE bool fetchSlow040(uint32_t addr, int fc);
    YAC68K_NOINLINE void writeRestartTranslated040();
    void checkFrame040(uint32_t addr, int n);
    void checkLocked040(uint32_t addr, int size);
    // 68040, the caches (src/m68040_cache.inc)
    enum class Written : uint8_t { DONE, FAILED, PUSHED, PUSH_FIRST };
    static uint32_t lineBytes040(const uint32_t* line, uint32_t at, int n);
    static uint32_t setLineBytes040(uint32_t* line, uint32_t at, int n, uint32_t v);
    int findLine040(int cache, uint32_t pa) const;
    int victim040(int cache, uint32_t pa) const;
    void takeLine040(int i);
    void writePush040(int fc, bool fast = true);
    bool pushCycles040(int fc);
    bool tryPush040(int fc = FC_SUPER_DATA);
    void cleanLine060(int i);
    void writeThrough060(int i, uint32_t pa, uint32_t v, int n, int fc, bool fast);
    bool dropLine040(int i);
    [[noreturn]] void pushFault040();
    void addPush040();
    void tasLine040(uint32_t pa);
    bool inhibited040(uint32_t pa, int fc, bool fastPage);
    void readLongs040(uint32_t pa, int fc, const uint8_t* p, const CycleClass& c);
    bool readLine040(uint32_t pa, int fc, bool fast);
    bool allocate040(int cache, int i, uint32_t pa, int fc, bool fast);
    uint32_t readData040(uint32_t pa, int left, int fc, bool fast, uint8_t mode, bool allocate);
    Written writeData040(uint32_t pa, uint32_t v, int left, int fc, bool fast, uint8_t mode);
    bool fetchCached040(uint32_t pa, int fc);
    bool walkRead040(uint32_t pa, uint32_t& d, bool locked = false);
    bool walkWrite040(uint32_t pa, uint32_t d);
    bool peek040(uint32_t pa, uint32_t& d, bool locked) const;
    static uint32_t transfer040(const M68040Unit::Access& a);
    void accessError040(uint32_t pc, uint32_t flags, uint32_t ea, const M68040Unit::Access& a,
                        const M68040Unit::Access* w1, const M68040Unit::Access* w3);
    [[noreturn]] void restart040();
    void finishWrites040(bool trace);
    [[noreturn]] void restartPush040();
    void rteAccess040(uint32_t sp, uint32_t hi, uint32_t lo);
    void resumeMovem040(uint32_t ea);
    template <int S> uint32_t movemEa040(int mode, int reg);
    void skipEa040(int mode, int reg);
    // 68040, the FP instructions (src/m68040_fp.inc)
    void fpException040(int format, int vector, uint32_t pc, uint32_t address, uint32_t faulted = 0);
    static int fpOperand040(uint16_t word, int& modes);
    void fpMissing040(uint16_t op);
    bool fpRte040(uint32_t sp, uint16_t sr, uint32_t pc);
    void undoFp040();
    static uint8_t fpGroup040(int transfer, int format, bool operand);
    static uint32_t fpStep040(uint16_t op, int len);
    uint32_t fpAddress040(uint16_t op, int len);
    void fpFinishAn040(uint16_t op, int len);
    uint32_t fpRead040(uint16_t op, int len, uint32_t* data, bool isDouble = false, bool control = false);
    // control: FMOVEM of control registers, long words each one operand (68060: timing and LE)
    void fpWrite040(uint16_t op, int len, uint32_t addr, const uint32_t* data, bool control = false);
    void fpMovem040(uint16_t op, uint16_t word);
    bool fpPending040();
    bool fpCondition040(uint16_t predicate, bool& result);
    void opFpGeneral040(uint16_t op);
    void opFpBcc040(uint16_t op);
    void opFpDbcc040(uint16_t op);
    void opFpScc040(uint16_t op);
    void opFpTrapcc040(uint16_t op);
    void opFsave040(uint16_t op);
    void opFrestore040(uint16_t op);
    void copBegin(uint16_t op);
    uint32_t copAddr(int cir) const;
    bool copFirstAccess(int cir, bool write, uint32_t& v);
    uint32_t copRead(int cir, int size);
    void copPass(int clocks);
    int copEaTime() const;
    void copRow(int internal, int cycles);
    void copEnd(int clocks, int more, int prefetches);
    void copWrite(int cir, int size, uint32_t v);
    void copDialog(bool resume = false);
    int copPrimitive(uint16_t w);
    void copMark();
    bool copStep() {
        if (!copSkip_) return true;
        copSkip_--;
        copStep_++;
        return false;
    }
    void copDone() {
        copStep_++;
        copMark();
    }
    void copEnter(int phase, uint32_t sel);
    bool copContinue();
    void copSaveRest();
    bool copFrameValid(const uint16_t* w) const;
    // +$56 of $B kind 7: the access to an interface register that failed (0: none, the fault was elsewhere)
    enum : uint16_t { COP_CIR_FAILED = 0x8000, COP_CIR_WRITE = 0x4000 };
    uint16_t copCirWord(bool cir) const {
        return cir ? (uint16_t)(COP_CIR_FAILED | (opWrite_ ? COP_CIR_WRITE : 0) | (opSize_ & 7) << 8 | (opAddr_ & 0x1f)) : 0;
    }
    bool copPending(int cir, int size, bool write) const;
    static int copStepLimit(int phase, uint16_t op, uint16_t resp, uint32_t sel, uint16_t format);
    void copSuspend(int state, bool interrupts);
    void copResume();
    void copEndGeneral();
    void copEndConditional(bool tf);
    bool copEaTransfer(uint16_t w);
    void copRegister(uint16_t w);
    void copBusy();
    void copFromStream(int len);
    bool copEaAddress();
    void copStack(int len, bool toMem);
    bool copControl(bool toCpu);
    void copMainRegisters(bool toCpu);
    void copStatus(bool toCpu, bool sp);
    bool copMultiple(uint16_t w);
    void copMove(uint32_t addr, int len, bool toMem, bool prog);
    void copRestoreWait();
    void copAbortLineF();
    void copFormatError();
    void copTake(int vector, int format);
    void copWriteFrame9(int vector, uint16_t sr);
    void rteCop(uint32_t sp, uint32_t hi, uint32_t lo);
};

// For the tests (opcode_test, the coverage recorder): the MC68000's opcode table. These are plain functions defined in
// src/m68k.cpp, so that a test does not depend on which template members the library's object file happens to emit.
struct Table68000 {
    using Handler = Core<0>::Handler;
    static uint16_t* index();       // 65536 entries
    static Handler* handlers();     // count() entries in use
    static int count();
    static int maxHandlers();
    static Handler decode(uint16_t op);
    static Handler illegal();
    static Handler lineA();
    static Handler lineF();
};

// The same for the MC68010, MC68020 (and 68EC020), MC68030, MC68040 (and 68LC040, 68EC040) and MC68060. Declared in
// every build, defined only in builds with YAC68K_WITH_68010, _68020, _68030, _68040 or _68060. A table is built when a
// Cpu first becomes that model
#define YAC68K_TABLE_STRUCT(T, M)                                                                                      \
    struct T {                                                                                                         \
        using Handler = Core<M>::Handler;                                                                              \
        static uint16_t* index();                                                                                      \
        static Handler* handlers();                                                                                    \
        static int count();                                                                                            \
        static int maxHandlers();                                                                                      \
        static Handler decode(uint16_t op);                                                                            \
        static Handler illegal();                                                                                      \
        static Handler lineA();                                                                                        \
        static Handler lineF();                                                                                        \
    }
YAC68K_TABLE_STRUCT(Table68010, 1);
YAC68K_TABLE_STRUCT(Table68020, 2);
YAC68K_TABLE_STRUCT(Table68030, 3);
YAC68K_TABLE_STRUCT(Table68040, 4);
YAC68K_TABLE_STRUCT(Table68060, 6);
#undef YAC68K_TABLE_STRUCT

// For the tests, in builds with YAC68K_WITH_68060: the records of the opcodes, and the function that they come from
struct Facts68060 {
    static int count();
    static int maxFacts();
    static const Fact060& known(uint16_t op);
    // op has to be an instruction with a time (not vector 61)
    static Fact060 of(uint16_t op, uint16_t ext);
    static int words(uint16_t op, uint16_t ext); // the length
};

} // namespace detail
} // namespace m68k
