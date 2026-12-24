// yac68k internal: the instruction code of one CPU model, as a class template over the model
#pragma once

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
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

// MODEL: 0 for the MC68000, 1 for the MC68010, 2 for the MC68020 and MC68EC020, 3 for the MC68030, 4 for the MC68040.
// Core<MODEL> adds no data members to
// CpuCore, so that Cpu can hold any model's core in the same storage. MODEL >= 1 is code for the 68010 and later;
// where the 68020 differs from the 68010, the code tests MODEL == 1 or MODEL >= 2.
template <int MODEL> class Core : public CpuCore {
public:
    explicit Core(Bus* bus) : CpuCore(bus) {}
    explicit Core(const CpuCore& state) : CpuCore(state) {} // another model's state (Cpu::setModel())

    // Address of exception vector v: from address 0 on the 68000, from VBR on the 68010 and later
    uint32_t vectorAddress(int v) const { return (MODEL >= 1 ? vbr_ : 0) + (uint32_t)v * 4; }
    // The handler's address, for the 68020 and later. On the 68040 a miss makes no line in the data cache (UM40 4-7)
    uint32_t readVector(int v) {
        if (MODEL == 4 && slow040_) return readTranslated040(vectorAddress(v), 4, fcData(), true, false);
        return read<4>(vectorAddress(v));
    }
    // 68010 and later: the format / vector offset word of an exception stack frame (format in bits 15-12, then the
    // vector offset, 4 * vector)
    static uint16_t formatWord(int format, int v) { return (uint16_t)((format << 12) | (((uint32_t)v * 4) & 0x0fff)); }

    // SR: T0 and M exist on the 68020 and later only (CpuCore::getSR() / setSR() decide at run time, for the state
    // functions)
    uint16_t getSR() const { return MODEL >= 2 ? CpuCore::getSR() : getSR68000(); }
    void setSR(uint16_t sr) {
        if (MODEL >= 2) setSR68020(sr);
        setSR68000(sr);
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
    static void buildTable(); // once, before the first Core of this model (Cpu::Cpu())
    static Handler decode(uint16_t op);
    YAC68K_ALWAYS_INLINE bool execOne();
    enum { ATTEND_EXECUTE, ATTEND_DONE, ATTEND_END_RUN };
    YAC68K_NOINLINE int attend(); // the slow path of execOne(), kept out of the instruction loop
#ifdef YAC68K_CHECK_ATTENTION
    static void attentionMismatch();
#endif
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
    YAC68K_HOT uint8_t readByteRaw(uint32_t addr, int fc);
    YAC68K_HOT void writeByteRaw(uint32_t addr, uint8_t v, int fc);
    template <int S> YAC68K_HOT uint32_t read(uint32_t addr, bool prog = false);
    template <int S> YAC68K_HOT void write(uint32_t addr, uint32_t v);
    template <int S> void writeLongLowFirst(uint32_t addr, uint32_t v);
    template <int S> YAC68K_HOT void writeBack(uint32_t addr, uint32_t v);
    YAC68K_HOT uint16_t fetch(uint32_t addr);
    uint16_t fetch020(uint32_t addr);
    uint32_t fetchLong020(uint32_t addr, int fc);
    // 68020 bus cycles (src/m68020_bus.inc)
    struct CycleClass {
        int width;           // 8, 16, 32, or 0: no class width
        const uint8_t* waits; // the class's 6 wait states, or nullptr without an extension block
    };
    uint8_t* cyclePage(uint32_t addr, int fc, bool write, CycleClass& c);
    int cycleBytes(uint32_t addr, int fc, bool fast, int width);
    void chargeCycle(const CycleClass& c, int n, bool write);
    void tasWaits(uint32_t addr, bool write);
    uint32_t busReadCycle(uint32_t addr, int n, int fc);
    void busWriteCycle(uint32_t addr, int n, uint32_t v, int fc);
    // FAST = false: never through a fast page (MOVES, whose space need not be the one of the page)
    template <int S, bool FAST = true> uint32_t readCycles(uint32_t addr, int fc);
    template <int S, bool FAST = true> void writeCycles(uint32_t addr, uint32_t v, int fc);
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
        if (MODEL == 4) forgetFetch040();
    }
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
    uint32_t indexed020(uint32_t base, bool pc); // src/m68020_ea.inc
    [[noreturn]] void reservedEa();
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
    YAC68K_ALWAYS_INLINE void beginInstr020(uint16_t op);
    static bool srWrite020(uint16_t op);
    bool traced020() const;
    static int format020(int vector);
    void writeFrame020(int format, int vector, uint16_t sr, uint32_t pc);
    void exception020(int vector, uint32_t pushPc, int idleBefore, int format);
    void interrupt020(int level);
    void rte020();

    // ---- 68020 coprocessor interface (src/m68020_cop.inc) ----
    static constexpr bool HAS_COP = MODEL == 2 || MODEL == 3; // the 68040 has none
    void opCpGen(uint16_t op);
    void opCpBcc(uint16_t op);
    void opCpScc(uint16_t op);
    void opCpDbcc(uint16_t op);
    void opCpTrapcc(uint16_t op);
    void opCpSave(uint16_t op);
    void opCpRestore(uint16_t op);
    // 68030 MMU (src/m68030_mmu.inc)
    void opMmu(uint16_t op);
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
    // 68040, bus errors (src/m68040_fault.inc)
    static constexpr uint32_t UNDO_COUNT = 3, UNDO_CCR = 0x1000, UNDO_SYSTEM = 0x2000, UNDO_TRACE = 0x4000,
                              UNDO_INTERRUPT = 0x8000, UNDO_FIELD = 0x10000, UNDO_MOVEM = 0x20000,
                              UNDO_RESUME = 0x40000;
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
    // The word at addr is used next (a word that is taken from IRC). Nothing on the other models
    void useWord(uint32_t addr) {
        if (MODEL == 4 && failedFetch_) needWord040(addr);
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
    // 68040, address translation (src/m68040_mmu.inc)
    uint32_t pageSize040() const { return unit040_->mmu_.tc & 0x4000 ? 0x2000 : 0x1000; }
    uint32_t atcTag040(uint32_t la, int fc) const {
        return (la & (0u - pageSize040())) | (uint32_t)(fc >> 2) << 1 | 1;
    }
    uint32_t matchTtr040(uint32_t la, int fc);
    int slot040(uint32_t la, int fc, bool& hit);
    uint32_t loadAtc040(int i, uint32_t la, int fc, bool write);
    bool translate040(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode);
    uint32_t searchTables040(uint32_t la, int fc, bool write);
    bool tryRead040(uint32_t pa, uint32_t& d);
    uint32_t readPart040(uint32_t pa, int left, int fc, bool fast);
    uint8_t locate040(uint32_t addr, int size, int fc, bool write);
    [[noreturn]] void atcFault040(uint8_t why);
    YAC68K_NOINLINE uint32_t readTranslated040(uint32_t addr, int size, int fc, bool fast, bool allocate = true);
    YAC68K_NOINLINE void writeSlow040(uint32_t addr, uint32_t v, int size, int fc, bool fast);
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
    void writePush040(int fc);
    bool tryPush040(int fc = FC_SUPER_DATA);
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
    void fpException040(int format, int vector, uint32_t pc, uint32_t address);
    bool fpRte040(uint32_t sp, uint16_t sr, uint32_t pc);
    void fpUndo040();
    static uint32_t fpStep040(uint16_t op, int len);
    uint32_t fpAddress040(uint16_t op, int len);
    void fpFinishAn040(uint16_t op, int len);
    uint32_t fpRead040(uint16_t op, int len, uint32_t* data);
    void fpWrite040(uint16_t op, int len, uint32_t addr, const uint32_t* data);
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
    void copWrite(int cir, int size, uint32_t v);
    void copDialog();
    void copSuspend(int state, bool interrupts);
    void copResume();
    void copEndGeneral();
    void copEndConditional(bool tf);
    bool copEaTransfer(uint16_t w);
    void copRegister(uint16_t w);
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

// The same for the MC68010, MC68020 (and 68EC020), MC68030 and MC68040. Declared in every build, defined only in builds
// with YAC68K_WITH_68010, _68020, _68030 or _68040. A table is built when a Cpu first becomes that model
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
#undef YAC68K_TABLE_STRUCT

} // namespace detail
} // namespace m68k
