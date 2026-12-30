// A Bus callback that leaves step(), run(), reset() or a snoop function for good: with longjmp() or with a C++
// exception of the program, not with Cpu::busError() (README, "Leaving a callback"). Each program below runs once for
// each call that it makes to the Bus, and that call leaves. The CPU then goes on with step() or run(), without reset(),
// loadState() or setRegisters(), and gets a bus error (of an operand, of an instruction fetch, in the acknowledge cycle
// of an interrupt, of the first push of an interrupt). Before issue #352, Cpu::busError() then jumped to a place in a
// function that had been left, or took the access for another one.
//
// What is expected: the CPU is not halted and takes the exception, with the address and the kind of the access in its
// frame. What the rest of the instruction that was left does is not defined, so nothing else is compared.
//
// Without arguments it runs a part of the combinations (usual()); with "all" every one, which takes a minute or more.
// Arguments to run one (all optional, "-" for any): the name of the model, program, number of the way to run, number of
// what comes after, "longjmp" or "throw", number of the call
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <memory>
#include <string>
#include <vector>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#endif

// Whether a C++ exception can pass the functions of the library: it is built without exceptions, so only where the
// compiler makes unwind tables all the same (README, "Leaving a callback"). To test it elsewhere, for example on macOS,
// build the library with -funwind-tables and this with -DCAN_THROW=1
#ifndef CAN_THROW
#if (defined(__cpp_exceptions) || defined(_CPPUNWIND)) && !defined(__APPLE__) && \
    (defined(__x86_64__) || defined(__aarch64__) || defined(_M_X64) || defined(_M_ARM64))
#define CAN_THROW 1
#else
#define CAN_THROW 0
#endif
#endif

using m68k::Model;

namespace {

int failures = 0;
unsigned long runs = 0, lefts = 0;

const uint32_t CODE = 0x1000, SUB = 0x1800, MODULE = 0x1a00, DATA = 0x2000, FILLER_DATA = 0x3000, SSP = 0x8000;
const uint32_t TABLES = 0x9000, SAFE = 0xc000, SAFE_END = 0xc100, MARK = 0x5a96;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }

enum : unsigned { M0 = 1, M1 = 2, M2 = 4, M3 = 8, M4 = 16, M6 = 32, LATER = M1 | M2 | M3 | M4 | M6,
                  M23 = M2 | M3, M46 = M4 | M6, M2UP = M23 | M46, ANY = M0 | LATER };
enum : unsigned {
    CACHES = 1,       // the caches on
    COPYBACK = 2,     // 68040, 68060: data in copyback mode
    TABLES_ON = 4,    // the MMU on, with descriptors whose U is clear
    IRQ = 8,          // an interrupt of level 3
    TRACE = 16,       // T1
    PORT8 = 32,       // the data is behind an 8-bit port
    BURST = 64,       // the page can burst
    RESET = 128,      // reset() first
    SNOOP = 256,      // cacheSnoopRead() after the program
    SNOOP_INSIDE = 512, // cacheSnoopRead() from the read of $2400
    ERRORS = 1024,    // bus errors: reads and writes of $2400 to $241f and the first fetch of SUB, once each
    COP_ERROR = 2048, // the second access to the coprocessor has a bus error
    REFUSED = 4096,   // nothing answers in CPU space
    SPACE7 = 8192,    // SFC and DFC: CPU space
    STORE_BUFFER = 16384, // 68060: ESB
    FIFTH = 1 << 15,      // more passes; ERRORS: only the fifth access to them
    SURE = 1 << 16,       // no bus error of the program can come after the leave
    COP_DONE = 1 << 17,   // the handler of COP_ERROR has made the access: it clears DF
    COP_POST = 1 << 18,   // the coprocessor asks for a post-instruction exception
    FPU = 1 << 19,        // the coprocessor is an m68k::Mc68881
};

struct Program {
    const char* name;
    unsigned models, flags;
    std::vector<uint16_t> words; // run twice
};
const std::vector<Program>& programs() {
    static const std::vector<Program> list = {
        {"reads and writes", ANY, 0,
         {0x2010, 0x2280, 0x4ad2, 0x48d2, 0x003f, 0x4cd1, 0x003f, 0x1028, 0x0001, 0xd090, 0xd190}},
        {"interrupt", ANY, IRQ, {0x4e71, 0x2010}},
        {"trace", ANY, TRACE, {0x4e71, 0x2010}},
        {"TRAP and BKPT", ANY, 0, {0x4e41, 0x4848}},
        {"reset()", ANY, RESET, {0x2010}},
        {"RESET", ANY, 0, {0x4e70, 0x2010}},
        // MOVE.L $2400,D0; MOVE.L D0,$2404; MOVEM.L $2408,D0-D5; JSR SUB; ADD.L D0,$241c
        {"bus errors", ANY, ERRORS,
         {0x2039, 0, 0x2400, 0x23c0, 0, 0x2404, 0x4cf9, 0x003f, 0, 0x2408, 0x4eb9, 0, SUB, 0xd1b9, 0, 0x241c}},
        {"bus errors in an interrupt and a trace", ANY, ERRORS | IRQ | TRACE, {0x2039, 0, 0x2400, 0x4eb9, 0, SUB}},
        // MOVE.L $23FE,D0: the second word has a bus error; MOVE.L (A0),$241C
        {"bus error in the second word", ANY, ERRORS, {0x2039, 0, 0x23fe}},
        {"bus error in the fifth pass", ANY, ERRORS | FIFTH | SURE, {0x23d0, 0, 0x241c, 0x4e71}},
        {"bus error in a block", M6, ERRORS | FIFTH | SURE, {0x23c0, 0, 0x241c, 0x4e71}},
        {"reads and writes in a block", M3 | M6, FIFTH, {0x3010, 0x3080, 0x2028, 0x0004, 0x2140, 0x0008, 0x5251}},
        // MOVEM.L D0-D3,$2404
        {"bus errors of MOVEM", ANY, ERRORS | SURE, {0x48f9, 0x000f, 0, 0x2404}},
        // MOVEQ #3,D4; MOVE.W (A0)+,(A1)+; DBF D4
        {"loop mode", M1, 0, {0x7803, 0x32d8, 0x51cc, 0xfffc}},
        {"loop mode, bus errors", M1, ERRORS, {0x41f8, 0x23fe, 0x7803, 0x32d8, 0x51cc, 0xfffc}},
        {"MOVES in CPU space", LATER, SPACE7, {0x0e90, 0x0000, 0x0e91, 0x1800}},
        {"operands at odd addresses, bit fields", M2UP, 0,
         {0x2028, 0x0001, 0x2140, 0x0003, 0xe8d0, 0x0040, 0xefd0, 0x0040}},
        {"an 8-bit port", M23, PORT8, {0x2010, 0x2080, 0x3028, 0x0001}},
        {"CAS", M2UP, 0, {0x0ed0, 0x0040, 0x4ad0}},
        {"CAS2", M23 | M4, 0, {0x0efc, 0x8040, 0x9040}},
        // FMOVE.S (A0),FP0; FSAVE (A0); FRESTORE (A0)
        {"coprocessor", M23, 0, {0xf210, 0x4400, 0xf310, 0xf350}},
        {"coprocessor, bus error", M23, COP_ERROR, {0xf210, 0x4400}},
        {"coprocessor, bus error, made by the handler", M23, COP_ERROR | COP_DONE, {0xf210, 0x4400}},
        {"coprocessor, exception and trace", M23, COP_POST | TRACE, {0xf210, 0x4400}},
        {"coprocessor, no answer", M23, REFUSED, {0xf210, 0x4400}},
        // FMOVE.D (A0),FP0; FADD.X FP0,FP0; FMOVEM.X FP0-FP1,(A1); FMOVEM.X (A1),FP0-FP1; FBNE +2; FSAVE (A2); FRESTORE (A2)
        {"MC68881", M23, FPU,
         {0xf210, 0x5400, 0xf200, 0x0022, 0xf211, 0xf0c0, 0xf211, 0xd0c0, 0xf28e, 0x0002, 0xf312, 0xf352}},
        {"CALLM", M2, 0, {0x06d0, 0x0000}},
        // MOVEC D6,CACR clears the caches of the 68030
        {"cache fills", M23, CACHES | BURST,
         {0x4e7b, 0x6002, 0x1010, 0x1228, 0x0014, 0x3428, 0x0026, 0x1628, 0x0105, 0x2080}},
        {"cache fills, 8-bit port", M3, CACHES | PORT8, {0x4e7b, 0x6002, 0x1010, 0x3428, 0x0026}},
        // PFLUSHA; MOVE.L $6100,D0; MOVE.L D0,$7100; PLOADR #5,(A0); PTESTR #5,(A0),#7
        {"table search", M3, TABLES_ON,
         {0xf000, 0x2400, 0x2039, 0, 0x6100, 0x23c0, 0, 0x7100, 0xf010, 0x2215, 0xf010, 0x9e15}},
        // PFLUSHA; ADDQ.L #1,D6
        {"PFLUSHA and ADDQ", M3, TABLES_ON, {0xf000, 0x2400, 0x5286, 0xf000, 0x2400, 0x4e71, 0x5286}},
        {"table search, TAS", M3, TABLES_ON | CACHES | BURST, {0xf000, 0x2400, 0x4ad0, 0x1010}},
        {"table search", M46, TABLES_ON, {0xf518, 0x2039, 0, 0x6100, 0x23c0, 0, 0x7100, 0x4ad0}},
        {"PTEST", M4, TABLES_ON, {0xf518, 0xf568}},
        {"PLPA", M6, TABLES_ON, {0xf518, 0xf5c8}},
        {"write-through caches", M46, CACHES, {0x2010, 0x2280, 0x4ad0, 0xf4f8, 0x2028, 0x000e}},
        // Six lines of one set written, CPUSHL DC,(A0), MOVE16 (A0)+,(A1)+, CPUSHA BC
        {"copyback caches", M46, CACHES | COPYBACK,
         {0x23c0, 0, 0xd000, 0x23c0, 0, 0xd800, 0x23c0, 0, 0xe000, 0x23c0, 0, 0xe800,
          0x23c0, 0, 0xf000, 0x23c0, 0, 0xf800, 0x2080, 0xf468, 0x2080, 0xf620, 0x9000, 0x2280, 0x4ad0, 0xf4f8}},
        {"copyback caches, bus errors", M46, CACHES | COPYBACK | ERRORS,
         {0x23c0, 0, 0x2404, 0xf478, 0x2039, 0, 0x2410, 0x4eb9, 0, SUB}},
        {"tables and copyback", M46, CACHES | COPYBACK | TABLES_ON,
         {0xf518, 0x2080, 0x2280, 0x23c0, 0, 0x6100, 0xf478}},
        {"snoop", M46, CACHES | COPYBACK | SNOOP, {0x2080}},
        {"snoop in a callback", M46, CACHES | COPYBACK | SNOOP_INSIDE, {0x2080, 0x2039, 0, 0x2400, 0xf4f8}},
        {"store buffer", M6, CACHES | STORE_BUFFER, {0x2080, 0x2280, 0x23c0, 0, 0x2404, 0x4e71}},
        {"store buffer, bus errors", M6, CACHES | STORE_BUFFER | ERRORS,
         {0x2080, 0x23c0, 0, 0x2404, 0x4e71, 0x2039, 0, 0x2400}},
        // MOVEC D5,BUSCR; MOVE.L (A0),D0; MOVE.L D0,(A1)
        {"BUSCR", M6, 0, {0x4e7b, 0x5008, 0x2010, 0x2280}},
        {"LPSTOP", M6, IRQ, {0xf800, 0x01c0, 0x2000}},
        // FMOVE.D (A0),FP0; FMOVE.D FP0,(A1); FMOVEM.X FP0-FP1,(A1)
        {"FP operands", M46, 0, {0xf210, 0x5400, 0xf211, 0x7400, 0xf211, 0xf0c0}},
    };
    return list;
}

enum Way { STEP, RUN_1, RUN, RUN_1_BLOCKS, RUN_BLOCKS, RUN_BLOCKS_STEP, WAYS };
enum After { NOTHING = -1, OPERAND, OPERAND_WRITE, FETCH, IACK, PUSH, RESET_VECTOR, LOADED, COPROCESSOR, AFTERS };
const char* const wayNames[] = {"step()", "run(1)", "run()", "run(1) with block memory",
                                "run() with block memory", "run() with block memory, step() after it"};
const char* const afterNames[] = {"operand read", "operand write", "fetch", "interruptAck()", "push",
                                  "reset()", "loadState()", "a coprocessor instruction"};

struct Left {};

class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    m68k::Cpu* cpu = nullptr;
    m68k::Mc68881 fpu; // FPU
    unsigned flags = 0;
    // The first part: the call that leaves
    bool counting = false, throws = false;
    unsigned calls = 0, leaveAt = 0;
    jmp_buf out;
    int hits = 0;       // FIFTH
    unsigned done = 0;  // ERRORS: bit n, the long word $2400 + 4 n; bit 31 the fetch
    int copReads = 0, copCalls = 0;
    uint32_t copLast = 0;
    uint32_t watch = 0; // reads of data there are counted
    int watched = 0;
    char dialog[40] = ""; // COPROCESSOR: the registers that were read and written
    void note(char c, uint32_t a) {
        const size_t n = strlen(dialog);
        if (after == COPROCESSOR && n < sizeof dialog - 4) snprintf(dialog + n, 4, "%c%02x", c, (unsigned)(a & 0x1f));
    }
    // The second part: the bus error
    int after = NOTHING;
    bool failed = false;
    enum { ROUNDS = 12 };
    int rounds = 0; // repeated(): reads of $3000. The first one has a bus error, those in RTE leave
    bool inRte = false;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) m[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    void call() {
        if (!counting || ++calls != leaveAt) return;
        counting = false;
#if CAN_THROW
        if (throws) throw Left();
#endif
        longjmp(out, 1);
    }
    void error(uint32_t a, bool write, int fc) {
        failed = true;
        cpu->busError(a, write, fc);
    }
    void access(uint32_t a, int size, bool write, int fc) {
        call();
        const uint32_t low = a & 0xffff;
        const bool prog = (fc & 3) == 2;
        if (rounds && !prog && !write && low == FILLER_DATA && (inRte || rounds == ROUNDS)) {
            if (rounds-- == ROUNDS) cpu->busError(a, write, fc);
            longjmp(out, 1);
        }
        if (watch && !prog && !write && low == watch) watched++;
        if (after < 0) {
            if (flags & ERRORS) {
                const uint32_t bit = prog ? (low >= SUB && low < SUB + 4 ? 1u << 31 : 0)
                                          : (low >= 0x2400 && low < 0x2420 ? 1u << ((low - 0x2400) >> 2) : 0);
                if (bit & ~done && (!(flags & FIFTH) || ++hits == 5)) {
                    done |= bit;
                    cpu->busError(a, write, fc);
                }
            }
            if ((flags & SNOOP_INSIDE) && !prog && !write && low == 0x2400) (void)cpu->cacheSnoopRead(DATA, 16);
            return;
        }
        const bool filler = !prog && low < FILLER_DATA + 4 && low + (uint32_t)size > FILLER_DATA;
        if (after == FETCH && prog && low >= 0x400 && !(low >= SAFE && low < SAFE_END)) error(a, write, fc);
        if (failed) return;
        if ((after == OPERAND || after == LOADED) && filler && !write) error(a, write, fc);
        if (after == OPERAND_WRITE && filler && write) error(a, write, fc);
        if (after == PUSH && write && low >= SSP - 0x800 && low < SSP) error(a, write, fc);
        if (after == RESET_VECTOR && low < 4) error(a, write, fc);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        access(a, size, false, fc);
        return get(a, size);
    }
    void to(uint32_t a, int size, uint32_t v, int fc) {
        access(a, size, true, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { to(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { to(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { to(a, 4, v, fc); }
    int interruptAck(int) override {
        call();
        cpu->setIPL(0);
        if (after == IACK && !failed) error(0xffffffff, false, 7);
        return -1;
    }
    bool locked = false, twice = false, ending = false, leaveLocked = false; // the last two: lockEnds()
    void busLock(bool on) override {
        twice |= on == locked;
        locked = on;
        if (!on && ending) {
            ending = false;
            cpu->addCycles(1000);
            cpu->endRun();
        }
        if (on && leaveLocked) longjmp(out, 1);
        call();
    }
    int portWidth(uint32_t a, int) override {
        call();
        return (flags & PORT8) && (a & 0xf000) == DATA ? 8 : 32;
    }
    bool cacheInhibit(uint32_t a, int) override {
        call();
        return (a & 0xfff0) == FILLER_DATA;
    }
    void resetDevices() override { call(); }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        call();
        if (after < 0 && (flags & FPU)) return fpu.cpuSpaceRead(a, size, v);
        if (after == COPROCESSOR && !(a & 0xf0000)) { // a BKPT of the program: NOP
            v = 0x4e71;
            return true;
        }
        note('R', a);
        if (after < 0 && (flags & REFUSED)) return false;
        if ((a & 0xf0000) == 0x10000) { // CALLM, RTM: the access status is 1
            v = 1;
            return true;
        }
        if ((flags & COP_ERROR) && ++copCalls == 2) cpu->busError(a, false, 7);
        switch (a & 0x1f) {
        case 0: // the response: evaluate the address and transfer 4 bytes to the coprocessor, then no more
            v = ++copReads & 1 ? 0x9504 : after < 0 && (flags & COP_POST) ? 0x1e00 | 11 : 0x0802;
            break;
        case 4: v = 0x1f18; break;    // save: an idle frame
        case 6: v = copLast; break;   // restore: the format word is taken
        default: v = 0; break;
        }
        if (size == 2) v &= 0xffff;
        return true;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        call();
        if (after < 0 && (flags & FPU)) return fpu.cpuSpaceWrite(a, size, v);
        note('W', a);
        copLast = v;
        return after >= 0 || !(flags & REFUSED);
    }
};

int group(Model m) {
    switch (m) {
    case Model::M68000: return 0;
    case Model::M68010: return 1;
    case Model::M68020:
    case Model::M68EC020: return 2;
    case Model::M68030:
    case Model::M68EC030: return 3;
    case Model::M68040:
    case Model::M68LC040:
    case Model::M68EC040: return 4;
    default: return 6;
    }
}
bool paged(Model m) { return m != Model::M68EC030 && m != Model::M68EC040 && m != Model::M68EC060; }
const char* modelName(Model m) {
    static const char* const names[] = {"68000", "68010", "68020", "68EC020", "68030", "68EC030",
                                        "68040", "68LC040", "68EC040", "68060", "68LC060", "68EC060"};
    return names[(int)m];
}

struct Case {
    Model model;
    const Program* program;
    int way, after;
    bool throws;
    unsigned leaveAt;
};
void failure(const Case& c, const char* what, unsigned long got = 0) {
    if (failures++ < 40)
        printf("  %s, %s, %s, call %u left with %s, then %s: %s (%lx)\n", modelName(c.model), c.program->name,
               wayNames[c.way], c.leaveAt, c.throws ? "an exception" : "longjmp()", afterNames[c.after], what, got);
}

const size_t BLOCK_SIZE = 512 * 1024;
struct Rig {
    Mem mem;
#ifdef YAC68K_WITH_68040
    m68k::M68040Unit unit040;
    m68k::M68040Fpu fpu040;
#endif
#ifdef YAC68K_WITH_68060
    m68k::M68060Unit unit060;
    m68k::M68060Fpu fpu060;
#endif
    alignas(void*) unsigned char ext[m68k::Cpu::extensionSize(0)];
    m68k::CpuState state;
    m68k::Cpu cpu;
    Rig() : cpu(&mem) { mem.cpu = &cpu; }

    void words(uint32_t a, const std::vector<uint16_t>& w) {
        for (uint16_t v : w) mem.put(a, 2, v), a += 2;
    }
    // MOVE.W $3000.W,D1 (or MOVE.W (A0),$3000.W) everywhere, so that the CPU makes this access wherever it goes on.
    // From the second word it is MOVE.W D0,D0 and then the same
    void fill(const Case& c, uint32_t from, uint32_t to) {
        const uint32_t move = c.after == OPERAND_WRITE ? 0x31d00000 : 0x32380000;
        for (uint32_t a = from; a < to; a += 4) mem.put(a, 4, move | FILLER_DATA);
    }
    bool start(const Case& c, unsigned char* blocks) {
        const int g = group(c.model);
        const unsigned flags = mem.flags = c.program->flags;
        fill(c, 0, 0x10000);
        for (int v = 0; v < 256; v++) mem.put(4 * (uint32_t)v, 4, handler(v));
        mem.put(0, 4, SSP);
        mem.put(4, 4, CODE);
        const uint16_t RTE = 0x4e73;
        if (g) words(handler(2), {RTE}); // (the 68000 cannot go on)
        if (flags & COP_DONE) words(handler(2), {0x08af, 0x0000, 0x000a, RTE}); // BCLR #0,10(SP)
        words(handler(9), {RTE});
        words(handler(27), {RTE});
        words(handler(33), {RTE});
        words(handler(4), {0x54af, 0x0002, RTE});  // ADDQ.L #2,2(SP): after BKPT
        words(handler(11), {0x58af, 0x0002, RTE}); // ADDQ.L #4,2(SP): after an instruction of the coprocessor
        words(SUB, {0x4e75});
        words(MODULE, {0x6000, 0x06c6}); // its data pointer in D6; RTM D6
        if (g == 2 && c.program->words[0] == 0x06d0) {
            mem.put(DATA, 4, 0x01000000);
            mem.put(DATA + 4, 4, MODULE);
        }
        std::vector<uint16_t> w = c.program->words;
        w.insert(w.begin(), (uint16_t)(!(flags & FIFTH) ? 0x7e01 : flags & ERRORS ? 0x7e05 : 0x7e0a)); // MOVEQ #1,D7
        w.push_back(0x5347);         // SUBQ.W #1,D7; BPL to the word after MOVEQ
        w.push_back((uint16_t)(0x6a00 | ((2 - 2 * (int)w.size() - 2) & 0xff)));
        words(CODE, w);

#ifdef YAC68K_WITH_68040
        if (g == 4) cpu.set68040(&unit040, &fpu040);
#endif
#ifdef YAC68K_WITH_68060
        if (g == 6) cpu.set68060(&unit060, &fpu060);
#endif
        if (!cpu.setModel(c.model)) return false;
        if (c.way >= RUN_1_BLOCKS) {
#ifdef YAC68K_WITH_68060
            if (g == 6 && !unit060.setBlockMemory(blocks, BLOCK_SIZE)) return false;
#endif
            if (g == 3 && !cpu.setBlockMemory(blocks, BLOCK_SIZE)) return false;
        }
        const bool caches = (flags & CACHES) || c.way >= RUN_1_BLOCKS; // (blocks need the instruction cache)
        if (g) {
            m68k::ControlRegisters r;
            cpu.getControlRegisters(r);
            r.sfc = r.dfc = flags & SPACE7 ? 7 : 5;
            if (caches && g == 2) r.cacr = 1;
            if (caches && g == 3) r.cacr = flags & CACHES ? 0x1111 : 0x11;
            if (caches && g > 3) r.cacr = flags & CACHES ? 0x80008000 : 0x8000;
            if (g == 6 && (flags & STORE_BUFFER)) r.cacr |= 0x20000000;
            if (!cpu.setControlRegisters(r)) return false;
        }
        if (flags & BURST) {
            m68k::BusClass k;
            k.portWidth = 32;
            k.termination = 2;
            if (!cpu.setExtension(ext, sizeof ext) || !cpu.setBusClass(1, k)) return false;
            if (!cpu.setPageClass(0, 1, 1)) return false;
        } else if (g == 3 && (c.way == RUN_1_BLOCKS || c.way == RUN_BLOCKS_STEP)) { // blocks call the Bus themselves
            m68k::BusClass k;
            k.portWidth = 32;
            if (!cpu.setExtension(ext, sizeof ext) || !cpu.setBusClass(1, k)) return false;
            if (!cpu.setPageClass(0, 1, 1)) return false;
        }
        if (flags & TABLES_ON) {
            // Every address is valid, as the memory comes again every 64 KB: an instruction that is made of what is
            // left of another one can have any address
            if (g == 3) { // 4 KB pages, two levels of 4 bits after 12 that are ignored
                for (uint32_t p = 0; p < 16; p++) {
                    mem.put(TABLES + 4 * p, 4, (TABLES + 0x400) | 2);
                    mem.put(TABLES + 0x400 + 4 * p, 4, p << 12 | 1);
                }
                m68k::MmuRegisters r;
                cpu.getMmuRegisters(r);
                r.crp = r.srp = (uint64_t)0x7fff0002 << 32 | TABLES;
                r.tc = 0x80cc4400;
                if (!cpu.setMmuRegisters(r)) return false;
            } else {
                for (uint32_t p = 0; p < 128; p++) {
                    mem.put(TABLES + 4 * p, 4, (TABLES + 0x200) | 2);
                    mem.put(TABLES + 0x200 + 4 * p, 4, (TABLES + 0x400) | 2);
                    if (p < 64) mem.put(TABLES + 0x400 + 4 * p, 4, (p & 15) << 12 | (flags & COPYBACK ? 0x20 : 0) | 1);
                }
            }
        }
        const uint32_t dtt0 = (flags & COPYBACK) && !(flags & TABLES_ON) ? 0x0000c020 : 0;
        const uint32_t root = flags & TABLES_ON ? TABLES : 0, tc = flags & TABLES_ON ? 0x8000 : 0;
        (void)dtt0, (void)root, (void)tc;
#ifdef YAC68K_WITH_68040
        if (g == 4) {
            m68k::Mmu040Registers r;
            cpu.getMmu040Registers(r);
            r.dtt0 = dtt0, r.urp = r.srp = root, r.tc = tc;
            if (!cpu.setMmu040Registers(r)) return false;
        }
#endif
#ifdef YAC68K_WITH_68060
        if (g == 6) {
            m68k::Mmu060Registers r;
            cpu.getMmu060Registers(r);
            r.dtt0 = dtt0, r.urp = r.srp = root, r.tc = tc;
            if (!cpu.setMmu060Registers(r)) return false;
        }
#endif
        m68k::Registers r;
        cpu.getRegisters(r);
        for (int i = 0; i < 7; i++) r.a[i] = DATA + 0x100 * (uint32_t)i;
        r.d[5] = 0x80000000; // BUSCR: L
        r.d[6] = 0x1919;     // CACR of the 68030: all on, and clear
        r.ssp = SSP;
        r.usp = SSP - 0x1000;
        r.sr = (uint16_t)(0x2000 | (flags & TRACE ? 0x8000 : 0));
        r.pc = CODE;
        if (g == 3 && c.way >= RUN_1_BLOCKS) { // its blocks are for code in fast pages: the same memory at $10000
            cpu.setFastPage(true, 1, mem.m, nullptr);
            r.pc += 0x10000;
        }
        r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
        r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
        cpu.setRegisters(r);
        cpu.saveState(state);
        if (flags & IRQ) cpu.setIPL(3);
        return true;
    }
    void go(int way) {
        if (way == STEP || way == RUN_BLOCKS_STEP) (void)cpu.step();
        else (void)cpu.run(1);
    }
    void first(const Case& c) {
        if (mem.flags & RESET) cpu.reset();
        const int steps = mem.flags & (ERRORS | TRACE | IRQ) ? 60 : 40;
        if (c.way == RUN || c.way >= RUN_BLOCKS) (void)cpu.run(1500);
        else
            for (int i = 0; i < steps; i++) go(c.way);
        if (mem.flags & SNOOP) (void)cpu.cacheSnoopRead(DATA, 16);
    }
    bool leaves(const Case& c) { // whether the call was made
        if (setjmp(mem.out)) return true;
#if CAN_THROW
        try {
            first(c);
        } catch (const Left&) {
            return true;
        }
#else
        first(c);
#endif
        return false;
    }

    // The frame of the bus error: an instruction fetch or not, and the address of a data access
    void frame(const Case& c) {
        mem.after = NOTHING;
        mem.flags = 0;
        if (!cpu.cacheSnoopRead(0, 0xffffffff)) failure(c, "cacheSnoopRead()"); // the frame can be in the cache only
        m68k::Registers r;
        cpu.getRegisters(r);
        const uint32_t sp = r.ssp;
        bool data = false;
        uint32_t address = 0;
        const int g = group(c.model);
        if (g == 0) data = (mem.get(sp, 2) & 3) == 1, address = mem.get(sp + 2, 4);
        if (g == 1) data = (mem.get(sp + 8, 2) & 3) == 1, address = mem.get(sp + 0xa, 4);
        if (g == 2 || g == 3) data = mem.get(sp + 0xa, 2) & 0x100, address = mem.get(sp + 0x10, 4);
        if (g == 4) data = (mem.get(sp + 0xc, 2) & 3) == 1, address = mem.get(sp + 0x14, 4);
        if (g == 6) data = (mem.get(sp + 0xc, 2) & 3) == 1, address = mem.get(sp + 8, 4);
        if (g && (mem.get(sp + 6, 2) & 0xfff) != 8) failure(c, "the format word", mem.get(sp + 6, 2));
        const uint32_t ssw = mem.get(sp + 0xa, 2);
        if (c.after == FETCH) {
            // 68020, 68030: DF can be set beside FC or FB, of an operand that RTE of an earlier frame had to read again
            if (g == 2 || g == 3) data = (ssw & 0x100) && !(ssw & 0xc000) && (ssw & 3) != 2;
            if (data) failure(c, "the frame is not of a fetch", ssw);
        } else {
            if (!data) failure(c, "the frame is not of an operand", ssw);
            else if ((g == 2 || g == 3) && (ssw & 0x80)) failure(c, "the frame is of a locked operand", ssw);
            else if ((address & 0xffff) != FILLER_DATA) failure(c, "the address in the frame", address);
        }
    }

    // go() for the MOVE.W $3000.W,D1 of fill(): if it ends, D1 has the word
    bool filler(m68k::Registers& r) const {
        cpu.getRegisters(r);
        return r.prefetch[0] == 0x3238 && r.prefetch[1] == FILLER_DATA;
    }
    // MOVE.W (A0),$3000.W with a bus error of its write: RTE does not make the read again (68010 to 68030)
    void resumeWrite(const Case& c) {
        m68k::Registers r;
        cpu.getRegisters(r);
        mem.watch = r.a[0] & 0xffff;
        mem.watched = 0;
        go(c.way);
        mem.watch = 0;
        if (mem.watched) failure(c, "RTE makes the read again");
    }
    bool moveFailed = false; // it was this MOVE that got the bus error
    void goSure(const Case& c) {
        m68k::Registers r, after;
        const bool move = filler(r), before = mem.failed;
        go(c.way);
        moveFailed |= (move || (r.prefetch[0] == 0x31d0 && r.prefetch[1] == FILLER_DATA)) && !before && mem.failed;
        cpu.getRegisters(after);
        if (move && after.pc == r.pc + 4 && (after.d[1] & 0xffff) != mem.get(FILLER_DATA, 2))
            failure(c, "MOVE without its operand", after.d[1]);
        if (r.prefetch[0] == 0x5286 && after.pc == r.pc + 2 && after.d[6] != r.d[6] + 1)
            failure(c, "ADDQ was not executed");
        // 68020, 68030: under the frame of the fetch, $A or $B, is not that of a trace
        if (c.after == FETCH && c.way == STEP && (c.program->flags & COP_POST) && !before && after.pc == SAFE &&
            (r.sr & 0xf000) == 0x2000 &&
            (int32_t)(r.ssp - after.ssp) > (mem.get(after.ssp + 6, 2) >> 12 == 0xa ? 0x20 : 0x5c))
            failure(c, "two exceptions", r.ssp - after.ssp);
    }
    // RTE from the bus error of that MOVE (not on the 68000): it gets the word now
    void resume(const Case& c) {
        mem.put(FILLER_DATA, 2, MARK); // (what is left of the program may have written there)
        for (int i = 0; i < 6; i++) go(c.way);
        m68k::Registers r;
        cpu.getRegisters(r);
        if ((r.d[1] & 0xffff) != MARK) failure(c, "RTE does not complete the MOVE", r.d[1]);
    }
    // The next FMOVE.S (A0),FP0 has its dialog from the start. Before it, what the CPU had fetched already
    void coprocessor(const Case& c) {
        m68k::Registers r;
        for (int i = 0; i < 600 && !cpu.halted(); i++) {
            // The program or its handler can go on in the instruction cache
            if (i == 300) (void)cpu.setCacheDisabled(true);
            cpu.getRegisters(r);
            if (r.prefetch[0] == 0xf210 && r.prefetch[1] == 0x4400) {
                mem.dialog[0] = 0;
                mem.copReads = 0;
                for (int k = 0; k < 6 && strlen(mem.dialog) < 12; k++) go(c.way);
                if (!strncmp(mem.dialog, "W0aR00W10R00", 12)) return;
                if (cpu.pc() == SAFE && !mem.dialog[0]) continue; // a bus error of the program, still to be taken
                failure(c, "the dialog of the next instruction");
                if (failures < 40) printf("    %s, PC %x\n", mem.dialog, (unsigned)cpu.pc());
                return;
            }
            go(c.way);
        }
        failure(c, cpu.halted() ? "halted" : "no coprocessor instruction", cpu.pc());
    }

    void second(const Case& c) {
        if (c.after == FETCH || c.after == COPROCESSOR) cpu.setFastPage(true, 1, nullptr, nullptr);
        fill(c, CODE, DATA); // the program has ended: no loop, and no handler that returns to it
        fill(c, handler(0), handler(256));
        mem.put(8, 4, SAFE);
        mem.after = c.after;
        mem.copCalls = 2; // no error of the program any more
        if (c.after == COPROCESSOR) {
            for (uint32_t a = 0x400; a < DATA; a += 4) mem.put(a, 4, 0xf2104400);
            for (uint32_t a = handler(0); a < handler(256); a += 4) mem.put(a, 4, 0xf2104400);
            for (uint32_t a = SAFE; a < 0x10000; a += 4) mem.put(a, 4, 0xf2104400);
            return coprocessor(c);
        }
        mem.put(FILLER_DATA, 2, MARK);
        words(SAFE, {0x4e73}); // RTE
        if (c.after == RESET_VECTOR) {
            cpu.reset();
            if (!cpu.halted()) failure(c, "a bus error of the vector does not halt it");
            cpu.reset();
            if (cpu.halted() || cpu.pc() != CODE) failure(c, "PC after another reset()", cpu.pc());
            return;
        }
        if (c.after == LOADED && !cpu.loadState(state)) return failure(c, "loadState() refused");
        // Also to end LPSTOP
        if (c.after == IACK || c.after == PUSH || ((mem.flags & IRQ) && group(c.model) == 6)) cpu.setIPL(7);
        else if (mem.flags & IRQ) cpu.setIPL(3); // again: an interrupt that was left in its acknowledge cycle is over
        const uint32_t want = c.after == IACK ? handler(24) : SAFE;
        for (int i = 0; i < 600; i++) {
            // The loop of the program can go on in the instruction cache, with any count
            if (i == 300 && !mem.failed) (void)cpu.setCacheDisabled(true);
            goSure(c);
            if (cpu.halted()) {
                // A bus error of the program that is still to be taken comes before the interrupt: that push is its own
                if (c.after == PUSH && (mem.flags & ERRORS) && mem.failed) return;
                return failure(c, "halted");
            }
            if (mem.failed && cpu.pc() >= want && cpu.pc() < want + 16) {
                const int g = group(c.model);
                if (c.after == PUSH && (g == 2 || g == 3)) { // (TAS and CAS that were left begin again after it)
                    mem.after = NOTHING;
                    (void)cpu.cacheSnoopRead(0, 0xffffffff);
                    m68k::Registers r;
                    cpu.getRegisters(r);
                    if (mem.get(r.ssp + 0xa, 2) & 0x80) failure(c, "the frame is of a locked operand");
                }
                if (c.after == OPERAND || c.after == OPERAND_WRITE || c.after == FETCH || c.after == LOADED) frame(c);
                if ((c.after == OPERAND || c.after == LOADED) && moveFailed && g >= 1 &&
                    !(c.program->flags & (TRACE | IRQ)))
                    resume(c);
                if (c.after == OPERAND_WRITE && moveFailed && g >= 1 && g <= 3 &&
                    !(c.program->flags & (TRACE | IRQ)))
                    resumeWrite(c);
                return;
            }
            if (!mem.failed && (c.program->flags & SURE) && cpu.pc() >= SAFE && cpu.pc() < SAFE + 4)
                return failure(c, "a bus error of nothing");
        }
        if (c.after == PUSH && (mem.flags & COPYBACK) && !mem.failed) return; // the stack is in the data cache
        failure(c, mem.failed ? "the handler does not run" : "no bus error", cpu.pc());
    }
};

// One program with one way to run: each of its calls leaves once, and at last none
void sweep(Case c, unsigned only) {
    static std::unique_ptr<unsigned char[]> blocks(new unsigned char[BLOCK_SIZE]);
    for (c.leaveAt = only ? only : 1; c.leaveAt < 400; c.leaveAt++) {
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, blocks.get())) return failure(c, "the program cannot start");
        rig->mem.leaveAt = c.leaveAt;
        rig->mem.throws = c.throws;
        rig->mem.counting = true;
        const bool left = rig->leaves(c);
        rig->mem.counting = false;
        runs++;
        lefts += left;
        rig->second(c);
        if (rig->mem.locked) failure(c, "the bus is still locked");
        if (rig->mem.twice) failure(c, "busLock() with the state that it has");
        if (only) printf("  left: %d\n", left);
        if (!left || only) return;
    }
}

// Many leaves in an instruction that RTE runs again after a bus error, with the same frame each time: the core counts
// how many RTEs it is in, and allows 8
void repeated(Model model) {
    const Program move = {"RTE of a bus error, left eleven times", ANY, 0, {0x3210}}; // MOVE.W (A0),D1
    const Case c = {model, &move, STEP, OPERAND, false, 0};
    std::unique_ptr<Rig> rig(new Rig);
    if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
    Mem& mem = rig->mem;
    for (uint32_t a = CODE + 4; a < SUB; a += 2) mem.put(a, 2, 0x4e73);
    mem.rounds = Mem::ROUNDS;
    m68k::Registers start;
    rig->cpu.getRegisters(start);
    start.a[0] = FILLER_DATA;
    rig->cpu.setRegisters(start);
    uint8_t frame[92];
    bool framed = false;
    for (volatile int i = 0; i < 200 && mem.rounds && !rig->cpu.halted(); i = i + 1) {
        m68k::Registers r;
        rig->cpu.getRegisters(r);
        mem.inRte = r.prefetch[0] == 0x4e73;
        if (mem.inRte) {
            const uint32_t at = r.ssp & 0xffff;
            if (framed) memcpy(mem.m + at, frame, sizeof frame);
            else memcpy(frame, mem.m + at, sizeof frame);
            framed = true;
        }
        if (r.pc >= handler(3) && r.pc < handler(256)) return failure(c, "another exception", r.pc);
        if (!setjmp(mem.out)) (void)rig->cpu.step();
    }
    if (mem.rounds) return failure(c, "the reads were not made", (unsigned long)mem.rounds);
    runs++;
    rig->second(c);
}

// Goes on at SAFE, with other words there; each call is one step()
bool goOn(Rig& rig, const std::vector<uint16_t>& code) {
    rig.words(SAFE, code);
    (void)rig.cpu.cacheSnoopWrite(0, 0xffffffff);
    m68k::Registers r;
    rig.cpu.getRegisters(r);
    r.pc = SAFE;
    r.sr = 0x2000;
    r.ssp = SSP;
    r.a[0] = r.a[1] = DATA;
    r.prefetch[0] = code[0];
    r.prefetch[1] = code[1];
    rig.cpu.setRegisters(r);
    return !rig.cpu.halted();
}

// loadState() after a traced exception of a coprocessor that was left: no trace comes with a bus error of a fetch
void traceLeft(Model model) {
    const Program move = {"loadState() after an exception and trace", M23, COP_POST | TRACE, {0xf210, 0x4400}};
    const Program nops = {"NOP", M23, 0, {0x4e71, 0x4e71, 0x4e71}};
    std::unique_ptr<Rig> plain(new Rig);
    const Case p = {model, &nops, STEP, FETCH, false, 0};
    if (!plain->start(p, nullptr)) return failure(p, "the program cannot start");
    for (unsigned at = 1; at < 120; at++) {
        const Case c = {model, &move, STEP, FETCH, false, at};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        rig->mem.leaveAt = at;
        rig->mem.counting = true;
        (void)rig->leaves(c);
        rig->mem.counting = false;
        rig->words(CODE, {0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71});
        rig->mem.put(8, 4, SAFE);
        rig->mem.after = FETCH;
        if (!rig->cpu.loadState(plain->state)) return failure(c, "loadState() refused");
        for (int i = 0; i < 20 && rig->cpu.pc() != SAFE; i++) (void)rig->cpu.step();
        m68k::Registers r;
        rig->cpu.getRegisters(r);
        if (r.pc != SAFE) failure(c, "no bus error", r.pc);
        else if (SSP - r.ssp > (rig->mem.get(r.ssp + 6, 2) >> 12 == 0xa ? 0x20u : 0x5cu)) {
            failure(c, "two exceptions", SSP - r.ssp);
        }
        runs++;
    }
}

// A table search of the 68040 or 68060 that was left: bus cycles after it are not timed as those of a search
void searchLeft(Model model) {
    const Program move = {"the clocks after a table search", M46, TABLES_ON, {0x2010, 0x2280}};
    uint64_t usualClocks = 0;
    for (unsigned at = 0; at < 40; at++) { // 0: nothing leaves
        const Case c = {model, &move, STEP, OPERAND, false, at};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        rig->mem.leaveAt = at;
        rig->mem.counting = true;
        (void)rig->leaves(c);
        rig->mem.counting = false;
        bool ready = true;
#ifdef YAC68K_WITH_68040
        if (group(model) == 4) ready = rig->cpu.setMmu040Registers(m68k::Mmu040Registers());
#endif
#ifdef YAC68K_WITH_68060
        if (group(model) == 6) ready = rig->cpu.setMmu060Registers(m68k::Mmu060Registers());
#endif
        if (!ready || !goOn(*rig, {0x4e71, 0x4e71, 0x4e71, 0x2010, 0x2280, 0x2010, 0x2280, 0x4e71, 0x4e71, 0x4e71}))
            return failure(c, "it cannot go on");
        for (int i = 0; i < 2; i++) (void)rig->cpu.step();
        const uint64_t before = rig->cpu.cycles();
        for (int i = 0; i < 6; i++) (void)rig->cpu.step();
        const uint64_t clocks = rig->cpu.cycles() - before;
        if (!at) usualClocks = clocks;
        if (clocks != usualClocks) failure(c, "other clocks", (unsigned long)clocks);
        runs++;
    }
}

// The busLock(false) at the start of the next step() or run() is a callback like any other: addCycles() counts in what
// the call returns, and endRun() ends run()
void lockEnds(Model model) {
    const Program tas = {"TAS, addCycles(), endRun()", M2UP, 0, {0x4ad0}};
    for (int way = STEP; way <= RUN; way += RUN - STEP) {
        const Case c = {model, &tas, way, OPERAND, false, 1};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        if (!setjmp(rig->mem.out)) {
            for (int i = 0; i < 40 && !rig->mem.locked; i++) {
                rig->mem.leaveLocked = true;
                (void)rig->cpu.step();
            }
        }
        rig->mem.leaveLocked = false;
        if (!rig->mem.locked) return failure(c, "TAS has not locked the bus");
        if (!goOn(*rig, {0x60fe, 0x60fe})) return failure(c, "it cannot go on"); // BRA to itself
        rig->mem.ending = true;
        const uint64_t before = rig->cpu.cycles();
        const int64_t clocks = way == STEP ? rig->cpu.step() : rig->cpu.run(100000);
        if (rig->mem.ending) failure(c, "no busLock(false)");
        if ((uint64_t)clocks != rig->cpu.cycles() - before) failure(c, "other clocks", (unsigned long)clocks);
        if (clocks < 1000 || clocks > 2000) failure(c, "endRun() is ignored", (unsigned long)clocks);
        runs++;
    }
}

// reset() after a run() that was left: endRun() before it or after it has no effect on the next step()
void requestLeft(Model model) {
    const Program move = {"endRun() and reset()", ANY, 0, {0x2010}};
    for (int later = 0; later < 2; later++) {
        const Case c = {model, &move, RUN, OPERAND, false, 3};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        rig->mem.leaveAt = c.leaveAt;
        rig->mem.counting = true;
        if (!rig->leaves(c)) return failure(c, "run() was not left");
        if (!later) rig->cpu.endRun();
        rig->cpu.reset();
        if (later) rig->cpu.endRun();
        (void)rig->cpu.step(); // MOVEQ #1,D7
        if (rig->cpu.pc() != CODE + 2) failure(c, later ? "endRun() after it" : "endRun() before it", rig->cpu.pc());
        runs++;
    }
}

// The same for a reset() that the busLock(false) of the 68060's LOCK leaves. (What was wrong shows only in a build with
// YAC68K_CHECK_ATTENTION)
void resetLeft(Model model) {
    const Program lock = {"BUSCR, reset()", M6, 0, {0x4e7b, 0x5008, 0x2010, 0x2280}}; // as "BUSCR"
    const Case c = {model, &lock, RUN, OPERAND, false, 0};
    std::unique_ptr<Rig> rig(new Rig);
    if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
    rig->mem.leaveLocked = true;
    if (!setjmp(rig->mem.out)) (void)rig->cpu.run(1500);
    rig->mem.leaveLocked = false;
    if (!rig->mem.locked) return failure(c, "the bus is not locked");
    rig->cpu.endRun();
    rig->mem.calls = 0;
    rig->mem.leaveAt = 1; // busLock(false)
    rig->mem.counting = true;
    if (!setjmp(rig->mem.out)) rig->cpu.reset();
    if (rig->mem.counting || rig->mem.locked) return failure(c, "reset() was not left there");
    (void)rig->cpu.step();
    rig->cpu.reset();
    (void)rig->cpu.step(); // MOVEQ #1,D7
    if (rig->cpu.pc() != CODE + 2) failure(c, "step() after another reset()", rig->cpu.pc());
    runs++;
}

// setRegisters(), loadState() and setModel() end an acknowledge cycle that was left at once, not only the next step():
// saveState() does not show it (CpuState::inIack). Nor the PC for a fault frame (faultPc), but setModel() keeps that
void stateLeft(Model model) {
    static std::unique_ptr<unsigned char[]> blocks(new unsigned char[BLOCK_SIZE]);
    const int g = group(model);
    const Model other = model != Model::M68000 ? Model::M68000 : Model::M68010;
    for (const Program& p : programs()) {
        if (!(p.models & (g == 6 ? M6 : 1u << g)) || ((p.flags & TABLES_ON) && !paged(model))) continue;
        for (int way : {(int)STEP, (int)RUN_BLOCKS_STEP}) {
            if (way == RUN_BLOCKS_STEP && g != 3) continue;
            for (int then = 0; then < 3; then++) {
                bool left = true;
                for (unsigned at = 1; left && at < 400; at++) {
                    const Case c = {model, &p, way, OPERAND, false, at};
                    std::unique_ptr<Rig> rig(new Rig);
                    if (!rig->start(c, blocks.get())) return failure(c, "the program cannot start");
                    rig->mem.leaveAt = at;
                    rig->mem.counting = true;
                    left = rig->leaves(c);
                    rig->mem.counting = false;
                    m68k::Registers r;
                    rig->cpu.getRegisters(r);
                    if (then == 0) rig->cpu.setRegisters(r);
                    else if (then == 1 && !rig->cpu.loadState(rig->state)) failure(c, "loadState() refused");
                    else if (then == 2 && !rig->cpu.setModel(other)) break; // (not in this build)
                    m68k::CpuState s;
                    rig->cpu.saveState(s);
                    static const char* const names[] = {"setRegisters()", "loadState()", "setModel()"};
                    if (s.inIack) failure(c, names[then], 1);
                    if (then < 2 && s.faultPc != rig->state.faultPc) failure(c, names[then], s.faultPc);
                    runs++;
                }
            }
        }
    }
}

// A buffered write of the 68060 that has failed, whose access error was to come after the instruction: it does not come
// after the CPU was another model for a step
void writeLeft(Model model) {
    if (!m68k::Cpu::modelAvailable(Model::M68020)) return;
    // MOVEM.L D0-D3,$2404
    const Program p = {"a failed write, then two changes of model", M6, ERRORS | STORE_BUFFER, {0x48f9, 0x000f, 0, 0x2404}};
    for (unsigned at = 1; at < 60; at++) {
        const Case c = {model, &p, STEP, OPERAND, false, at};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        rig->mem.leaveAt = at;
        rig->mem.counting = true;
        const bool left = rig->leaves(c);
        rig->mem.counting = false;
        if (!left) return;
        rig->mem.flags = 0; // no more bus errors
        for (uint32_t a = CODE; a < DATA; a += 2) rig->mem.put(a, 2, 0x4e71);
        rig->mem.put(handler(2), 2, 0x4e71); // not RTE: the exception shows in the PC and SSP
        if (!rig->cpu.setModel(Model::M68020)) return failure(c, "setModel()");
        (void)rig->cpu.step();
        m68k::Registers r;
        rig->cpu.getRegisters(r);
        if (r.pc < CODE || r.pc >= SUB) continue; // in a handler (an RTE that was left: its frame is not one of the 68020)
        const uint32_t ssp = r.ssp;
        if (!rig->cpu.setModel(model)) return failure(c, "setModel()");
        for (int i = 0; i < 4; i++) (void)rig->cpu.step();
        rig->cpu.getRegisters(r);
        if (r.ssp != ssp || r.pc < CODE || r.pc >= DATA) failure(c, "an exception", r.pc);
        runs++;
    }
}

// LOCK of the 68060. With LE in the BUSCR the next write ends it, whatever was left in it. Without, it stays until L is
// cleared, and TAS changes nothing; after L is cleared, TAS has its own lock
void lockLeft(Model model, bool le) {
#ifdef YAC68K_WITH_68060
    // MOVEC D5,BUSCR; MOVE.L D0,(A0); MOVE.L D0,1(A1); BFINS D0,2(A0){7:32}; TAS (A0); MOVEC D6,BUSCR; TAS (A0)
    const Program lock = {le ? "L and LE" : "L", M6, 0, {0x4e7b, 0x5008, 0x2080, 0x2340, 0x0001, 0xefe8, 0x01c0,
                                                         0x0002, 0x4ad0, 0x4e7b, 0x6008, 0x4ad0}};
    for (unsigned at = 1; at < 80; at++) {
        const Case c = {model, &lock, STEP, OPERAND_WRITE, false, at};
        std::unique_ptr<Rig> rig(new Rig);
        if (!rig->start(c, nullptr)) return failure(c, "the program cannot start");
        m68k::Registers r;
        rig->cpu.getRegisters(r);
        r.d[5] = le ? 0xa0000000 : 0x80000000;
        r.d[6] = 0;
        rig->cpu.setRegisters(r);
        Mem& mem = rig->mem;
        mem.leaveAt = at;
        mem.counting = true;
        (void)rig->leaves(c);
        mem.counting = false;
        const bool was = mem.locked;
        m68k::Control060Registers control;
        rig->cpu.getControl060Registers(control);
        const bool holds = control.buscr >> 31;
        // NOP; TAS (A0); MOVE.L D1,(A1)
        if (!goOn(*rig, {0x4e71, 0x4ad0, 0x2280, 0x4e71, 0x4e71, 0x4e71})) return failure(c, "it cannot go on");
        (void)rig->cpu.step();
        if (holds && !le && mem.locked != was) failure(c, "the lock of BUSCR has changed");
        if (!holds && mem.locked) failure(c, "the bus is still locked after NOP");
        for (int i = 0; i < 2; i++) (void)rig->cpu.step();
        if (mem.locked != (holds && !le)) failure(c, "the lock after TAS and MOVE");
        rig->cpu.reset();
        if (mem.locked) failure(c, "the bus is still locked after reset()");
        if (mem.twice) failure(c, "busLock() with the state that it has");
        runs++;
    }
#else
    (void)model, (void)le;
#endif
}

// What runs without arguments. step() with everything that comes after; the other ways with what they do differently
bool usual(Model model, int way, int after, bool throws) {
    const bool first = model == Model::M68000 || model == Model::M68010 || model == Model::M68020 ||
                       model == Model::M68030 || model == Model::M68040 || model == Model::M68060;
    if (throws || !first) return way == STEP && (after == OPERAND || (after == FETCH && !throws));
    if (way == STEP) return true;
    if (way == RUN_1) return after == OPERAND;
    if (way == RUN_1_BLOCKS) return after == FETCH;
    return after == OPERAND || ((after == FETCH || after == OPERAND_WRITE) && way >= RUN_BLOCKS);
}

} // namespace

int main(int argc, char** argv) {
    const bool all = argc > 1;
    if (argc == 2 && !strcmp(argv[1], "all")) argc = 1;
    auto arg = [&](int i, const std::string& name) { return argc <= i || !strcmp(argv[i], "-") || name == argv[i]; };
    for (int n = 0; n <= (int)Model::M68EC060; n++) {
        const Model model = (Model)n;
        if (!m68k::Cpu::modelAvailable(model) || !arg(1, modelName(model))) continue;
        const int g = group(model);
        if (argc == 1) requestLeft(model), stateLeft(model);
        if (g == 6 && argc == 1) writeLeft(model);
        if (g >= 1 && g <= 3 && argc == 1) repeated(model);
        if (g >= 2 && argc == 1) lockEnds(model);
        if ((g == 2 || g == 3) && argc == 1) traceLeft(model);
        if (g >= 4 && argc == 1 && paged(model)) searchLeft(model);
        if (g == 6 && argc == 1) resetLeft(model);
        if (g == 6 && argc == 1) lockLeft(model, true), lockLeft(model, false);
        for (const Program& p : programs()) {
            if (!(p.models & (g == 6 ? M6 : 1u << g)) || !arg(2, p.name)) continue;
            if ((p.flags & TABLES_ON) && !paged(model)) continue;
            for (int way = 0; way < WAYS; way++) {
                if ((way >= RUN_1_BLOCKS && g != 3 && g != 6) || !arg(3, std::to_string(way))) continue;
                for (int after = 0; after < AFTERS; after++) {
                    if (!arg(4, std::to_string(after)) || (after == COPROCESSOR && g != 2 && g != 3)) continue;
                    for (int throws = 0; throws <= CAN_THROW; throws++) {
                        if (!arg(5, throws ? "throw" : "longjmp")) continue;
                        if (!all && !usual(model, way, after, throws != 0)) continue;
                        sweep(Case{model, &p, way, after, throws != 0, 0}, argc > 6 ? (unsigned)atoi(argv[6]) : 0);
                    }
                }
            }
        }
    }
    printf("leave_callback_test: %lu runs, %lu left by a callback, %d failures\n", runs, lefts, failures);
    return failures != 0;
}
