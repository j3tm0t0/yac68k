// MC68060: a CPU that is saved and loaded between two instructions continues exactly as one that runs without
// interruption (yac68k issue #197). Written without looking at the code that saves the state.
// Sources: the README ("Saving and restoring state", "MC68060"), the headers, and the M68060 User's Manual (UM): the
// tables 4-7 to 4-15, CACR 5-5, BUSCR 7-4, exceptions 8-3 to 8-25.
//
// - testPrograms: random programs in two machines with their own memory. One runs on. The other one is saved after each
//   step and loaded into another Cpu with its own M68060Unit and M68060Fpu, which has an older state or is new. After
//   each step the clocks, the calls of the Bus and all registers have to be the same. The programs meet STOP, LPSTOP,
//   trace, interrupts (from outside and in the middle of an instruction), traps, TAS and CAS, BUSCR, bus errors of
//   operands and instructions, the RTE of their frames, FP instructions, and those of the MMU and the caches.
// - testFetchFaults: an instruction fetch that fails, for each cause that the fault status long word names. The frame
//   after a load at every step has to be that of the uninterrupted CPU.
// - testRefused, testDamaged: states that cannot be are refused and change nothing; testVersions: those of older
//   versions; testModels: the states of other models.
//
// What the headers do not declare yet is left out, and is tested as soon as they do: the state of the MMU
// (m68k::Mmu060State), of the caches (Cache060State) and of the FPU (Fpu060State), and the MC68LC060 and MC68EC060.
// Without the state of the MMU no program turns it on, without that of the caches none turns them on, and without that
// of the FPU there are no enabled FP exceptions, FSAVE or FRESTORE. The names are a guess (choice), after the 68040's.
#include <stdio.h>
#include <string.h>

#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif

namespace m68k { // so that the names exist; the headers define the structs, or not yet
struct Mmu060State;
struct Cache060State;
struct Fpu060State;
} // namespace m68k

namespace {

using m68k::CpuState;
using m68k::Model;

int failures = 0;

#define CHECK(cond, ...)                              \
    do {                                              \
        if (!(cond) && ++failures <= 30) {            \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                      \
            printf("\n");                             \
        }                                             \
    } while (0)

struct Random {
    uint64_t s;
    explicit Random(uint64_t seed) : s(seed * 2 + 1) {}
    uint32_t next() { // xorshift64*
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return (uint32_t)(s * 0x2545f4914f6cdd1dull >> 32);
    }
    uint32_t below(uint32_t n) { return next() % n; }
    bool chance(uint32_t percent) { return below(100) < percent; }
};

// ---- What the headers declare ----

template <class T, class = void> struct Complete : std::false_type {};
template <class T> struct Complete<T, typename std::enable_if<(sizeof(T) > 0)>::type> : std::true_type {};

// The fields of a state, without the padding between them
typedef std::vector<uint64_t> Fields;
template <class A> void addAtc(Fields& f, const A& a) {
    f.insert(f.end(), a.tag, a.tag + 64);
    f.insert(f.end(), a.data, a.data + 64);
    f.push_back(a.counter);
}
template <class L> void addLines(Fields& f, const L& l) {
    for (const auto& t : l.tag) f.push_back(t);
    for (const auto& line : l.data) f.insert(f.end(), line, line + 4);
    f.push_back(l.counter);
}

template <class S> struct Functions; // save() and load() of the Cpu or its FPU, and add() of its fields
template <> struct Functions<m68k::Mmu060State> {
    template <class C, class S> static auto save(const C& c, S& s, int) -> decltype((bool)c.saveMmu060State(s)) {
        return c.saveMmu060State(s);
    }
    template <class C, class S> static auto load(C& c, const S& s, int) -> decltype((bool)c.loadMmu060State(s)) {
        return c.loadMmu060State(s);
    }
    template <class S> static void add(Fields& f, const S& s) {
        const auto& r = s.registers;
        for (uint32_t v : {s.version, (uint32_t)s.model, r.tc, r.urp, r.srp, r.itt0, r.itt1, r.dtt0, r.dtt1,
                           s.control.buscr, s.control.pcr, s.fetchFault, (uint32_t)s.lock})
            f.push_back(v);
        addAtc(f, s.inst), addAtc(f, s.data);
    }
};
template <> struct Functions<m68k::Cache060State> {
    template <class C, class S> static auto save(const C& c, S& s, int) -> decltype((bool)c.saveCache060State(s)) {
        return c.saveCache060State(s);
    }
    template <class C, class S> static auto load(C& c, const S& s, int) -> decltype((bool)c.loadCache060State(s)) {
        return c.loadCache060State(s);
    }
    template <class S> static void add(Fields& f, const S& s) {
        f.push_back(s.version), f.push_back((uint64_t)s.model);
        addLines(f, s.inst), addLines(f, s.data);
        const auto& t = s.timing;
        for (uint32_t v : {(uint32_t)t.busBusy, (uint32_t)t.lineBusy, (uint32_t)t.fpuBusy, (uint32_t)t.changed,
                           (uint32_t)t.quick, (uint32_t)t.loaded, (uint32_t)t.pairable, (uint32_t)t.prevChanged,
                           (uint32_t)t.prevQuick, (uint32_t)t.prevLoaded, (uint32_t)t.lastExec, (uint32_t)t.lastAddr,
                           (uint32_t)t.lastStall, (uint32_t)t.lastMem, (uint32_t)t.lastMoveL, (uint32_t)t.lastOpL})
            f.push_back(v);
    }
};
template <> struct Functions<m68k::Fpu060State> {
    template <class C, class S> static auto save(const C& c, S& s, int) -> decltype(c.saveState(s), true) {
        c.saveState(s);
        return true;
    }
    template <class C, class S> static auto load(C& c, const S& s, int) -> decltype((bool)c.loadState(s)) {
        return c.loadState(s);
    }
    template <class S> static void add(Fields& f, const S& s) {
        for (uint32_t v : {s.version, s.fpcr, s.fpsr, s.fpiar, (uint32_t)s.used, (uint32_t)s.pending,
                           (uint32_t)s.waits})
            f.push_back(v);
        for (const auto& x : s.fp) f.push_back(x.signExp), f.push_back(x.mant);
        f.push_back(s.operand.signExp), f.push_back(s.operand.mant);
    }
};

// A state of its own, as raw memory, so that it can be compared, damaged and missing. OF: Cpu or M68060Fpu
template <class S, class OF, bool = Complete<S>::value> struct Part {
    static const bool exists = false;
    bool save(const OF&) { return true; }
    bool load(OF&) const { return true; }
    bool operator==(const Part&) const { return true; }
};
template <class S, class OF> struct Part<S, OF, true> {
    static const bool exists = true;
    S s;
    Part() { memset(static_cast<void*>(&s), 0, sizeof s); }
    bool save(const OF& c) {
        memset(static_cast<void*>(&s), 0, sizeof s); // the padding
        return Functions<S>::save(c, s, 0);
    }
    bool load(OF& c) const { return Functions<S>::load(c, s, 0); }
    bool operator==(const Part& o) const {
        Fields a, b;
        Functions<S>::add(a, s), Functions<S>::add(b, o.s);
        return a == b;
    }
};
typedef Part<m68k::Mmu060State, m68k::Cpu> MmuPart;
typedef Part<m68k::Cache060State, m68k::Cpu> CachePart;
typedef Part<m68k::Fpu060State, m68k::M68060Fpu> FpuPart;
const bool kMmu = MmuPart::exists, kCache = CachePart::exists, kFpu = FpuPart::exists;

// The models of the 68060; M68000 for one that the headers do not have
template <class T> auto lc060(int) -> decltype(T::M68LC060) { return T::M68LC060; }
template <class T> T lc060(long) { return T::M68000; }
template <class T> auto ec060(int) -> decltype(T::M68EC060) { return T::M68EC060; }
template <class T> T ec060(long) { return T::M68000; }
std::vector<Model> models060() {
    std::vector<Model> all;
    for (Model m : {Model::M68060, lc060<Model>(0), ec060<Model>(0)})
        if (m != Model::M68000 && m68k::Cpu::modelAvailable(m)) all.push_back(m);
    return all;
}

// ---- Memory ----

const uint32_t SIZE = 0x80000;
const uint32_t HANDLERS = 0x1000, RETURN = 0x1800, CODE = 0x2000, CODE_END = 0x4000, USP = 0x6000, SSP = 0x7000;
const uint32_t ROOT = 0x8000, POINTERS = 0x8200, LOW = 0x8400, HIGH = 0x8500;
const uint32_t DATA = 0x40000, PAGES = 48; // logical addresses of the data, in pages of 4 Kbytes
const uint16_t NOP = 0x4e71, RTE = 0x4e73;

uint32_t handler(uint32_t vector) { return HANDLERS + 4 * vector; }

class Memory : public m68k::Bus {
public:
    std::vector<uint8_t> bytes;
    std::vector<uint32_t> calls;
    m68k::Cpu* cpu = nullptr;
    uint32_t failAt = 1;            // a bus error at each access to this long word (1: none)
    int raiseIn = 0, raise = 0;     // the interrupt level that the raiseIn-th access from now requests
    long errors = 0, acknowledged = 0;
    Memory() : bytes(SIZE) {}
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | bytes[(a + (uint32_t)i) % SIZE];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) bytes[(a + (uint32_t)i) % SIZE] = (uint8_t)v;
    }
    void log(uint32_t kind, uint32_t a, uint32_t v, int fc) {
        calls.push_back(kind << 4 | (uint32_t)fc);
        calls.push_back(a);
        calls.push_back(v);
    }
    void access(uint32_t kind, uint32_t a, int size, uint32_t v, int fc) {
        log(kind, a, v, fc);
        if (raiseIn > 0 && --raiseIn == 0) cpu->setIPL(raise);
        if (!(failAt & 1) && (failAt - a < (uint32_t)size || a - failAt < 4)) {
            errors++;
            cpu->busError(a, kind >= 8, fc);
        }
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        access((uint32_t)size, a, size, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        access(8 | (uint32_t)size, a, size, v, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool on) override { log(16, 0, on, 0); }
    void resetDevices() override { log(17, 0, 0, 0); }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t&) override {
        log(18, a, (uint32_t)size, 7);
        return false;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        log(19, a, v, size);
        return false;
    }
    int interruptAck(int level) override {
        log(20, 0, (uint32_t)level, 7);
        acknowledged++;
        cpu->setIPL(0);
        return -1; // autovector
    }
};

// Vectors, handlers, and tables that map the first 256 Kbytes to themselves (UM 4-7 to 4-15)
void prepare(Memory& m) {
    for (uint32_t v = 0; v < 256; v++) {
        m.put(4 * v, 4, handler(v));
        const bool returns = v == 9 || (v >= 24 && v < 48); // trace, interrupts, TRAP
        m.put(handler(v), 2, returns ? RTE : NOP);          // the others end here (Machine::resume())
        m.put(handler(v) + 2, 2, NOP);
    }
    m.put(0, 4, SSP);
    m.put(4, 4, CODE);
    m.put(RETURN, 2, RTE);
    m.put(RETURN + 2, 2, NOP);
    m.put(ROOT, 4, POINTERS | 0xa);
    m.put(POINTERS, 4, LOW | 0xa);
    m.put(POINTERS + 4, 4, HIGH | 0xa);
    for (uint32_t p = 0; p < 64; p++) m.put(LOW + 4 * p, 4, p << 12 | 0x59); // noncachable, U and M set, resident
}

// ---- A Cpu with what belongs to it ----

struct States {
    CpuState cpu;
    m68k::Mmu060Registers mmuRegisters;
    m68k::Control060Registers control;
    m68k::M68060FpuRegisters fpuRegisters;
    MmuPart mmu;
    CachePart cache;
    FpuPart fpu;
};

struct Machine {
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Cpu cpu;
    explicit Machine(Memory& m) : cpu(&m) { CHECK(cpu.set68060(&unit, &fpu), "set68060()"); }
    void start(Model model) {
        CHECK(cpu.setModel(model), "setModel()");
        cpu.reset();
    }
    void save(States& s) {
        cpu.saveState(s.cpu);
        cpu.getMmu060Registers(s.mmuRegisters);
        cpu.getControl060Registers(s.control);
        fpu.getRegisters(s.fpuRegisters);
        CHECK(s.mmu.save(cpu), "save the MMU");
        CHECK(s.cache.save(cpu), "save the caches");
        CHECK(s.fpu.save(fpu), "save the FPU");
    }
    // loadState() first, then the rest in any order. The registers alone only if there is no state that has them
    bool load(const States& s, uint32_t order) {
        if (!kFpu && fpu.pendingException()) cpu.reset(); // nothing else ends an exception that waits here
        if (!cpu.loadState(s.cpu)) return false;
        if (!kMmu && (!cpu.setMmu060Registers(s.mmuRegisters) || !cpu.setControl060Registers(s.control))) return false;
        if (!kFpu && !fpu.setRegisters(s.fpuRegisters)) return false;
        for (uint32_t i = 0; i < 3; i++) {
            const uint32_t k = (i + order) % 3;
            if (!(k == 0 ? s.mmu.load(cpu) : k == 1 ? s.cache.load(cpu) : s.fpu.load(fpu))) return false;
        }
        return true;
    }
};

Fields fields(const CpuState& c) {
    Fields f = {(uint64_t)c.model, c.inactiveSp, c.pc, c.ird, c.irc, c.flagX, c.flagN, c.flagZ, c.flagV, c.flagC,
                c.sflag, c.tflag, (uint64_t)c.imask, c.cycles, (uint64_t)c.ipl, (uint64_t)c.lastIpl, c.nmiPending,
                c.halted, c.stopped, c.faultPc, c.faultNotInstr, c.noTrace, c.curOp, c.vbr, c.sfc, c.dfc, c.t0flag,
                c.mflag, c.otherSsp, c.cacr, c.caar, c.holdAddr, c.holdData, c.holdValid, c.cacheDisabled, c.overlap,
                c.copState, c.loopActive, c.failedFetch, c.failedFetchAtc, c.interruptHeld};
    for (int i = 0; i < 8; i++) {
        f.push_back(c.d[i]);
        f.push_back(c.a[i]);
    }
    return f;
}
Fields fields(const States& s) {
    Fields f = fields(s.cpu);
    const m68k::Mmu060Registers& r = s.mmuRegisters;
    for (uint32_t v : {r.tc, r.urp, r.srp, r.itt0, r.itt1, r.dtt0, r.dtt1, s.control.buscr, s.control.pcr,
                       s.fpuRegisters.fpcr, s.fpuRegisters.fpsr, s.fpuRegisters.fpiar})
        f.push_back(v);
    for (const m68k::FpuExtended& x : s.fpuRegisters.fp) {
        f.push_back(x.signExp);
        f.push_back(x.mant);
    }
    return f;
}
bool same(const States& a, const States& b) {
    return fields(a) == fields(b) && a.mmu == b.mmu && a.cache == b.cache && a.fpu == b.fpu;
}

// ---- 1. Programs ----

struct Counts {
    long steps = 0, stopped = 0, traced = 0, interrupts = 0, held = 0, errors = 0, returned = 0, pending = 0,
         unimplemented = 0, locked = 0, failedFetch = 0, translated = 0, cached = 0, runs = 0, busBusy = 0,
         lineBusy = 0, fpuBusy = 0, pairable = 0;
};

// One instruction (and, for a control register, the MOVE before it), up to 5 words
int instruction(Random& r, uint32_t* w, Model model) {
    const uint32_t a = r.below(6), b = r.below(6), d = r.below(7), f = r.below(8), g = r.below(8);
    const auto control = [&](uint32_t value, uint32_t code) { // MOVE.L #value,D7; MOVEC D7,code
        w[0] = 0x2e3c, w[1] = value >> 16, w[2] = value & 0xffff, w[3] = 0x4e7b, w[4] = 0x7000 | code;
        return 5;
    };
    w[0] = NOP;
    switch (r.below(50)) {
    case 0: case 1: w[0] = 0x2010 | d << 9 | a; return 1; // MOVE.L (An),Dn
    case 2: w[0] = 0x3018 | d << 9 | a; return 1;         // MOVE.W (An)+,Dn
    case 3: case 4: w[0] = 0x2080 | a << 9 | d; return 1; // MOVE.L Dn,(An)
    case 5: w[0] = 0x10c0 | a << 9 | d; return 1;         // MOVE.B Dn,(An)+
    case 6: case 7: w[0] = 0x20d8 | a << 9 | b; return 1; // MOVE.L (Ay)+,(Ax)+
    case 8: case 9: w[0] = 0xd190 | d << 9 | a; return 1; // ADD.L Dn,(An)
    case 10: w[0] = 0x4ad0 | a; return 1;                 // TAS (An)
    case 11: case 12: w[0] = 0x0ed0 | a, w[1] = d << 6 | (d ^ 1); return 2; // CAS.L; may be misaligned
    case 13: w[0] = 0x0e90 | a, w[1] = d << 12 | (r.chance(50) ? 0x800 : 0); return 2;        // MOVES.L
    case 14: return control(r.chance(80) ? 5 : r.below(8), r.below(2));                       // SFC, DFC
    case 15: w[0] = 0x4cd0 | a, w[1] = 0x000f; return 2;                                      // MOVEM.L (An),D0-D3
    case 16: w[0] = 0x48e0 | a, w[1] = 0xf000; return 2;                                      // MOVEM.L D0-D3,-(An)
    case 17: w[0] = 0x203a | d << 9, w[1] = 0x20 + (r.next() & 0x1e); return 2;               // MOVE.L (d16,PC),Dn
    case 18: w[0] = 0x4e72, w[1] = 0x2000 | r.below(8) << 8 | (r.chance(20) ? 0x8000 : 0); return 2;  // STOP
    case 19: w[0] = 0xf800, w[1] = 0x01c0, w[2] = 0x2000 | r.below(8) << 8; return 3;         // LPSTOP
    case 20: w[0] = 0x4e40 | r.below(16); return 1;                                           // TRAP
    case 21: w[0] = 0x6000 | r.below(16) << 8 | 2 * (1 + r.below(8)); return 1;               // Bcc, BRA, BSR
    case 22: w[0] = 0x4c10 | a, w[1] = d << 12 | 0x400 | (d ^ 1); return 2;                   // MULU.L, 64 bits: 61
    case 23: w[0] = 0x0148 | d << 9 | a, w[1] = r.below(64); return 2;                        // MOVEP: 61
    case 24: w[0] = 0x46fc, w[1] = 0x2000 | (r.next() & 0x971f); return 2;                    // MOVE #,SR
    case 25: case 26: return control((r.chance(40) ? 1u << 31 : 0) | (r.chance(40) ? 1u << 29 : 0), 0x008); // BUSCR
    case 27: return control(r.below(20) == 0 ? 2 : r.below(2), 0x808);                        // PCR: DFP, ESS
    case 28: case 29: case 30: case 31: { // FADD, FSUB, FMUL, FDIV, FSQRT, FMOVE, FCMP, FTST
        const uint32_t ops[] = {0x22, 0x28, 0x23, 0x20, 0x04, 0x00, 0x38, 0x3a};
        const uint32_t op = ops[r.below(8)];
        if (r.chance(50)) w[0] = 0xf200, w[1] = f << 10 | g << 7 | op;
        else w[0] = 0xf210 | a, w[1] = 0x4000 | (r.chance(50) ? 1u : r.chance(50) ? 0u : 4u) << 10 | g << 7 | op;
        return 2;
    }
    case 32: w[0] = 0xf210 | a, w[1] = 0x6000 | (r.chance(50) ? 1u : r.chance(50) ? 0u : 5u) << 10 | g << 7;
        return 2;                                                                             // FMOVE FPn,(An)
    case 33: w[0] = 0xf200 | d, w[1] = 0x000e | g << 7; return 2;                             // FSIN: 11
    case 34: w[0] = 0xf220 | a, w[1] = 0xe000 | (1 + r.below(255)); return 2;                 // FMOVEM.X list,-(An)
    case 35: w[0] = 0xf210 | a, w[1] = 0xd000 | (1 + r.below(255)); return 2;                 // FMOVEM.X (An),list
    case 36: { // FPCR
        uint32_t v = r.below(16) << 4;
        if (kFpu && r.chance(60)) v |= (r.next() & 0xff) << 8;
        w[0] = 0xf23c, w[1] = 0x9000, w[2] = 0, w[3] = v;
        return 4;
    }
    case 37: w[0] = 0xf200, w[1] = 0xa800 | (r.chance(50) ? 0x400 : 0); return 2;             // FPSR or FPSR/FPIAR
    case 38: w[0] = 0xf280 | r.below(32), w[1] = 2 + 2 * r.below(6); return 2;                // FBcc.W
    case 39: if (kFpu) w[0] = 0xf320 | a; return 1;                                           // FSAVE -(An)
    case 40: if (kFpu) w[0] = 0xf350 | a | (r.chance(50) ? 8 : 0); return 1;                  // FRESTORE (An), (An)+
    case 41: w[0] = 0xf500 | (r.chance(20) ? 0x18 : r.below(4) << 3) | a; return 1;           // PFLUSH
    case 42: w[0] = (r.chance(50) ? 0xf588 : 0xf5c8) | a; return 1;                           // PLPAW, PLPAR
    case 43: w[0] = 0xf400 | r.below(4) << 6 | (1 + r.below(3)) << 3 | a | 0x20; return 1;    // CPUSH
    case 44: if (r.chance(20)) w[0] = 0xf400 | r.below(4) << 6 | (1 + r.below(3)) << 3 | a; return 1; // CINV
    case 45: w[0] = 0xf620 | a, w[1] = 0x8000 | b << 12; return 2;                            // MOVE16
    case 46:
        if (!kCache) return 1;
        {
            uint32_t v = 0; // CACR: EDC and EIC mostly; NAD, ESB, DPI, FOC, EBC, NAI, FIC and the clear bits (UM 5-5)
            if (r.chance(90)) v |= 1u << 31;
            if (r.chance(90)) v |= 1u << 15;
            for (int bit : {30, 29, 28, 27, 23, 22, 21, 14, 13})
                if (r.chance(bit == 29 || bit == 23 ? 60 : 8)) v |= 1u << bit;
            return control(v, 0x002);
        }
    case 47:
        if (!kMmu || model == ec060<Model>(0)) return 1;
        return control(r.chance(90) ? 0x8000 : 0, 0x003); // TC
    case 48:
        if (!kMmu) return 1;
        // A transparent data range that maps some data pages to themselves, or none (UM 4-5)
        return control(r.chance(70) ? 0 : 0x0000c000 | r.below(4) << 5, 0x006 + r.below(2));
    default: w[0] = 0x2020 | d << 9 | a; return 1; // MOVE.L -(An),Dn
    }
}

uint32_t randomPage(Random& r) {
    uint32_t d = 0x10000 + r.below(0x30) * 0x1000;
    d |= r.below(4) << 5;             // CM
    if (r.chance(50)) d |= 8;         // U
    if (d & 8 && r.chance(50)) d |= 0x10; // M
    if (r.chance(10)) d |= 4;         // W
    if (r.chance(10)) d |= 0x80;      // S
    if (r.chance(20)) d |= 0x400;     // G
    return r.chance(8) ? d : d | 1;   // not resident, or resident
}

void runProgram(Model model, uint64_t seed, int steps, Counts& n) {
    Random r(seed);
    static Memory memory[2];
    for (Memory& m : memory) m = Memory();
    prepare(memory[0]);
    for (uint32_t a = 0x10000; a < SIZE; a += 4) memory[0].put(a, 4, r.next());
    // Numbers of single precision between the random ones, for the FPU
    for (uint32_t a = 0x10000; a < SIZE; a += 16) memory[0].put(a, 4, 0x3e000000 + (r.next() & 0x83ffffff));
    for (uint32_t p = 0; p < 64; p++) memory[0].put(HIGH + 4 * p, 4, randomPage(r));
    std::vector<uint32_t> starts;
    uint32_t end = CODE;
    while (end < CODE_END) {
        uint32_t w[5] = {NOP, NOP, NOP, NOP, NOP};
        const int words = instruction(r, w, model);
        starts.push_back(end);
        for (int i = 0; i < words; i++, end += 2) memory[0].put(end, 2, w[i]);
    }
    for (int i = 0; i < 16; i++, end += 2) memory[0].put(end, 2, NOP); // for the branches
    memory[0].put(end, 2, 0x6000);                                     // BRA.W to the start
    memory[0].put(end + 2, 2, CODE - (end + 2));
    memory[1].bytes = memory[0].bytes;

    std::unique_ptr<Machine> whole(new Machine(memory[0])), parts[2];
    for (std::unique_ptr<Machine>& p : parts) p.reset(new Machine(memory[1]));
    int now = 0;
    for (int i = 0; i < 2; i++) {
        Machine& m = i ? *parts[0] : *whole;
        memory[i].cpu = &m.cpu;
        m.start(model);
        m68k::Mmu060Registers mmu;
        mmu.urp = mmu.srp = ROOT;
        if (kMmu && model != ec060<Model>(0)) mmu.tc = 0x8000;
        CHECK(m.cpu.setMmu060Registers(mmu), "setMmu060Registers()");
    }

    static States a, b, again;
    for (int step = 0; step < steps && !failures; step++) {
        // From outside, the same on both
        const uint32_t pc = whole->cpu.pc();
        const bool ended = pc >= HANDLERS && pc < RETURN && memory[0].get(pc, 2) == NOP;
        const bool lost = !ended && (pc < HANDLERS || pc >= end + 4);
        // A reset is due. Also for an FP exception that waits: at once if there is nothing yet that saves it, or else
        // sometimes when its handler has started, as nothing there ends it
        const bool fpHandler = pc >= handler(48) && pc <= handler(55);
        const bool halted = whole->cpu.halted() || (!kFpu && whole->fpu.pendingException() != 0) ||
                            (fpHandler && r.chance(60));
        const bool accessError = pc == handler(2);
        const bool back = accessError && r.chance(50); // RTE of the access error's frame, with the error repaired
        const bool resume = ended || lost;
        const bool change = step % 10 == 0;
        const uint32_t target = back ? RETURN : starts[r.below((uint32_t)starts.size())];
        uint32_t address[6];
        for (uint32_t& x : address) {
            x = DATA + r.below(PAGES) * 0x1000 + (r.next() & 0xfff);
            if (r.chance(60)) x &= ~3u;
        }
        const uint16_t sr = (uint16_t)((r.chance(75) ? 0x2000 : 0) | (r.chance(12) ? 0x8000 : 0) |
                                       (r.chance(20) ? 0x1000 : 0) | r.below(8) << 8);
        const uint32_t page = r.chance(3) ? r.below(PAGES) : PAGES, descriptor = randomPage(r);
        const bool stopped = whole->cpu.stopped();
        const int level = r.chance(stopped ? 50 : 4) ? 1 + (int)r.below(7) : 0;
        const int raise = r.chance(4) ? 1 + (int)r.below(7) : 0, raiseIn = 1 + (int)r.below(6);
        uint32_t fail = memory[0].failAt;
        if (resume) fail = 1;
        else if (r.chance(3)) fail = (r.chance(50) ? pc + 4 * r.below(3) : 0x10000 + r.below(0x70000)) & ~3u;
        n.returned += back;
        n.unimplemented += pc == handler(61);
        n.stopped += stopped;
        for (int i = 0; i < 2; i++) {
            Machine& m = i ? *parts[now] : *whole;
            Memory& bus = memory[i];
            bus.failAt = 1;
            if (halted) m.cpu.reset();
            if (resume || halted || change) {
                m68k::Registers regs;
                m.cpu.getRegisters(regs);
                for (int k = 0; k < 6 && (change || halted); k++) regs.a[k] = address[k];
                if (resume || halted) {
                    regs.pc = halted ? starts[0] : target;
                    regs.prefetch[0] = (uint16_t)bus.get(regs.pc, 2);
                    regs.prefetch[1] = (uint16_t)bus.get(regs.pc + 2, 2);
                    if (!back || halted) {
                        regs.ssp = SSP;
                        regs.usp = USP;
                        regs.sr = sr;
                    } else {
                        regs.sr |= 0x2000;
                    }
                }
                if (resume || halted || !stopped) m.cpu.setRegisters(regs);
            }
            if (page < PAGES) bus.put(HIGH + 4 * page, 4, descriptor);
            if (level) m.cpu.setIPL(level);
            bus.failAt = fail;
            bus.raise = raise;
            bus.raiseIn = raise ? raiseIn : 0;
            bus.calls.clear();
        }

        int64_t clocks[2];
        const bool many = r.chance(5);
        for (int i = 0; i < 2; i++) {
            Machine& m = i ? *parts[now] : *whole;
            const uint64_t from = m.cpu.cycles();
            if (many) m.cpu.run(60);
            else m.cpu.step();
            clocks[i] = (int64_t)(m.cpu.cycles() - from);
        }
        CHECK(clocks[0] == clocks[1], "model %d seed %d step %d, PC %lx: %d clocks, %d after a load", (int)model,
              (int)seed, step, (unsigned long)pc, (int)clocks[0], (int)clocks[1]);
        CHECK(memory[0].calls == memory[1].calls, "model %d seed %d step %d, PC %lx: other calls of the Bus",
              (int)model, (int)seed, step, (unsigned long)pc);
        whole->save(a);
        parts[now]->save(b);
        CHECK(same(a, b), "model %d seed %d step %d, PC %lx: other states", (int)model, (int)seed, step,
              (unsigned long)pc);
        CHECK(whole->fpu.pendingException() == parts[now]->fpu.pendingException(),
              "model %d seed %d step %d: other FP exception", (int)model, (int)seed, step);
        if (failures) return;

        now ^= 1;
        if (r.chance(10)) parts[now].reset(new Machine(memory[1]));
        memory[1].cpu = &parts[now]->cpu;
        CHECK(parts[now]->load(b, r.below(3)), "model %d seed %d step %d: load", (int)model, (int)seed, step);
        parts[now]->save(again);
        CHECK(same(again, b), "model %d seed %d step %d: load, then save", (int)model, (int)seed, step);

        n.steps++;
        n.runs += many;
        n.traced += whole->cpu.pc() == handler(9);
        n.held += a.cpu.interruptHeld;
        n.pending += whole->fpu.pendingException() != 0;
        n.locked += (a.control.buscr >> 31) != 0;
        n.failedFetch += a.cpu.failedFetch != 0;
        n.translated += (a.mmuRegisters.tc & 0x8000) != 0;
        n.cached += a.cpu.cacr >> 31 != 0;
        const auto& t = a.cache.s.timing;
        n.busBusy += t.busBusy != 0;
        n.lineBusy += t.lineBusy != 0;
        n.fpuBusy += t.fpuBusy != 0;
        n.pairable += t.pairable;
    }
    CHECK(memory[0].bytes == memory[1].bytes, "model %d seed %d: memory", (int)model, (int)seed);
    n.interrupts += memory[0].acknowledged;
    n.errors += memory[0].errors;
}

void testPrograms() {
    for (Model model : models060()) {
        Counts n;
        const uint64_t seeds = model == Model::M68060 ? 60 : 15;
        for (uint64_t seed = 1; seed <= seeds && !failures; seed++) runProgram(model, seed, 1000, n);
        printf("model %d: %ld steps, %ld with run(); stopped before %ld, %ld traced, %ld interrupts, held after %ld, "
               "%ld bus errors, %ld returns from them, %ld vector 61, BUSCR.L after %ld, FP exception pending after "
               "%ld, a failed fetch after %ld, MMU on after %ld, data cache on after %ld; busy after: the bus "
               "%ld, a line %ld, the FPU %ld; a pair possible after %ld\n",
               (int)model, n.steps, n.runs, n.stopped, n.traced, n.interrupts, n.held, n.errors, n.returned,
               n.unimplemented, n.locked, n.pending, n.failedFetch, n.translated, n.cached, n.busBusy, n.lineBusy,
               n.fpuBusy, n.pairable);
        if (failures) return;
        // On average one in each program. The MC68EC060 has only bus errors to return from, no faults of the MMU
        const long few = (long)seeds;
        CHECK(n.stopped > few && n.traced > few && n.interrupts > few && n.held > few && n.errors > few &&
                  n.returned > (model == ec060<Model>(0) ? 5 : few) && n.unimplemented > few && n.locked > few &&
                  n.runs > few && n.busBusy > few && n.lineBusy > few && n.pairable > few,
              "too few of something");
        CHECK(!kFpu || model != Model::M68060 || n.pending > few, "too few FP exceptions");
        CHECK(model != Model::M68060 || n.fpuBusy > few, "the FPU was never busy");
        CHECK(!kMmu || model == ec060<Model>(0) || n.translated > few, "the MMU was off");
        CHECK(!kCache || n.cached > few, "the caches were off");
    }
}

// ---- 2. A fetch that fails, by its cause ----

const uint32_t PTA = 1u << 12, PTB = 1u << 11, IL = 1u << 10, PF = 1u << 9, SP = 1u << 8, TWE = 1u << 6, RE = 1u << 5,
               TTR = 1u << 3; // UM Figure 8-6

struct FetchCase {
    const char* name;
    uint32_t cause;    // the bits of the fault status long word that have to be set
    uint32_t boundary; // the first address that cannot be fetched
    bool user;
};
const FetchCase kFetches[] = {
    {"a bus error", RE, 0x3000, false},
    {"a bus error, user", RE, 0x3000, true},
    {"a bus error in a transparent range", RE | TTR, 0x3000, false},
    {"an invalid root descriptor", PTA, 0x02000000, false},
    {"an invalid pointer descriptor", PTB, 0x01040000, false},
    {"an invalid page descriptor", PF, 0x01041000, false},
    {"an indirect descriptor that points to another one", IL, 0x01041000, false},
    {"a supervisor page, user", SP, 0x01041000, true},
    {"a bus error in the table search", TWE, 0x01041000, false},
};

// extension: the instruction starts before the boundary, and its last word is behind it
void testFetch(Model model, const FetchCase& c, bool extension) {
    static Memory memory[2];
    const uint32_t physical = c.boundary < SIZE ? c.boundary : 0x21000; // of the first word that fails
    const uint32_t extraPages = 0x8a00, indirect = 0x8b00;
    uint32_t failAt = 1;
    for (Memory& m : memory) {
        m = Memory();
        prepare(m);
        // Logical 0x01000000 and up: the last page before the boundary is good
        for (uint32_t a = physical - 0x1000; a < physical + 0x1000; a += 2) m.put(a, 2, NOP);
        if (extension) m.put(physical - 2, 2, 0x303c); // MOVE.W #,D0
        if (c.boundary >= SIZE) {
            const uint32_t before = c.boundary - 0x1000;
            m.put(POINTERS + 4 * (before >> 18 & 127), 4, extraPages | 0xa); // root descriptor 0
            m.put(extraPages + 4 * (before >> 12 & 63), 4, (physical - 0x1000) | 0x59);
            const uint32_t at = extraPages + 4 * (c.boundary >> 12 & 63);
            if (c.cause == IL) {
                m.put(at, 4, indirect | 2);
                m.put(indirect, 4, (indirect + 4) | 2);
                m.put(indirect + 4, 4, physical | 0x59);
            } else if (c.cause == SP) {
                m.put(at, 4, physical | 0xd9);
            } else if (c.cause == TWE) {
                m.put(at, 4, physical | 0x59);
                failAt = at;
            } else if (c.cause == PF) {
                m.put(at, 4, 0);
            }
        } else {
            failAt = physical;
        }
    }

    std::unique_ptr<Machine> whole(new Machine(memory[0])), part(new Machine(memory[1]));
    for (int i = 0; i < 2; i++) {
        Machine& m = i ? *part : *whole;
        memory[i].cpu = &m.cpu;
        m.start(model);
        m68k::Mmu060Registers mmu;
        mmu.urp = mmu.srp = ROOT;
        if (c.boundary >= SIZE) mmu.tc = 0x8000;
        if (c.cause & TTR) mmu.itt0 = 0x0000c000; // $00xxxxxx, user and supervisor
        CHECK(m.cpu.setMmu060Registers(mmu), "setMmu060Registers()");
        m68k::Registers regs;
        m.cpu.getRegisters(regs);
        regs.sr = c.user ? 0 : 0x2700;
        regs.ssp = SSP;
        regs.usp = USP;
        regs.pc = c.boundary - 20;
        regs.prefetch[0] = regs.prefetch[1] = NOP;
        m.cpu.setRegisters(regs);
        memory[i].failAt = failAt;
    }
    static States a, b;
    int step = 0;
    bool waited = false; // the fetch has failed, and its access error has not come yet
    for (; step < 20 && whole->cpu.pc() != handler(2) && !failures; step++) {
        for (int i = 0; i < 2; i++) memory[i].calls.clear();
        const int clocks = whole->cpu.step(), others = part->cpu.step();
        CHECK(clocks == others, "%s, step %d: %d clocks, %d after a load", c.name, step, clocks, others);
        CHECK(memory[0].calls == memory[1].calls, "%s, step %d: other calls of the Bus", c.name, step);
        whole->save(a);
        part->save(b);
        CHECK(same(a, b), "%s, step %d: other states", c.name, step);
        waited = waited || (a.cpu.failedFetch != 0 && whole->cpu.pc() != handler(2));
        part.reset(new Machine(memory[1]));
        memory[1].cpu = &part->cpu;
        CHECK(part->load(b, (uint32_t)step % 3), "%s, step %d: load", c.name, step);
    }
    if (failures) return;
    if (whole->cpu.pc() != handler(2)) {
        CHECK(false, "%s: no access error", c.name);
        return;
    }
    const uint32_t frame = a.cpu.a[7], fslw = memory[0].get(frame + 12, 4);
    CHECK(memory[0].get(frame + 6, 2) == 0x4008, "%s: format and vector offset", c.name);
    // The causes come with the MMU; what the core says before that is not compared
    if (kMmu)
        CHECK((fslw & (PTA | PTB | IL | PF | SP | TWE | RE | TTR)) == c.cause, "%s: FSLW %08lx, not %08lx", c.name,
              (unsigned long)fslw, (unsigned long)c.cause);
    CHECK(memory[1].get(frame + 12, 4) == fslw && memory[1].get(frame + 8, 4) == memory[0].get(frame + 8, 4),
          "%s: another frame after a load", c.name);
    // A bus error may still come at the fetch (README; issue #193); then there is nothing between the two to save
    if (!waited) printf("%s%s: the access error came at the fetch\n", c.name, extension ? ", extension word" : "");
    CHECK(waited || !(c.cause & ~(RE | TTR)), "%s: the fetch never waited for its use (CpuState::failedFetch)",
          c.name);
}

void testFetchFaults() {
    for (Model model : models060())
        for (const FetchCase& c : kFetches) {
            if (!kMmu && (c.boundary >= SIZE || (c.cause & TTR))) continue;
            if (model == ec060<Model>(0) && c.boundary >= SIZE) continue; // no paged translation
            for (int extension = 0; extension < 2; extension++) testFetch(model, c, extension != 0);
        }
}

// ---- 3. What is refused ----

// A 68060 in the middle of something: registers that are not 0, a handler that has just started
void busyMachine(Machine& m, Memory& memory, Model model) {
    prepare(memory);
    memory.cpu = &m.cpu;
    m.start(model);
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.sfc = 1;
    c.dfc = 5;
    c.vbr = 0;
    CHECK(m.cpu.setControlRegisters(c), "setControlRegisters()");
    m68k::Control060Registers k;
    m.cpu.getControl060Registers(k);
    k.buscr = 1u << 29;
    k.pcr |= 1;
    CHECK(m.cpu.setControl060Registers(k), "setControl060Registers()");
    m68k::Mmu060Registers mmu;
    mmu.srp = mmu.urp = ROOT;
    mmu.dtt1 = 0x55aa0000;
    CHECK(m.cpu.setMmu060Registers(mmu), "setMmu060Registers()");
    if (model == Model::M68060) {
        m68k::M68060FpuRegisters f;
        m.fpu.getRegisters(f);
        f.fp[3].signExp = 0x4000;
        f.fp[3].mant = 0xc000000000000000ull;
        f.fpcr = 0x10;
        CHECK(m.fpu.setRegisters(f), "setRegisters() of the FPU");
    }
    m68k::Registers r;
    m.cpu.getRegisters(r);
    for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01010101 * (i + 1);
    r.pc = CODE;
    memory.put(CODE, 2, 0x4e41); // TRAP #1
    r.prefetch[0] = 0x4e41;
    r.prefetch[1] = NOP;
    r.sr = 0x2010;
    m.cpu.setRegisters(r);
    m.cpu.step();
    CHECK(m.cpu.pc() == handler(33), "TRAP #1");
}

void testRefused() {
    for (Model model : models060()) {
        static Memory memory;
        std::unique_ptr<Machine> m(new Machine(memory));
        busyMachine(*m, memory, model);
        static States good, after;
        m->save(good);
        CHECK(good.cpu.version == CpuState::VERSION && good.cpu.model == model, "version and model");
        CHECK(good.cpu.interruptHeld, "a handler has started, but interrupts are not held");
        const auto expect = [&](const CpuState& s, bool accepted, const char* what) {
            CHECK(m->cpu.loadState(s) == accepted, "model %d: %s: not %s", (int)model, what,
                  accepted ? "accepted" : "refused");
            if (accepted) {
                CHECK(m->load(good, 0), "the state before");
                return;
            }
            m->save(after);
            CHECK(same(after, good), "model %d: %s: refused, but something changed", (int)model, what);
        };
#define STATE(accepted, change)          \
    do {                                 \
        CpuState s = good.cpu;           \
        s.d[0] ^= 1;                     \
        change;                          \
        expect(s, accepted, #change);    \
    } while (0)
        STATE(true, (void)0);
        STATE(false, s.version = 3);
        STATE(false, s.version = CpuState::VERSION + 1);
        STATE(false, s.model = (Model)200);
        STATE(false, s.flagX = 2);
        STATE(false, s.flagN = 2);
        STATE(false, s.flagZ = 2);
        STATE(false, s.flagV = 2);
        STATE(false, s.flagC = 0xffffffff);
        STATE(false, s.imask = 8);
        STATE(false, s.imask = -1);
        STATE(false, s.ipl = 8);
        STATE(false, s.ipl = -1);
        STATE(false, s.lastIpl = 8);
        STATE(false, s.lastIpl = -1);
        STATE(false, s.sfc = 8);
        STATE(false, s.dfc = 8);
        STATE(false, s.t0flag = true);                   // UM Figure 3-4
        STATE(true, s.mflag = !s.mflag);                 // M is there, and selects nothing
        STATE(false, s.otherSsp = 0x100);                // one supervisor stack
        STATE(false, s.caar = 1);                        // no CAAR
        STATE(kCache, s.cacheDisabled = true); // the 68060 has CDIS since its caches (#194)
        STATE(false, s.copState = 1; s.copOp = 0xf200);  // no coprocessor interface
        STATE(false, s.loopActive = true; s.loopOp = 0x20d8); // the 68010's
        STATE(false, s.holdAddr |= 2);
        STATE(false, s.failedFetch = 0x5001);            // not at the PC
        STATE(false, s.failedFetch = 0; s.failedFetchAtc = true);
        STATE(true, s.interruptHeld = false);
        // CACR: EDC, NAD, ESB, DPI, FOC, EBC, EIC, NAI and FIC; the clear bits read as 0 (UM 5-5, README)
        for (int bit = 0; bit < 32; bit++) {
            const bool exists = (bit >= 27 || bit == 23 || (bit >= 13 && bit <= 15));
            CpuState s = good.cpu;
            s.cacr = 1u << bit;
            char what[32];
            snprintf(what, sizeof what, "CACR bit %d", bit);
            expect(s, exists, what);
        }
#undef STATE
        // A 68060 needs its two objects
        static Memory other;
        m68k::Cpu bare(&other);
        CpuState before, now;
        bare.saveState(before);
        CHECK(!bare.loadState(good.cpu), "model %d: loaded without a M68060Unit", (int)model);
        bare.saveState(now);
        CHECK(fields(before) == fields(now), "model %d: refused without a M68060Unit, but something changed",
              (int)model);
        // The registers that have functions of their own
        m68k::Control060Registers k = good.control;
        k.pcr ^= 0x00010000;
        CHECK(!m->cpu.setControl060Registers(k), "PCR of another processor");
        m->save(after);
        CHECK(same(after, good), "PCR refused, but something changed");
    }
}

// Every kind of damage: single bits of a state whose fields the test does not know. A state is refused and nothing
// changes, or it is taken; then what the Cpu has can be saved and loaded again. No field may be a bool: with another
// value than 0 or 1 it would be undefined behaviour before the load function can refuse it
template <class P, class OF> void testDamaged(Machine& m, OF& of, const char* name, Random& r, std::true_type) {
    P good, now, again;
    CHECK(good.save(of), "%s: save", name);
    CHECK(good.load(of) && now.save(of) && now == good, "%s: load, then save", name);
    CHECK(good.s.version == decltype(good.s)::VERSION, "%s: version", name);
    for (uint32_t v : {0u, (uint32_t)decltype(good.s)::VERSION + 1, 0xffffffffu}) {
        P bad = good;
        bad.s.version = v;
        CHECK(!bad.load(of), "%s: version %lx", name, (unsigned long)v);
        CHECK(now.save(of) && now == good, "%s: version %lx refused, but something changed", name, (unsigned long)v);
    }
    const uint32_t bits = 8 * (uint32_t)sizeof good.s, tries = bits < 6000 ? bits : 6000;
    long refused = 0;
    for (uint32_t i = 0; i < tries && !failures; i++) {
        P bad = good;
        const uint32_t bit = tries == bits ? i : r.below(bits);
        reinterpret_cast<uint8_t*>(&bad.s)[bit / 8] ^= (uint8_t)(1 << bit % 8);
        if (bad.load(of)) {
            CHECK(now.save(of) && now.load(of) && again.save(of) && again == now,
                  "%s: bit %lu taken, but the state cannot be loaded again", name, (unsigned long)bit);
            CHECK(good.load(of), "%s: the state before", name);
        } else {
            refused++;
            CHECK(now.save(of) && now == good, "%s: bit %lu refused, but something changed", name,
                  (unsigned long)bit);
        }
    }
    printf("%s: %ld of %lu damaged states refused\n", name, refused, (unsigned long)tries);
    (void)m;
}
template <class P, class OF> void testDamaged(Machine&, OF&, const char* name, Random&, std::false_type) {
    printf("%s: not declared yet, left out\n", name);
}

template <class P> void testPart(Machine& m, m68k::Cpu& of, const char* name, Random& r) {
    testDamaged<P>(m, of, name, r, std::integral_constant<bool, P::exists>());
}

// The state of one model is refused on another, and nothing is saved there
template <class P> void testOtherModel(const char* name, std::true_type) {
    static Memory memory;
    Machine m(memory);
    prepare(memory);
    memory.cpu = &m.cpu;
    std::vector<Model> all = models060();
#ifdef YAC68K_WITH_68040
    m68k::M68040Unit unit40;
    m68k::M68040Fpu fpu40;
    CHECK(m.cpu.set68040(&unit40, &fpu40), "set68040()");
    if (m68k::Cpu::modelAvailable(Model::M68040)) all.push_back(Model::M68040);
#endif
    for (Model x : {Model::M68000, Model::M68020, Model::M68030})
        if (m68k::Cpu::modelAvailable(x)) all.push_back(x);
    for (Model from : models060()) {
        CHECK(m.cpu.setModel(from), "setModel()");
        m.cpu.reset();
        P good;
        CHECK(good.save(m.cpu) && good.s.model == from, "%s: save on model %d", name, (int)from);
        for (Model to : all) {
            if (to == from) continue;
            CHECK(m.cpu.setModel(to), "setModel(%d)", (int)to);
            bool is060 = false;
            for (Model x : models060()) is060 = is060 || x == to;
            CHECK(!good.load(m.cpu), "%s: a state of model %d taken by model %d", name, (int)from, (int)to);
            P now;
            CHECK(now.save(m.cpu) == is060, "%s: save on model %d", name, (int)to);
            P named = good;
            named.s.model = to;
            if (!is060) CHECK(!named.load(m.cpu), "%s: load on model %d", name, (int)to);
            CHECK(m.cpu.setModel(from), "setModel()");
        }
    }
}
template <class P> void testOtherModel(const char*, std::false_type) {}

// A program fills the structures first, so that there is something to damage
void testParts() {
    Random r(99);
    for (Model model : models060()) {
        static Memory memory;
        std::unique_ptr<Machine> m(new Machine(memory));
        busyMachine(*m, memory, model);
        m68k::Mmu060Registers mmu;
        mmu.urp = mmu.srp = ROOT;
        if (kMmu && model != ec060<Model>(0)) mmu.tc = 0x8000;
        CHECK(m->cpu.setMmu060Registers(mmu), "setMmu060Registers()");
        m68k::ControlRegisters c;
        m->cpu.getControlRegisters(c);
        c.cacr = kCache ? 0x80008000 : 0;
        CHECK(m->cpu.setControlRegisters(c), "setControlRegisters()");
        for (uint32_t p = 0; p < 64; p++) memory.put(HIGH + 4 * p, 4, 0x10000 + p % 48 * 0x1000 | 0x39); // copyback
        for (uint32_t i = 0; i < 64; i++) {
            m68k::Registers regs;
            m->cpu.getRegisters(regs);
            regs.a[0] = DATA + 0x1000 * (i % PAGES) + 0x10 * i;
            regs.pc = CODE;
            regs.sr = 0x2700;
            regs.prefetch[0] = i & 1 ? 0x2010 : 0x2080; // MOVE.L (A0),D0, MOVE.L D0,(A0)
            regs.prefetch[1] = NOP;
            m->cpu.setRegisters(regs);
            m->cpu.step();
        }
        testPart<MmuPart>(*m, m->cpu, "Mmu060State", r);
        testPart<CachePart>(*m, m->cpu, "Cache060State", r);
        if (model == Model::M68060)
            testDamaged<FpuPart>(*m, m->fpu, "Fpu060State", r, std::integral_constant<bool, FpuPart::exists>());
    }
    testOtherModel<MmuPart>("Mmu060State", std::integral_constant<bool, MmuPart::exists>());
    testOtherModel<CachePart>("Cache060State", std::integral_constant<bool, CachePart::exists>());
}

// ---- 4. States of older versions and of other models, into a Cpu that is a 68060 ----

// A short program: MOVE.L D0,D1; ADD.L D1,D2; MOVE.L D2,-(A7); BRA to the start
void testLoadInto060(CpuState s, uint32_t version, const char* name) {
    static Memory memory[2];
    for (Memory& m : memory) {
        m = Memory();
        prepare(m);
        const uint16_t words[] = {0x2200, 0xd481, 0x2f02, 0x60f8};
        for (uint32_t i = 0; i < 4; i++) m.put(CODE + 2 * i, 2, words[i]);
    }
    Machine reference(memory[0]), old(memory[1]); // the first gets the state as it is, the other one as a 68060
    memory[0].cpu = &reference.cpu;
    memory[1].cpu = &old.cpu;
    CHECK(reference.cpu.loadState(s), "%s: loadState()", name);
    old.start(Model::M68060);
    s.version = version;
    CHECK(old.cpu.loadState(s), "%s: version %lu refused", name, (unsigned long)version);
    CHECK(old.cpu.model() == s.model, "%s: version %lu: the model", name, (unsigned long)version);
    for (int i = 0; i < 12 && !failures; i++) {
        for (Memory& m : memory) m.calls.clear();
        const int a = reference.cpu.step(), b = old.cpu.step();
        CpuState x, y;
        reference.cpu.saveState(x);
        old.cpu.saveState(y);
        CHECK(a == b && memory[0].calls == memory[1].calls && fields(x) == fields(y),
              "%s: version %lu: step %d differs", name, (unsigned long)version, i);
    }
}

void testVersions() {
    static Memory memory;
    prepare(memory);
    memory.put(CODE, 2, 0x2200);
    memory.put(CODE + 2, 2, 0xd481);
    Machine m(memory);
    memory.cpu = &m.cpu;
    const struct {
        Model model;
        uint32_t first; // the first version that has the model
        const char* name;
    } kModels[] = {{Model::M68000, 4, "a 68000"}, {Model::M68010, 4, "a 68010"}, {Model::M68020, 5, "a 68020"},
                   {Model::M68EC020, 5, "a 68EC020"}, {Model::M68060, 6, "a 68060"}};
    for (const auto& k : kModels) {
        if (!m68k::Cpu::modelAvailable(k.model)) continue;
        CHECK(m.cpu.setModel(k.model), "setModel()");
        m.cpu.reset();
        CpuState s;
        m.cpu.saveState(s);
        s.d[0] = 0x01020304;
        for (uint32_t v = k.first; v <= CpuState::VERSION; v++) testLoadInto060(s, v, k.name);
        // Older than the model: refused, and the 68060 stays as it is
        CHECK(m.cpu.setModel(Model::M68060), "setModel()");
        CpuState before, after;
        m.cpu.saveState(before);
        for (uint32_t v = 0; v < k.first; v++) {
            s.version = v;
            CHECK(!m.cpu.loadState(s), "%s: version %lu taken", k.name, (unsigned long)v);
        }
        m.cpu.saveState(after);
        CHECK(fields(before) == fields(after), "%s: an old version refused, but something changed", k.name);
    }
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(Model::M68060)) {
        printf("SKIP: no MC68060 in this build\n");
        return 0;
    }
    testRefused();
    testVersions();
    testParts();
    testFetchFaults();
    if (!failures) testPrograms();
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures != 0;
}
