// MC68030: the PMMU instructions (M12.4): PMOVE, PFLUSH, PLOAD and PTEST, the words of coprocessor ID 0 that the 68030
// does not support, and the MMU configuration exception. Written from the MC68030 User's Manual, third edition
// ("UM30"), sections 8.1.10 and 9.7 to 9.8, and the PMMU pages of the M68000 Family Programmer's Reference Manual
// ("PRM", 6-32 to 6-34, 6-43 to 6-50, 6-63 to 6-67).
//
// Each case runs one instruction at 0x1000 in supervisor mode. TT0 maps the supervisor spaces at 0x00xxxxxx as they
// are (code, vectors, stack, and the operands of PMOVE); translated addresses are elsewhere. Each exception vector
// that a case can take has its own handler, at HANDLERS + 4 * vector.
//
// The choices of src/m68030_mmu.inc where the manual is silent are tested as yac68k makes them; each such case says so.
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <string>
#include <vector>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond)) {                                                                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                               \
            printf(__VA_ARGS__);                                                                                      \
            printf("\n");                                                                                             \
            failures++;                                                                                               \
        }                                                                                                             \
    } while (0)

typedef std::vector<std::string> Log;

const uint32_t SYSTEM_TT = 0x00008143; // base $00, mask $00, E, RWM, FC base 4, FC mask 3: FC 4 to 7
const uint32_t CODE = 0x1000, HANDLERS = 0x3000, STACK = 0x8000, DATA = 0x6000;
const uint32_t NO_TC = 0;                       // translation off
const uint64_t NO_ROOT = 0x7fff000100000000ull; // a root pointer with DT = 1
const char* const LOCK = "lock";
const char* const UNLOCK = "unlock";

// MMUSR bits (UM30 figure 9-38)
const uint16_t SR_B = 0x8000, SR_L = 0x4000, SR_S = 0x2000, SR_W = 0x0800, SR_I = 0x0400, SR_M = 0x0200,
               SR_T = 0x0040;

// 16 MB of memory, mirrored; 32-bit ports. berrAt: Cpu::busError() at the next access there
class TestBus : public m68k::Bus {
public:
    std::vector<uint8_t> mem = std::vector<uint8_t>(1 << 24);
    Log log;
    bool logging = false;
    m68k::Cpu* cpu = nullptr;
    uint32_t berrAt = 0xffffffff;

    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | mem[(a + (uint32_t)i) & 0xffffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) mem[(a + (uint32_t)i) & 0xffffff] = (uint8_t)v;
    }
    int calls = 0; // the calls of read8 to write32 while logging, the program fetches too
    void record(const char* kind, uint32_t a, uint32_t v, int fc) {
        if (logging) calls++;
        if (!logging || fc == 6) return;
        char b[64];
        snprintf(b, sizeof b, "%s %08x %08x fc%d", kind, a, v, fc);
        log.push_back(b);
    }
    void fault(uint32_t a, bool write, int fc) {
        if (a != berrAt) return;
        berrAt = 0xffffffff;
        record("berr", a, 0, fc);
        cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r8", a, get(a, 1), fc);
        return (uint8_t)get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r16", a, get(a, 2), fc);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        fault(a, false, fc);
        record("r32", a, get(a, 4), fc);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        fault(a, true, fc);
        record("w8", a, v, fc);
        put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        fault(a, true, fc);
        record("w16", a, v, fc);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        fault(a, true, fc);
        record("w32", a, v, fc);
        put(a, 4, v);
    }
    void busLock(bool locked) override {
        if (logging) log.push_back(locked ? LOCK : UNLOCK);
    }
};

std::string call(const char* kind, uint32_t a, uint32_t v, int fc) {
    char b[64];
    snprintf(b, sizeof b, "%s %08x %08x fc%d", kind, a, v, fc);
    return b;
}
std::string r32(uint32_t a, uint32_t v, int fc = 5) { return call("r32", a, v, fc); }
std::string w32(uint32_t a, uint32_t v, int fc = 5) { return call("w32", a, v, fc); }

void same(const char* name, const Log& got, const Log& want) {
    if (got == want) return;
    failures++;
    printf("FAIL %s\n  got:\n", name);
    for (const std::string& s : got) printf("    %s\n", s.c_str());
    printf("  want:\n");
    for (const std::string& s : want) printf("    %s\n", s.c_str());
}

class Rig {
public:
    TestBus bus;
    m68k::Cpu cpu{&bus};
    bool ok = true;

    Rig() {
        bus.cpu = &cpu;
        ok = cpu.setModel(m68k::Model::M68030);
        bus.put(0, 4, STACK);
        bus.put(4, 4, CODE);
        for (uint32_t v = 2; v < 64; v++) {
            bus.put(v * 4, 4, HANDLERS + 4 * v);
            bus.put(HANDLERS + 4 * v, 2, 0x4e71);
        }
        cpu.reset();
    }
    bool mmu(uint32_t tc, uint64_t crp, uint64_t srp = NO_ROOT, uint32_t tt0 = SYSTEM_TT, uint32_t tt1 = 0,
             uint16_t mmusr = 0) {
        m68k::MmuRegisters m;
        m.tc = tc;
        m.crp = crp;
        m.srp = srp;
        m.tt0 = tt0;
        m.tt1 = tt1;
        m.mmusr = mmusr;
        return cpu.setMmuRegisters(m);
    }
    m68k::MmuRegisters mmu() {
        m68k::MmuRegisters m;
        cpu.getMmuRegisters(m);
        return m;
    }
    void spaces(int sfc, int dfc) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = (uint32_t)sfc;
        c.dfc = (uint32_t)dfc;
        CHECK(cpu.setControlRegisters(c), "setControlRegisters");
    }
    void reg(bool address, int n, uint32_t v) {
        m68k::Registers r;
        cpu.getRegisters(r);
        if (address) r.a[n] = v;
        else r.d[n] = v;
        cpu.setRegisters(r);
    }
    m68k::Registers regs() {
        m68k::Registers r;
        cpu.getRegisters(r);
        return r;
    }
    // One instruction at CODE with the SR given; the Bus calls without the program fetches
    Log run(std::initializer_list<uint16_t> words, uint16_t sr = 0x2700) {
        return run(std::vector<uint16_t>(words), sr);
    }
    Log run(const std::vector<uint16_t>& words, uint16_t sr = 0x2700) {
        uint32_t a = CODE;
        for (uint16_t w : words) {
            bus.put(a, 2, w);
            a += 2;
        }
        bus.put(a, 2, 0x4e71);
        next = a;
        m68k::Registers r;
        cpu.getRegisters(r);
        r.pc = CODE;
        r.sr = sr;
        r.ssp = STACK;
        r.usp = 0x7000;
        r.prefetch[0] = (uint16_t)bus.get(CODE, 2);
        r.prefetch[1] = (uint16_t)bus.get(CODE + 2, 2);
        cpu.setRegisters(r);
        bus.log.clear();
        bus.calls = 0;
        bus.logging = true;
        const uint64_t before = cpu.cycles();
        cpu.step();
        clocks = (int)(cpu.cycles() - before);
        bus.logging = false;
        return bus.log;
    }
    uint32_t next = 0; // the address after the instruction of the last run()
    int clocks = 0;    // the clocks of the last run()
    // The vector of the exception the last run() took, or 0
    int vector() const {
        const uint32_t pc = cpu.pc();
        return pc >= HANDLERS && pc < HANDLERS + 256 && (pc & 3) == 0 ? (int)((pc - HANDLERS) / 4) : 0;
    }
    bool completed() const { return cpu.pc() == next; }
    // The words of the frame on the supervisor stack
    uint32_t stacked(int offset, int n) const { return bus.get(STACK - frameSize + (uint32_t)offset, n); }
    uint32_t frameSize = 0;
};

// Opcodes: $F000 + the effective address
const uint16_t EA_A0 = 0xf010, EA_D16_A0 = 0xf028, EA_INDEX_A0 = 0xf030, EA_ABS_W = 0xf038, EA_ABS_L = 0xf039;

// FC operands (bits 4-0 of the command word)
uint16_t fcImm(int fc) { return (uint16_t)(0x10 | fc); }
uint16_t fcData(int n) { return (uint16_t)(0x08 | n); }
const uint16_t FC_SFC = 0, FC_DFC = 1;

// Command words (PRM)
const uint16_t PMOVE_TC = 0x4000, PMOVE_SRP = 0x4800, PMOVE_CRP = 0x4c00, PMOVE_TT0 = 0x0800, PMOVE_TT1 = 0x0c00,
               PMOVE_MMUSR = 0x6000, TO_MEMORY = 0x0200, FD = 0x0100, PFLUSHA = 0x2400;
uint16_t pflush(int mask, uint16_t fc) { return (uint16_t)(0x3000 | mask << 5 | fc); }
uint16_t pflushEa(int mask, uint16_t fc) { return (uint16_t)(0x3800 | mask << 5 | fc); }
uint16_t pload(bool read, uint16_t fc) { return (uint16_t)(0x2000 | (read ? 0x200 : 0) | fc); }
uint16_t ptest(int level, bool read, uint16_t fc, int an = -1) {
    return (uint16_t)(0x8000 | level << 10 | (read ? 0x200 : 0) | (an >= 0 ? 0x100 | an << 5 : 0) | fc);
}

// A root pointer: L/U, LIMIT, DT and the table address
uint64_t root(bool lower, uint32_t limit, int dt, uint32_t table) {
    return (uint64_t)((lower ? 0x80000000u : 0) | limit << 16 | (uint32_t)dt) << 32 | table;
}
const uint32_t NO_LIMIT = 0x7fff;

// TC: E, SRE, FCL, PS, IS, TIA to TID
uint32_t tcOf(bool sre, bool fcl, int ps, int is, int tia, int tib, int tic = 0, int tid = 0) {
    return 0x80000000u | (sre ? 0x02000000u : 0) | (fcl ? 0x01000000u : 0) | (uint32_t)ps << 20 | (uint32_t)is << 16 |
           (uint32_t)tia << 12 | (uint32_t)tib << 8 | (uint32_t)tic << 4 | (uint32_t)tid;
}

// Short tables: PS 4 KB, TIA 10, TIB 10, root at $10000. la $40801234: A index $102, B index $001
struct ShortTables {
    Rig r;
    static const uint32_t ROOT = 0x10000, B = 0x11000;
    static const uint32_t LA = 0x40801234;
    explicit ShortTables(uint32_t page = 0x00222001, uint32_t tc = tcOf(false, false, 12, 0, 10, 10)) {
        CHECK(r.mmu(tc, root(false, NO_LIMIT, 2, ROOT)), "short tables");
        r.bus.put(ROOT + 0x102 * 4, 4, B | 2);
        r.bus.put(B + 1 * 4, 4, page);
    }
};

// ---- Which words are instructions ----

// The forms of the PRM, as (mask, value) of the command word, with whether they take an effective address and an FC
// operand. Written from the format tables, apart from src/m68030_mmu.inc
struct Form {
    uint16_t mask, value;
    bool ea, fc;
} const FORMS[] = {
    {0xfcff, 0x4000, true, false},  // PMOVE TC (R/W and FD free)
    {0xfcff, 0x4800, true, false},  // PMOVE SRP
    {0xfcff, 0x4c00, true, false},  // PMOVE CRP
    {0xfcff, 0x0800, true, false},  // PMOVE TT0
    {0xfcff, 0x0c00, true, false},  // PMOVE TT1
    {0xfdff, 0x6000, true, false},  // PMOVE MMUSR (R/W free)
    {0xffff, 0x2400, false, false}, // PFLUSHA
    {0xff00, 0x3000, false, true},  // PFLUSH FC,#mask
    {0xff00, 0x3800, true, true},   // PFLUSH FC,#mask,<ea>
    {0xfde0, 0x2000, true, true},   // PLOAD
    {0xe1e0, 0x8000, true, true},   // PTEST without An (level and R/W free)
    {0xe100, 0x8100, true, true},   // PTEST with An, level 1 to 7 (checked below)
};

bool fcExists(uint16_t w) {
    const int f = w & 0x1f;
    return (f & 0x18) == 0x10 || (f & 0x18) == 0x08 || f == 0 || f == 1;
}

bool isInstruction(uint16_t w, bool controlEa) {
    for (const Form& f : FORMS) {
        if ((w & f.mask) != f.value) continue;
        if (f.value == 0x8100 && (w & 0x1c00) == 0) continue; // level 0 with An: line F (PRM 6-66)
        if (f.ea && !controlEa) continue;
        if (f.fc && !fcExists(w)) continue;
        return true;
    }
    return false;
}

// Every command word with (A0), and with a mode that is not control alterable: the line F exception for the words that
// are not instructions, with the PC of the opcode; no line F for the others. In user mode a privilege violation for
// all (UM30 9-64, 9-65)
void decoding() {
    Rig r;
    long lineF = 0, instructions = 0;
    for (uint32_t w = 0; w < 0x10000; w++) {
        for (uint16_t op : {(uint16_t)0xf010, (uint16_t)0xf018}) { // (A0), (A0)+
            CHECK(r.mmu(NO_TC, NO_ROOT, NO_ROOT, 0, 0), "reset the MMU");
            r.reg(true, 0, DATA);
            r.reg(false, 0, 0);
            for (int i = 0; i < 16; i++) r.bus.put(DATA + (uint32_t)i * 4, 4, 0);
            r.run({op, (uint16_t)w, 0, 0});
            const bool want = isInstruction((uint16_t)w, op == 0xf010);
            const bool got = r.vector() != 11;
            instructions += want;
            lineF += !want;
            if (got != want) {
                CHECK(false, "op %04x command %04x: %s", op, w, want ? "took line F" : "no line F");
                if (failures > 20) return;
                continue;
            }
            if (!want) {
                r.frameSize = 8;
                CHECK(r.stacked(2, 4) == CODE && r.stacked(6, 2) == 0x002c, "op %04x command %04x: frame $0 of line F",
                      op, w);
            }
        }
    }
    // 2,651 forms with (A0): PMOVE 5 x 4 + 2, PFLUSHA 1, PFLUSH 8 masks x 18 FC operands x 2, PLOAD 2 x 18, PTEST
    // 8 levels x 2 x 18 without An and 7 x 2 x 8 x 18 with; with (A0)+ only the 145 that take no address
    CHECK(instructions == 2796, "%ld instructions, %ld line F", instructions, lineF);

    // The other effective address modes with PMOVE (A0),TC's command word
    const uint16_t modes[] = {0xf000, 0xf008, 0xf020, 0xf03a, 0xf03b, 0xf03c, 0xf03d};
    for (uint16_t op : modes) {
        r.run({op, PMOVE_TC, 0, 0});
        CHECK(r.vector() == 11, "op %04x: line F", op);
    }
    r.reg(true, 0, DATA);
    r.reg(false, 0, 0);
    r.run({EA_A0, PMOVE_TC | TO_MEMORY});
    CHECK(r.completed(), "PMOVE TC,(A0)");
    for (uint16_t op : {EA_D16_A0, EA_INDEX_A0, EA_ABS_W}) {
        r.run({op, PMOVE_TC | TO_MEMORY, 0x6000});
        CHECK(r.completed(), "op %04x: PMOVE TC,<ea>", op);
    }
    r.run({EA_ABS_L, PMOVE_TC | TO_MEMORY, 0, 0x6000});
    CHECK(r.completed(), "PMOVE TC,(xxx).L");
    // The other coprocessor instruction types (PBcc, PDBcc, PScc, PTRAPcc, PSAVE, PRESTORE): line F
    for (uint16_t type = 1; type < 8; type++) {
        r.run({(uint16_t)(0xf010 | type << 6), 0, 0, 0});
        CHECK(r.vector() == 11, "type %d: line F", type);
    }
    // User mode: a privilege violation, whatever follows
    for (uint32_t w = 0; w < 0x10000; w += 251) {
        r.run({EA_A0, (uint16_t)w, 0, 0}, 0x0000);
        CHECK(r.vector() == 8, "user mode, command %04x: privilege violation", w);
    }
    r.run({0xf0d0, 0, 0}, 0x0000);
    CHECK(r.vector() == 8, "user mode, PSAVE (A0): privilege violation");
}

// ---- PMOVE ----

void pmove() {
    Rig r;
    CHECK(r.mmu(NO_TC, NO_ROOT), "TT0 for the supervisor spaces");
    // From memory: TC, TT0, TT1, SRP, CRP, MMUSR, with the bits the manual shows as 0 cleared
    r.reg(true, 0, DATA);
    r.bus.put(DATA, 4, tcOf(true, true, 12, 2, 9, 9) | 0x7c000000); // bits 30-26 set
    same("PMOVE (A0),TC", r.run({EA_A0, PMOVE_TC}), {r32(DATA, tcOf(true, true, 12, 2, 9, 9) | 0x7c000000)});
    CHECK(r.completed() && r.mmu().tc == tcOf(true, true, 12, 2, 9, 9), "TC %08x", r.mmu().tc);
    r.bus.put(DATA, 4, 0xffffffff);
    r.run({EA_A0, PMOVE_TT0});
    CHECK(r.completed() && r.mmu().tt0 == 0xffff8777, "TT0 %08x", r.mmu().tt0);
    r.run({EA_A0, PMOVE_TT1});
    CHECK(r.mmu().tt1 == 0xffff8777, "TT1 %08x", r.mmu().tt1);
    r.bus.put(DATA, 4, 0xffffffff);
    r.bus.put(DATA + 4, 4, 0xffffffff);
    same("PMOVE (A0),SRP", r.run({EA_A0, PMOVE_SRP}), {r32(DATA, 0xffffffff), r32(DATA + 4, 0xffffffff)});
    CHECK(r.mmu().srp == 0xffff0003fffffff0ull, "SRP %016llx", (unsigned long long)r.mmu().srp);
    r.bus.put(DATA, 4, 0x80010002);
    r.bus.put(DATA + 4, 4, 0x12345678);
    r.run({EA_A0, PMOVE_CRP});
    CHECK(r.completed() && r.mmu().crp == 0x8001000212345670ull, "CRP %016llx", (unsigned long long)r.mmu().crp);
    r.bus.put(DATA, 2, 0xffff);
    same("PMOVE (A0),MMUSR", r.run({EA_A0, PMOVE_MMUSR}), {call("r16", DATA, 0xffff, 5)});
    CHECK(r.mmu().mmusr == 0xee47, "MMUSR %04x", r.mmu().mmusr);

    // To memory, in the same layouts
    same("PMOVE TC,(A0)", r.run({EA_A0, PMOVE_TC | TO_MEMORY}), {w32(DATA, tcOf(true, true, 12, 2, 9, 9))});
    same("PMOVE CRP,(A0)", r.run({EA_A0, PMOVE_CRP | TO_MEMORY}), {w32(DATA, 0x80010002), w32(DATA + 4, 0x12345670)});
    same("PMOVE SRP,(A0)", r.run({EA_A0, PMOVE_SRP | TO_MEMORY}), {w32(DATA, 0xffff0003), w32(DATA + 4, 0xfffffff0)});
    same("PMOVE TT0,(A0)", r.run({EA_A0, PMOVE_TT0 | TO_MEMORY}), {w32(DATA, 0xffff8777)});
    same("PMOVE TT1,(A0)", r.run({EA_A0, PMOVE_TT1 | TO_MEMORY}), {w32(DATA, 0xffff8777)});
    same("PMOVE MMUSR,(A0)", r.run({EA_A0, PMOVE_MMUSR | TO_MEMORY}), {call("w16", DATA, 0xee47, 5)});
    // FD in a PMOVE to memory has no effect (a choice: the PRM defines FD for loads only)
    same("PMOVE TC,(A0) with FD", r.run({EA_A0, PMOVE_TC | TO_MEMORY | FD}),
         {w32(DATA, tcOf(true, true, 12, 2, 9, 9))});
    CHECK(r.completed(), "PMOVE TC,(A0) with FD completes");

    // Other effective addresses: (d16,A0), (d8,A0,D1.L*4), (xxx).W, (xxx).L
    r.reg(false, 1, 4);
    same("PMOVE TT0,(16,A0)", r.run({EA_D16_A0, PMOVE_TT0 | TO_MEMORY, 16}), {w32(DATA + 16, 0xffff8777)});
    same("PMOVE TT0,(8,A0,D1.L*4)", r.run({EA_INDEX_A0, PMOVE_TT0 | TO_MEMORY, 0x1c08}), {w32(DATA + 24, 0xffff8777)});
    same("PMOVE TT0,($6020).W", r.run({EA_ABS_W, PMOVE_TT0 | TO_MEMORY, 0x6020}), {w32(0x6020, 0xffff8777)});
    same("PMOVE TT0,($6030).L", r.run({EA_ABS_L, PMOVE_TT0 | TO_MEMORY, 0, 0x6030}), {w32(0x6030, 0xffff8777)});
    CHECK(r.completed(), "PMOVE TT0,($6030).L completes");
}

// FD = 0 flushes the ATC; FD = 1 (PMOVEFD) does not; MMUSR never does (UM30 9-61). Seen with PTEST level 0
void pmoveFlush() {
    const struct {
        const char* name;
        uint16_t command;
        uint32_t value;
        bool flushes;
    } cases[] = {
        {"TC", PMOVE_TC, 0, true},
        {"TC, FD", PMOVE_TC | FD, 0, false},
        {"TT0", PMOVE_TT0, SYSTEM_TT, true},
        {"TT0, FD", PMOVE_TT0 | FD, SYSTEM_TT, false},
        {"TT1", PMOVE_TT1, 0, true},
        {"TT1, FD", PMOVE_TT1 | FD, 0, false},
        {"CRP", PMOVE_CRP, 0x7fff0002, true},  {"CRP, FD", PMOVE_CRP | FD, 0x7fff0002, false},
        {"SRP", PMOVE_SRP, 0x7fff0002, true},  {"SRP, FD", PMOVE_SRP | FD, 0x7fff0002, false},
        {"MMUSR", PMOVE_MMUSR, 0, false},
    };
    for (const auto& c : cases) {
        ShortTables t;
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, pload(true, fcImm(1))});
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == 0, "%s: the entry is loaded (MMUSR %04x)", c.name, r.mmu().mmusr);
        r.reg(true, 0, DATA);
        r.bus.put(DATA, 4, c.value);
        r.bus.put(DATA + 4, 4, ShortTables::ROOT);
        r.run({EA_A0, c.command});
        CHECK(r.completed(), "%s: completes", c.name);
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == (c.flushes ? SR_I : 0), "%s: MMUSR %04x after it", c.name, r.mmu().mmusr);
    }
}

// The MMU configuration exception (UM30 8-21, 8-22, 9-54, 9-62): after the register is loaded (TC with E cleared),
// vector 56, frame $2 with the PC of the next instruction and the address of the PMOVE
void configuration() {
    struct Case {
        const char* name;
        uint16_t command;
        uint32_t hi, lo;
        bool exception;
    } const cases[] = {
        {"TC: sum 31", PMOVE_TC, tcOf(false, false, 12, 0, 10, 9), 0, true},
        {"TC: sum 33", PMOVE_TC, tcOf(false, false, 12, 0, 10, 11), 0, true},
        {"TC: PS 7", PMOVE_TC, tcOf(false, false, 7, 0, 10, 10, 5), 0, true},
        {"TC: the TIx after the first zero do not count", PMOVE_TC, tcOf(false, false, 12, 0, 10, 10, 0, 5), 0, false},
        {"TC: E = 0 is not checked", PMOVE_TC, tcOf(false, false, 2, 0, 1, 1) & 0x7fffffff, 0, false},
        {"TC: valid", PMOVE_TC, tcOf(false, false, 12, 0, 10, 10), 0, false},
        {"CRP: DT 0", PMOVE_CRP, 0x7fff0000, 0x10000, true},
        {"SRP: DT 0", PMOVE_SRP, 0x7fff0000, 0x10000, true},
        {"CRP: DT 1", PMOVE_CRP, 0x7fff0001, 0x10000, false},
        {"SRP: DT 3", PMOVE_SRP, 0x7fff0003, 0x10000, false},
        {"CRP: DT 0 with FD", PMOVE_CRP | FD, 0x7fff0000, 0, true},
    };
    for (const Case& c : cases) {
        Rig r;
        CHECK(r.mmu(NO_TC, NO_ROOT), "TT0 for the supervisor spaces");
        r.reg(true, 0, DATA);
        r.bus.put(DATA, 4, c.hi);
        r.bus.put(DATA + 4, 4, c.lo);
        r.run({EA_D16_A0, c.command, 0});
        const m68k::MmuRegisters m = r.mmu();
        if ((c.command & 0xfc00) == PMOVE_TC) {
            const uint32_t want = c.exception ? c.hi & 0x7fffffff : c.hi;
            CHECK(m.tc == want, "%s: TC %08x, want %08x", c.name, m.tc, want);
        } else {
            const uint64_t got = (c.command & 0xfc00) == PMOVE_CRP ? m.crp : m.srp;
            CHECK(got == ((uint64_t)c.hi << 32 | c.lo), "%s: loaded %016llx", c.name, (unsigned long long)got);
        }
        if (!c.exception) {
            CHECK(r.completed(), "%s: no exception", c.name);
            continue;
        }
        CHECK(r.vector() == 56, "%s: vector %d", c.name, r.vector());
        r.frameSize = 12;
        CHECK(r.stacked(0, 2) == 0x2700, "%s: SR %04x", c.name, r.stacked(0, 2));
        CHECK(r.stacked(2, 4) == CODE + 6, "%s: PC %08x (the next instruction)", c.name, r.stacked(2, 4));
        CHECK(r.stacked(6, 2) == 0x20e0, "%s: format and vector %04x", c.name, r.stacked(6, 2));
        CHECK(r.stacked(8, 4) == CODE, "%s: address of the PMOVE %08x", c.name, r.stacked(8, 4));
    }
    // The register is loaded and FD = 0 has flushed when the exception has been taken. In which order the two come is
    // not visible here (src/m68030_mmu.inc flushes first; the manual does not order them)
    {
        ShortTables t;
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, pload(true, fcImm(1))});
        r.reg(true, 0, DATA);
        r.bus.put(DATA, 4, tcOf(false, false, 12, 0, 10, 9));
        r.run({EA_A0, PMOVE_TC});
        CHECK(r.vector() == 56, "flush: exception");
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == SR_I, "flush before the exception: MMUSR %04x", r.mmu().mmusr);
    }
    // With T1 set: the trace exception after it, its frame on top (as the instruction traps, src/m68020_exc.inc)
    {
        Rig r;
        r.reg(true, 0, DATA);
        r.bus.put(DATA, 4, 0x7fff0000);
        r.run({EA_A0, PMOVE_CRP}, 0xa700);
        CHECK(r.vector() == 9, "traced: the trace handler first (vector %d)", r.vector());
        CHECK(r.bus.get(STACK - 12 + 6, 2) == 0x20e0, "traced: the frame of vector 56 below");
    }
}

// The effective addresses with extension words: vector 56 stacks the PC of the next instruction and the address of the
// PMOVE whatever their number (UM30 8-21, 8-22)
void configurationModes() {
    struct Mode {
        const char* name;
        std::vector<uint16_t> words; // the opcode, then the extension words after the command word
        uint32_t a0;
    } const modes[] = {
        {"(A0)", {0xf010}, DATA},
        {"(d16,A0)", {EA_D16_A0, 0x0100}, DATA - 0x100},
        {"(d8,A0,D0.L)", {EA_INDEX_A0, 0x0810}, DATA - 0x10},
        {"(bd.L,A0,D0.L)", {EA_INDEX_A0, 0x0930, 0, (uint16_t)DATA}, 0},
        {"(xxx).W", {EA_ABS_W, (uint16_t)DATA}, 0},
        {"(xxx).L", {EA_ABS_L, 0, (uint16_t)DATA}, 0},
    };
    for (const Mode& m : modes) {
        for (int k = 0; k < 2; k++) {
            const char* reg = k ? "CRP" : "TC";
            Rig r;
            r.reg(true, 0, m.a0);
            r.reg(false, 0, 0);
            r.bus.put(DATA, 4, k ? 0x7fff0000 : tcOf(false, false, 12, 0, 10, 9)); // DT = 0; a sum of 31
            r.bus.put(DATA + 4, 4, 0x10000);
            std::vector<uint16_t> words = {m.words[0], k ? PMOVE_CRP : PMOVE_TC};
            words.insert(words.end(), m.words.begin() + 1, m.words.end());
            r.run(words);
            CHECK(r.vector() == 56, "%s %s: vector %d", reg, m.name, r.vector());
            r.frameSize = 12;
            CHECK(r.stacked(2, 4) == r.next, "%s %s: PC %08x, want %08x", reg, m.name, r.stacked(2, 4), r.next);
            CHECK(r.stacked(6, 2) == 0x20e0, "%s %s: format and vector %04x", reg, m.name, r.stacked(6, 2));
            CHECK(r.stacked(8, 4) == CODE, "%s %s: address %08x", reg, m.name, r.stacked(8, 4));
        }
    }
}

// The clocks (README, "Time of the 68030"): the row of UM30 11-60 and the MMU effective address of 11-58 without
// separation (11-59), here (An): 4 clocks, 1 prefetch. The instruction cache is off, so each long word of code fetched
// adds its share of NCC - CC (truncated); 32-bit ports without a bus class: asynchronous, 1 wait state on every cycle
// (UM30 7-28). The MMU configuration exception is part of the rows "invalid"
void clocks() {
    Rig r;
    CHECK(r.mmu(NO_TC, NO_ROOT), "TT0 for the supervisor spaces");
    const auto bus = [&](const char* name, int calls, bool exception, int want) {
        CHECK(r.bus.calls == calls, "%s: %d bus calls, want %d", name, r.bus.calls, calls);
        CHECK(r.clocks == want, "%s: %d clocks, want %d", name, r.clocks, want);
        CHECK((r.vector() == 56) == exception, "%s: vector %d", name, r.vector());
    };
    // CC + (NCC - CC) x fetched / prefetches + a wait state per bus call
    const auto rows = [](int cc, int ncc, int prefetches, int fetched, int calls) {
        return cc + (ncc - cc) * fetched / prefetches + calls;
    };
    r.run({0xf000, PFLUSHA});
    bus("PFLUSHA", 1, false, rows(12, 14, 2, 1, 1));
    r.reg(true, 0, DATA);
    r.bus.put(DATA, 4, SYSTEM_TT);
    r.run({EA_A0, PMOVE_TT0});
    bus("PMOVE (A0),TT0", 2, false, rows(12 + 4, 14 + 4, 2 + 1, 1, 2));
    r.run({EA_A0, PMOVE_TC | TO_MEMORY});
    bus("PMOVE TC,(A0)", 2, false, rows(4 + 4, 5 + 4, 1 + 1, 1, 2));
    r.bus.put(DATA, 4, 0x7fff0001);
    r.bus.put(DATA + 4, 4, 0);
    r.run({EA_A0, PMOVE_CRP});
    bus("PMOVE (A0),CRP", 3, false, rows(12 + 4, 14 + 4, 2 + 1, 1, 3));
    // The exception: the PMOVE's cycles, three long words of frame $2, the vector and the handler's first prefetch
    r.bus.put(DATA, 4, 0x7fff0000);
    r.run({EA_A0, PMOVE_CRP});
    bus("PMOVE (A0),CRP to vector 56", 8, true, rows(28 + 4, 30 + 4, 2 + 1, 2, 8));
    r.bus.put(DATA, 4, tcOf(false, false, 12, 0, 10, 9));
    r.run({EA_A0, PMOVE_TC});
    bus("PMOVE (A0),TC to vector 56", 7, true, rows(56 + 4, 58 + 4, 2 + 1, 2, 7));
    // A search of two short descriptors (UM30 11-54, 11-55): 7 + 8 + 8, and 3 + bus for each, bus 3 (asynchronous).
    // PTEST reads them (its row of level 0 and the search); PLOAD also writes U into both: 4 + max(bus - 3, 0) for the
    // table descriptor, 2 + max(bus - 3, 0) for the page descriptor. The prefetch has its wait state
    for (int k = 0; k < 2; k++) {
        ShortTables t;
        t.r.reg(true, 0, ShortTables::LA);
        t.r.run({EA_A0, k ? pload(true, fcImm(1)) : ptest(7, true, fcImm(1))});
        const char* name = k ? "PLOADR with a search" : "PTESTR level 7 with a search";
        CHECK(t.r.bus.calls == (k ? 5 : 3), "%s: %d bus calls", name, t.r.bus.calls);
        const int search = 7 + 8 + 8 + 2 * (3 + 3) + (k ? 4 + 2 : 0);
        const int want = (k ? rows(8 + 4, 10 + 4, 2 + 1, 1, 1) : rows(22 + 4, 22 + 4, 1 + 1, 1, 1)) + search;
        CHECK(t.r.clocks == want, "%s: %d clocks, want %d", name, t.r.clocks, want);
    }
}

// ---- PFLUSH ----

// Four entries: FC 1, 2, 5 at LA, and FC 1 one page up. Returns which are still there (bit 0 to 3)
int remaining(Rig& r) {
    const struct {
        uint32_t la;
        int fc;
    } entries[] = {{ShortTables::LA, 1}, {ShortTables::LA, 2}, {ShortTables::LA, 5}, {ShortTables::LA + 0x1000, 1}};
    int bits = 0;
    for (int i = 0; i < 4; i++) {
        r.reg(true, 0, entries[i].la);
        r.run({EA_A0, ptest(0, true, fcImm(entries[i].fc))});
        if (!(r.mmu().mmusr & SR_I)) bits |= 1 << i;
    }
    return bits;
}
void loadFour(Rig& r) {
    r.bus.put(ShortTables::B + 2 * 4, 4, 0x00333001); // the page of LA + $1000
    for (int fc : {1, 2, 5}) {
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, pload(true, fcImm(fc))});
    }
    r.reg(true, 0, ShortTables::LA + 0x1000);
    r.run({EA_A0, pload(true, fcImm(1))});
}

void pflushTests() {
    // A TC with TT0 for FC 4-7 at 0x00xxxxxx only: LA (0x40xxxxxx) is translated for FC 5 too
    const struct {
        const char* name;
        std::initializer_list<uint16_t> words;
        int d0;
        int left;
    } cases[] = {
        {"PFLUSHA", {0xf000, PFLUSHA}, 0, 0},
        {"PFLUSHA, other ea field", {0xf03f, PFLUSHA}, 0, 0}, // the field is not used (a choice)
        {"PFLUSH #1,#7", {0xf000, pflush(7, fcImm(1))}, 0, 0x6},
        {"PFLUSH #1,#0 (mask 0: every FC)", {0xf000, pflush(0, fcImm(1))}, 0, 0},
        {"PFLUSH #5,#4 (FC2 only)", {0xf000, pflush(4, fcImm(5))}, 0, 0xb},
        {"PFLUSH #0,#4 (FC2 = 0)", {0xf000, pflush(4, fcImm(0))}, 0, 0x4},
        {"PFLUSH D0,#7", {0xf000, pflush(7, fcData(0))}, 0x7ffffff2, 0xd},
        {"PFLUSH SFC,#7", {0xf000, pflush(7, FC_SFC)}, 0, 0xb},
        {"PFLUSH DFC,#7", {0xf000, pflush(7, FC_DFC)}, 0, 0xd},
        {"PFLUSH #1,#7,(A0)", {EA_A0, pflushEa(7, fcImm(1))}, 0, 0xe},
        {"PFLUSH #0,#0,(A0)", {EA_A0, pflushEa(0, fcImm(0))}, 0, 0x8},
        {"PFLUSH #1,#7,(4096,A0)", {EA_D16_A0, pflushEa(7, fcImm(1)), 0x1000}, 0, 0x7},
    };
    for (const auto& c : cases) {
        ShortTables t;
        Rig& r = t.r;
        r.spaces(5, 2);
        loadFour(r);
        CHECK(remaining(r) == 0xf, "%s: four entries", c.name);
        r.reg(true, 0, ShortTables::LA + 0x10); // any address in the page
        r.reg(false, 0, (uint32_t)c.d0);
        r.run(c.words);
        CHECK(r.completed(), "%s: completes", c.name);
        const int left = remaining(r);
        CHECK(left == c.left, "%s: entries left %x, want %x", c.name, left, c.left);
    }
}

// ---- PLOAD ----

void ploadTests() {
    // PLOADR: U written as for a read, the entry loaded; PLOADW: U and M (UM30 9-64; PRM 6-44)
    {
        ShortTables t;
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        same("PLOADR #1,(A0)", r.run({EA_A0, pload(true, fcImm(1))}),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222009),
              UNLOCK});
        CHECK(r.completed(), "PLOADR completes");
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == 0, "PLOADR: entry with M = 0 (MMUSR %04x)", r.mmu().mmusr);
        // PLOADW flushes the entry and searches again, now setting M
        same("PLOADW #1,(A0)", r.run({EA_A0, pload(false, fcImm(1))}),
             {LOCK, r32(0x10408, 0x1100a), r32(0x11004, 0x222009), w32(0x11004, 0x222019), UNLOCK});
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == SR_M, "PLOADW: entry with M = 1 (MMUSR %04x)", r.mmu().mmusr);
        // The loaded entry translates the next access without a search
        r.spaces(1, 1);
        same("access after PLOADW", r.run({0x0e90, 0x1000}), {r32(0x222234, 0, 1)});
    }
    // With TC.E = 0 (UM30 9-55: the MMU instructions work whatever E is); the entry is used once E = 1 with FD
    {
        ShortTables t;
        Rig& r = t.r;
        const uint32_t tc = tcOf(false, false, 12, 0, 10, 10);
        CHECK(r.mmu(tc & 0x7fffffff, root(false, NO_LIMIT, 2, ShortTables::ROOT)), "E = 0");
        r.reg(true, 0, ShortTables::LA);
        r.reg(false, 2, 0xfffffff9); // FC 1 from bits 2-0
        same("PLOADW with E = 0", r.run({EA_A0, pload(false, fcData(2))}),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), r32(0x11004, 0x222001), w32(0x11004, 0x222019),
              UNLOCK});
        r.reg(true, 0, DATA);
        r.bus.put(DATA, 4, tc);
        r.run({EA_A0, PMOVE_TC | FD});
        r.bus.put(ShortTables::B + 4, 4, 0); // the descriptor goes: only the ATC can translate now
        r.spaces(1, 1);
        r.reg(true, 0, ShortTables::LA);
        same("access after PMOVEFD", r.run({0x0e90, 0x1000}), {r32(0x222234, 0, 1)});
    }
    // An invalid descriptor loads an entry with B; a bus error in the search too. No exception (PRM 6-44)
    {
        ShortTables t(0);
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, pload(true, fcImm(1))});
        CHECK(r.completed(), "PLOAD of an invalid page completes");
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == (SR_B | SR_I), "PLOAD of an invalid page: B (MMUSR %04x)", r.mmu().mmusr);
    }
    {
        ShortTables t;
        Rig& r = t.r;
        r.bus.berrAt = 0x11004;
        r.reg(true, 0, ShortTables::LA);
        same("PLOAD, bus error", r.run({EA_A0, pload(true, fcImm(1))}),
             {LOCK, r32(0x10408, 0x11002), w32(0x10408, 0x1100a), call("berr", 0x11004, 0, 5), UNLOCK});
        CHECK(r.completed(), "PLOAD with a bus error completes");
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == (SR_B | SR_I), "PLOAD with a bus error: B (MMUSR %04x)", r.mmu().mmusr);
    }
    // PLOAD ignores TTx: TT0 maps FC 4-7 at 0x00xxxxxx, yet PLOAD #5 there searches
    {
        ShortTables t;
        Rig& r = t.r;
        r.reg(true, 0, 0x00801234);
        same("PLOAD inside TT0", r.run({EA_A0, pload(true, fcImm(5))}), {LOCK, r32(0x10008, 0), UNLOCK});
    }
}

// ---- PTEST ----

void ptestLevel0() {
    ShortTables t(0x00222005); // WP in the page descriptor
    Rig& r = t.r;
    // No entry: I. TT0 matching: T only. With R/W: a TT1 for writes only gives T for PTESTW, not PTESTR (UM30 9-64)
    r.reg(true, 0, ShortTables::LA);
    same("PTEST level 0 reads no memory", r.run({EA_A0, ptest(0, true, fcImm(1))}), {});
    CHECK(r.mmu().mmusr == SR_I, "no entry: I (%04x)", r.mmu().mmusr);
    r.reg(true, 0, 0x00001000);
    r.run({EA_A0, ptest(0, true, fcImm(5))});
    CHECK(r.mmu().mmusr == SR_T, "TT0: T (%04x)", r.mmu().mmusr);
    CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT), NO_ROOT, SYSTEM_TT,
                0x40008013),
          "TT1 for writes of FC 1");
    r.reg(true, 0, ShortTables::LA);
    r.run({EA_A0, ptest(0, false, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_T, "PTESTW, TT1 for writes: T (%04x)", r.mmu().mmusr);
    r.run({EA_A0, ptest(0, true, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_I, "PTESTR, TT1 for writes: I (%04x)", r.mmu().mmusr);
    // An entry with WP; then with M
    r.run({EA_A0, pload(true, fcImm(1))});
    r.run({EA_A0, ptest(0, true, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_W, "WP: W (%04x)", r.mmu().mmusr);
    CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, ShortTables::ROOT)), "no TT1");
    r.bus.put(ShortTables::B + 4, 4, 0x00222001);
    r.run({EA_A0, pload(false, fcImm(1))});
    r.run({EA_A0, ptest(0, true, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_M, "M: M (%04x)", r.mmu().mmusr);
    // Another FC has no entry
    r.run({EA_A0, ptest(0, true, fcImm(2))});
    CHECK(r.mmu().mmusr == SR_I, "FC 2: I (%04x)", r.mmu().mmusr);
    // An address register is not allowed with level 0: line F (PRM 6-66)
    r.run({EA_A0, ptest(0, true, fcImm(1), 3)});
    CHECK(r.vector() == 11, "level 0 with An: line F");
}

// PTEST level 0 does not touch the history bits (a choice: "does not alter the ATC", UM30 9-64). 22 entries are loaded
// by accesses; PTEST of the oldest before a 23rd access must not save it from replacement
void ptestHistory() {
    // PS 4 KB, IS 5, TIA 15: one short table of page descriptors at $100000, page n -> $400000 + n * $1000
    Rig r;
    CHECK(r.mmu(tcOf(false, false, 12, 5, 15, 0), root(false, NO_LIMIT, 2, 0x100000)), "one level");
    for (uint32_t n = 0; n < 32; n++) r.bus.put(0x100000 + n * 4, 4, (0x400000 + n * 0x1000) | 0x19);
    r.spaces(1, 1);
    for (uint32_t n = 0; n < 22; n++) {
        r.reg(true, 0, 0x40000000 + n * 0x1000);
        r.run({0x0e90, 0x1000});
    }
    // A 23rd: the pointer passes all 22 history bits and replaces entry 0 (page 0), clearing the rest
    r.reg(true, 0, 0x40000000 + 22 * 0x1000);
    r.run({0x0e90, 0x1000});
    // Page 1 is next in turn; PTEST level 0 of it must not set its bit
    r.reg(true, 0, 0x40001000);
    r.run({EA_A0, ptest(0, true, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_M, "page 1 is in the ATC (%04x)", r.mmu().mmusr);
    r.reg(true, 0, 0x40000000 + 23 * 0x1000);
    r.run({0x0e90, 0x1000});
    r.reg(true, 0, 0x40001000);
    r.run({EA_A0, ptest(0, true, fcImm(1))});
    CHECK(r.mmu().mmusr == SR_I, "page 1 replaced after the PTEST (%04x)", r.mmu().mmusr);
}

void ptestLevels() {
    // Two short levels: N, An, no writes, the lock around the reads (UM30 Table 9-3; PRM 6-64)
    {
        ShortTables t;
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.reg(true, 3, 0x55555555);
        same("PTESTR #1,(A0),#7,A3", r.run({EA_A0, ptest(7, true, fcImm(1), 3)}),
             {LOCK, r32(0x10408, 0x11002), r32(0x11004, 0x222001), UNLOCK});
        CHECK(r.completed() && r.mmu().mmusr == 2, "level 7: N = 2 (%04x)", r.mmu().mmusr);
        CHECK(r.regs().a[3] == 0x11004, "level 7: A3 %08x", r.regs().a[3]);
        same("level 1", r.run({EA_A0, ptest(1, true, fcImm(1), 3)}), {LOCK, r32(0x10408, 0x11002), UNLOCK});
        CHECK(r.mmu().mmusr == 1 && r.regs().a[3] == 0x10408, "level 1: N = 1, A3 = the table descriptor (%04x %08x)",
              r.mmu().mmusr, r.regs().a[3]);
        // Nothing was loaded
        r.run({EA_A0, ptest(0, true, fcImm(1))});
        CHECK(r.mmu().mmusr == SR_I, "PTEST loads no entry (%04x)", r.mmu().mmusr);
        // Without A, A3 keeps its value
        r.reg(true, 3, 0x55555555);
        r.run({EA_A0, ptest(7, false, fcImm(1))});
        CHECK(r.regs().a[3] == 0x55555555 && r.mmu().mmusr == 2, "no An: A3 kept");
        CHECK(r.regs().a[0] == ShortTables::LA, "no An: A0 (register field 0) kept: %08x", r.regs().a[0]);
        // A register field without A: line F (a choice: the PRM says it must be 0)
        r.run({EA_A0, (uint16_t)(ptest(7, true, fcImm(1)) | 3 << 5)});
        CHECK(r.vector() == 11, "register without A: line F");
    }
    // M and W of the page descriptor; W of a table descriptor
    {
        ShortTables t(0x00222015); // M and WP
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, ptest(7, true, fcImm(1))});
        CHECK(r.mmu().mmusr == (SR_W | SR_M | 2), "M and WP: %04x", r.mmu().mmusr);
        r.bus.put(ShortTables::ROOT + 0x102 * 4, 4, ShortTables::B | 6); // WP in the table descriptor
        r.bus.put(ShortTables::B + 4, 4, 0x00222001);
        r.run({EA_A0, ptest(7, false, fcImm(1))});
        CHECK(r.mmu().mmusr == (SR_W | 2), "WP in the table: %04x", r.mmu().mmusr);
    }
    // Invalid page descriptor: I and N; the invalid descriptor counts and is the last one read
    {
        ShortTables t(0);
        Rig& r = t.r;
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, ptest(7, true, fcImm(1), 0)});
        CHECK(r.mmu().mmusr == (SR_I | 2) && r.regs().a[0] == 0x11004, "invalid: %04x %08x", r.mmu().mmusr,
              r.regs().a[0]);
    }
    // Bus error on the second descriptor: B, I, N = 2 (the failed one counts, UM30 9-60), An the first (PRM 6-64:
    // only a descriptor read completely)
    {
        ShortTables t;
        Rig& r = t.r;
        r.bus.berrAt = 0x11004;
        r.reg(true, 0, ShortTables::LA);
        same("bus error", r.run({EA_A0, ptest(7, true, fcImm(1), 2)}),
             {LOCK, r32(0x10408, 0x11002), call("berr", 0x11004, 0, 5), UNLOCK});
        CHECK(r.completed() && r.mmu().mmusr == (SR_B | SR_I | 2) && r.regs().a[2] == 0x10408, "bus error: %04x %08x",
              r.mmu().mmusr, r.regs().a[2]);
    }
    // Root pointer with DT = 1: N = 0, An = 0 (PRM 6-64); with a limit: L and I
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, 0x0ff, 1, 0x200000)), "root DT 1");
        r.reg(true, 0, 0x3ff00000);
        r.reg(true, 1, 0x55555555);
        same("root DT 1", r.run({EA_A0, ptest(7, true, fcImm(1), 1)}), {});
        CHECK(r.mmu().mmusr == 0 && r.regs().a[1] == 0, "root DT 1: %04x %08x", r.mmu().mmusr, r.regs().a[1]);
        r.reg(true, 0, 0x40000000); // TIA index $100 above the limit $0ff
        r.run({EA_A0, ptest(7, true, fcImm(1), 1)});
        CHECK(r.mmu().mmusr == (SR_L | SR_I) && r.regs().a[1] == 0, "root limit: %04x %08x", r.mmu().mmusr,
              r.regs().a[1]);
    }
    // Long tables with S: S for FC2 = 0 only; the search goes on to the page (UM30 Table 9-3)
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 3, 0x10000)), "long tables");
        r.bus.put(0x10000 + 0x102 * 8, 4, 0x7fff0102); // S, short table
        r.bus.put(0x10000 + 0x102 * 8 + 4, 4, 0x11000);
        r.bus.put(0x11000 + 4, 4, 0x00222001);
        r.reg(true, 0, ShortTables::LA);
        r.run({EA_A0, ptest(7, true, fcImm(1), 4)});
        CHECK(r.mmu().mmusr == (SR_S | 2) && r.regs().a[4] == 0x11004, "S, user: %04x %08x", r.mmu().mmusr,
              r.regs().a[4]);
        r.run({EA_A0, ptest(7, true, fcImm(5))});
        CHECK(r.mmu().mmusr == 2, "S, supervisor: %04x", r.mmu().mmusr);
        // Level 2 ending at an indirect descriptor below it: S as well for FC2 = 0
        r.bus.put(0x11000 + 4, 4, 0x12002);
        r.bus.put(0x12000, 4, 0x00222001);
        r.run({EA_A0, ptest(2, true, fcImm(1), 4)});
        CHECK(r.mmu().mmusr == (SR_S | 2) && r.regs().a[4] == 0x11004, "S, indirect, user: %04x %08x", r.mmu().mmusr,
              r.regs().a[4]);
        r.run({EA_A0, ptest(2, true, fcImm(5))});
        CHECK(r.mmu().mmusr == 2, "S, indirect, supervisor: %04x", r.mmu().mmusr);
        r.bus.put(0x11000 + 4, 4, 0x00222001);
        // A limit in the long table descriptor: L and I, N = 1
        r.bus.put(0x10000 + 0x102 * 8, 4, 0x00000102); // upper limit 0: index 1 is out
        r.run({EA_A0, ptest(7, true, fcImm(1), 4)});
        CHECK(r.mmu().mmusr == (SR_L | SR_I | 1) && r.regs().a[4] == 0x10810, "limit: %04x %08x", r.mmu().mmusr,
              r.regs().a[4]);
    }
    // Indirect: the indirect descriptor and its page descriptor count as two; level 2 stops before the page
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 2, 0x10000)), "indirect");
        r.bus.put(0x10000 + 0x102 * 4, 4, 0x11002);
        r.bus.put(0x11000 + 4, 4, 0x12002); // indirect, short
        r.bus.put(0x12000, 4, 0x00222011);  // page with M
        r.reg(true, 0, ShortTables::LA);
        same("indirect, level 7", r.run({EA_A0, ptest(7, true, fcImm(1), 5)}),
             {LOCK, r32(0x10408, 0x11002), r32(0x11004, 0x12002), r32(0x12000, 0x222011), UNLOCK});
        CHECK(r.mmu().mmusr == (SR_M | 3) && r.regs().a[5] == 0x12000, "indirect: %04x %08x", r.mmu().mmusr,
              r.regs().a[5]);
        same("indirect, level 2", r.run({EA_A0, ptest(2, true, fcImm(1), 5)}),
             {LOCK, r32(0x10408, 0x11002), r32(0x11004, 0x12002), UNLOCK});
        CHECK(r.mmu().mmusr == 2 && r.regs().a[5] == 0x11004, "indirect level 2: %04x %08x", r.mmu().mmusr,
              r.regs().a[5]);
    }
    // FC lookup: the function code table counts as a level
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, true, 12, 0, 10, 10), root(false, NO_LIMIT, 2, 0x10000)), "FCL");
        r.bus.put(0x10000 + 1 * 4, 4, 0x14002);
        r.bus.put(0x14000 + 0x102 * 4, 4, 0x11002);
        r.bus.put(0x11000 + 4, 4, 0x00222001);
        r.reg(true, 0, ShortTables::LA);
        r.spaces(1, 1);
        same("FCL, SFC", r.run({EA_A0, ptest(7, true, FC_SFC, 6)}),
             {LOCK, r32(0x10004, 0x14002), r32(0x14408, 0x11002), r32(0x11004, 0x222001), UNLOCK});
        CHECK(r.mmu().mmusr == 3 && r.regs().a[6] == 0x11004, "FCL: %04x %08x", r.mmu().mmusr, r.regs().a[6]);
    }
    // Early termination with a long page descriptor and its limit
    {
        Rig r;
        CHECK(r.mmu(tcOf(false, false, 12, 0, 10, 10), root(false, NO_LIMIT, 3, 0x10000)), "early termination");
        r.bus.put(0x10000 + 0x102 * 8, 4, 0x00000001); // long page descriptor, upper limit 0
        r.bus.put(0x10000 + 0x102 * 8 + 4, 4, 0x00400000);
        r.reg(true, 0, ShortTables::LA - 0x1000); // B index 0: inside the limit
        r.run({EA_A0, ptest(7, true, fcImm(1))});
        CHECK(r.mmu().mmusr == 1, "early termination: %04x", r.mmu().mmusr);
        r.reg(true, 0, ShortTables::LA); // B index 1: outside
        r.run({EA_A0, ptest(7, true, fcImm(1))});
        CHECK(r.mmu().mmusr == (SR_L | SR_I | 1), "early termination, limit: %04x", r.mmu().mmusr);
    }
}

// PLOAD and PTEST with a TC that PMOVE cannot load with E = 1 (E = 0): no crash or shift by 32. The results are not
// defined by the manual; only that they end is checked (and UBSan, when the tests run with it). With `chain`, every
// descriptor that a search can read from $10000 to $2ffff is a short table descriptor for $10000, so that the search
// goes through all the levels and past 32 bits of address. With `early`, the third table holds page descriptors, so
// that a search that has used more than 32 bits ends early at level C
void oddTc() {
    const uint32_t tcs[] = {0x00000000, 0x000f0000, 0x00f0ffff, 0x000ff000, 0x00800000, 0x00000f00,
                            0x003fffff, 0x008ffff0, 0x008fffff, 0x00cfffff, 0x00f8ffff};
    for (uint32_t tc : tcs) {
        for (int dt = 1; dt <= 5; dt++) {
            const bool chain = dt == 4, early = dt == 5;
            Rig r;
            CHECK(r.mmu(tc, root(false, NO_LIMIT, chain || early ? 2 : dt, 0x10000)), "TC %08x", tc);
            if (chain) {
                for (uint32_t a = 0x10000; a < 0x30000; a += 4) r.bus.put(a, 4, 0x00010002);
            }
            if (early) {
                for (uint32_t a = 0x10000; a < 0x30000; a += 4) r.bus.put(a, 4, 0x00030002);
                for (uint32_t a = 0x30000; a < 0x50000; a += 4) r.bus.put(a, 4, 0x00050002);
                for (uint32_t a = 0x50000; a < 0x70000; a += 4) r.bus.put(a, 4, 0x00222001);
            }
            for (uint32_t la : {0u, 0xffffffffu, 0x12345678u}) {
                r.reg(true, 0, la);
                r.run({EA_A0, pload(false, fcImm(1))});
                CHECK(r.completed(), "PLOAD, TC %08x DT %d la %08x", tc, dt, la);
                r.run({EA_A0, ptest(7, true, fcImm(1), 1)});
                CHECK(r.completed(), "PTEST, TC %08x DT %d la %08x", tc, dt, la);
                r.run({EA_A0, ptest(0, true, fcImm(1))});
                CHECK(r.completed(), "PTEST 0, TC %08x DT %d la %08x", tc, dt, la);
            }
        }
    }
}

} // namespace

int main() {
    {
        Rig r;
        if (!r.ok) {
            printf("SKIP: no MC68030 in this build\n");
            return 0;
        }
    }
    decoding();
    pmove();
    pmoveFlush();
    configuration();
    configurationModes();
    clocks();
    pflushTests();
    ploadTests();
    ptestLevel0();
    ptestHistory();
    ptestLevels();
    oddTc();
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
