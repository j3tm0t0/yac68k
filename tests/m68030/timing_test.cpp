// The clocks of the MC68030, compared with the tables and the examples of its User's Manual (UM30), section 11. The
// tables are in timing_tables.h. Written from the manual, apart from the core's code and its tables.
//
// The rules of the manual:
// - In the instruction cache (11-10, 11-11): the clocks of the address and of the operation, less min(head of the
//   operation, tail of the address), less min(head of the first part, tail of the instruction before).
// - Data cache hits (11-16, 11-17), wait states (11-18, 11-19; MOVEM: 11-39), the table search (11-52 to 11-57).
// - Without the cache, the average case is the sum of both rows, without overlap (11-23).
// The examples of 11-12 to 11-22 are here as literals.
//
// Choices of yac68k that the tests need (README):
// - Each long word fetched from the bus adds its share of (average no-cache case - cache case). One clock is left open.
// - An asynchronous cycle (DSACKx, at least 3 clocks: 7-28, 7-48) counts as one with a wait state.
// - A data cycle that the table does not have takes 2 clocks and its wait states. A later cycle of a burst, 1 (7-48).
// - Cycles in CPU space (interrupt acknowledge, breakpoint) are in their rows. They have no bus class, and so neither
//   its wait states nor the clock of an asynchronous cycle.
// - An address part without any time (Dn, An) is no part: the head is that of the operation.
// - Without a row: a division by zero takes its row and that of TRAPcc, a BKPT that nothing answers its row and that of
//   an illegal instruction, one that is answered its row and that of the instruction.
//
// Where the manual has two rows for the same address, ([d16,An]) and ([d16,B]) with B = An (11-27), both are accepted,
// but only the same one in all situations of an instruction. The example of 11-20 asks for the second.
//
// Where the manual contradicts itself:
// - 11-22: TAS has the wait states of its write only, as if the read had hit. By 11-17 it always misses, and by 11-19
//   its waits count: 2 clocks more.
// - Figures 11-4 and 11-5 split their 16 clocks as 8 + 8 and 10 + 6, which the shares above do not give. The test takes
//   the number of bus cycles from the figures.
//
// Not tested: MOVE #<data>,CCR, for which the table that its row names has no address.
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <set>
#include <string>
#include <vector>

#include "timing_tables.h"
#include "yac68k/m68k.h"

using namespace m68030;

namespace {

int failures = 0, runs = 0;
std::set<const Row*> used;

bool expect(bool ok, const char* name, const char* what, long got = 0, long want = 0) {
    if (!ok && ++failures <= 80) printf("  %s: %s: got %ld, want %ld\n", name, what, got, want);
    return ok;
}
int larger(int a, int b) { return a > b ? a : b; }
int smaller(int a, int b) { return a < b ? a : b; }

// ---- The rules ----

enum Kind { OPERATION, FETCHED, CALCULATED }; // an address of the fetch tables includes the read of the operand

struct Part {
    const Row* row;
    Kind kind;
    int items; // registers of MOVEM
};

enum { DATA_HIT = 1, ADDRESS_MISS = 2, LOCKED = 4 }; // LOCKED: read-modify-write, which always misses (11-17)

int readsOf(const Part& p) {
    // 11-31, 11-34: two rows have 2 reads in the cache case, 1 in the other. A calculated address reads one pointer
    return smaller(p.row->cache.reads, p.row->noCache.reads) + (p.row->flags & ITEM_READS ? p.items : 0);
}
int writesOf(const Part& p) {
    if (!strcmp(p.row->name, "ROXd Mem by 1")) return 1; // the row has none
    return p.row->cache.writes + (p.row->flags & ITEM_WRITES ? p.items : 0);
}

struct Adjusted {
    int head, tail, clocks;
};

Adjusted adjust(const Part& p, int opHead, int w, int how) {
    const Row& r = *p.row;
    Adjusted a = {r.head + (r.opHead ? opHead : 0), r.tail, r.cache.clocks};
    const int n = p.items, late = larger(0, w - 2);
    if (r.flags & ITEM_READS) { // 11-39
        a.clocks += 4 * n + late * n;
        return a;
    }
    if (r.flags & ITEM_WRITES) {
        a.clocks += 2 * n + (n - 1) * w + late;
        a.tail = w <= 2 ? (n - 1) * w : n * w + n * (w - 2);
        return a;
    }
    const int reads = readsOf(p), writes = writesOf(p);
    if (p.kind == OPERATION) {
        if (!(how & DATA_HIT) || how & LOCKED) a.clocks += w * reads; // 2a, 2b
        a.clocks += w * writes;                                       // 3a, 3b
        if (writes) a.tail += w;
    } else if (how & DATA_HIT) {
        if (p.kind == FETCHED && reads && a.tail > 0) {
            const int less = a.tail > 1 ? a.tail - 1 : 1;
            a.tail -= less;
            a.clocks -= less;
        }
        if (how & ADDRESS_MISS) a.clocks += w;
    } else {
        a.clocks += w * reads; // 1a to 1c
        if (p.kind == FETCHED && reads) a.tail += w;
    }
    return a;
}

struct Model { // one instruction: what the manual adds up
    std::vector<Part> parts;
    std::vector<const Row*> rows; // all its rows, those without clocks included: compare() marks them as used
    Model() {}
    Model& add(const Row* r, Kind k = OPERATION, int items = 0) {
        if (!r) return *this;
        rows.push_back(r);
        if (k == OPERATION || r->cache.clocks) parts.push_back(Part{r, k, items});
        return *this;
    }
    int reads() const {
        int n = 0;
        for (const Part& p : parts) n += readsOf(p);
        return n;
    }
    int writes() const {
        int n = 0;
        for (const Part& p : parts) n += writesOf(p);
        return n;
    }
    int prefetches() const {
        int n = 0;
        for (const Part& p : parts) n += p.row->noCache.prefetches;
        return n;
    }
    // With waits: 11-23
    int noCache(int w) const {
        int n = w * (reads() + writes());
        for (const Part& p : parts)
            n += p.row->noCache.clocks + (p.row->flags & ITEM_READS ? 4 : p.row->flags & ITEM_WRITES ? 2 : 0) * p.items;
        return n;
    }
    // Equation 11-2. `tail`: of the instruction before, and then of this one
    int clocks(int& tail, int w = 0, int how = 0) const {
        int total = 0;
        for (size_t i = 0; i < parts.size(); i++) {
            const Adjusted a = adjust(parts[i], i + 1 < parts.size() ? parts[i + 1].row->head : 0, w, how);
            total += a.clocks - smaller(a.head, tail);
            tail = a.tail;
        }
        return total;
    }
    int clocksAfter(int tail, int w = 0, int how = 0) const { return clocks(tail, w, how); }
};

const Row* find(const char* name) {
    for (const Row& r : ROWS)
        if (!strcmp(r.name, name)) return &r;
    expect(false, name, "no such row");
    return &ROWS[0];
}

// 11-52 to 11-56. `bus`: the clocks of a bus cycle
struct Walk {
    bool functionCode;
    int longs, shorts; // descriptors, those of the pages included, indirect ones not
    bool longPage, early;
    int indirect; // the indirect descriptor: 0 none, 1 short, 2 long
    int pointerWrites;
    bool pageWrite;
};
int searchClocks(const Walk& w, int bus) {
    int n = 7 + (w.functionCode ? 6 : 8) + 8;
    n += w.longs * (6 + bus + larger(0, bus - 4)) - (w.longPage ? 2 : 0);
    n += w.shorts * (3 + bus);
    n += w.pointerWrites * (4 + larger(0, bus - 3));
    n += w.pageWrite ? 2 + larger(0, bus - 3) : 0;
    n += w.indirect == 2 ? 2 + 2 * bus : w.indirect ? 3 + bus : 0;
    return n + (w.early ? 3 : 0);
}

// ---- Memory. The code and the data are in different lines of the caches ----

const uint32_t VECTORS = 0x0000, CODE = 0x1040, TARGET = 0x1080, HANDLER = 0x10c0, STACK = 0x6000, DATA = 0x7000;
const uint32_t POINTER = 0x00018080; // what the memory indirect modes read, and so the address of their operand
const uint32_t TABLES = 0x10000;     // of the MMU
const uint16_t NOP = 0x4e71;
const uint32_t LONG_HEAD = 0xedc00000; // BFFFO D0{0:32},D0: a head of 20 and 20 clocks, so that it shows the tail

class Bus : public m68k::Bus {
public:
    static uint8_t mem[0x20000];
    m68k::Cpu* cpu = nullptr;
    int program = 0, data = 0; // bus cycles
    uint64_t last = 0;
    bool backwards = false; // cycles() was less than at the call before

    int answer = -1; // the word that answers a breakpoint cycle (-1: a bus error)
    int spaceCalls = 0, acknowledged = 0;
    bool cpuSpaceRead(uint32_t a, int, uint32_t& v) override {
        clock();
        spaceCalls++;
        if (a >= 0x20000) return coprocessorRead(a & 0x1f, v);
        v = (uint32_t)answer;
        return answer >= 0;
    }
    bool cpuSpaceWrite(uint32_t a, int, uint32_t) override {
        clock();
        spaceCalls++;
        return a >= 0x20000 && script;
    }
    // A coprocessor, if script is not null: these are its answers in the response register, then "null, done"
    const uint16_t* script = nullptr;
    int scriptLength = 0, scriptAt = 0;
    uint32_t saveFormat = 0;
    bool coprocessorRead(uint32_t reg, uint32_t& v) {
        if (reg == 4) { // the save register
            v = saveFormat;
            return script != nullptr;
        }
        v = reg ? 0 : scriptAt < scriptLength ? script[scriptAt++] : 0x0802u;
        return script != nullptr;
    }
    int interruptAck(int) override {
        clock();
        acknowledged++;
        return -1;
    }
    int spaceCycles() const { return spaceCalls + acknowledged; }

    // Each cycle: 'P' an instruction fetch, 'R' and 'W' data
    struct Call {
        char kind;
        uint32_t address;
    };
    Call calls[64];
    int count = 0;
    void log(char kind, uint32_t a) {
        if (count < 64) calls[count++] = Call{kind, a};
    }

    // Instruction fetches are whole long words. An operand or a pointer in program space is at one of these addresses,
    // where no code is
    uint32_t operandsFrom = 0, operandsTo = 0;
    bool isData(uint32_t a, int size, int fc) const {
        return (fc & 3) != 2 || size != 4 || (a >= operandsFrom && a < operandsTo);
    }
    void put16(uint32_t a, uint32_t v) {
        mem[a] = (uint8_t)(v >> 8);
        mem[a + 1] = (uint8_t)v;
    }
    void put32(uint32_t a, uint32_t v) {
        put16(a, v >> 16);
        put16(a + 2, v & 0xffff);
    }
    void clock() {
        const uint64_t now = cpu->cycles();
        if (now < last) backwards = true;
        last = now;
    }
    void forget() {
        program = data = spaceCalls = acknowledged = scriptAt = count = 0;
        clock();
    }
    int failSearch = 0; // the read of the MMU's tables that has a bus error (1: the first)
    uint32_t failAt = 1; // the address of an operand that has one (1: none)
    uint32_t in(uint32_t a, int size, int fc) {
        clock();
        if (failSearch && a >= TABLES && a < TABLES + 0x1000 && !--failSearch) cpu->busError(a, false, fc);
        if (a == failAt) cpu->busError(a, false, fc);
        const bool d = isData(a, size, fc);
        (d ? data : program)++;
        log(d ? 'R' : 'P', a);
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | mem[(a + (uint32_t)i) % sizeof mem];
        return v;
    }
    void out(uint32_t a, int size, uint32_t v) {
        clock();
        if (a == failAt) cpu->busError(a, true, 5);
        data++;
        log('W', a);
        for (int i = 0; i < size; i++) mem[(a + (uint32_t)i) % sizeof mem] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int) override { out(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { out(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { out(a, 4, v); }
    int dataPort = 32; // the port width of the data, for more bus cycles than the tables have
    int tablePort = 32; // that of the MMU's tables
    int secondPort = 0; // when not 0, that of the second long word of each long descriptor (at an address 8n + 4)
    int portWidth(uint32_t a, int) override {
        if (a >= TABLES && a < TABLES + 0x1000) return secondPort && (a & 4) ? secondPort : tablePort;
        return a >= STACK - 0x600 && a < DATA + 0x800 ? dataPort : 32;
    }
};
uint8_t Bus::mem[0x20000];

Bus bus;
m68k::Cpu cpu(&bus);
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(0)];

// ---- Instructions and addresses ----

struct Code {
    uint16_t w[24];
    int n = 0;
    bool indirect = false; // the memory holds pointers
    bool pcOperand = false, jump = false;
    int distance = -1, distanceWords = 0; // the words with a distance from the PC
    uint32_t d6 = 0;                      // or it is in D6
    Code& add(uint32_t v) {
        w[n++] = (uint16_t)v;
        return *this;
    }
    Code& addLong(uint32_t v) { return add(v >> 16).add(v & 0xffff); }
};

enum Mode { DN, AN, IND, POST, PRE, D16, ABSW, ABSL, IMM, D8, FULL };
enum Index { NO_INDEX, IN_BASE, AFTER }; // AFTER: added to the pointer

struct Ea {
    Mode mode;
    bool pc;
    int bd; // words: 0, 1, 2
    bool indirect;
    Index index;
    int od;
};

enum { // the modes that an instruction has, besides the control modes with An
    M_DN = 1,
    M_AN = 2,
    M_POST = 4,
    M_PRE = 8,
    M_IMM = 16,
    M_PC = 32,
    MEMORY = M_POST | M_PRE,
    DATA_MODES = MEMORY | M_DN | M_IMM | M_PC,
};

std::vector<Ea> addresses(unsigned modes) {
    std::vector<Ea> list;
    const auto simple = [&](Mode m, bool pc) { list.push_back(Ea{m, pc, 0, false, NO_INDEX, 0}); };
    if (modes & M_DN) simple(DN, false);
    if (modes & M_AN) simple(AN, false);
    simple(IND, false);
    if (modes & M_POST) simple(POST, false);
    if (modes & M_PRE) simple(PRE, false);
    simple(ABSW, false);
    simple(ABSL, false);
    if (modes & M_IMM) simple(IMM, false);
    for (int pc = 0; pc < (modes & M_PC ? 2 : 1); pc++) {
        simple(D16, pc != 0);
        simple(D8, pc != 0);
        for (int bd = 0; bd < 3; bd++) {
            for (int i = 0; i < 3; i++) {
                if (pc && !bd && i != IN_BASE) continue; // the operand would be in the code
                if (i != AFTER) list.push_back(Ea{FULL, pc != 0, bd, false, (Index)i, 0});
                for (int od = 0; od < 3; od++) list.push_back(Ea{FULL, pc != 0, bd, true, (Index)i, od});
            }
        }
    }
    return list;
}

// Adds the words of an address with register `reg` (all operands are long-word aligned) and returns the mode bits. The
// index is D7 = 8, or D6 where only it can bring the PC to the data
uint32_t addEa(Code& c, const Ea& e, uint32_t reg, int size) {
    const uint32_t here = CODE + 4 + 2 * (uint32_t)c.n;
    if (e.pc) c.pcOperand = true;
    if (e.indirect) c.indirect = true;
    switch (e.mode) {
    case DN: return reg;
    case AN: return 010 | reg;
    case IND: return 020 | reg;
    case POST: return 030 | reg;
    case PRE: return 040 | reg;
    case D16:
        if (e.pc) {
            c.distance = c.n;
            c.distanceWords = 1;
            c.add(DATA + 0x10 - here);
            return 072;
        }
        c.add(0x10);
        return 050 | reg;
    case ABSW: c.add(DATA + 0x10); return 070;
    case ABSL: c.addLong(DATA + 0x20); return 071;
    case IMM:
        if (size == 2) c.addLong(0x00010001);
        else c.add(1);
        return 074;
    case D8:
        if (e.pc) {
            c.d6 = DATA + 0x10 - here - 4;
            c.add(0x6804);
            return 073;
        }
        c.add(0x7804);
        return 060 | reg;
    case FULL: break;
    }
    const bool d6 = e.pc && !e.bd;
    uint32_t word = 0x0100 | (uint32_t)(e.bd + 1) << 4;
    word |= e.index == NO_INDEX ? 0x0040 : d6 ? 0x6800 : 0x7800;
    if (e.indirect) word |= (uint32_t)(e.od + 1) | (e.index == AFTER ? 4 : 0);
    c.add(word);
    uint32_t base = 0x10;
    if (e.pc) base = DATA + 0x10 - here;
    if (d6) {
        c.d6 = base;
    } else if (e.pc) {
        c.distance = c.n;
        c.distanceWords = e.bd;
    }
    if (e.bd == 1) c.add(base);
    if (e.bd == 2) c.addLong(base);
    if (e.od == 1) c.add(0x10);
    if (e.od == 2) c.addLong(0x10);
    return e.pc ? 073 : 060 | reg;
}

// The row of a table: the names of the immediate and the MOVE tables have a prefix. "or" begins a second name
const Row* findAddress(const Row* rows, int count, const char* prefix, bool full, const char* address) {
    for (int i = 0; i < count; i++) {
        const char* s = rows[i].name;
        const bool isFull = !strncmp(s, "full ", 5);
        if (isFull != full) continue;
        if (isFull) s += 5;
        if (strncmp(s, prefix, strlen(prefix))) continue;
        s += strlen(prefix);
        const size_t n = strlen(address);
        if (!strncmp(s, address, n) && (!s[n] || !strncmp(s + n, " or ", 4))) return rows + i;
    }
    return nullptr;
}

// The one or two rows that fit
std::vector<const Row*> rowsOf(const Row* rows, int count, const char* prefix, const Ea& e, int size) {
    std::vector<const Row*> found;
    const auto look = [&](bool full, const char* address) {
        const Row* const r = findAddress(rows, count, prefix, full, address);
        if (r) found.push_back(r);
        return r != nullptr;
    };
    static const char* const immediate[] = {"#<data>.B", "#<data>.W", "#<data>.L"};
    switch (e.mode) {
    case DN: look(false, "Dn"); break;
    case AN: look(false, "An"); break;
    case IND: look(false, "(An)"); break;
    case POST: look(false, "(An)+"); break;
    case PRE: look(false, "-(An)"); break;
    case D16: look(false, "(d16,An)"); break;
    case ABSW: look(false, "(xxx).W") || look(false, "$XXX.W") || look(false, "XXX.W"); break;
    case ABSL: look(false, "(xxx).L") || look(false, "$XXX.L") || look(false, "XXX.L"); break;
    case IMM: look(false, immediate[size]); break;
    case D8: look(false, "(d8,An,Xn)"); break;
    case FULL: {
        static const char* const displacement[] = {"", "d16,", "d32,"};
        static const char* const outer[] = {"", ",d16", ",d32"};
        char text[48];
        if (!e.indirect) {
            if (e.bd == 1) look(true, e.index ? "(d16,An,Xn)" : "(d16,An)");
            snprintf(text, sizeof text, "(%sB)", displacement[e.bd]);
            look(false, text);
            break;
        }
        const char* const od = outer[e.od];
        if (e.bd == 1 && e.index != IN_BASE) {
            snprintf(text, sizeof text, "([d16,An]%s%s)", e.index ? ",Xn" : "", od);
            if (!look(false, text)) { // MOVE has only the one with the index
                snprintf(text, sizeof text, "([d16,An],Xn%s)", od);
                look(false, text);
            }
        }
        snprintf(text, sizeof text, "([%sB]%s%s)", displacement[e.bd], e.index == AFTER ? ",I" : "", od);
        if (!look(false, text)) { // 11-59 has no ([d16,B],I,d32)
            snprintf(text, sizeof text, "([%sB]%s)", displacement[e.bd], od);
            look(false, text);
        }
    }
    }
    return found;
}

#define TABLE(t) t, (int)(sizeof t / sizeof t[0])
std::vector<const Row*> addressRows(EaTable t, const Ea& e, int size, bool longImmediate) {
    const char* const prefix = longImmediate ? "#<data>.L," : "#<data>.W,";
    switch (t) {
    case FETCH_EA: return rowsOf(TABLE(FETCH), "", e, size);
    case FETCH_IMM_EA: return rowsOf(TABLE(FETCH_IMM), prefix, e, size);
    case CALC_EA: return rowsOf(TABLE(CALC), "", e, size);
    case CALC_IMM_EA: return rowsOf(TABLE(CALC_IMM), prefix, e, size);
    case JUMP_EA: return rowsOf(TABLE(JUMP), "", e, size);
    case MMU_EA: return rowsOf(TABLE(CALC_MMU), "", e, size);
    case NONE: break;
    }
    return std::vector<const Row*>();
}
Kind kindOf(EaTable t) { return t == FETCH_EA || t == FETCH_IMM_EA ? FETCHED : CALCULATED; }

m68k::MmuRegisters mmuOff() { // the root pointers must be valid (UM30 9-52)
    m68k::MmuRegisters m;
    m.crp = m.srp = (uint64_t)0x7fff0002 << 32;
    return m;
}

struct State {
    m68k::Registers r;
    uint32_t stack[20]; // on the stack
    int stackCount;
    uint32_t data; // all of the operands
    m68k::MmuRegisters mmu;
};

State usual() {
    State s;
    memset(&s.r, 0, sizeof s.r);
    memset(s.stack, 0, sizeof s.stack);
    s.stackCount = 0;
    for (int i = 0; i < 8; i++) s.r.d[i] = 1;
    s.r.d[7] = 8;
    for (int i = 0; i < 7; i++) s.r.a[i] = DATA + 0x40 * (uint32_t)i;
    s.r.ssp = STACK;
    s.r.usp = STACK - 0x400;
    s.r.sr = 0x2700;
    s.data = 0x00010001;
    s.mmu = mmuOff();
    return s;
}

// ---- Measuring ----

struct Setup {
    bool cache = true, dataCache = false;
    int shift = 0;       // words, of the code
    int waitsBefore = -1; // ST (A6) with these waits comes before, with a tail of 1 and the waits. -1: a NOP, with none
    int waits = 0;
    int termination = 1;
    int level = 0; // of an interrupt that is requested before the instruction
};

struct Result {
    int clocks, program, data, space;
    int next; // the clocks of LONG_HEAD behind it, or -1
};

int portWidth = 0; // when not 0, setClass() gives this port width (with termination 0)
void setClass(const char* name, int waits, int termination) {
    m68k::BusClass cls;
    cls.waits.read8 = cls.waits.read16 = cls.waits.read32 = (uint8_t)waits;
    cls.waits.write8 = cls.waits.write16 = cls.waits.write32 = (uint8_t)waits;
    cls.termination = (uint8_t)termination;
    cls.portWidth = (uint8_t)(portWidth ? portWidth : termination ? 32 : 0);
    expect(cpu.setBusClass(0, cls), name, "setBusClass()");
}

const uint32_t CACHE_ON = 0x001, CACHE_CLEAR = 0x808, DATA_CACHE_ON = 0x100;
void setCaches(const char* name, uint32_t cacr) {
    m68k::ControlRegisters control;
    cpu.getControlRegisters(control);
    control.vbr = VECTORS;
    control.cacr = cacr;
    control.sfc = control.dfc = 5;
    expect(cpu.setControlRegisters(control), name, "setControlRegisters()");
}

void fill(uint32_t from, uint32_t to, uint32_t value) {
    for (uint32_t a = from; a < to; a += 4) bus.put32(a, value);
}

void setMemory(const Code& code, const State& s, uint32_t at) {
    fill(DATA - 0x20, DATA + 0x400, code.indirect ? POINTER : s.data);
    fill(POINTER - 0x20, POINTER + 0x100, s.data);
    fill(STACK - 0x600, STACK + 0x40, 0);
    fill(CODE, HANDLER + 0x40, (uint32_t)NOP << 16 | NOP);
    fill(VECTORS, VECTORS + 0x400, HANDLER);
    for (int i = 0; i < code.n; i++) bus.put16(at + 2 * (uint32_t)i, code.w[i]);
    if (code.distance >= 0) { // the code is not where it was written for
        const uint32_t a = at + 2 * (uint32_t)code.distance, back = at - (CODE + 4);
        if (code.distanceWords == 1) bus.put16(a, code.w[code.distance] - back);
        else bus.put32(a, ((uint32_t)code.w[code.distance] << 16 | code.w[code.distance + 1]) - back);
    }
    bus.put32(at + 2 * (uint32_t)code.n, LONG_HEAD);
    bus.put32(TARGET, LONG_HEAD);
    bus.put32(HANDLER, LONG_HEAD);
    for (int i = 0; i < s.stackCount; i++) bus.put32(s.r.ssp + 4 * (uint32_t)i, s.stack[i]);
}

void start(const m68k::Registers& from, uint32_t pc) {
    m68k::Registers r = from;
    r.pc = pc;
    r.prefetch[0] = (uint16_t)(bus.mem[pc] << 8 | bus.mem[pc + 1]);
    r.prefetch[1] = (uint16_t)(bus.mem[pc + 2] << 8 | bus.mem[pc + 3]);
    cpu.setRegisters(r);
}

m68k::Registers now() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

int step(const char* name) {
    const uint64_t before = cpu.cycles();
    const int clocks = cpu.step();
    bus.clock();
    expect((uint64_t)clocks == cpu.cycles() - before, name, "step() against cycles()", clocks,
           (long)(cpu.cycles() - before));
    return clocks;
}

// Runs `code` at CODE + 4 + 2 x shift. With the caches, a first run fills them
Result measure(const char* name, const Code& code, const State& s, const Setup& u) {
    Result result = {0, 0, 0, 0, -1};
    const uint32_t at = CODE + 4 + 2 * (uint32_t)u.shift;
    bus.operandsFrom = DATA - 0x20; // where a jump reads its pointer, but not where it goes
    bus.operandsTo = !code.pcOperand || (code.jump && !code.indirect) ? 0 : code.jump ? POINTER - 0x20 : sizeof bus.mem;
    cpu.setIPL(0);
    setCaches(name, CACHE_CLEAR | (u.cache ? CACHE_ON : 0) | (u.dataCache ? DATA_CACHE_ON : 0));
    for (int pass = u.cache ? 0 : 1; pass < 2; pass++) {
        setMemory(code, s, at);
        if (u.waitsBefore >= 0) bus.put16(at - 2, 0x50d6);
        if (pass != (u.cache ? 0 : 1)) setCaches(name, CACHE_ON | (u.dataCache ? DATA_CACHE_ON : 0));
        expect(cpu.setMmuRegisters(s.mmu), name, "setMmuRegisters()");
        setClass(name, larger(0, u.waitsBefore), 1);
        m68k::Registers r = s.r;
        if (code.d6) r.d[6] = code.d6 - 2 * (uint32_t)u.shift;
        start(r, CODE);
        for (int i = 0; i < 2 + u.shift; i++) cpu.step();
        setClass(name, u.waits, u.termination);
        cpu.setIPL(u.level);
        bus.forget();
        result.clocks = step(name);
        result.program = bus.program;
        result.data = bus.data;
        result.space = bus.spaceCycles();
        cpu.setIPL(0);
        const uint32_t pc = now().pc;
        const bool known = pc == at + 2 * (uint32_t)code.n || pc == TARGET || pc == HANDLER || code.jump;
        if (u.cache && known && !cpu.stopped() && !cpu.halted()) {
            bus.forget();
            result.next = step(name);
            if (pass) expect(bus.program == 0, name, "the next instruction is not in the cache", bus.program);
        }
        if (!pass)
            for (int i = 0; i < 3; i++) cpu.step();
    }
    return result;
}

enum {
    COUNTS_OPEN = 1,    // the number of data cycles is not that of the table
    LONG_IMMEDIATE = 2, // an immediate of a long word comes before the address
    LOCK = 4,
    HANDLED = 8, // it must end in the handler
};

// Marks the rows of a model as used (testAllUsed()) when the core gave its clocks
void credit(bool good, const Model& m) {
    if (good) used.insert(m.rows.begin(), m.rows.end());
}

// Compares one instruction in all situations with a model, or with the better one of several
void compare(const char* name, const Code& code, const State& s, const std::vector<Model>& models, int flags = 0,
             int level = 0) {
    char what[96];
    bool ok = false;
    runs++;
    for (size_t k = 0; k < models.size(); k++) { // all of them, so that each row that gives the time counts as used
        const Model& m = models[k];
        const bool report = k + 1 == models.size() && !ok;
        int bad = 0;
        const auto test = [&](bool good, const char* text, long got, long want) {
            if (good) return;
            bad++;
            if (report) expect(false, name, text, got, want);
        };
        const int cycles = m.reads() + m.writes(), locked = flags & LOCK ? LOCKED : 0;
        // The cycles that the table does not have, and wait states only for those that there are
        const auto more = [&](const Result& r, int w) {
            const int all = r.data + r.space;
            return all > cycles ? (all - cycles) * (2 + w) : (all - cycles) * w;
        };
        const auto tail = [&](const Result& r, int t, const char* text) {
            if (r.next >= 0) test(r.next == 20 - smaller(20, t), text, 20 - r.next, t);
        };
        Setup u;
        u.level = level;
        // In the cache
        {
            const Result r = measure(name, code, s, u);
            int t = 0;
            const int want = m.clocks(t);
            test(r.program == 0, "program cycles from the cache", r.program, 0);
            if (flags & HANDLED) test(r.next >= 0, "no exception", 0, 0);
            if (!(flags & COUNTS_OPEN)) test(r.data + r.space == cycles, "data cycles", r.data + r.space, cycles);
            test(r.clocks == want + more(r, 0), "clocks, cache case", r.clocks, want + more(r, 0));
            tail(r, t, "tail");
        }
        // After an instruction with a tail
        static const int before[] = {0, 1, 6, 12};
        for (int w : before) {
            u.waitsBefore = w;
            const Result r = measure(name, code, s, u);
            const int want = m.clocksAfter(1 + w) + more(r, 0);
            snprintf(what, sizeof what, "clocks after a tail of %d", 1 + w);
            test(r.clocks == want, what, r.clocks, want);
        }
        u.waitsBefore = -1;
        // With wait states, and asynchronous: one more
        static const struct {
            int waits, termination;
        } slow[] = {{1, 1}, {2, 1}, {3, 1}, {6, 1}, {0, 2}, {2, 2}, {0, 0}, {2, 0}};
        for (const auto& i : slow) {
            u.waits = i.waits;
            u.termination = i.termination;
            const int w = i.waits + (i.termination ? 0 : 1);
            const Result r = measure(name, code, s, u);
            int t = 0;
            const int want = m.clocks(t, w) + more(r, w);
            snprintf(what, sizeof what, "clocks with %d waits, termination %d", i.waits, i.termination);
            test(r.clocks == want - w * r.space, what, r.clocks, want - w * r.space);
            if (r.data + r.space != cycles) continue;
            snprintf(what, sizeof what, "tail with %d waits, termination %d", i.waits, i.termination);
            tail(r, t, what);
        }
        u.waits = 0;
        u.termination = 1;
        // Data cache hits
        if (m.reads() && !(flags & COUNTS_OPEN) && !level) {
            u.dataCache = true;
            const Result r = measure(name, code, s, u);
            int t = 0;
            const int want = m.clocks(t, 0, DATA_HIT | locked);
            if (!locked) test(r.data == m.writes(), "data cycles with data cache hits", r.data, m.writes());
            test(r.clocks == want, "clocks with data cache hits", r.clocks, want);
            tail(r, t, "tail with data cache hits");
            u.dataCache = false;
        }
        // Without the cache, at an even and at an odd word
        u.cache = false;
        for (int i = 0; i < 4; i++) {
            u.shift = i & 1;
            u.waits = i > 1 ? 3 : 0;
            if (u.waits && m.parts.back().items) continue; // the formulas of MOVEM are for the cache case
            const Result r = measure(name, code, s, u);
            const int w = u.waits, p = m.prefetches(), f = r.program;
            const int cached = m.clocksAfter(0, w), average = m.noCache(w);
            // With wait states the overlap within the instruction grows, and it is not said whether that is so here
            int share = p ? (average - cached) * f / p : 0, other = p ? (m.noCache(0) - m.clocksAfter(0)) * f / p : 0;
            const int rest = cached + f * w + more(r, w) - w * r.space;
            const int least = rest + smaller(share, other), most = rest + larger(share, other) + 1;
            snprintf(what, sizeof what, "clocks without the cache, %d fetches, word %d, %d waits", f, u.shift, w);
            test(r.clocks >= least && r.clocks <= most, what, r.clocks, least);
        }
        ok = ok || !bad;
        credit(!bad, m); // only a model that the core matched
    }
}

// One row, or `dn` for a register if it is not null, for all addresses in `modes`. The words of `between` come before
// those of the address
struct RowTest {
    const char *row, *dn;
    uint32_t op;
    unsigned modes;
    int size, flags, items;
    Code between;
    State s;
    RowTest(const char* rowName, uint32_t opcode, unsigned allModes, int operandSize = 1)
        : row(rowName), dn(nullptr), op(opcode), modes(allModes), size(operandSize), flags(0), items(0), s(usual()) {}
    RowTest& forDn(const char* name) {
        dn = name;
        return *this;
    }
    RowTest& with(int f) {
        flags = f;
        return *this;
    }
    RowTest& state(const State& t) {
        s = t;
        return *this;
    }
    RowTest& registers(int n) {
        items = n;
        return *this;
    }
    RowTest& words(const Code& c) {
        between = c;
        return *this;
    }
    void run() const {
        for (const Ea& e : addresses(modes)) {
            const Row* const r = find((e.mode == DN || e.mode == AN) && dn ? dn : row);
            Code c;
            c.jump = r->ea == JUMP_EA;
            c.add(0);
            for (int i = 0; i < between.n; i++) c.add(between.w[i]);
            c.w[0] = (uint16_t)(op | addEa(c, e, 0, size));
            std::vector<Model> models;
            std::string names;
            if (r->ea == NONE) {
                models.push_back(Model().add(r));
            } else {
                for (const Row* a : addressRows(r->ea, e, size, (flags & LONG_IMMEDIATE) != 0)) {
                    models.push_back(Model().add(a, kindOf(r->ea)).add(r, OPERATION, items));
                    if (names.empty()) names = a->name;
                }
            }
            char name[200];
            snprintf(name, sizeof name, "%s, %s%s, %04x", r->name, names.c_str(), e.pc ? " (PC)" : "", c.w[0]);
            if (expect(!models.empty(), name, "no row for the address", e.mode)) compare(name, c, s, models, flags);
        }
    }
};

// Instructions without an address: the rows add up
void testRows(const char* name, const Code& c, std::initializer_list<const char*> rows, int flags = 0,
              const State& s = usual(), int level = 0) {
    Model m;
    for (const char* r : rows) m.add(find(r));
    compare(name, c, s, std::vector<Model>(1, m), flags, level);
}
void testPlain(const char* row, const Code& c, int flags = 0, const State& s = usual()) {
    expect(find(row)->ea == NONE, row, "a row without an address");
    char name[120];
    snprintf(name, sizeof name, "%s, %04x", row, c.w[0]);
    testRows(name, c, {row}, flags, s);
}
void testPlain(const char* row, uint32_t op, int flags = 0) { testPlain(row, Code().add(op), flags); }

// ---- The instructions ----

void testMoveOf(const Ea& from, const Ea& to, int size) {
    static const uint32_t sizes[] = {1, 3, 2};
    if (!size && (from.mode == AN || to.mode == AN)) return;
    Code c;
    c.add(0);
    const uint32_t source = addEa(c, from, 0, size), destination = addEa(c, to, 1, size);
    c.w[0] = (uint16_t)(sizes[size] << 12 | (destination & 7) << 9 | (destination >> 3) << 6 | source);
    const bool reg = from.mode == DN || from.mode == AN;
    const std::vector<const Row*> sources = rowsOf(TABLE(FETCH), "", from, size);
    std::vector<const Row*> destinations;
    if (reg) destinations = rowsOf(TABLE(ROWS), "MOVE Rn,", to, size);
    if (destinations.empty()) destinations = rowsOf(TABLE(ROWS), "MOVE SOURCE,", to, size);
    if (destinations.empty()) destinations = rowsOf(TABLE(ROWS), "MOVE EA,", to, size);
    std::vector<Model> models;
    for (const Row* d : destinations)
        for (const Row* s : sources) models.push_back(Model().add(s, FETCHED).add(d));
    char name[160];
    snprintf(name, sizeof name, "MOVE %04x, %s to %s", c.w[0], sources.empty() ? "?" : sources[0]->name,
             destinations.empty() ? "?" : destinations[0]->name);
    if (expect(!models.empty(), name, "no row for the address")) compare(name, c, usual(), models);
}

void testMove() {
    const std::vector<Ea> sources = addresses(DATA_MODES | M_AN), destinations = addresses(MEMORY | M_DN | M_AN);
    for (const Ea& from : sources)
        for (const Ea& to : destinations) {
            // All sources with a few destinations, all destinations with a few sources
            const bool few = to.mode == DN || to.mode == IND || to.mode == D16 || to.mode == D8;
            const bool some = from.mode < D16 || from.mode == IMM || (from.mode == D8 && !from.pc);
            const bool full = from.mode == FULL && to.mode == FULL && from.bd == to.bd && from.od == to.od && !from.pc;
            if (few || some || full) testMoveOf(from, to, 2);
            if (few && some)
                for (int size = 0; size < 2; size++) testMoveOf(from, to, size);
        }
}

void testSpecialMove() {
    static const uint32_t exg[] = {0xc141, 0xc149, 0xc189};
    for (uint32_t op : exg) testPlain("EXG Ry,Rx", op);
    testPlain("MOVEC Cr,Rn", Code().add(0x4e7a).add(0x1801));
    testPlain("MOVEC Cr,Rn", Code().add(0x4e7a).add(0x1002));
    testPlain("MOVEC Rn,Cr-A", Code().add(0x4e7b).add(0x1800)); // USP
    testPlain("MOVEC Rn,Cr-A", Code().add(0x4e7b).add(0x1802)); // CAAR
    testPlain("MOVEC Rn,Cr-B", Code().add(0x4e7b).add(0x1000)); // SFC
    testPlain("MOVEC Rn,Cr-B", Code().add(0x4e7b).add(0x1001)); // DFC
    testPlain("MOVEC Rn,Cr-B", Code().add(0x4e7b).add(0x1002)); // CACR
    testPlain("MOVE CCR,Dn", 0x42c1);
    testPlain("MOVE SR,Dn", 0x40c1);
    testPlain("MOVE Dn,CCR", 0x44c1);
    RowTest("MOVE CCR,Mem", 0x42c0, MEMORY).run();
    RowTest("MOVE SR,Mem", 0x40c0, MEMORY).run();
    RowTest("MOVE EA,CCR", 0x44c0, MEMORY | M_PC).with(COUNTS_OPEN).run(); // the row has no read
    State s = usual();
    s.r.d[0] = 0x2700;
    s.data = 0x27002700;
    RowTest("MOVE EA,SR", 0x46c0, MEMORY | M_PC | M_DN).state(s).run();
    static const int counts[] = {1, 2, 3, 5, 14};
    for (int n : counts) {
        const Code list = Code().add(((1u << n) - 1) << 1);
        RowTest("MOVEM EA,RL", 0x4cc0, M_POST | M_PC).words(list).registers(n).run();
        RowTest("MOVEM RL,EA", 0x48c0, M_PRE).words(list).registers(n).run();
    }
    RowTest("MOVEM EA,RL", 0x4c80, 0).words(Code().add(2)).registers(1).run(); // MOVEM.W
    RowTest("MOVEM RL,EA", 0x4880, 0).words(Code().add(2)).registers(1).run();
    testPlain("MOVEP.W Dn,(d16,An)", Code().add(0x0188).add(0));
    testPlain("MOVEP.L Dn,(d16,An)", Code().add(0x01c8).add(0));
    testPlain("MOVEP.W (d16,An),Dn", Code().add(0x0108).add(0));
    testPlain("MOVEP.L (d16,An),Dn", Code().add(0x0148).add(0));
    for (uint32_t size = 0; size < 3; size++) {
        RowTest("MOVES EA,Rn", 0x0e00 | size << 6, MEMORY).words(Code().add(0x1000)).run();
        RowTest("MOVES Rn,EA", 0x0e00 | size << 6, MEMORY).words(Code().add(0x1800)).run();
    }
    testPlain("MOVE An,USP", 0x4e61);
    testPlain("MOVE USP,An", 0x4e69);
    testPlain("SWAP Dn", 0x4841);
}

void testArithmetic() {
    static const struct {
        const char *toDn, *registers, *toMemory;
        uint32_t op;
    } two[] = {{"ADD EA,Dn", "ADD Rn,Dn", "ADD Dn,EA", 0xd200},
               {"SUB EA,Dn", "SUB Rn,Dn", "SUB Dn,EA", 0x9200},
               {"AND EA,Dn", "AND Dn,Dn", "AND Dn,EA", 0xc200},
               {"OR EA,Dn", "OR Dn,Dn", "OR Dn,EA", 0x8200},
               {"CMP EA,Dn", "CMP Rn,Dn", "EOR Dn,EA", 0xb200}};
    for (const auto& t : two) {
        for (uint32_t size = 0; size < 3; size++) {
            RowTest(t.toDn, t.op | size << 6, DATA_MODES, (int)size).forDn(t.registers).run();
            RowTest(t.toMemory, t.op | 0x100 | size << 6, MEMORY).run();
        }
        if (t.op != 0xc200 && t.op != 0x8200)
            for (uint32_t size = 1; size < 3; size++) testPlain(t.registers, t.op | size << 6 | 010);
    }
    for (uint32_t size = 0; size < 3; size++) testPlain("EOR Dn,Dn", 0xb300 | size << 6);
    static const struct {
        const char *row, *registers;
        uint32_t op;
        int size;
    } toAn[] = {{"ADD.W EA,An", "ADDA.W Rn,An", 0xd2c0, 1}, {"ADDA.L EA,An", "ADDA.L Rn,An", 0xd3c0, 2},
                {"SUBA.W EA,An", "SUBA.W Rn,An", 0x92c0, 1}, {"SUBA.L EA,An", "SUBA.L Rn,An", 0x93c0, 2},
                {"CMPA EA,An", "CMPA Rn,An", 0xb2c0, 1}, {"CMPA EA,An", "CMPA Rn,An", 0xb3c0, 2}};
    for (const auto& t : toAn) RowTest(t.row, t.op, DATA_MODES | M_AN, t.size).forDn(t.registers).run();
    State inside = usual(), outside = usual();
    outside.r.d[1] = 0xfffffffb; // -5: below 0 for CHK.W and CHK.L (PRM 4-69)
    for (uint32_t size = 0; size < 3; size++) {
        inside.r.d[1] = size == 2 ? inside.data : 1;
        const uint32_t op = 0x00c0 | size << 9;
        RowTest("CMP2 EA,Rn", op, M_PC).with(COUNTS_OPEN).words(Code().add(0x1000)).state(inside).run();
        RowTest("CHK2 Mem,Rn (No Exception)", op, M_PC)
            .with(COUNTS_OPEN)
            .words(Code().add(0x1800))
            .state(inside)
            .run();
        RowTest("CHK2 Mem,Rn (Exception Taken)", op, M_PC)
            .with(COUNTS_OPEN | HANDLED)
            .words(Code().add(0x1800))
            .state(outside)
            .run();
    }
    static const struct {
        uint32_t op;
        int size;
    } chk[] = {{0x4380, 1}, {0x4300, 2}};
    for (const auto& c : chk) {
        RowTest("CHK EA,Dn (No Exception)", c.op, DATA_MODES, c.size).forDn("CHK Dn,Dn (No Exception)").run();
        RowTest("CHK EA,Dn (Exception Taken)", c.op, DATA_MODES, c.size)
            .forDn("CHK Dn,Dn (Exception Taken)")
            .with(COUNTS_OPEN | HANDLED)
            .state(outside)
            .run();
    }
    RowTest("MULU.W EA,Dn", 0xc2c0, DATA_MODES).run();
    RowTest("MULS.W EA,Dn", 0xc3c0, DATA_MODES).run();
    RowTest("DIVU.W EA,Dn", 0x82c0, DATA_MODES).forDn("DIVU.W Dn,Dn").run();
    RowTest("DIVS.W EA,Dn", 0x83c0, DATA_MODES).forDn("DIVS.W Dn,Dn").run();
    static const uint32_t extensions[] = {0x1001, 0x1402}; // 32 and 64 bits
    for (uint32_t e : extensions) {
        const Code u = Code().add(e), s = Code().add(e | 0x0800);
        RowTest("MULU.L EA,Dn", 0x4c00, DATA_MODES, 2).words(u).run();
        RowTest("MULS.L EA,Dn", 0x4c00, DATA_MODES, 2).words(s).run();
        RowTest("DIVU.L EA,Dn", 0x4c40, DATA_MODES, 2).forDn("DIVU.L Dn,Dn").words(u).run();
        RowTest("DIVS.L EA,Dn", 0x4c40, DATA_MODES, 2).forDn("DIVS.L Dn,Dn").words(s).run();
    }
}

void testImmediate() {
    testPlain("MOVEQ #<data>,Dn", 0x7201);
    testPlain("ADDQ #<data>,Rn", 0x5281);
    testPlain("ADDQ #<data>,Rn", 0x5289);
    testPlain("SUBQ #<data>,Rn", 0x5381);
    testPlain("SUBQ #<data>,Rn", 0x5389);
    for (uint32_t size = 0; size < 3; size++) {
        RowTest("ADDQ #<data>,Mem", 0x5200 | size << 6, MEMORY).run();
        RowTest("SUBQ #<data>,Mem", 0x5300 | size << 6, MEMORY).run();
        static const struct {
            const char *dn, *memory;
            uint32_t op;
        } rows[] = {{"ORI #<data>,Dn", "ORI #<data>,Mem", 0x0000},   {"ANDI #<data>,Dn", "ANDI #<data>,Mem", 0x0200},
                    {"SUBI #<data>,Dn", "SUBI #<data>,Mem", 0x0400}, {"ADDI #<data>,Dn", "ADDI #<data>,Mem", 0x0600},
                    {"EORI #<data>,Dn", "EORI #<data>,Mem", 0x0a00}, {"CMPI #<data>,Dn", "CMPI #<data>,Mem", 0x0c00}};
        const Code immediate = size == 2 ? Code().addLong(1) : Code().add(1);
        for (const auto& r : rows)
            RowTest(r.memory, r.op | size << 6, MEMORY | M_DN | (r.op == 0x0c00 ? M_PC : 0))
                .forDn(r.dn)
                .with(size == 2 ? LONG_IMMEDIATE : 0)
                .words(immediate)
                .run();
    }
}

void testDecimalAndSingle() {
    static const struct {
        const char *dn, *memory;
        uint32_t op;
    } pairs[] = {{"ABCD Dn,Dn", "ABCD -(An),-(An)", 0xc100}, {"SBCD Dn,Dn", "SBCD -(An),-(An)", 0x8100},
                 {"ADDX Dn,Dn", "ADDX -(An),-(An)", 0xd180}, {"SUBX Dn,Dn", "SUBX -(An),-(An)", 0x9180}};
    for (const auto& p : pairs) {
        testPlain(p.dn, p.op | 0x0201);
        testPlain(p.memory, p.op | 0x0208);
    }
    testPlain("CMPM (An)+,(An)+", 0xb388);
    testPlain("PACK Dn,Dn,#<data>", Code().add(0x8340).add(0));
    testPlain("PACK -(An),-(An),#<data>", Code().add(0x8348).add(0), COUNTS_OPEN);
    testPlain("UNPK Dn,Dn,#<data>", Code().add(0x8380).add(0));
    testPlain("UNPK -(An),-(An),#<data>", Code().add(0x8388).add(0), COUNTS_OPEN);
    static const struct {
        const char *dn, *memory;
        uint32_t op;
    } single[] = {{"CLR Dn", "CLR Mem", 0x4200}, {"NEG Dn", "NEG Mem", 0x4400}, {"NEGX Dn", "NEGX Mem", 0x4000},
                  {"NOT Dn", "NOT Mem", 0x4600}};
    for (const auto& i : single)
        for (uint32_t size = 0; size < 3; size++) RowTest(i.memory, i.op | size << 6, MEMORY | M_DN).forDn(i.dn).run();
    static const uint32_t ext[] = {0x4881, 0x48c1, 0x49c1};
    for (uint32_t op : ext) testPlain("EXT Dn", op);
    testPlain("NBCD Dn", 0x4801);
    static const uint32_t scc[] = {0x50c0, 0x51c0};
    for (uint32_t op : scc) RowTest("Scc Mem", op, MEMORY | M_DN).forDn("Scc Dn").run();
    testPlain("TAS Dn", 0x4ac1);
    RowTest("TAS Mem", 0x4ac0, MEMORY).with(LOCK).run();
    for (uint32_t size = 0; size < 3; size++)
        RowTest("TST Mem", 0x4a00 | size << 6, DATA_MODES, (int)size).forDn("TST Dn").run();
}

void testShifts() {
    static const struct {
        const char *immediate, *few, *many, *memory;
        uint32_t kind; // the type and the direction
    } shifts[] = {
        {"ASR #<data>,Dy", "ASR Dx,Dy (count <= size)", "ASR Dx,Dy (count > size)", "ASR Mem by 1", 0},
        {"ASL #<data>,Dy", "ASL Dx,Dy", "ASL Dx,Dy", "ASL Mem by 1", 1},
        {"LSd #<data>,Dy", "LSd Dx,Dy (count <= size)", "LSd Dx,Dy (count > size)", "LSd Mem by 1", 2},
        {"LSd #<data>,Dy", "LSd Dx,Dy (count <= size)", "LSd Dx,Dy (count > size)", "LSd Mem by 1", 3},
        {"ROXd Dn", "ROXd Dn", "ROXd Dn", "ROXd Mem by 1", 4},
        {"ROXd Dn", "ROXd Dn", "ROXd Dn", "ROXd Mem by 1", 5},
        {"ROd #<data>,Dy", "ROd Dx,Dy", "ROd Dx,Dy", "ROd Mem by 1", 6},
        {"ROd #<data>,Dy", "ROd Dx,Dy", "ROd Dx,Dy", "ROd Mem by 1", 7}};
    for (const auto& i : shifts) {
        const uint32_t left = (i.kind & 1) << 8, type = i.kind >> 1;
        RowTest(i.memory, 0xe0c0 | type << 9 | left, MEMORY).run();
        for (uint32_t size = 0; size < 3; size++) {
            const uint32_t op = 0xe001 | left | size << 6 | type << 3;
            testPlain(i.immediate, op | 1 << 9);
            testPlain(i.immediate, op); // by 8
            // D3 has the count
            const uint32_t bits = 8u << size, counts[] = {0, 1, bits, bits + 1, 63};
            for (uint32_t n : counts) {
                State s = usual();
                s.r.d[3] = n;
                testPlain(n > bits ? i.many : i.few, Code().add(op | 0x20 | 3 << 9), 0, s);
            }
        }
    }
}

void testBits() {
    static const char* const names[] = {"BTST", "BCHG", "BCLR", "BSET"};
    for (uint32_t k = 0; k < 4; k++) {
        char row[4][24];
        static const char* const ends[] = {" #<data>,Dn", " Dn,Dn", " #<data>,Mem", " Dn,Mem"};
        for (int i = 0; i < 4; i++) snprintf(row[i], sizeof row[i], "%s%s", names[k], ends[i]);
        const uint32_t type = k << 6;
        testPlain(row[0], Code().add(0x0801 | type).add(1));
        testPlain(row[1], 0x0301 | type);
        RowTest(row[2], 0x0800 | type, MEMORY | (k ? 0 : M_PC)).words(Code().add(1)).run();
        RowTest(row[3], 0x0300 | type, MEMORY | (k ? 0 : M_PC | M_IMM), 0).run();
    }
}

void testBitFields() {
    static const char* const names[] = {"BFTST", "BFEXTU", "BFCHG", "BFEXTS", "BFCLR", "BFFFO", "BFSET", "BFINS"};
    for (uint32_t k = 0; k < 8; k++) {
        char row[3][32];
        static const char* const ends[] = {" Dn", " Mem (<5 Bytes)", " Mem (5 Bytes)"};
        for (int i = 0; i < 3; i++) snprintf(row[i], sizeof row[i], "%s%s", names[k], ends[i]);
        const uint32_t op = 0xe8c0 | k << 8;
        const unsigned modes = k == 0 || k == 1 || k == 3 || k == 5 ? M_PC : 0;
        testPlain(row[0], Code().add(op | 1).add(0x1085)); // {2:5}
        static const uint32_t fields[] = {0x1085, 0x1000, 0x1108}; // {2:5}, {0:32}, {4:8}
        for (uint32_t f : fields) RowTest(row[1], op, modes).words(Code().add(f)).run();
        RowTest(row[2], op, modes).words(Code().add(0x1100)).run(); // {4:32}
    }
}

void testBranches() {
    const uint32_t there = TARGET - (CODE + 6);
    static const uint32_t taken[] = {0x6000, 0x6600}, notTaken = 0x6700; // Z is clear
    for (uint32_t op : taken) {
        testPlain("Bcc (Taken)", Code().add(op | there));
        testPlain("Bcc (Taken)", Code().add(op).add(there));
        testPlain("Bcc (Taken)", Code().add(op | 0xff).addLong(there));
    }
    testPlain("Bcc.B (Not Taken)", Code().add(notTaken | there));
    testPlain("Bcc.W (Not Taken)", Code().add(notTaken).add(there));
    testPlain("Bcc.L (Not Taken)", Code().add(notTaken | 0xff).addLong(there));
    testPlain("DBcc (cc = False, Count Not Expired)", Code().add(0x51c9).add(there));
    State s = usual();
    s.r.d[1] = 0;
    testPlain("DBcc (cc = False, Count Expired)", Code().add(0x51c9).add(there), 0, s);
    testPlain("DBcc (cc = True)", Code().add(0x50c9).add(there));
    // As the answer to a breakpoint cycle: the row of BKPT, and that of the branch. The displacement is in the program
    const Code byte = Code().add(0x4848), word = Code().add(0x4848).add(there);
    const Code more = Code().add(0x4848).addLong(there);
    const struct {
        const char* row;
        uint32_t op;
        const Code& code;
        const State& state;
    } answers[] = {{"Bcc (Taken)", 0x6600 | there, byte, s},
                   {"Bcc (Taken)", 0x6600, word, s},
                   {"Bcc.B (Not Taken)", 0x6700 | there, byte, s},
                   {"Bcc.W (Not Taken)", 0x6700, word, s},
                   {"Bcc.L (Not Taken)", 0x67ff, more, s},
                   {"DBcc (cc = False, Count Expired)", 0x51c9, word, s},
                   {"DBcc (cc = False, Count Not Expired)", 0x51ca, word, s},
                   {"DBcc (cc = True)", 0x50c9, word, s}};
    for (const auto& a : answers) {
        bus.answer = (int)a.op;
        char name[100];
        snprintf(name, sizeof name, "BKPT, answered with %04x, %s", (unsigned)a.op, a.row);
        testRows(name, a.code, {"BKPT", a.row}, COUNTS_OPEN, a.state);
    }
    bus.answer = -1;
}

State withStack(std::initializer_list<uint32_t> words) {
    State s = usual();
    s.r.ssp -= 0x40;
    for (uint32_t w : words) s.stack[s.stackCount++] = w;
    return s;
}

void testControl() {
    static const struct {
        const char* row;
        uint32_t op, value;
    } sr[] = {{"ANDI to SR", 0x027c, 0xffff}, {"EORI to SR", 0x0a7c, 0}, {"ORI to SR", 0x007c, 0},
              {"ANDI to CCR", 0x023c, 0xff},  {"EORI to CCR", 0x0a3c, 0}, {"ORI to CCR", 0x003c, 0}};
    for (const auto& i : sr) testPlain(i.row, Code().add(i.op).add(i.value));
    const uint32_t there = TARGET - (CODE + 6);
    testPlain("BSR", Code().add(0x6100 | there));
    testPlain("BSR", Code().add(0x6100).add(there));
    testPlain("BSR", Code().add(0x61ff).addLong(there));
    State s = usual();
    s.r.d[1] = s.data;
    s.r.d[2] = 7;
    RowTest("CAS (Successful Compare)", 0x0ec0, MEMORY).with(LOCK).words(Code().add(0x0081)).state(s).run();
    RowTest("CAS (Unsuccessful Compare)", 0x0ec0, MEMORY).with(LOCK).words(Code().add(0x0082)).state(s).run();
    testPlain("CAS2 (Successful Compare)", Code().add(0x0efc).add(0x8081).add(0x90c1), LOCK, s);
    testPlain("CAS2 (Unsuccessful Compare)", Code().add(0x0efc).add(0x8082).add(0x90c2), LOCK, s);
    State jump = usual();
    jump.data = LONG_HEAD;
    RowTest("JMP", 0x4ec0, M_PC).state(jump).run();
    RowTest("JSR", 0x4e80, M_PC).state(jump).run();
    RowTest("LEA", 0x43c0, M_PC).run();
    RowTest("PEA", 0x4840, M_PC).run();
    testPlain("LINK.W", Code().add(0x4e51).add(0xfff0));
    testPlain("LINK.L", Code().add(0x4809).addLong(0xfffffff0));
    testPlain("NOP", NOP);
    testPlain("RTD", Code().add(0x4e74).add(8), 0, withStack({TARGET}));
    testPlain("RTS", Code().add(0x4e75), 0, withStack({TARGET}));
    // The stack is aligned, so that the PC of RTR is not: one cycle more
    testPlain("RTR", Code().add(0x4e77), COUNTS_OPEN, withStack({TARGET >> 16, TARGET << 16}));
    testPlain("UNLK", 0x4e59);
}

void testExceptions() {
    const int trap = COUNTS_OPEN | HANDLED;
    testPlain("TRAP #n", 0x4e41, trap);
    testPlain("Illegal Instruction", 0x4afc, trap);
    testPlain("A-Line Trap", 0xa000, trap);
    testPlain("F-Line Trap", 0xf1c0, trap);
    State user = usual();
    user.r.sr = 0;
    testPlain("Privilege Violation", Code().add(0x4e70), trap, user);
    testPlain("TRAPcc (Trap)", 0x50fc, trap);
    testPlain("TRAPcc (No Trap)", 0x51fc);
    testPlain("TRAPcc.W (Trap)", Code().add(0x50fa).add(0), trap);
    testPlain("TRAPcc.W (No Trap)", Code().add(0x51fa).add(0));
    testPlain("TRAPcc.L (Trap)", Code().add(0x50fb).addLong(0), trap);
    testPlain("TRAPcc.L (No Trap)", Code().add(0x51fb).addLong(0));
    State overflow = usual();
    overflow.r.sr |= 2;
    testPlain("TRAPV (Trap)", Code().add(0x4e76), trap, overflow);
    testPlain("TRAPV (No Trap)", 0x4e76);
    testPlain("RESET Instruction", 0x4e70);
    testPlain("STOP", Code().add(0x4e72).add(0x2700));

    const Code nop = Code().add(NOP);
    State s = usual();
    s.r.sr = 0x2000;
    testRows("interrupt, I stack", nop, {"Interrupt (I-Stack)"}, trap, s, 3);
    s.r.sr = 0x3000;
    testRows("interrupt, M stack", nop, {"Interrupt (M-Stack)"}, trap, s, 3);
    s = usual();
    s.r.d[2] = 0;
    testRows("DIVU.W D2,D1, zero", Code().add(0x82c2), {"DIVU.W Dn,Dn", "TRAPcc (Trap)"}, trap, s);
    testRows("DIVS.W D2,D1, zero", Code().add(0x83c2), {"DIVS.W Dn,Dn", "TRAPcc (Trap)"}, trap, s);
    testRows("BKPT, not answered", Code().add(0x4848), {"BKPT", "Illegal Instruction"}, trap);
    bus.answer = 0xd281; // ADD.L D1,D1
    testRows("BKPT, answered with ADD.L", Code().add(0x4848), {"BKPT", "ADD Rn,Dn"}, COUNTS_OPEN);
    bus.answer = -1;

    // RTE: the words of the frames are aligned as with UM30 8-32. "RTE (Throwaway)": "Add the time for RTE on second
    // stack frame" (11-51)
    const uint32_t pc = TARGET << 16, sr = 0x2700u << 16 | TARGET >> 16;
    testPlain("RTE (Normal Four Word)", Code().add(0x4e73), COUNTS_OPEN, withStack({sr, pc}));
    testPlain("RTE (Six Word)", Code().add(0x4e73), COUNTS_OPEN, withStack({sr, pc | 0x2000, CODE}));
    testRows("RTE of a throwaway frame and a normal one", Code().add(0x4e73),
             {"RTE (Throwaway)", "RTE (Normal Four Word)"}, COUNTS_OPEN, withStack({sr, pc | 0x1000, sr, pc}));
    testRows("RTE of two throwaway frames and a normal one", Code().add(0x4e73),
             {"RTE (Throwaway)", "RTE (Throwaway)", "RTE (Normal Four Word)"}, COUNTS_OPEN,
             withStack({sr, pc | 0x1000, sr, pc | 0x1000, sr, pc}));
    // The format error has no row: 2 clocks and the wait states for each bus cycle (README)
    for (int w = 0; w < 4; w += 3) {
        Setup u;
        u.waits = w;
        const Result r = measure("RTE, format error", Code().add(0x4e73), withStack({sr, pc | 0x5000}), u);
        expect(now().pc == HANDLER + 4, "RTE, format error", "PC", (long)now().pc, HANDLER + 4);
        expect(r.data >= 5, "RTE, format error", "data cycles", r.data, 5);
        expect(r.clocks == r.data * (2 + w), "RTE, format error", "clocks", r.clocks, r.data * (2 + w));
        runs++;
    }
}

// A trace, after the instruction in the same step or in one of its own. Compared with the instruction and its row
void testTrace() {
    const Row *const nop = find("NOP"), *const branch = find("Bcc (Taken)"), *const trace = find("TRACE");
    for (int kind = 0; kind < 3; kind++) { // NOP with T1, BRA with T0, NOP with T0 (no trace)
        const char* const name = kind == 0 ? "NOP, T1" : kind == 1 ? "BRA, T0" : "NOP, T0";
        const Code c = Code().add(kind == 1 ? 0x6000 | (TARGET - (CODE + 6)) : NOP);
        for (int w = 0; w < 3; w += 2) {
            setCaches(name, CACHE_CLEAR | CACHE_ON);
            setClass(name, w, 1);
            expect(cpu.setMmuRegisters(mmuOff()), name, "setMmuRegisters()");
            int clocks = 0;
            for (int pass = 0; pass < 2; pass++) {
                setMemory(c, usual(), CODE + 4);
                m68k::Registers r = usual().r;
                r.sr = kind == 0 ? 0xa700 : 0x6700;
                start(r, CODE + 4);
                bus.forget();
                clocks = step(name);
                if (kind < 2 && now().pc != HANDLER) clocks += step(name);
                expect(now().pc == (kind < 2 ? HANDLER : CODE + 6), name, "PC", (long)now().pc);
            }
            Model m;
            m.add(kind == 1 ? branch : nop);
            if (kind < 2) m.add(trace);
            const int more = bus.data - m.reads() - m.writes();
            const int want = m.clocksAfter(0, w) + (more > 0 ? more * (2 + w) : more * w);
            expect(bus.program == 0, name, "program cycles from the cache", bus.program);
            expect(clocks == want, name, "clocks", clocks, want);
            credit(clocks == want, m);
            runs++;
        }
    }
}

// An instruction of a coprocessor that waits, an interrupt with frame $9, and the RTE from it. All cycles take 3 clocks
// here (asynchronous). The row of RTE has the 5 clocks of the read of the response, 4 follow, and 4 for the end. The handler has a NOP before the RTE, so that nothing overlaps
void testCoprocessorFrame() {
    const char* const name = "frame $9";
    static const uint16_t waiting[] = {0x8900, 0x8900, 0x0802};
    bus.script = waiting;
    bus.scriptLength = 3;
    const Code general = Code().add(0xf200).add(0);
    State s = usual();
    s.r.sr = 0x2000;
    s.r.ssp -= 0x100;
    setCaches(name, CACHE_CLEAR | CACHE_ON);
    expect(cpu.setMmuRegisters(mmuOff()), name, "setMmuRegisters()");
    setClass(name, 0, 0);
    int clocks = 0, data = 0, space = 0;
    for (int pass = 0; pass < 2; pass++) { // the second one has the handler in the cache
        setMemory(general, s, CODE + 4);
        bus.put32(HANDLER, (uint32_t)NOP << 16 | 0x4e73);
        start(s.r, CODE + 4);
        bus.forget();
        cpu.step();
        cpu.setIPL(3);
        cpu.step();
        cpu.setIPL(0);
        const uint32_t sp = now().ssp;
        expect(now().pc == HANDLER && bus.mem[sp + 6] == 0x90, name, "no interrupt with this frame", (long)now().pc);
        cpu.step();
        bus.data = bus.program = bus.spaceCalls = 0;
        bus.scriptAt = 2; // done
        clocks = step(name);
        if (now().pc != CODE + 8) clocks += step(name);
        data = bus.data;
        space = bus.spaceCalls;
    }
    expect(now().pc == CODE + 8, name, "PC after the RTE", (long)now().pc, CODE + 8);
    Model m;
    m.add(find("RTE (Coprocessor)"));
    const int more = data - m.reads(), want = m.clocksAfter(0, 1) + (more > 0 ? 3 * more : more) + 4 + 4;
    expect(clocks == want && space == 1, name, "clocks of the RTE and the response", clocks, want);
    credit(clocks == want && space == 1, m);
    bus.script = nullptr;
    runs++;
}

// ---- The MMU's instructions, and the table searches ----

void testMmuInstructions() {
    static const struct {
        const char* row;
        uint32_t word, data, tc;
        int flags;
    } moves[] = {
        {"PMOVE (from CRP, SRP)", 0x4e00, 0, 0, 0},
        {"PMOVE (from CRP, SRP)", 0x4a00, 0, 0, 0},
        {"PMOVE (to CRP, SRP, valid)", 0x4c00, 2, 0, 0},
        {"PMOVE (to CRP, SRP, valid)", 0x4800, 2, 0, 0},
        {"PMOVE (to CRP, SRP, invalid)", 0x4c00, 0, 0, COUNTS_OPEN | HANDLED},
        {"PMOVE (from TT0, TT1)", 0x0a00, 0, 0, 0},
        {"PMOVE (from TT0, TT1)", 0x0e00, 0, 0, 0},
        {"PMOVE (to TT0, TT1)", 0x0800, 0x00ff8107, 0, 0},
        {"PMOVE (to TT0, TT1)", 0x0c00, 0x00ff8107, 0, 0},
        {"PMOVE (from MMUSR)", 0x6200, 0, 0, 0},
        {"PMOVE (to MMUSR)", 0x6000, 0, 0, 0},
        {"PMOVE (from TC)", 0x4200, 0, 0, 0},
        {"PMOVE (to TC), translation disabled", 0x4000, 0x00c0aa00, 0, 0},
        {"PMOVE (to TC, valid), translation enabled", 0x4000, 0x80c0aa00, 1, 0},
        {"PMOVE (to TC, invalid), translation enabled", 0x4000, 0x80c00000, 1, COUNTS_OPEN | HANDLED},
    };
    for (const auto& m : moves) {
        State s = usual();
        s.data = m.data;
        if (m.tc) s.mmu.tt0 = 0x00ff8107; // everything is transparent
        RowTest(m.row, 0xf000, 0).words(Code().add(m.word)).with(m.flags).state(s).run();
    }
    testPlain("PFLUSHA", Code().add(0xf000).add(0x2400));
    static const struct {
        const char *flush, *flushAddress;
        uint32_t functionCodes[2];
    } kinds[] = {{"PFLUSH <fc>,#<mask> (fc is immediate or data register)",
                  "PFLUSH <fc>,#<mask>,<ea> (fc is immediate or data register)",
                  {0x15, 0x09}},
                 {"PFLUSH <fc>,#<mask> (fc is in SFC or DFC register)",
                  "PFLUSH <fc>,#<mask>,<ea> (fc is in SFC or DFC register)",
                  {0, 1}}};
    for (const auto& k : kinds)
        for (uint32_t fc : k.functionCodes) {
            testPlain(k.flush, Code().add(0xf000).add(0x30e0 | fc));
            RowTest(k.flushAddress, 0xf000, 0).words(Code().add(0x38e0 | fc)).run();
        }
    RowTest("PTEST[R:W] <fc>,<ea>,#0", 0xf000, 0).words(Code().add(0x8215)).run();
    RowTest("PTEST[R:W] <fc>,<ea>,#0", 0xf000, 0).words(Code().add(0x8015)).run();
}

// Translation tables that map each page to itself, in the formats of a row of 11-57, for the addresses below 0x20000.
// Pages of 4 KB: the last level has 5 bits, those above it 4, and the rest is the initial shift
struct Tables {
    m68k::MmuRegisters mmu;
    Walk walk;
    // updates: 0 no U and M bits are to be set, 1 those of the page, 2 all. early: the last pointer is a page
    // descriptor. indirect: 1 a short, 2 a long descriptor behind the page table
    void build(const char* formats, int updates, bool early, int indirect) {
        uint32_t at = TABLES;
        const bool functionCode = formats[0] != 'x';
        char levels[6];
        int n = 0;
        for (const char* f = formats; *f; f++)
            if (*f != 'x') levels[n++] = *f;
        levels[n] = 0;
        const int address = n - (functionCode ? 1 : 0); // levels with bits of the address
        walk = Walk{functionCode, 0, 0, false, early, indirect, 0, updates > 0};
        mmu = m68k::MmuRegisters();
        mmu.tc = 0x80c00000 | (functionCode ? 0x01000000 : 0) | (uint32_t)(15 - 4 * (address - 1)) << 16;
        for (int i = 0; i < address; i++) mmu.tc |= (i + 1 < address ? 4u : 5u) << (12 - 4 * i);
        const uint32_t type = levels[0] == 'L' ? 3 : 2;
        mmu.crp = mmu.srp = (uint64_t)(0x7fff0000 | type) << 32 | at;
        const int last = early ? n - 2 : n - 1; // the level with the page descriptors
        for (int i = 0; i <= last; i++) {
            const bool isLong = levels[i] == 'L', pages = i == last;
            const int bytes = isLong ? 8 : 4, entries = i == 0 && functionCode ? 8 : i == n - 1 ? 32 : 16;
            const uint32_t next = at + 0x100, behind = at + 0x100;
            for (int e = 0; e < entries; e++) {
                uint32_t target = next, kind = levels[i + 1] == 'L' ? 3 : 2, bits = updates == 2 ? 0 : 8; // U
                if (pages) {
                    target = early ? 0 : (uint32_t)e << 12;
                    kind = 1;
                    bits = updates ? 0 : 0x18; // U and M
                    if (indirect) {
                        const uint32_t size = indirect == 2 ? 8 : 4;
                        put(behind + size * (uint32_t)e, indirect == 2, target, kind, bits);
                        target = behind + size * (uint32_t)e;
                        kind = indirect == 2 ? 3 : 2;
                        bits = 0;
                    }
                }
                put(at + (uint32_t)(e * bytes), isLong, target, kind, bits);
            }
            // The script of 11-52 to 11-55: the descriptor that points to the page descriptor is the indirect one (UM30
            // 9-27, 9-28), by its own format; the page descriptor behind it counts as a long or a short one. A long
            // page descriptor is "one box less", also at an early termination (only one at the root pointer is not)
            if (pages && indirect) {
                walk.indirect = isLong ? 2 : 1;
                (indirect == 2 ? walk.longs : walk.shorts)++;
                walk.longPage = indirect == 2;
            } else {
                (isLong ? walk.longs : walk.shorts)++;
                if (pages) walk.longPage = isLong;
            }
            if (updates == 2 && !pages) walk.pointerWrites++;
            at = next;
        }
    }
    static void put(uint32_t at, bool isLong, uint32_t target, uint32_t kind, uint32_t bits) {
        if (isLong) {
            bus.put32(at, 0x7ffffc00 | bits | kind); // the limit does not limit
            bus.put32(at + 4, target);
        } else {
            bus.put32(at, target | bits | kind);
        }
    }
    int reads() const { return 2 * walk.longs + walk.shorts + walk.indirect; }
    int writes() const { return walk.pointerWrites + (walk.pageWrite ? 1 : 0); }
};

// One instruction that misses in the ATC, with the code in the cache and in the ATC, against the same one that hits.
// (A0) is in a page that nothing used before
struct Miss {
    int hit, miss, data, space;
};
Miss measureMiss(const char* name, const Code& code, const Tables& t, int waits, int termination, bool flushTwice,
                 const State& s) {
    Miss result = {0, 0, 0, 0};
    setCaches(name, CACHE_CLEAR | CACHE_ON);
    setClass(name, waits, termination);
    static uint8_t tables[0x1000];
    memcpy(tables, bus.mem + TABLES, sizeof tables);
    expect(cpu.setMmuRegisters(t.mmu), name, "setMmuRegisters()");
    // The code runs three times: with (A0) in another page, then in its own twice
    for (int pass = 0; pass < 3; pass++) {
        setMemory(code, s, CODE + 4);
        memcpy(bus.mem + TABLES, tables, sizeof tables);
        m68k::Registers r = s.r;
        if (!pass) r.a[0] = POINTER;
        if (pass == 2 && flushTwice) break;
        start(r, CODE);
        cpu.step();
        cpu.step();
        bus.forget();
        const int clocks = step(name);
        if (pass) expect(bus.program == 0, name, "program cycles from the cache", bus.program);
        if (pass == 1) result = Miss{0, clocks, bus.data, bus.spaceCycles()};
        if (pass == 2) result.hit = clocks;
        for (int i = 0; i < 3 && !pass; i++) cpu.step();
        expect(now().pc != HANDLER, name, "an exception");
    }
    return result;
}

void testSearch(const char* formats, int updates, bool early, int indirect, const Search::Count* printed) {
    static const struct {
        int waits, termination;
    } buses[] = {{0, 1}, {1, 1}, {2, 1}, {4, 1}, {0, 0}, {2, 0}, {255, 1}, {255, 0}};
    for (const auto& b : buses) {
        const int w = b.waits + (b.termination ? 0 : 1), length = 2 + w;
        char name[120];
        snprintf(name, sizeof name, "search %s, updates %d%s, indirect %d, cycles of %d clocks", formats, updates,
                 early ? ", early" : "", indirect, length);
        Tables t;
        t.build(formats, updates, early, indirect);
        const int want = searchClocks(t.walk, length), cycles = t.reads() + t.writes();
        if (printed && !w) {
            // 11-57 has 44 for xSLLx without updates; the script gives 42
            const int misprint = !strcmp(formats, "xSLLx") && !updates ? 2 : 0;
            expect(want + misprint == printed->clocks, name, "the script and 11-57", want, printed->clocks);
            expect(t.reads() == printed->reads && t.writes() == printed->writes, name, "the cycles of 11-57", cycles,
                   printed->reads + printed->writes);
        }
        for (int write = 0; write < 2; write++) {
            const Miss m = measureMiss(name, Code().add(write ? 0x2081 : 0x2210), t, b.waits, b.termination, false,
                                       usual()); // MOVE.L D1,(A0), or (A0),D1
            expect(m.data == cycles + 1, name, write ? "bus cycles, write" : "bus cycles, read", m.data, cycles + 1);
            expect(m.miss - m.hit == want, name, write ? "clocks, write" : "clocks, read", m.miss - m.hit, want);
        }
        // PLOAD: its row and the search. PTEST: between the row of level 0 and the maximum
        static const struct {
            const char* row;
            uint32_t word;
        } loads[] = {{"PLOAD[R:W] <fc>,<ea> (fc is immediate or data register)", 0x2215},
                     {"PLOAD[R:W] <fc>,<ea> (fc is immediate or data register)", 0x2015},
                     {"PLOAD[R:W] <fc>,<ea> (fc is in SFC or DFC register)", 0x2200}};
        const Row* const address = findAddress(TABLE(CALC_MMU), "", false, "(An)");
        for (const auto& l : loads) {
            const Miss m = measureMiss(l.row, Code().add(0xf010).add(l.word), t, b.waits, b.termination, true,
                                       usual());
            const Model load = Model().add(address, CALCULATED).add(find(l.row));
            const int all = load.clocksAfter(0) + want;
            expect(m.data == cycles, name, "bus cycles of PLOAD", m.data, cycles);
            expect(m.miss == all, name, "clocks of PLOAD", m.miss, all);
            credit(m.miss == all, load);
        }
        if (!w && !updates) {
            const Row* const none = find("PTEST[R:W] <fc>,<ea>,#0");
            const Row* const six = find("PTEST[R:W] <fc>,<ea>,#6");
            for (uint32_t level = 1; level < 8; level++) {
                const Miss m = measureMiss(name, Code().add(0xf010).add(0x8215 | level << 10), t, 0, 1, true, usual());
                const Model zero = Model().add(address, CALCULATED).add(none);
                const int least = zero.clocksAfter(0);
                const int most = Model().add(address, CALCULATED).add(six).clocksAfter(0);
                expect(m.miss >= least && m.miss <= most, name, "clocks of PTEST", m.miss, most);
                // A level that reaches the page: the row of level 0 and the whole search (UM30 11-50)
                const int levels = t.walk.longs + t.walk.shorts + (t.walk.indirect ? 1 : 0);
                if ((int)level >= levels) {
                    expect(m.miss == least + want, name, "clocks of PTEST to the page", m.miss, least + want);
                    credit(m.miss == least + want, zero);
                }
            }
        }
        runs++;
    }
}

// A narrow port: "the time required for two bus cycles in the case of a 16-bit data bus ... four bus cycles in the case
// of an 8-bit data bus" is the bus cycle time of the script (UM30 11-51, 11-52). Two short descriptors, asynchronous
// cycles of 3 clocks: 7 + 8 + 8 + 2 x (3 + bus) with bus 3, 6 and 12. A long one reads two long words, each of which
// takes the time of one bus cycle of the script. And wait states up to 255 (a 32-bit cycle of 258 clocks)
void testNarrowSearches() {
    static const struct {
        const char* formats;
        int width, waits, clocks;
    } cases[] = {{"xSSxx", 32, 0, 35}, {"xSSxx", 16, 0, 41}, {"xSSxx", 8, 0, 53},
                 {"xLSxx", 16, 0, 7 + 8 + 8 + (6 + 6 + 2) + (3 + 6)},
                 {"xSLxx", 8, 0, 7 + 8 + 8 + (3 + 12) + (6 + 12 + 8 - 2)},
                 {"xSSxx", 32, 255, 7 + 8 + 8 + 2 * (3 + 258)}};
    for (const auto& c : cases) {
        char name[80];
        snprintf(name, sizeof name, "search %s, port of %d bits, %d waits", c.formats, c.width, c.waits);
        Tables t;
        t.build(c.formats, 0, false, 0);
        portWidth = c.width;
        const Miss m = measureMiss(name, Code().add(0x2210), t, c.waits, 0, false, usual()); // MOVE.L (A0),D1
        portWidth = 0;
        expect(m.miss - m.hit == c.clocks, name, "clocks", m.miss - m.hit, c.clocks);
        runs++;
    }
    // The long words of each long descriptor on different ports, asynchronous: 3 clocks for the first, 6 for the
    // second over 16 bits. The script has one bus for both; the second takes the place of the bus in max(bus - 4, 0)
    // and in the second bus of 2 x bus (README)
    static const struct {
        const char* formats;
        int indirect, clocks;
    } mixed[] = {{"xLLxx", 0, 7 + 8 + 8 + (6 + 3 + 2) + (6 + 3 + 2 - 2)},
                 {"xLLxx", 2, 7 + 8 + 8 + (6 + 3 + 2) + (2 + 3 + 6) + (6 + 3 + 2 - 2)}};
    for (const auto& c : mixed) {
        char name[80];
        snprintf(name, sizeof name, "search %s, indirect %d, long words on ports of 32 and 16 bits", c.formats,
                 c.indirect);
        Tables t;
        t.build(c.formats, 0, false, c.indirect);
        bus.secondPort = 16;
        const Miss m = measureMiss(name, Code().add(0x2210), t, 0, 0, false, usual()); // MOVE.L (A0),D1
        bus.secondPort = 0;
        expect(m.miss - m.hit == c.clocks, name, "clocks", m.miss - m.hit, c.clocks);
        runs++;
    }
}

void testSearches() {
    for (const Search& s : SEARCHES) {
        const Search::Count* const columns[] = {&s.none, &s.page, &s.all};
        for (int updates = 0; updates < 3; updates++) {
            testSearch(s.tables, updates, false, 0, columns[updates]);
            testSearch(s.tables, updates, true, 0, nullptr);
            testSearch(s.tables, updates, false, 1, nullptr);
            testSearch(s.tables, updates, false, 2, nullptr);
        }
    }
}

// A bus error in a table search: the cycles of the descriptor that was not read take their own clocks. PTEST finds a
// long descriptor on an 8-bit port, of whose cycles the first, the second, ... fails: each one more is 2 clocks, 1 for
// an asynchronous cycle, and the wait states
void testFailedSearch() {
    const char* const name = "PTEST, a bus error in the table search";
    for (int w = 0; w < 256; w += 255) {
        int before = 0;
        for (int k = 1; k <= 8; k++) {
            Tables t;
            t.build("LLxxx", 0, false, 0);
            setCaches(name, CACHE_CLEAR | CACHE_ON);
            setClass(name, w, 0);
            expect(cpu.setMmuRegisters(t.mmu), name, "setMmuRegisters()");
            int clocks = 0;
            for (int pass = 0; pass < 2; pass++) { // the second one in the cache
                const Code c = Code().add(0xf010).add(0x9e15); // PTESTR #5,(A0),#7
                static uint8_t tables[0x1000];
                memcpy(tables, bus.mem + TABLES, sizeof tables);
                setMemory(c, usual(), CODE + 4);
                memcpy(bus.mem + TABLES, tables, sizeof tables);
                start(usual().r, CODE);
                cpu.step();
                cpu.step();
                bus.forget();
                bus.tablePort = 8;
                bus.failSearch = pass ? k : 0;
                clocks = step(name);
                bus.tablePort = 32;
                expect(now().pc == CODE + 8, name, "PC", (long)now().pc, CODE + 8);
                for (int i = 0; i < 3 && !pass; i++) cpu.step();
            }
            expect(bus.failSearch == 0, name, "the bus error did not come", bus.failSearch);
            m68k::MmuRegisters m;
            cpu.getMmuRegisters(m);
            expect((m.mmusr & 0x8400) == 0x8400, name, "MMUSR: B and I", m.mmusr, 0x8400);
            if (k > 1) expect(clocks - before == 3 + w, name, "clocks of one cycle more", clocks - before, 3 + w);
            before = clocks;
            runs++;
        }
    }
}

// The frames of a bus error ($B: the row of the long fault) and of an odd target ($A: the short one), and the RTE of
// both. The fault takes the place of the instruction that it ends; the odd target is found after the jump, whose time
// stays. RTE of $B makes the access again in its own time, a write as a cycle that the row does not have; that of $A
// goes on at a PC that the handler made even. The cycle that failed is not in the count of the Bus: its wait states
// stay. A 16-bit port for the stack and the operand, with asynchronous cycles (one more clock): only there do the two
// rows give different times, as the short one with 2 clocks for each write beyond it comes to the long one otherwise
void testFaultFrames() {
    for (int kind = 0; kind < 3; kind++) {
        static const char* const names[] = {"bus error, read", "bus error, write", "address error"};
        const char* const name = names[kind];
        // MOVE.L (A1),D1; MOVE.L D1,(A1); JMP (A1)
        const Code c = Code().add(kind == 0 ? 0x2211 : kind == 1 ? 0x2281 : 0x4ed1);
        for (int i = 0; i < 3; i++) {
            const bool narrow = i == 2;
            const int waits = i == 1 ? 2 : 0, w = waits + narrow;
            bus.dataPort = narrow ? 16 : 32;
            State s = usual();
            s.r.a[1] = kind == 2 ? TARGET + 1 : DATA + 0x40;
            setCaches(name, CACHE_CLEAR | CACHE_ON);
            expect(cpu.setMmuRegisters(mmuOff()), name, "setMmuRegisters()");
            setClass(name, waits, narrow ? 0 : 1);
            int clocks = 0, back = 0, jump = 0, data = 0, reads = 0;
            for (int pass = 0; pass < 3; pass++) { // 0: fills the cache; 1: the jump to an even address; 2: measured
                if (pass == 1 && kind < 2) continue;
                setMemory(c, s, CODE + 4);
                bus.put32(HANDLER, (uint32_t)NOP << 16 | 0x4e73);
                State from = s;
                if (pass == 1) from.r.a[1] = TARGET;
                start(from.r, CODE + 4);
                bus.failAt = kind < 2 ? DATA + 0x40 : 1;
                bus.forget();
                clocks = step(name);
                bus.failAt = 1;
                if (pass == 1) {
                    jump = clocks;
                    continue;
                }
                if (now().pc != HANDLER) clocks += step(name);
                data = bus.data;
                const uint32_t sp = now().ssp;
                expect(now().pc == HANDLER && bus.mem[sp + 6] >> 4 == (kind < 2 ? 0xb : 0xa), name, "no such frame",
                       (long)now().pc);
                if (kind == 2) bus.put32(sp + 2, TARGET);
                cpu.step(); // NOP
                bus.forget();
                back = step(name);
                reads = bus.data;
            }
            const uint32_t next = kind < 2 ? CODE + 6 : TARGET;
            expect(now().pc == next, name, "PC after the RTE", (long)now().pc, next);
            expect(bus.program <= 2, name, "the RTE runs from the cache", bus.program);
            Model fault, rte;
            fault.add(find(kind < 2 ? "Bus Cycle Fault (Long)" : "Bus Cycle Fault (Short)"));
            rte.add(find(kind < 2 ? "RTE (Long Fault)" : "RTE (Short Fault)"));
            const int more = data - fault.reads() - fault.writes(), write = kind == 1 ? 1 + narrow : 0;
            const int again = larger(0, reads - write - rte.reads()) + write;
            const int want = jump + fault.clocksAfter(0) + (data + (kind < 2)) * w + 2 * larger(0, more);
            const int wantBack = rte.clocksAfter(0) + reads * w + 2 * again;
            expect(clocks == want, name, "clocks", clocks, want);
            expect(back == wantBack, name, "clocks of the RTE", back, wantBack);
            credit(clocks == want, fault);
            credit(back == wantBack, rte);
            runs++;
        }
    }
    bus.dataPort = 32;
}

// ---- The examples of 11-9 to 11-22 ----

struct Example {
    const char* name;
    Code code;
    std::vector<Model> models; // of its instructions, for the clocks of each
    State s;
    std::vector<uint32_t> memory; // pairs of an address and a long word
    bool dataCache;
    uint32_t forget; // the address of a pointer that is not in the data cache
    int waits;
    int clocks;        // of the manual
    const char* order; // of the reads and writes
};

void testExample(const Example& e) {
    setCaches(e.name, CACHE_CLEAR | CACHE_ON | (e.dataCache ? DATA_CACHE_ON : 0));
    setClass(e.name, e.waits, 1);
    expect(cpu.setMmuRegisters(mmuOff()), e.name, "setMmuRegisters()");
    bus.operandsTo = 0;
    for (int pass = 0; pass < 2; pass++) {
        setMemory(e.code, e.s, CODE + 4);
        for (size_t i = 0; i + 1 < e.memory.size(); i += 2) bus.put32(e.memory[i], e.memory[i + 1]);
        if (pass && e.forget) {
            m68k::ControlRegisters control;
            cpu.getControlRegisters(control);
            control.caar = e.forget;
            control.cacr |= 0x400; // CED
            expect(cpu.setControlRegisters(control), e.name, "setControlRegisters()");
        }
        start(e.s.r, CODE);
        cpu.step();
        cpu.step();
        bus.forget();
        int clocks = 0, tail = 0, sum = 0;
        for (size_t i = 0; i < e.models.size(); i++) {
            const Model& m = e.models[i];
            int how = e.dataCache ? DATA_HIT : 0;
            if (e.forget && m.reads() == 2) how |= ADDRESS_MISS;
            for (const Part& p : m.parts)
                if (!strcmp(p.row->name, "TAS Mem")) how |= LOCKED;
            const int n = step(e.name), want = m.clocks(tail, e.waits, how);
            clocks += n;
            sum += want;
            char what[40];
            snprintf(what, sizeof what, "clocks of instruction %d", (int)i + 1);
            if (pass) expect(n == want, e.name, what, n, want), credit(n == want, m);
        }
        expect(now().pc == CODE + 4 + 2 * (uint32_t)e.code.n, e.name, "PC", (long)now().pc);
        if (!pass) continue;
        expect(sum == e.clocks, e.name, "the rules of this test", sum, e.clocks);
        expect(clocks == e.clocks, e.name, "clocks", clocks, e.clocks);
        std::string order;
        for (int i = 0; i < bus.count; i++) order += bus.calls[i].kind;
        if (!expect(order == e.order, e.name, "the bus cycles"))
            printf("    got %s, want %s\n", order.c_str(), e.order);
    }
    runs++;
}

// The rows by their names: of the address, if there is one, and of the operation
Model rowsNamed(const Row* rows, int count, const char* address, const char* operation, int items = 0) {
    Model m;
    if (rows) {
        const Row* found = nullptr;
        for (int i = 0; i < count && !found; i++)
            if (!strcmp(rows[i].name, address)) found = rows + i;
        expect(found != nullptr, address, "no such row");
        m.add(found, rows == FETCH || rows == FETCH_IMM ? FETCHED : CALCULATED);
    }
    return m.add(find(operation), OPERATION, items);
}

void testExamples() {
    const State s = usual();
    // ADD.L A1,D1; SUBA.W D1,A2 (the text has SUBA.L, but its time is that of the word)
    testExample(Example{"11-12", Code().add(0xd289).add(0x94c1),
                        {rowsNamed(nullptr, 0, "", "ADD Rn,Dn"), rowsNamed(nullptr, 0, "", "SUBA.W Rn,An")},
                        s, {}, false, 0, 0, 6, ""});

    // ADD.L -(A1),D1; AND.L D1,([A2]); MOVE.L (A6),(8,A1); TAS (A3)+; NEG.L D3
    State t = usual();
    t.r.a[6] = DATA + 0x1a0; // not in a line of the others
    const std::vector<uint32_t> pointer = {t.r.a[2], DATA + 0x290};
    const Code four = Code().add(0xd2a1).add(0xc3b2).add(0x0151).add(0x2356).add(8).add(0x4adb);
    const std::vector<Model> fourModels = {
        rowsNamed(TABLE(FETCH), "-(An)", "ADD EA,Dn"), rowsNamed(TABLE(FETCH), "([B])", "AND Dn,EA"),
        rowsNamed(TABLE(FETCH), "(An)", "MOVE EA,(d16,An)"), rowsNamed(TABLE(CALC), "(An)+", "TAS Mem")};
    std::vector<Model> five = fourModels;
    five.push_back(rowsNamed(nullptr, 0, "", "NEG Dn"));
    testExample(Example{"11-13", Code(four).add(0x4483), five, t, pointer, false, 0, 0, 40, "RRRWRWRW"});

    // EORI.W #$400,-(A1); ADDI.L #$6000FF,D1
    testExample(Example{"11-14", Code().add(0x0a61).add(0x0400).add(0x0681).addLong(0x6000ff),
                        {rowsNamed(TABLE(FETCH_IMM), "#<data>.W,-(An)", "EORI #<data>,Mem"),
                         rowsNamed(TABLE(FETCH_IMM), "#<data>.L,Dn", "ADDI #<data>,Dn")},
                        s, {}, false, 0, 0, 12, "RW"});

    // MULU.L D7,D1:D2; BFCLR $6000{0:8}; DIVS.L #$10000,D3:D4. The example has the address of BFCLR from the fetch
    // table; the row names the other one. The sum is the same
    Code words;
    words.add(0x4c07).add(0x2401).add(0xecf8).add(0x0008).add(0x6000).add(0x4c7c).add(0x4c03).addLong(0x10000);
    testExample(Example{"11-15", words,
                        {rowsNamed(TABLE(FETCH_IMM), "#<data>.W,Dn", "MULU.L EA,Dn"),
                         rowsNamed(TABLE(CALC_IMM), "#<data>.W,$XXX.W", "BFCLR Mem (<5 Bytes)"),
                         rowsNamed(TABLE(FETCH_IMM), "#<data>.W,#<data>.L", "DIVS.L EA,Dn")},
                        s, {}, false, 0, 0, 160, "RW"});

    // The first four of 11-13 with data cache hits, and then with two wait states, where ([A2]) misses. The manual has
    // 45, without the 2 wait states for the read of TAS. The Bus gets that read in two calls: the byte, and the rest
    // of the long word for the cache
    testExample(Example{"11-17", four, fourModels, t, pointer, true, 0, 0, 37, "WWRRW"});
    testExample(Example{"11-22", four, fourModels, t, pointer, true, t.r.a[2], 2, 45 + 2, "RWWRRW"});

    // MOVE.L ($800,A2,D3),(A5,D2); ADD.L D1,([$30,A4]); BFCLR ($20,A5){1:5}; BFTST ($10,A3,D3){31:31};
    // MOVEM.L ([A1,D1]),A1-A4
    State u = usual();
    u.r.a[2] -= 0x800;
    u.r.d[1] = u.r.d[2] = u.r.d[3] = 8;
    Code c;
    c.add(0x2bb2).add(0x3920).add(0x0800).add(0x2910);
    c.add(0xd3b4).add(0x0161).add(0x0030);
    c.add(0xeced).add(0x0045).add(0x0020);
    c.add(0xe8f3).add(0x07df).add(0x3920).add(0x0010);
    c.add(0x4cf1).add(0x1e00).add(0x1911);
    testExample(Example{"11-20", c,
                        {rowsNamed(TABLE(FETCH), "full (d16,An,Xn) or (d16,PC,Xn)", "MOVE EA,(B)"),
                         rowsNamed(TABLE(FETCH), "([d16,B])", "ADD Dn,EA"),
                         rowsNamed(TABLE(CALC_IMM), "#<data>.W,(d16,An)", "BFCLR Mem (<5 Bytes)"),
                         rowsNamed(TABLE(CALC_IMM), "full #<data>.W,(d16,An,Xn) or (d16,PC,Xn)", "BFTST Mem (5 Bytes)"),
                         rowsNamed(TABLE(CALC_IMM), "#<data>.W,([B])", "MOVEM EA,RL", 4)},
                        u, {u.r.a[4] + 0x30, DATA + 0x200, u.r.a[1] + 8, DATA + 0x220}, false, 0, 2, 116,
                        "RWRRWRWRRRRRRR"});
}

// MOVE.L (d16,A0,D7),D1; CMPI.W #1,(d16,A1), without the caches (figures 11-4 and 11-5): three fetches and two reads at
// both alignments. When the CPU fetches is left open: the figures have it one long word further ahead than two words
void testAlignments() {
    for (uint32_t odd = 0; odd < 2; odd++) {
        const char* const name = odd ? "figure 11-5" : "figure 11-4";
        const Code c = Code().add(0x2230).add(0x7920).add(0x10).add(0x0c69).add(1).add(0x10);
        const uint32_t n = CODE + 4;
        setCaches(name, CACHE_CLEAR);
        setClass(name, 0, 1);
        expect(cpu.setMmuRegisters(mmuOff()), name, "setMmuRegisters()");
        bus.operandsTo = 0;
        setMemory(c, usual(), n + 2 * odd);
        start(usual().r, CODE);
        for (uint32_t i = 0; i < 2 + odd; i++) cpu.step();
        bus.forget();
        const Model models[] = {rowsNamed(TABLE(FETCH), "full (d16,An,Xn) or (d16,PC,Xn)", "MOVE EA,Dn"),
                                rowsNamed(TABLE(FETCH_IMM), "#<data>.W,(d16,An)", "CMPI #<data>,Mem")};
        int fetched = 0, sum = 0;
        for (int i = 0; i < 2; i++) {
            const Model& m = models[i];
            const int clocks = step(name), f = bus.program - fetched, cached = m.clocksAfter(0);
            sum += clocks;
            fetched = bus.program;
            const int least = cached + (m.noCache(0) - cached) * f / m.prefetches();
            const char* const what = i ? "clocks of CMPI" : "clocks of MOVE";
            expect(clocks >= least && clocks <= least + 1, name, what, clocks, least);
            credit(clocks >= least && clocks <= least + 1, m);
        }
        expect(bus.program == 3, name, "fetches", bus.program, 3);
        // 11-9 and 11-10 print 16 at both alignments; each instruction's share of the NCC is truncated (README)
        expect(sum == 15, name, "clocks of both", sum, 15);
        uint32_t next = 0;
        std::vector<uint32_t> reads;
        for (int i = 0; i < bus.count; i++) {
            const Bus::Call& call = bus.calls[i];
            if (call.kind != 'P') {
                reads.push_back(call.address);
                continue;
            }
            expect(!next || call.address == next, name, "the address of a fetch", (long)call.address, (long)next);
            next = call.address + 4;
        }
        const bool right = reads.size() == 2 && reads[0] == DATA + 0x18 && reads[1] == DATA + 0x50;
        expect(right, name, "the reads", (long)reads.size(), 2);
        runs++;
    }
}

// ---- More bus cycles than the tables have ----

// Operands that are not aligned, and ports of 16 and 8 bits: 2 clocks and the wait states for each cycle more
void testMoreCycles() {
    static const struct {
        uint32_t op;
        const char* row;
        bool write;
        int size;
    } moves[] = {{0x2210, "MOVE EA,Dn", false, 4},
                 {0x3210, "MOVE EA,Dn", false, 2},
                 {0x2081, "MOVE Rn,(An)", true, 4},
                 {0x3081, "MOVE Rn,(An)", true, 2}};
    static const int ports[] = {32, 16, 8};
    for (const auto& m : moves)
        for (int port : ports)
            for (uint32_t low = 0; low < 4; low++)
                for (int k = 0; k < (port == 32 ? 4 : 2); k++) {
                    Setup u;
                    u.waits = k & 1 ? 3 : 0;
                    u.termination = k >> 1;
                    const int w = u.waits + (u.termination ? 0 : 1), width = port / 8;
                    // The cycles: up to the next boundary of the port
                    int cycles = 0;
                    for (int left = m.size, a = (int)low; left > 0; cycles++) {
                        const int n = smaller(left, width - a % width);
                        a += n;
                        left -= n;
                    }
                    State s = usual();
                    s.r.a[0] += low;
                    Model model;
                    if (!m.write) model.add(findAddress(TABLE(FETCH), "", false, "(An)"), FETCHED);
                    model.add(find(m.row));
                    char name[100];
                    snprintf(name, sizeof name, "MOVE %04x, address + %d, %d-bit port, %d waits, termination %d",
                             (unsigned)m.op, (int)low, port, u.waits, u.termination);
                    bus.dataPort = port;
                    const Result r = measure(name, Code().add(m.op), s, u);
                    bus.dataPort = 32;
                    const int want = model.clocksAfter(0, w) + (cycles - 1) * (2 + w);
                    // A cycle of 32 bits at an odd address can be two calls
                    const bool calls = r.data == cycles || (low & 1 && port == 32 && r.data == cycles + 1);
                    expect(calls, name, "data cycles", r.data, cycles);
                    expect(r.clocks == want, name, "clocks", r.clocks, want);
                    credit(calls && r.clocks == want, model);
                    runs++;
                }
}

// (d16,Xn), the base suppressed: the row of (d16,B)
// in each table that has the row, and as the destination of MOVE
void testNoBase() {
    State jump = usual();
    jump.data = LONG_HEAD;
    const struct {
        const char* name;
        uint16_t op;
        uint32_t between; // what comes before the extension word, in `words` words
        int words;
        const Row* rows;
        int count;
        const char* prefix;
        Kind kind;
        const char* operation;
        const State& s;
    } cases[] = {
        {"MOVE.L (d16,D7.L),D1", 0x2230, 0, 0, TABLE(FETCH), "", FETCHED, "MOVE EA,Dn", usual()},
        {"CMPI.W #1,(d16,D7.L)", 0x0c70, 1, 1, TABLE(FETCH_IMM), "#<data>.W,", FETCHED, "CMPI #<data>,Mem", usual()},
        {"CMPI.L #1,(d16,D7.L)", 0x0cb0, 1, 2, TABLE(FETCH_IMM), "#<data>.L,", FETCHED, "CMPI #<data>,Mem", usual()},
        {"LEA (d16,D7.L),A1", 0x43f0, 0, 0, TABLE(CALC), "", CALCULATED, "LEA", usual()},
        {"MOVES.L (d16,D7.L),D1", 0x0eb0, 0x1000, 1, TABLE(CALC_IMM), "#<data>.W,", CALCULATED, "MOVES EA,Rn",
         usual()},
        {"JMP (d16,D7.L)", 0x4ef0, 0, 0, TABLE(JUMP), "", CALCULATED, "JMP", jump},
        {"PFLUSH #5,#0,(d16,D7.L)", 0xf030, 0x38e0 | 0x15, 1, TABLE(CALC_MMU), "", CALCULATED,
         "PFLUSH <fc>,#<mask>,<ea> (fc is immediate or data register)", usual()},
        {"MOVE.L D1,(d16,D7.L)", 0x2181, 0, 0, nullptr, 0, "", OPERATION, "MOVE EA,(d16,B)", usual()},
    };
    for (const auto& c : cases) {
        Code code = Code().add(c.op);
        if (c.words == 2) code.addLong(c.between);
        if (c.words == 1) code.add((uint16_t)c.between);
        code.add(0x79a0).add(DATA + 0x10);
        code.jump = c.s.data == LONG_HEAD;
        Model m;
        if (c.rows) m.add(findAddress(c.rows, c.count, c.prefix, false, "(d16,B)"), c.kind);
        m.add(find(c.operation));
        compare(c.name, code, c.s, std::vector<Model>(1, m), c.words == 2 ? LONG_IMMEDIATE : 0);
    }
}

// The most wait states that a class can have, with the clock of an asynchronous cycle or without it
void testLongCycles() {
    for (uint32_t op : {0x2210u, 0x2081u}) { // MOVE.L (A0),D1; D1,(A0)
        for (int termination = 0; termination < 2; termination++) {
            Setup u;
            u.waits = 255;
            u.termination = termination;
            Model m;
            if (op == 0x2210) m.add(findAddress(TABLE(FETCH), "", false, "(An)"), FETCHED);
            m.add(find(op == 0x2210 ? "MOVE EA,Dn" : "MOVE Rn,(An)"));
            const Result r = measure("MOVE.L with 255 waits", Code().add(op), usual(), u);
            const int want = m.clocksAfter(0, 255 + (termination ? 0 : 1));
            expect(r.clocks == want, "MOVE.L with 255 waits", "clocks", r.clocks, want);
            credit(r.clocks == want, m);
            runs++;
        }
    }
}

// cpSAVE and cpRESTORE of the longest state frame, 252 bytes and its format (written as a long word, read as a word),
// over an 8-bit port. The times of the MC68881/MC68882 User's Manual, Tables 8-9, 8-22 and 8-23, and 2 for (A0),
// are for a memory of 32 bits: 3 clocks more for each further cycle (asynchronous)
void testLongFrames() {
    static const uint16_t none = 0;
    bus.script = &none;
    bus.saveFormat = 0x18fc;
    bus.dataPort = 8;
    State s = usual();
    s.data = 0x18fc0000;
    Setup u;
    u.termination = 0; // the port is that of portWidth()
    for (uint32_t op : {0xf310u, 0xf350u}) { // cpSAVE (A0), cpRESTORE (A0)
        const char* const name = op == 0xf310 ? "cpSAVE, 252 bytes" : "cpRESTORE, 252 bytes";
        const Result r = measure(name, Code().add(op), s, u);
        const int cycles = op == 0xf310 ? 256 : 254;
        expect(r.data == cycles, name, "data cycles", r.data, cycles);
        const int longs = 63, inTables = longs + 1;
        const int want = (op == 0xf310 ? 15 + 1 : 18 + 3) + 2 + 6 * longs + 3 * (r.data - inTables);
        expect(r.clocks == want, name, "clocks", r.clocks, want);
        runs++;
    }
    bus.dataPort = 32;
    bus.saveFormat = 0;
    bus.script = nullptr;
}

// Bursts: 1 clock and the wait states for each cycle after the first
void testBursts() {
    for (int w = 0; w < 4; w++) {
        const char* const name = "MOVE.L (A0),D1 with a burst";
        for (int bursts = 0; bursts < 2; bursts++) {
            setCaches(name, CACHE_CLEAR | CACHE_ON);
            setClass(name, w, 1 + bursts);
            expect(cpu.setMmuRegisters(mmuOff()), name, "setMmuRegisters()");
            bus.operandsTo = 0;
            int clocks = 0;
            for (int pass = 0; pass < 2; pass++) {
                setMemory(Code().add(0x2210), usual(), CODE + 4);
                if (pass) setCaches(name, CACHE_ON | 0x800 | DATA_CACHE_ON | 0x1000); // clear and enable, DBE
                start(usual().r, CODE);
                cpu.step();
                cpu.step();
                bus.forget();
                clocks = step(name);
            }
            const int want = 5 + w + bursts * 3 * (1 + w);
            expect(bus.data == 1 + 3 * bursts, name, "data cycles", bus.data, 1 + 3 * bursts);
            expect(clocks == want, name, "clocks", clocks, want);
            runs++;
        }
        // A line of NOPs. Its four long words come with a burst or one by one; the row of NOP has no clock for them
        const char* const line = "NOPs, a burst of the instruction cache";
        setMemory(Code(), usual(), CODE + 4);
        fill(CODE, HANDLER, (uint32_t)NOP << 16 | NOP);
        setCaches(line, CACHE_CLEAR | CACHE_ON | 0x10); // IBE
        setClass(line, w, 2);
        start(usual().r, CODE);
        for (int i = 0; i < 8; i++) cpu.step(); // the CPU is at the beginning of the next line, and fetches ahead
        bus.forget();
        int clocks = 0;
        for (int i = 0; i < 8; i++) clocks += step(line);
        const int want = 8 * 2 + w + 3 * (1 + w);
        expect(bus.program == 4, line, "program cycles", bus.program, 4);
        expect(clocks >= want && clocks <= want + 1, line, "clocks", clocks, want);
        runs++;
    }
}

// ---- cycles(), run() and the saved state ----

void testTime() {
    // MOVE.L D1,(A1); MOVEQ #1,D0; BRA.B back: the tails take the time of the next instructions, but the loop goes on
    const Code loop = Code().add(0x2281).add(0x7001).add(0x60fa);
    for (int w = 0; w < 11; w += 5) {
        setCaches("loop", CACHE_CLEAR | CACHE_ON);
        setClass("loop", w, 1);
        expect(cpu.setMmuRegisters(mmuOff()), "loop", "setMmuRegisters()");
        setMemory(loop, usual(), CODE + 4);
        start(usual().r, CODE + 4);
        for (int i = 0; i < 6; i++) cpu.step();
        Model store, quick, branch;
        store.add(find("MOVE Rn,(An)"));
        quick.add(find("MOVEQ #<data>,Dn"));
        branch.add(find("Bcc (Taken)"));
        for (int i = 0; i < 20; i++) {
            const uint64_t before = cpu.cycles();
            for (int k = 0; k < 3; k++) step("loop");
            int tail = 0, want = store.clocks(tail, w);
            want += quick.clocks(tail, w);
            want += branch.clocks(tail, w);
            const bool good = (int)(cpu.cycles() - before) == want;
            expect(good, "loop", "clocks", (long)(cpu.cycles() - before), want);
            credit(good, store), credit(good, quick), credit(good, branch);
        }
        const uint64_t before = cpu.cycles();
        const int64_t used0 = cpu.run(1000);
        expect(used0 >= 1000 && used0 < 1100 && cpu.cycles() - before == (uint64_t)used0, "run(1000)", "clocks",
               (long)used0, 1000);
        // The tail is part of the saved state
        cpu.step();
        while (now().pc != CODE + 6) cpu.step();
        static m68k::CpuState state;
        static m68k::Cache030State caches;
        cpu.saveState(state);
        expect(cpu.saveCache030State(caches), "saved state", "saveCache030State()");
        const int here = step("saved state");
        m68k::Cpu other(&bus);
        alignas(void*) static unsigned char block[m68k::Cpu::extensionSize(0)];
        expect(other.setModel(m68k::Model::M68030) && other.setExtension(block, sizeof block), "saved state",
               "another Cpu");
        m68k::BusClass cls;
        cls.waits.read32 = cls.waits.write32 = (uint8_t)w;
        cls.termination = 1;
        cls.portWidth = 32;
        expect(other.setBusClass(0, cls), "saved state", "setBusClass()");
        bus.cpu = &other;
        bus.last = 0;
        expect(other.loadState(state) && other.loadCache030State(caches), "saved state", "loadState() refused");
        const int there = other.step();
        bus.cpu = &cpu;
        expect(here == 2 - smaller(2, 1 + w), "saved state", "clocks after the write", here, 2 - smaller(2, 1 + w));
        expect(there == here, "saved state", "clocks after loadState()", there, here);
        runs++;
    }
}

// Each row must have been compared with an instruction, but for those that are known below
void testAllUsed() {
    const struct {
        const char* name;
        const Row* rows;
        int count;
    } tables[] = {{"fea", TABLE(FETCH)}, {"fiea", TABLE(FETCH_IMM)}, {"cea", TABLE(CALC)}, {"ciea", TABLE(CALC_IMM)},
                  {"jump", TABLE(JUMP)}, {"MMU ea", TABLE(CALC_MMU)}, {"operation", TABLE(ROWS)}};
    for (const auto& t : tables)
        for (int i = 0; i < t.count; i++) {
            const Row& r = t.rows[i];
            bool known = false;
            // Operations with a calculated address have no registers, and a word before it
            if (t.rows == CALC || t.rows == CALC_IMM)
                known = known || !strcmp(r.name, "Dn") || !strcmp(r.name, "An") ||
                        (t.rows == CALC_IMM && (strstr(r.name, "#<data>.L") || strstr(r.name, ",Dn")));
            // The second of two rows with one name (11-36)
            if (i && !strcmp(r.name, t.rows[i - 1].name)) known = true;
            // The rows of ([d16,An]) beside those of ([d16,B]) (11-27): the core takes the second (top of the file)
            if (strstr(r.name, "[d16,An]")) known = true;
            // The row of PTEST level 6 is a maximum; the core takes the row of level 0 and the search (README)
            if (!strcmp(r.name, "PTEST[R:W] <fc>,<ea>,#6")) known = true;
            expect(known != (used.count(&r) != 0), t.name, r.name, used.count(&r) != 0, !known);
        }
}

} // namespace

int main() {
    bus.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68030) || !cpu.setExtension(extension, sizeof extension)) {
        printf("FAIL: no MC68030 in this build\n");
        return 1;
    }
    static const struct {
        const char* name;
        void (*run)();
    } groups[] = {
        {"the MMU's instructions", testMmuInstructions}, // first: PMOVE may change what the others need
        {"MOVE", testMove},
        {"special MOVE", testSpecialMove},
        {"arithmetic", testArithmetic},
        {"immediate", testImmediate},
        {"decimal and single operand", testDecimalAndSingle},
        {"shifts", testShifts},
        {"bits", testBits},
        {"bit fields", testBitFields},
        {"branches", testBranches},
        {"control", testControl},
        {"exceptions", testExceptions},
        {"trace", testTrace},
        {"frame $9", testCoprocessorFrame},
        {"table searches", testSearches},
        {"table searches on narrow ports", testNarrowSearches},
        {"failed table searches", testFailedSearch},
        {"fault frames", testFaultFrames},
        {"examples", testExamples},
        {"alignments", testAlignments},
        {"more bus cycles", testMoreCycles},
        {"no base register", testNoBase},
        {"long bus cycles", testLongCycles},
        {"long state frames", testLongFrames},
        {"bursts", testBursts},
        {"time", testTime},
        {"rows without a test", testAllUsed},
    };
    for (const auto& g : groups) {
        const int before = failures, ran = runs;
        g.run();
        if (failures != before) printf("  -- %s: %d failures, %d runs\n", g.name, failures - before, runs - ran);
    }
    expect(!bus.backwards, "all", "cycles() went back between two calls of the Bus");
    printf("%s: m68030 timing_test (%d instructions, %d failures)\n", failures ? "FAIL" : "PASS", runs, failures);
    return failures ? 1 : 0;
}
