// Continuing after a bus error on the MC68030: each Bus call of each program fails in turn, and after the handler's RTE
// everything has to be as in the run without the fault.
//
// The programs run at 32-, 16- and 8-bit ports, on operands at each alignment, in both privilege modes, and
// - without the MMU (also the MC68EC030);
// - with the MMU, every logical address different from its physical one, and the pages in the ATC;
// - with the MMU and an empty ATC: the cycles of the table searches fail as well;
// - with both caches and bursts, with and without the MMU.
// The handler is an RTE (DF, RC and RB as they are: the CPU runs the cycle again), an RTE that fails again first, or it
// does the cycle itself (DF, or RC and RB, cleared). Then the paging tests: every page is absent at first, and the
// handler has nothing but the frame to find out which one is needed.
//
// Sources: UM30 8-7 to 8-8 and 7-82 to 7-88 (when a bus error is an exception), 8-25 to 8-34 (RTE, frames, rerun or
// completion by software), 9-14 to 9-19 and 9-81 (MMU faults), 9-82 to 9-85 (the paging handler). The operands' order
// and the port rules are those of the README. Not from the manual but chosen on yac68k issues #16 and #40, marked
// "choice" below: every completed read and write is on the bus once; DF cleared on a part of an operand stands for all
// that is left of the operand (SIZE has its bytes); the PC in frame $B is that of the instruction.
#include "fault_machine.h"

using namespace fault030;

namespace {

enum { SUPER = 1, BRANCH = 2, RMW = 4, ALIGNED = 8, SOFTWARE_NO = 16 };

// An operand: kind 'r' or 'w', its size, and where: 'a', 'b', 'c', 'd' relative to A0 to A3, 's' to the stack pointer,
// 'p' to CODE (program space), 'i' to what (A3) points to
struct Operand {
    char kind;
    int size;
    char where;
    int offset;
};
struct Program {
    const char* name;
    uint16_t code[5];
    int words, end; // done when PC is at CODE + end
    int flags;
    Operand operands[7];
};

const Program kPrograms[] = {
    {"MOVE.B (A0),D0", {0x1010}, 1, 2, 0, {{'r', 1, 'a', 0}}},
    {"MOVE.W (A0)+,(A1)+", {0x32d8}, 1, 2, 0, {{'r', 2, 'a', 0}, {'w', 2, 'b', 0}}},
    {"MOVE.L (A0)+,-(A1)", {0x2318}, 1, 2, 0, {{'r', 4, 'a', 0}, {'w', 4, 'b', -4}}},
    {"MOVE.B -(A0),8(A1)", {0x1360, 8}, 2, 4, 0, {{'r', 1, 'a', -1}, {'w', 1, 'b', 8}}},
    {"MOVE.L 8(A0),12(A1)", {0x2368, 8, 12}, 3, 6, 0, {{'r', 4, 'a', 8}, {'w', 4, 'b', 12}}},
    {"MOVE.L #,(A1)", {0x22bc, 0x1234, 0x5678}, 3, 6, 0, {{'w', 4, 'b', 0}}},
    {"MOVE.W #,D0; MOVE.L #,D1", {0x303c, 0x1234, 0x223c, 0x89ab, 0xcdef}, 5, 10, 0, {}},
    {"MOVE.W 16(PC),D0", {0x303a, 0x10}, 2, 4, 0, {{'r', 2, 'p', 0x12}}},
    {"MOVE.L (8.L,A0),D0", {0x2030, 0x0170, 0, 8}, 4, 8, 0, {{'r', 4, 'a', 8}}},
    {"MOVE.L ([A3]),D0", {0x2033, 0x0151}, 2, 4, 0, {{'r', 4, 'd', 0}, {'r', 4, 'i', 0}}},
    {"MOVE.W D0,(A1); MOVE.W (A0),D1", {0x3280, 0x3210}, 2, 4, 0, {{'w', 2, 'b', 0}, {'r', 2, 'a', 0}}},
    {"ADD.L D0,(A0)+", {0xd198}, 1, 2, 0, {{'r', 4, 'a', 0}, {'w', 4, 'a', 0}}},
    {"ADD.W (A0)+,D0", {0xd058}, 1, 2, 0, {{'r', 2, 'a', 0}}},
    {"ADDI.L #,(A0)+", {0x0698, 1, 0xffff}, 3, 6, 0, {{'r', 4, 'a', 0}, {'w', 4, 'a', 0}}},
    {"ADDX.L -(A0),-(A1)", {0xd388}, 1, 2, 0, {{'r', 4, 'a', -4}, {'r', 4, 'b', -4}, {'w', 4, 'b', -4}}},
    {"ABCD -(A0),-(A1)", {0xc308}, 1, 2, 0, {{'r', 1, 'a', -1}, {'r', 1, 'b', -1}, {'w', 1, 'b', -1}}},
    {"CMPM.L (A0)+,(A1)+", {0xb388}, 1, 2, 0, {{'r', 4, 'a', 0}, {'r', 4, 'b', 0}}},
    {"CLR.L (A0)+", {0x4298}, 1, 2, 0, {{'w', 4, 'a', 0}}},
    {"NEG.W -(A0)", {0x4460}, 1, 2, 0, {{'r', 2, 'a', -2}, {'w', 2, 'a', -2}}},
    {"ST (A0)+", {0x50d8}, 1, 2, 0, {{'w', 1, 'a', 0}}},
    {"ASL (A0)+", {0xe1d8}, 1, 2, 0, {{'r', 2, 'a', 0}, {'w', 2, 'a', 0}}},
    {"BSET D0,(A0)+", {0x01d8}, 1, 2, 0, {{'r', 1, 'a', 0}, {'w', 1, 'a', 0}}},
    {"MULU.L (A0)+,D0", {0x4c18, 0}, 2, 4, 0, {{'r', 4, 'a', 0}}},
    {"DIVU.L (A0),D1", {0x4c50, 0x1001}, 2, 4, 0, {{'r', 4, 'a', 0}}},
    {"CMP2.L (A0),D1", {0x04d0, 0x1000}, 2, 4, 0, {{'r', 4, 'a', 0}, {'r', 4, 'a', 4}}},
    {"BFEXTU (A0){3:12},D1", {0xe9d0, 0x10cc}, 2, 4, ALIGNED, {{'r', 2, 'a', 0}}},
    {"BFINS D1,(A0){4:32}", {0xefd0, 0x1100}, 2, 4, ALIGNED,
     {{'r', 4, 'a', 0}, {'r', 1, 'a', 4}, {'w', 4, 'a', 0}, {'w', 1, 'a', 4}}},
    {"MOVEM.L D0-D3/A0-A1,-(A2)", {0x48e2, 0xf0c0}, 2, 4, 0,
     {{'w', 4, 'c', -4}, {'w', 4, 'c', -8}, {'w', 4, 'c', -12}, {'w', 4, 'c', -16}, {'w', 4, 'c', -20},
      {'w', 4, 'c', -24}}},
    {"MOVEM.L (A0)+,D0-D3/A1", {0x4cd8, 0x020f}, 2, 4, 0,
     {{'r', 4, 'a', 0}, {'r', 4, 'a', 4}, {'r', 4, 'a', 8}, {'r', 4, 'a', 12}, {'r', 4, 'a', 16}}},
    {"MOVEM.W (A0),D0-D1/A0", {0x4c90, 0x0103}, 2, 4, 0, {{'r', 2, 'a', 0}, {'r', 2, 'a', 2}, {'r', 2, 'a', 4}}},
    {"MOVEP.L D0,8(A0)", {0x01c8, 8}, 2, 4, 0,
     {{'w', 1, 'a', 8}, {'w', 1, 'a', 10}, {'w', 1, 'a', 12}, {'w', 1, 'a', 14}}},
    {"MOVEP.L 8(A0),D1", {0x0348, 8}, 2, 4, 0,
     {{'r', 1, 'a', 8}, {'r', 1, 'a', 10}, {'r', 1, 'a', 12}, {'r', 1, 'a', 14}}},
    {"PEA 8(A0)", {0x4868, 8}, 2, 4, 0, {{'w', 4, 's', -4}}},
    {"LINK, UNLK", {0x4e56, 0xfff8, 0x4e5e}, 3, 6, 0, {{'w', 4, 's', -4}, {'r', 4, 's', -4}}},
    {"BSR, RTS", {0x6102, 0x6002, 0x4e75}, 3, 6, BRANCH, {{'w', 4, 's', -4}, {'r', 4, 's', -4}}},
    {"MOVE.L D0,-(A7); MOVE.L (A7)+,D1", {0x2f00, 0x221f}, 2, 4, 0, {{'w', 4, 's', -4}, {'r', 4, 's', -4}}},
    {"MOVEM.L D0-D3,-(A7)", {0x48e7, 0xf000}, 2, 4, 0,
     {{'w', 4, 's', -4}, {'w', 4, 's', -8}, {'w', 4, 's', -12}, {'w', 4, 's', -16}}},
    {"loop: MOVE.W (A0)+,(A1)+; DBF", {0x7e02, 0x32d8, 0x51cf, 0xfffc}, 4, 8, BRANCH,
     {{'r', 2, 'a', 0}, {'w', 2, 'b', 0}, {'r', 2, 'a', 2}, {'w', 2, 'b', 2}, {'r', 2, 'a', 4}, {'w', 2, 'b', 4}}},
    {"MOVES.W D0,(A0)+; MOVES.L (A1)+,D1", {0x0e58, 0x0800, 0x0e99, 0x1000}, 4, 8, SUPER,
     {{'w', 2, 'a', 0}, {'r', 4, 'b', 0}}},
    {"TAS (A0)", {0x4ad0}, 1, 2, RMW, {{'r', 1, 'a', 0}, {'w', 1, 'a', 0}}},
    // What a handler that emulates the instruction does with (A0)+ is not in the manual
    {"TAS (A0)+", {0x4ad8}, 1, 2, RMW | SOFTWARE_NO, {{'r', 1, 'a', 0}, {'w', 1, 'a', 0}}},
    {"CAS.B D2,D3,(A0)", {0x0ad0, 0x00c2}, 2, 4, RMW, {{'r', 1, 'a', 0}, {'w', 1, 'a', 0}}},
    {"CAS.W D2,D3,(A0)", {0x0cd0, 0x00c2}, 2, 4, RMW, {{'r', 2, 'a', 0}, {'w', 2, 'a', 0}}},
    {"CAS.L D2,D3,(A0)", {0x0ed0, 0x00c2}, 2, 4, RMW, {{'r', 4, 'a', 0}, {'w', 4, 'a', 0}}},
    {"CAS2.L D2:D3,D4:D5,(A0):(A1)", {0x0efc, 0x8102, 0x9143}, 3, 6, RMW,
     {{'r', 4, 'a', 0}, {'r', 4, 'b', 0}, {'w', 4, 'a', 0}, {'w', 4, 'b', 0}}},
};

struct Variant {
    uint32_t area;
    int align;
    bool super;
    uint32_t code; // offset of the program
};

Machine* machine; // the one with faults
Machine* clean;   // the one without
char name[200];
long runs, faults, dropped, searches, fetchFaults;

m68k::Registers load(Machine& m, const Program& p, const Variant& v) {
    m.mem.restore();
    for (int i = 0; i < p.words; i++) m.mem.put(v.code + 2 * (uint32_t)i, 2, p.code[i]);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    const uint32_t b = m.base(), other = v.align ? (uint32_t)(v.align + 1) & 3 : 0;
    for (int i = 0; i < 8; i++) r.d[i] = 0x11223344u * (uint32_t)(i + 1) + 5;
    r.a[0] = b + v.area + 0x100 + (uint32_t)v.align;
    r.a[1] = b + v.area + 0x200 + other;
    r.a[2] = b + v.area + 0x300 + (uint32_t)v.align;
    r.a[3] = b + v.area + 0x400 + other;
    r.a[6] = b + v.area + 0x600;
    m.mem.put(v.area + 0x400 + other, 4, b + v.area + 0x500 + (uint32_t)v.align);
    if (p.flags & RMW) { // the compare operands of CAS and CAS2 are equal to the memory, so that they write
        const int size = p.operands[0].size;
        r.d[2] = m.mem.get(v.area + 0x100 + (uint32_t)v.align, size);
        r.d[3] = p.words == 3 ? m.mem.get(v.area + 0x200 + other, 4) : 0x5a6b7c8d;
    }
    r.ssp = b + SUPER_STACK;
    r.usp = b + USER_STACK;
    r.sr = v.super ? 0x2715 : 0x0015;
    r.pc = b + v.code;
    return r;
}
uint32_t operandAddress(const Operand& o, const Variant& v) {
    const uint32_t other = v.align ? (uint32_t)(v.align + 1) & 3 : 0;
    const uint32_t at = o.where == 'a'   ? v.area + 0x100 + (uint32_t)v.align
                        : o.where == 'b' ? v.area + 0x200 + other
                        : o.where == 'c' ? v.area + 0x300 + (uint32_t)v.align
                        : o.where == 'd' ? v.area + 0x400 + other
                        : o.where == 'i' ? v.area + 0x500 + (uint32_t)v.align
                        : o.where == 'p' ? v.code
                        : v.super        ? SUPER_STACK
                                         : USER_STACK;
    return at + (uint32_t)o.offset;
}
bool isFetch(const Call& c, const Program& p, const Variant& v) {
    const Operand& o = p.operands[0];
    return c.fetch() && !(o.where == 'p' && c.addr + (uint32_t)c.size > operandAddress(o, v) &&
                          c.addr < operandAddress(o, v) + 2);
}

// What a call of the clean run is. at: the first byte of its operand that it moves, cycle: the first one of its bus
// cycle (a cycle can be two calls), start: the number of the cycle's first call
struct Place {
    char kind; // 'f' a fetch, 't' a table search, 'o' an operand
    int operand;
    uint32_t at, cycle, end;
    int start;
};
std::vector<Place> places;
std::vector<Call> data; // the operands' calls

// Compares the clean run's calls with the operands of the program. False if they do not fit
bool place(const Program& p, const Variant& v) {
    places.clear();
    data.clear();
    int k = -1;
    uint32_t at = 0, end = 0;
    for (const Call& c : clean->mem.log) {
        if (c.table()) {
            places.push_back(Place{'t', 0, 0, 0, 0, 0});
            continue;
        }
        if (isFetch(c, p, v)) {
            places.push_back(Place{'f', 0, c.addr, c.addr, c.addr + (uint32_t)c.size, 0});
            continue;
        }
        if (at == end) {
            if (++k == 7 || !p.operands[k].kind) return expect(name, "more bus cycles than the operands need", false);
            at = operandAddress(p.operands[k], v);
            end = at + (uint32_t)p.operands[k].size;
        }
        if (c.write != (p.operands[k].kind == 'w') || c.addr > at || c.addr + (uint32_t)c.size <= at) {
            printf("    %s of %d bytes at %lx\n", c.write ? "write" : "read", c.size, (unsigned long)c.addr);
            return expect(name, "a bus cycle does not fit the operands", false);
        }
        const uint32_t port = (uint32_t)clean->mem.portWidth(PHY + at, 5) / 8;
        Place q = {'o', k, at, at, end, (int)places.size()};
        if (!places.empty()) { // the second call of a cycle: the same port, the same operand
            const Place& l = places.back();
            if (l.kind == 'o' && l.operand == k && l.at / port == at / port) q.cycle = l.cycle, q.start = l.start;
        }
        places.push_back(q);
        data.push_back(c);
        at = c.addr + (uint32_t)c.size < end ? c.addr + (uint32_t)c.size : end;
    }
    return expect(name, "bus cycles are missing", at == end && (k == 6 || !p.operands[k + 1].kind));
}

// The operands' calls of the faulted run that did not fail: up to the first fault, and after each RTE. Not the
// exception's own cycles and not RTE's reads of the frame
struct Trail {
    std::vector<Call> calls;
    size_t next = 0;
    uint32_t frame = 0;
    int size = 0;
    void take(const Program& p, const Variant& v, bool toFault) {
        const std::vector<Call>& log = machine->mem.log;
        bool inFrame = size != 0;
        for (; next < log.size(); next++) {
            const Call& c = log[next];
            // A failed fetch: the exception comes later. A failed fill cycle: perhaps none
            if (c.table() || isFetch(c, p, v) || c.failed) continue;
            if (inFrame && !c.write && c.fc == 5 && c.addr >= frame && c.addr < frame + (uint32_t)size) continue;
            // The stacking of the exception, in the last step
            if (toFault && next >= machine->lastStep && c.fc == 5 && c.write && c.addr >= exceptionFrame &&
                c.addr < exceptionTop)
                break;
            inFrame = false;
            calls.push_back(c);
        }
        next = log.size();
    }
    uint32_t exceptionFrame = 0, exceptionTop = 0;
};

bool sameCalls(const std::vector<Call>& a, const std::vector<Call>& b) { return a == b; }

void compareEnd(const m68k::Registers& got, const m68k::Registers& want) {
    for (int i = 0; i < 8; i++) check(name, "Dn", got.d[i], want.d[i]);
    for (int i = 0; i < 7; i++) check(name, "An", got.a[i], want.a[i]);
    check(name, "USP", got.usp, want.usp);
    check(name, "SSP", got.ssp, want.ssp);
    check(name, "SR", got.sr, want.sr);
    check(name, "PC", got.pc, want.pc);
    check(name, "accesses outside of the memory", (unsigned long)machine->mem.stray, 0);
    // Memory: all that either run changed, but the frames below the supervisor stack pointer
    for (int k = 0; k < 2; k++) {
        const std::vector<uint32_t>& changed = k ? clean->mem.changed : machine->mem.changed;
        for (uint32_t a : changed) {
            if (a >= TABLES || (a >= PRIME && a < PRIME + 4)) continue;
            if (a >= SUPER_STACK - 0x800 && a < machine->offset(want.ssp)) continue;
            if (!check(name, "memory", machine->mem.m[a], clean->mem.m[a])) return;
        }
    }
}

// Whether call n of a log belongs to a table search for the page of the supervisor stack. If it fails, the search
// leaves an entry with the B bit for that page (UM30 9-19), so that the frame cannot be stacked: a double bus fault
// (7-94, 8-8)
bool searchesStack(const std::vector<Call>& log, size_t n) {
    if (!log[n].table()) return false;
    while (n < log.size() && log[n].table()) n++;
    return n < log.size() && log[n].fc == 5 && log[n].addr / PAGE == (SUPER_STACK - 1) / PAGE;
}

enum Mode { RERUN, AGAIN, SOFTWARE };

// The fault of clean call n. what: the call that it hits (for one of a table search, the access that searches)
void failOne(const Program& p, const Variant& v, int n, int mode) {
    int hit = n;
    while (places[(size_t)hit].kind == 't')
        if (++hit == (int)places.size()) return;
    // The search for the page of the next instruction's words: their fault waits until they are used (UM30 8-27). An
    // operand in the same page and space comes first and finds the entry with the B bit (9-19): a data fault.
    // start() gives the first two words in the pipe. At 4n + 2 the second one is the first half of the long word that
    // is fetched next: it is good, whatever becomes of that fetch, as each stage has its own status (11-2), and so it
    // is after a change of the ATC, which only translates accesses (9-17). The fetch is then for the word after it
    const uint32_t inPipe = v.code + 4, wanted = std::max(places[(size_t)hit].at, inPipe);
    bool fetchWaits = false;
    if (hit != n && places[(size_t)hit].kind == 'f' && wanted >= v.code + (uint32_t)p.end)
        for (int i = hit; i < (int)places.size(); i++) {
            const Call &f = clean->mem.log[(size_t)hit], &o = clean->mem.log[(size_t)i];
            if (places[(size_t)i].kind != 'o' || o.fc != f.fc || o.addr / PAGE != f.addr / PAGE) continue;
            hit = i;
            fetchWaits = true;
            break;
        }
    const Place& q = places[(size_t)hit];
    const Call& c = clean->mem.log[(size_t)hit];
    const bool search = hit != n, fetch = q.kind == 'f', rmw = (p.flags & RMW) && !fetch;
    if (mode == SOFTWARE && (rmw && (p.flags & SOFTWARE_NO))) return;
    if (mode == AGAIN && fetch) return;
    Machine& m = *machine;
    const m68k::Registers r = load(m, p, v);
    m.start(r);
    m.mem.failAt = n;
    runs++;
    const uint32_t end = v.code + (uint32_t)p.end;
    Machine::Stop stop = m.run(end);
    Trail trail;
    if (fetch) {
        // Taken only if the word is used (UM30 8-7, 7-82)
        if (stop == Machine::END) {
            dropped++;
            expect(name, "no exception for a word that is executed", (p.flags & BRANCH) || c.addr >= end);
            trail.take(p, v, false);
            expect(name, "bus cycles differ after a fetch that was not needed", sameCalls(trail.calls, data));
            compareEnd(m.registers(), clean->registers());
            return;
        }
        expect(name, "a bus error for a word that is never executed", c.addr <= end);
        fetchFaults++;
    }
    if (searchesStack(clean->mem.log, (size_t)n)) {
        check(name, "halted: no page for the frame", stop, Machine::HALTED);
        return;
    }
    if (!check(name, "stopped in the bus error handler", stop, Machine::FAULTED)) return;
    faults++;
    searches += search;
    uint32_t frame = m.ssp();
    const m68k::Registers inHandler = m.registers();
    trail.exceptionFrame = frame;
    if (fetch ? !checkFetchFrame(name, m, frame, c.addr, c.size) : !checkFormat(name, m, frame)) return;
    trail.exceptionTop = frame + (uint32_t)frameSize(m.word(frame + FORMAT));
    trail.take(p, v, true);
    check(name, "system byte of the stacked SR", m.word(frame) & 0xff00, r.sr & 0xff00);
    bool stacked = false;
    for (const Operand& o : p.operands) stacked = stacked || (o.kind && o.where == 's');
    if (!stacked || !v.super) check(name, "end of the frame", trail.exceptionTop, SUPER_STACK);
    uint32_t left = 0;
    if (!fetch) {
        // The fault address is that of the cycle, or of the part of it that the second call moves
        const uint32_t address = m.offset(m.longWord(frame + FAULT));
        const uint32_t at = address == q.cycle && !search ? q.cycle : q.at;
        left = q.end - at;
        const int fc = p.flags & SUPER ? 1 : c.fc;
        if (!checkDataFrame(name, m, frame, at, (int)left, c.write, fc, rmw)) return;
        if (fetchWaits) {
            // The instruction is in stage D, its extension word in C, and the word that failed, 4 bytes after the
            // opcode, in B (UM30 11-2, 8-27). Nothing has tried to use that one: RB without FB. C is good (8-28)
            check(name, "FC, FB, RC and RB: only stage B has no word", m.word(frame + SSW) & (FC | FB | RC | RB), RB);
            check(name, "stacked PC, of the instruction", m.offset(m.longWord(frame + 2)), v.code);
            check(name, "address of the stage B word", m.stageAddress(frame, true), wanted);
        }
        if (c.write) {
            const uint32_t mask = left == 4 ? 0xffffffffu : (1u << 8 * left) - 1;
            check(name, "data output buffer", m.longWord(frame + DOB) & mask, clean->mem.get(at, (int)left));
        }
        if (p.words * 2 == p.end && !(p.flags & BRANCH) && m.word(frame + FORMAT) >> 12 == 0xb) { // choice
            const uint32_t stackedPc = m.offset(m.longWord(frame + 2));
            expect(name, "stacked PC outside of the program", stackedPc >= v.code && stackedPc < end);
        }
    }
    if (search) m.flush(); // the entry of the failed search stays in the ATC otherwise (UM30 9-19)
    std::vector<Call> want = data;
    m68k::Registers last = clean->registers();
    // The calls of the operands before the failed one
    size_t before = 0;
    for (int i = 0; i < hit; i++) before += places[(size_t)i].kind == 'o';
    size_t from = before;
    if (!fetch && !search)
        for (int i = q.start; i < hit; i++) from--;
    if (mode == SOFTWARE) {
        if (fetch) {
            repairStages(m, frame);
        } else if (rmw) {
            // The handler does the whole instruction (UM30 8-30): memory, data registers, condition codes
            for (const Operand& o : p.operands)
                if (o.kind == 'w') {
                    const uint32_t a = operandAddress(o, v);
                    m.mem.put(a, o.size, clean->mem.get(a, o.size));
                }
            m68k::Registers h = inHandler;
            for (int i = 0; i < 8; i++) h.d[i] = last.d[i];
            m.setRegisters(h);
            m.mem.put(frame, 2, (m.word(frame) & 0xff00) | (last.sr & 0xff));
            m.mem.put(frame + SSW, 2, m.word(frame + SSW) & ~(uint32_t)DF);
            want.assign(data.begin(), data.begin() + (long)before);
        } else {
            repairData(m, frame);
            size_t rest = before; // the calls for what is left of the operand
            for (int i = hit; i < (int)places.size(); i++)
                if (places[(size_t)i].kind == 'o') {
                    if (places[(size_t)i].operand != q.operand) break;
                    rest++;
                }
            want.erase(want.begin() + (long)before, want.begin() + (long)rest);
        }
    }
    trail.frame = frame;
    trail.size = (int)(trail.exceptionTop - frame);
    trail.next = m.mem.log.size();
    if (mode == AGAIN) { // the rerun fails too: a new frame in the place of the old one (UM30 8-31)
        const uint32_t oldSsw = m.word(frame + SSW), oldFault = m.longWord(frame + FAULT);
        const uint32_t at = rmw ? operandAddress(p.operands[0], v) : m.offset(oldFault);
        m.mem.failFrom = at;
        m.mem.failBytes = 1;
        m.mem.failTimes = 1;
        m.mem.failKind = !rmw && c.write ? 'w' : 'r';
        m.cpu.step();
        if (!check(name, "stopped in the handler again", m.run(end), Machine::FAULTED)) return;
        check(name, "the second frame", m.ssp(), frame);
        if (!checkFormat(name, m, frame)) return;
        const uint32_t part = 0x70 | DF | RM | 7;
        if (!rmw) check(name, "special status word of the second frame", m.word(frame + SSW) & part, oldSsw & part);
        check(name, "fault address of the second frame", m.offset(m.longWord(frame + FAULT)), at);
        trail.next = m.mem.log.size();
        m.mem.failTimes = 0;
    }
    if (rmw && mode != SOFTWARE) {
        // The whole instruction runs again (UM30 8-31), on what the memory holds now
        std::vector<Call> writes;
        for (const Call& w : trail.calls)
            if (w.write) writes.push_back(w);
        const m68k::Registers again = load(*clean, p, v);
        for (const Call& w : writes) clean->mem.put(w.addr, w.size, w.value);
        clean->start(again);
        clean->run(end);
        last = clean->registers();
        want.assign(trail.calls.begin(), trail.calls.end());
        for (const Call& w : clean->mem.log)
            if (!w.table() && !isFetch(w, p, v)) want.push_back(w);
        from = before;
    }
    m.cpu.step(); // RTE
    stop = m.run(end);
    if (check(name, "end of the program", stop, Machine::END)) {
        trail.take(p, v, false);
        // A cycle of two calls runs again as a whole, or only the call that failed
        std::vector<Call> whole = want;
        if (from != before && mode != SOFTWARE)
            whole.insert(whole.begin() + (long)before, data.begin() + (long)from, data.begin() + (long)before);
        expect(name, "the operands' bus cycles differ from the run without the fault",
               sameCalls(trail.calls, want) || sameCalls(trail.calls, whole));
        compareEnd(m.registers(), last);
    }
    if (rmw && mode != SOFTWARE) { // back to the run without a fault
        clean->start(load(*clean, p, v));
        clean->run(end);
    }
}

const Config kConfigs[] = {
    {"MMU off", m68k::Model::M68030, false, false, false, false},
    {"68EC030", m68k::Model::M68EC030, false, false, false, false},
    {"MMU on", m68k::Model::M68030, true, false, false, false},
    {"MMU on, ATC empty", m68k::Model::M68030, true, true, false, false},
};
const Config kCached[] = {
    {"caches", m68k::Model::M68030, false, false, true, false},
    {"caches, bursts", m68k::Model::M68030, false, false, true, true},
    {"caches, MMU on, ATC empty", m68k::Model::M68030, true, true, true, true},
};

void describe(const Config& c, const Program& p, const Variant& v, const char* rest) {
    snprintf(name, sizeof name, "%s, %s, %d-bit port, alignment %d, %s mode%s", c.name, p.name,
             v.area == D32 ? 32 : v.area == D16 ? 16 : 8, v.align, v.super ? "supervisor" : "user", rest);
}

template <class F> void forEach(const Config& c, F f) {
    machine->setup(c);
    clean->setup(c);
    if (!machine->ok) return;
    for (const Program& p : kPrograms)
        for (uint32_t area = D32; area <= D8; area += 0x10000)
            for (int align = 0; align < 4; align++) {
                if (align && (p.flags & ALIGNED)) continue;
                for (int super = 0; super < 2; super++) {
                    if (!super && (p.flags & SUPER)) continue;
                    const Variant v = {area, align, super != 0, CODE + (align & 1 ? 2u : 0u)};
                    describe(c, p, v, "");
                    clean->start(load(*clean, p, v));
                    if (!check(name, "the run without a fault", clean->run(v.code + (uint32_t)p.end), Machine::END))
                        continue;
                    f(c, p, v);
                }
            }
}

// Without caches: the exact cycles
void testEachCycle() {
    for (const Config& c : kConfigs)
        forEach(c, [](const Config& config, const Program& p, const Variant& v) {
            if (!place(p, v)) return;
            static const char* const modes[] = {"", ", fails again", ", completed by the handler"};
            for (int n = 0; n < (int)places.size(); n++)
                for (int mode = RERUN; mode <= SOFTWARE; mode++) {
                    char rest[64];
                    snprintf(rest, sizeof rest, ", call %d%s", n, modes[mode]);
                    describe(config, p, v, rest);
                    failOne(p, v, n, mode);
                }
        });
    expect("each cycle", "no faults", faults > 0 && dropped > 0 && searches > 0 && fetchFaults > 0);
}

// With caches: a bus error in a cycle that only fills a cache is no exception, and one that is invalidates entries, so
// that later cycles differ. The registers, the memory and the writes have to be the same
void testCached() {
    long taken = 0, silent = 0;
    for (const Config& c : kCached)
        forEach(c, [&](const Config& config, const Program& p, const Variant& v) {
            const std::vector<Call> log = clean->mem.log;
            const uint32_t end = v.code + (uint32_t)p.end;
            for (int n = 0; n < (int)log.size(); n++) {
                char rest[32];
                snprintf(rest, sizeof rest, ", call %d", n);
                describe(config, p, v, rest);
                const Call& f = log[(size_t)n];
                bool wrote = false; // a write of a read-modify-write is on the bus: the rerun finds other memory
                for (int i = 0; i < n; i++) wrote = wrote || (log[(size_t)i].write && !log[(size_t)i].table());
                if ((p.flags & RMW) && wrote) continue;
                Machine& m = *machine;
                m.start(load(m, p, v));
                m.mem.failAt = n;
                runs++;
                Machine::Stop stop = m.run(end);
                if (searchesStack(log, (size_t)n)) {
                    check(name, "halted: no page for the frame", stop, Machine::HALTED);
                    continue;
                }
                std::vector<Call> writes, want, twice;
                Trail trail;
                if (stop == Machine::FAULTED) {
                    taken++;
                    const uint32_t frame = m.ssp();
                    if (!checkFormat(name, m, frame)) continue;
                    const uint32_t ssw = m.word(frame + SSW);
                    if (f.table()) {
                        m.flush();
                    } else if (isFetch(f, p, v)) {
                        checkFetchFrame(name, m, frame, f.addr, f.size);
                    } else {
                        const uint32_t a = m.offset(m.longWord(frame + FAULT));
                        expect(name, "the frame has no data fault", (ssw & DF) != 0);
                        check(name, "data fault address, long word", a & ~3u, f.addr & ~3u);
                    }
                    trail.exceptionFrame = frame;
                    trail.exceptionTop = frame + (uint32_t)frameSize(m.word(frame + FORMAT));
                    trail.take(p, v, true);
                    m.cpu.step();
                    stop = m.run(end);
                } else {
                    silent++;
                    expect(name, "no exception for a write", !f.write || f.table());
                }
                if (!check(name, "end of the program", stop, Machine::END)) continue;
                trail.take(p, v, false);
                for (const Call& w : trail.calls)
                    if (w.write) writes.push_back(w);
                // Every write once. Only a cycle at a 32-bit port that is two calls, of three bytes or of a word at
                // 4n + 1, may run again as a whole when its second call failed: then the first one is there twice
                size_t before = 0; // the writes before the call that failed
                for (int i = 0; i < (int)log.size(); i++) {
                    const Call& w = log[(size_t)i];
                    if (!w.write || w.table()) continue;
                    want.push_back(w);
                    before += i < n;
                }
                bool same = writes == want;
                if (!same && f.write && !f.table() && before && (f.addr < D16 || f.addr >= D8 + 0x10000)) {
                    const Call& first = want[before - 1];
                    const int size = first.size + f.size;
                    if (first.addr + (uint32_t)first.size == f.addr && first.addr / 4 == f.addr / 4 &&
                        (size == 3 || (size == 2 && first.addr % 4 == 1))) {
                        twice = want;
                        twice.insert(twice.begin() + (long)before, first);
                        same = writes == twice;
                    }
                }
                expect(name, "the writes differ from the run without the fault", same);
                compareEnd(m.registers(), clean->registers());
            }
        });
    expect("caches", "no exceptions, or no fills that failed without one", taken > 0 && silent > 0);
}

// ---- Paging ----

// The handler of a paging system: it knows the frame only. Makes the pages present that the frame names, as 9-84 does
// (without PLOAD: the ATC is flushed). False if they were present: the same fault would come for ever
bool pageIn(uint32_t frame, uint32_t absentBits) {
    Machine& m = *machine;
    const uint32_t ssw = m.word(frame + SSW);
    uint32_t addresses[3];
    int n = 0;
    if (ssw & DF) addresses[n++] = m.offset(m.longWord(frame + FAULT));
    if (ssw & FC) addresses[n++] = m.stageAddress(frame, false);
    if (ssw & FB) addresses[n++] = m.stageAddress(frame, true);
    bool progress = false;
    for (int i = 0; i < n; i++) {
        if (!expect(name, "the frame names an address outside of the memory", addresses[i] < TABLES)) return false;
        const uint32_t d = PTES + addresses[i] / PAGE * 4;
        if ((m.longWord(d) & 7) != absentBits) continue;
        m.setDescriptor(addresses[i], 1);
        progress = true;
    }
    m.flush();
    return expect(name, "the frame does not name the page that is absent", progress);
}

// Every page of the program and its data is absent (or write-protected). An access that the MMU stops never reaches the
// bus, so that the operands' cycles are those of the run with all pages. The program lies across a page boundary, with
// 0 to all of its words in the first page, and so do the operands (alignment 1 to 3: in the middle of one)
void testPaging(bool protect) {
    static const Config config = {"paging", m68k::Model::M68030, true, true, false, false};
    static const Config cached = {"paging, caches", m68k::Model::M68030, true, true, true, true};
    const uint32_t bits = protect ? 5 : 0; // WP and a page descriptor; an invalid one
    for (const Config* c : {&config, &cached}) {
        machine->setup(*c);
        clean->setup(*c);
        for (const Program& p : kPrograms)
            for (int words = 0; words <= p.words; words++)
                for (int align = 0; align < 4; align++)
                    for (int super = 0; super < 2; super++) {
                        if ((!super && (p.flags & SUPER)) || (align && (p.flags & ALIGNED))) continue;
                        const Variant v = {D32, align, super != 0, CODE + PAGE - 2 * (uint32_t)words};
                        char rest[64];
                        snprintf(rest, sizeof rest, ", %d words before the page boundary%s", words,
                                 protect ? ", write-protected" : "");
                        describe(*c, p, v, rest);
                        Machine& m = *machine;
                        // The operands go to the end of a page: A0 and A1 point to its last long word
                        std::vector<Call> calls[2];
                        const uint32_t end = v.code + (uint32_t)p.end;
                        for (int k = 0; k < 2; k++) {
                            Machine& x = k ? m : *clean;
                            m68k::Registers r = load(x, p, v);
                            const uint32_t edge = x.base() + D32 + PAGE - 4;
                            const uint32_t a0 = r.a[0], a1 = r.a[1];
                            r.a[0] = edge + (uint32_t)align;
                            r.a[1] = edge + 4 * PAGE + (a1 & 3);
                            for (int i = -8; i < 24; i++) {
                                x.mem.put(x.offset(r.a[0]) + (uint32_t)i, 1, x.mem.get(x.offset(a0) + (uint32_t)i, 1));
                                x.mem.put(x.offset(r.a[1]) + (uint32_t)i, 1, x.mem.get(x.offset(a1) + (uint32_t)i, 1));
                            }
                            if (k) {
                                for (uint32_t a = CODE; a < CODE + 2 * PAGE; a += PAGE) m.setDescriptor(a, bits);
                                for (uint32_t a = D32; a < D32 + 8 * PAGE; a += PAGE) m.setDescriptor(a, bits);
                                m.setDescriptor(USER_STACK - 8, bits);
                            }
                            x.start(r);
                            if (!k) {
                                if (!check(name, "the run without a fault", x.run(end), Machine::END)) break;
                                continue;
                            }
                            runs++;
                            for (const Call& w : clean->mem.log)
                                if (!w.table() && !isFetch(w, p, v)) calls[0].push_back(w);
                            Trail trail;
                            int count = 0;
                            Machine::Stop stop;
                            while ((stop = x.run(end)) == Machine::FAULTED && count++ < 12) {
                                const uint32_t frame = x.ssp();
                                if (!checkFormat(name, x, frame) || !pageIn(frame, bits)) break;
                                if (protect) check(name, "fault on a fetch", x.word(frame + SSW) & (FC | FB), 0);
                                trail.exceptionFrame = frame;
                                trail.exceptionTop = frame + (uint32_t)frameSize(x.word(frame + FORMAT));
                                trail.take(p, v, true);
                                if ((x.word(frame + SSW) & (DF | RM)) == (DF | RM)) {
                                    // The RTE runs the whole instruction again (UM30 8-31), also its reads of a page
                                    // that was there. It has not written yet: the MMU takes each of its cycles for a
                                    // write (8-31), so that the first cycle in a page finds every fault
                                    bool good = trail.calls.size() <= calls[0].size();
                                    for (size_t i = 0; good && i < trail.calls.size(); i++)
                                        good = trail.calls[i] == calls[0][i] && !trail.calls[i].write;
                                    if (!c->caches)
                                        expect(name, "bus cycles of a read-modify-write before the page fault", good);
                                    trail.calls.clear();
                                }
                                trail.frame = frame;
                                trail.size = (int)(trail.exceptionTop - frame);
                                x.cpu.step();
                            }
                            if (!check(name, "end of the program", stop, Machine::END)) break;
                            trail.take(p, v, false);
                            if (!protect) expect(name, "no page fault", count > 0);
                            calls[1] = trail.calls;
                            if (!c->caches)
                                expect(name, "the operands' bus cycles differ from the run with all pages",
                                       calls[0] == calls[1]);
                            compareEnd(x.registers(), clean->registers());
                        }
                    }
    }
}

} // namespace

int main() {
    Machine a, b;
    if (!a.ok) {
        printf("SKIP: no MC68030 in this build\n");
        return 0;
    }
    machine = &a;
    clean = &b;
    testEachCycle();
    testCached();
    testPaging(false);
    testPaging(true);
    printf("%ld runs, %ld faults (%ld of fetches, %ld in table searches), %ld failed fetches that were not needed\n",
           runs, faults, fetchFaults, searches, dropped);
    if (failures()) {
        printf("continuation_test: %d failures\n", failures());
        return 1;
    }
    printf("continuation_test: all passed\n");
    return 0;
}
