// Tests of the MC68010's bus and address errors: the long frame, and RTE continuing the instruction.
//
// Each program runs once without a fault. Then it runs again for each of its bus cycles, which fails; the handler is
// an RTE. After it, the bus cycles have to be those of the run without a fault, from the failed one on, and the final
// registers and memory the same. A core that starts the instruction again instead of continuing it shows other bus
// cycles.
//
// Sources: M68000 8-/16-/32-Bit Microprocessors User's Manual, ninth edition (UM): 6.3.9.2 and figures 6-8 and 6-9
// (frame), 6.3.10 (address error), 6.4 (RTE), tables 9-18 and 9-19 (bus cycles). What the manual leaves open is not
// checked: the internal words and the version number, the clocks of an instruction that is cut short, and the exact
// stacked PC (only that it is at most five words after the instruction).
// Chosen, from figure 6-8: the 3 words of the frame that are not written are those marked "unused, reserved".
#include "cpu010.h"
#include "timing_tables.h"

using namespace m68010;

namespace {

// Offsets in the long frame
const uint32_t SSW = 8, FAULT = 10, OUT = 16, IN = 20, INSTRUCTION = 24, VERSION = 26, LAST = 56, LONG_FRAME = 58;
// Special status word
const uint16_t RR = 0x8000, IF = 0x2000, DF = 0x1000, RM = 0x0800, HB = 0x0400, BY = 0x0200, RW = 0x0100;

Mem mem, clean;
Cpu cpu(&mem), cleanCpu(&clean);

enum { SUPER = 1, BRANCH = 2, MOVEP = 4, SHORT_FRAME = 8 };

struct Program {
    const char* name;
    uint16_t code[6];
    int words;
    uint32_t end; // the program is done when PC is here
    int flags;
    uint32_t pcOperand; // address of a PC-relative operand
};

const Program kPrograms[] = {
    {"MOVE.W (A0)+,(A1)+", {0x32d8}, 1, 2, 0, 0},
    {"MOVE.L (A0)+,-(A1)", {0x2318}, 1, 2, 0, 0},
    {"MOVE.B -(A0),8(A1)", {0x1360, 0x0008}, 2, 4, 0, 0},
    {"MOVE.W (xxx).L,(xxx).L", {0x33f9, 0, 0x2100, 0, 0x2200}, 5, 10, 0, 0},
    {"MOVE.L #,D0", {0x203c, 0x1234, 0x5678}, 3, 6, 0, 0},
    {"MOVE.W 16(PC),D0", {0x303a, 0x0010}, 2, 4, 0, CODE + 0x12},
    {"ADD.L D0,(A0)+", {0xd198}, 1, 2, 0, 0},
    {"ADD.W (A0)+,D0", {0xd058}, 1, 2, 0, 0},
    {"ADDI.L #,(A0)+", {0x0698, 0x0001, 0xffff}, 3, 6, 0, 0},
    {"ADDX.L -(A0),-(A1)", {0xd388}, 1, 2, 0, 0},
    {"ABCD -(A0),-(A1)", {0xc308}, 1, 2, 0, 0},
    {"CMPM.L (A0)+,(A1)+", {0xb388}, 1, 2, 0, 0},
    {"CLR.L (A0)+", {0x4298}, 1, 2, 0, 0},
    {"NEG.W -(A0)", {0x4460}, 1, 2, 0, 0},
    {"ST (A0)+", {0x50d8}, 1, 2, 0, 0},
    {"ASL (A0)+", {0xe1d8}, 1, 2, 0, 0},
    {"BSET D0,(A0)+", {0x01d8}, 1, 2, 0, 0},
    {"TAS (A0)+", {0x4ad8}, 1, 2, 0, 0},
    {"MULU (A0)+,D0", {0xc0d8}, 1, 2, 0, 0},
    {"DIVU (A0)+,D0", {0x80d8}, 1, 2, 0, 0},
    {"MOVEM.L D0-D3/A0-A1,-(A4)", {0x48e4, 0xf0c0}, 2, 4, 0, 0},
    {"MOVEM.L (A0)+,D0-D3/A1", {0x4cd8, 0x020f}, 2, 4, 0, 0},
    {"MOVEM.W (A0),D0-D1/A0", {0x4c90, 0x0103}, 2, 4, 0, 0},
    {"MOVEP.L D0,8(A0)", {0x01c8, 0x0008}, 2, 4, MOVEP, 0},
    {"MOVEP.L 8(A0),D1", {0x0348, 0x0008}, 2, 4, MOVEP, 0},
    {"PEA 8(A0)", {0x4868, 0x0008}, 2, 4, 0, 0},
    {"LINK, UNLK", {0x4e56, 0xfff8, 0x4e5e}, 3, 6, 0, 0},
    {"BSR, RTS", {0x6102, 0x6002, 0x4e75}, 3, 6, BRANCH, 0},
    {"PEA, RTD", {0x487a, 0x0006, 0x4e74, 0x0004}, 4, 8, BRANCH, 0},
    {"loop: MOVE.W (A0)+,(A1)+; DBF", {0x7e04, 0x32d8, 0x51cf, 0xfffc}, 4, 8, BRANCH, 0},
    {"loop: ADD.L D0,(A0)+; DBF", {0x7e04, 0xd198, 0x51cf, 0xfffc}, 4, 8, BRANCH, 0},
    {"MOVES.W D0,(A0)+; MOVES.L (A1)+,D1", {0x0e58, 0x0800, 0x0e99, 0x1000}, 4, 8, SUPER, 0},
    {"RTE, short frame", {RTE}, 1, 2, SUPER | BRANCH | SHORT_FRAME, 0},
};

Registers load(Mem& m, const Program& p) {
    fill(m);
    for (int i = 0; i < p.words; i++) m.w16(CODE + 2 * (uint32_t)i, p.code[i]);
    m.w16(handler(BUS_ERROR), RTE);
    m.w16(handler(ADDRESS_ERROR), RTE);
    Registers r = initial(m, p.flags & SUPER ? 0x2015 : 0x0015);
    r.sfc = 1;
    r.dfc = 3;
    if (p.flags & SHORT_FRAME) {
        r.ssp -= 8;
        m.w16(r.ssp, 0x000a);
        m.w32(r.ssp + 2, CODE + p.end);
        m.w16(r.ssp + 6, 0x0010);
    }
    return r;
}

void start(Mem& m, Cpu& c, const Registers& r) {
    m.cpu = &c;
    c.setIPL(0);
    setRegisters(c, r);
    m.count = 0;
}

// Runs until PC is `pc`
bool runTo(Cpu& c, uint32_t pc) {
    for (int i = 0; i < 300 && !c.halted(); i++) {
        if (registers(c).pc == pc) return true;
        c.step();
    }
    return registers(c).pc == pc;
}

bool isFetch(const Program& p, const Access& a) {
    return !a.write && (a.fc == 2 || a.fc == 6) && !(p.pcOperand && a.addr == p.pcOperand);
}
bool highByte(const Program& p, const Registers& r, const Access& a) {
    return (p.flags & MOVEP) && a.size == 1 && ((a.addr - (r.a[0] + 8)) >> 1 & 1) == 0;
}

// Fails bus cycle n and runs to the handler. Returns the address of the frame, 0 if that went wrong
uint32_t faultAt(const char* name, const Program& p, const Registers& r, int n) {
    start(mem, cpu, r);
    mem.failAt = n;
    uint32_t pc = CODE;
    while (mem.count <= n) {
        pc = registers(cpu).pc;
        cpu.step();
        if (cpu.halted()) break;
    }
    if (!expect(name, "halted", !cpu.halted())) return 0;
    if (!check(name, "PC in the handler", registers(cpu).pc, handler(BUS_ERROR))) return 0;
    const Access& a = clean.log[n];
    // RTE from the short frame has left it, and supervisor mode, when it reads the first instruction words
    const bool returned = (p.flags & SHORT_FRAME) && a.fc == 2;
    const uint32_t top = returned ? SUPER_STACK : r.ssp, frame = top - LONG_FRAME;
    if (!check(name, "SSP in the handler", registers(cpu).ssp, frame)) return 0;

    for (int i = 0; i < n; i++) expect(name, "bus cycles before the fault differ", mem.log[i] == clean.log[i]);
    check(name, "S and T in the handler", registers(cpu).sr & 0xa000, 0x2000);
    check(name, "system byte of the stacked SR", mem.r16(frame) & 0xff00, returned ? 0 : r.sr & 0xff00);
    check(name, "format/offset word", mem.r16(frame + 6), 0x8000 | BUS_ERROR * 4);
    check(name, "fault address", mem.r32(frame + FAULT) & 0xffffff, a.addr);
    if (!(p.flags & BRANCH)) {
        const uint32_t stacked = mem.r32(frame + 2);
        expect(name, "stacked PC not within five words of the instruction", stacked >= pc && stacked <= pc + 10);
    }
    const uint16_t ssw = mem.r16(frame + SSW);
    const bool fetch = isFetch(p, a), high = highByte(p, r, a);
    const int want = (fetch ? IF : a.write ? 0 : DF) | (a.rmw ? RM : 0) | (high ? HB : 0) | (a.size == 1 ? BY : 0) |
                     (a.write ? 0 : RW) | a.fc;
    const uint16_t mask = a.size == 1 ? 0xffff : (uint16_t)~HB; // HB says nothing about a word
    check(name, "special status word", ssw & mask, (unsigned long)(want & mask));
    if (a.write) {
        const uint16_t out = mem.r16(frame + OUT);
        check(name, "data output buffer", a.size == 2 ? out : high ? out >> 8 : out & 0xff, a.value);
    }

    // 126(4/26): the vector and two instruction words; 26 of the 29 words
    check(name, "reads of the exception", (unsigned long)mem.reads(n + 1, mem.count), 4);
    check(name, "writes of the exception", (unsigned long)mem.writes(n + 1, mem.count), 26);
    bool written[LONG_FRAME / 2] = {};
    for (int i = n + 1; i < mem.count; i++) {
        const Access& w = mem.log[i];
        if (!w.write) continue;
        if (expect(name, "write outside the frame", w.addr >= frame && w.addr < top && w.size == 2 && w.fc == 5))
            written[(w.addr - frame) / 2] = true;
    }
    for (uint32_t o = 0; o < LONG_FRAME; o += 2)
        check(name, "word written", written[o / 2], o != 14 && o != 18 && o != 22);
    return frame;
}

// From the RTE in the handler to the end of the program: 26 reads of the frame, then the bus cycles of the run without
// a fault from number `next` on
void checkContinued(const char* name, const Program& p, uint32_t frame, int next) {
    const int from = mem.count;
    if (!expect(name, "the program doesn't end", runTo(cpu, CODE + p.end))) return;
    int i = from, reads = 0;
    for (; i < mem.count && !mem.log[i].write && mem.log[i].addr >= frame && mem.log[i].addr < frame + LONG_FRAME; i++) {
        check(name, "function code of the frame", mem.log[i].fc, 5);
        reads++;
    }
    // Table 9-18: 110(26/0) without the retried cycle
    check(name, "reads of the frame", (unsigned long)reads, 26);
    if (check(name, "bus cycles after the frame", (unsigned long)(mem.count - i), (unsigned long)(clean.count - next))) {
        for (int k = next; k < clean.count; k++, i++) {
            if (expect(name, "bus cycles after the frame differ from the run without a fault", mem.log[i] == clean.log[k]))
                continue;
            printf("    cycle %d: address %x, want %x\n", k, (unsigned)mem.log[i].addr, (unsigned)clean.log[k].addr);
            break;
        }
    }
    sameRegisters(name, registers(cpu), registers(cleanCpu));
    for (uint32_t a = 0; a < 0x10000; a++) {
        if (a >= SUPER_STACK - 0x200 && a < SUPER_STACK) continue;
        if (!check(name, "memory", mem.m[a], clean.m[a])) break;
    }
}

// Does the bus cycle in software (UM 6.3.9.2): the data goes to the buffer that IF or DF names, or from the output
// buffer to memory. A byte is in the low half unless HB is set. All of a read-modify-write is done, and the flags are
// set for it
void completeInSoftware(uint32_t frame, const Access& a) {
    const uint16_t ssw = mem.r16(frame + SSW);
    const uint16_t value = ssw & BY && ssw & HB ? (uint16_t)(a.value << 8) : a.value;
    if (ssw & RW) {
        if (ssw & IF) mem.w16(frame + INSTRUCTION, value);
        if (ssw & DF) mem.w16(frame + IN, value);
        if (ssw & RM) {
            const int nz = (a.value & 0x80 ? 8 : 0) | (a.value ? 0 : 4);
            mem.w16(frame, (uint16_t)((mem.r16(frame) & 0xfff0) | nz));
            mem.m[a.addr] = (uint8_t)(a.value | 0x80);
        }
    } else {
        const uint16_t out = mem.r16(frame + OUT);
        if (ssw & BY) mem.m[a.addr] = (uint8_t)(ssw & HB ? out >> 8 : out);
        else mem.w16(a.addr, out);
    }
    mem.w16(frame + SSW, ssw | RR);
}

// Each bus cycle of each program fails: the frame, and then, with `continued`, the RTE and the rest of the program
void testFaults(bool continued) {
    char name[96];
    for (const Program& p : kPrograms) {
        const Registers r = load(clean, p);
        start(clean, cleanCpu, r);
        if (!expect(p.name, "the run without a fault doesn't end", runTo(cleanCpu, CODE + p.end))) continue;
        for (int n = 0; n < clean.count; n++) {
            const Access& a = clean.log[n];
            for (int software = 0; software < (continued ? 2 : 1); software++) {
                snprintf(name, sizeof name, "%s, bus cycle %d%s", p.name, n, software ? ", RR set" : "");
                load(mem, p);
                const uint32_t frame = faultAt(name, p, r, n);
                if (!frame || !continued) continue;
                int next = software ? n + 1 : n;
                if (a.rmw) next = software ? (a.write ? n + 1 : n + 2) : (a.write ? n - 1 : n);
                if (software) completeInSoftware(frame, a);
                checkContinued(name, p, frame, next);
            }
        }
    }
}

void testFrame() { testFaults(false); }
void testContinuation() { testFaults(true); }

const Program kLoad = {"MOVE.W (A0),D0", {0x3010}, 1, 2, 0, 0};
const Program kLoadLong = {"MOVE.L (A0),D0", {0x2010}, 1, 2, 0, 0};
const Program kStore = {"MOVE.W D0,(A0)", {0x3080}, 1, 2, 0, 0};

// The handler can give other data than memory has, and with RR clear another address: the fault address in the frame
// is used for the retry (UM 6.3.10)
void testChangedFrame() {
    for (int address = 0; address < 2; address++) {
        const Registers r = load(mem, kLoad);
        start(mem, cpu, r);
        mem.failAddr = r.a[0];
        cpu.step();
        const uint32_t frame = registers(cpu).ssp;
        if (!check("changed frame", "SSP", frame, SUPER_STACK - LONG_FRAME)) continue;
        if (address) {
            mem.w32(frame + FAULT, r.a[0] + 0x20);
        } else {
            mem.w16(frame + IN, 0xbeef);
            mem.w16(frame + SSW, mem.r16(frame + SSW) | RR);
        }
        expect("changed frame", "the program doesn't end", runTo(cpu, CODE + 2));
        const uint16_t want = address ? mem.r16(r.a[0] + 0x20) : (uint16_t)0xbeef;
        check(address ? "changed fault address" : "changed input buffer", "D0", registers(cpu).d[0] & 0xffff, want);
    }
}

// Address error: vector 3, the same frame, no bus cycle at the odd address (UM 6.3.10). RTE with RR clear makes the
// same error again; with RR set the handler can do the access in software. Without `continued` only the frame
void testAddressErrors(bool continued) {
    const Program* const programs[] = {&kLoad, &kLoadLong, &kStore};
    for (const Program* p : programs) {
        Registers r = load(mem, *p);
        r.a[0] = DATA + 0x101;
        r.d[0] = 0x89abcdef;
        start(mem, cpu, r);
        cpu.step();
        const uint32_t frame = SUPER_STACK - LONG_FRAME;
        for (int again = 0; again < 2; again++) {
            if (!check(p->name, "address error: PC", registers(cpu).pc, handler(ADDRESS_ERROR))) break;
            check(p->name, "address error: SSP", registers(cpu).ssp, frame);
            check(p->name, "address error: format/offset word", mem.r16(frame + 6), 0x8000 | ADDRESS_ERROR * 4);
            check(p->name, "address error: fault address", mem.r32(frame + FAULT) & 0xfffffd, r.a[0] & 0xfffffd);
            const int kind = p == &kStore ? 0 : DF | RW;
            check(p->name, "address error: special status word", mem.r16(frame + SSW) & (uint16_t)~HB,
                  (unsigned long)(kind | 1));
            if (!continued) break;
            if (!again) cpu.step(); // RTE
        }
        if (!continued) continue;
        int steps = 0;
        while (registers(cpu).pc == handler(ADDRESS_ERROR) && steps++ < 4) {
            const uint32_t a = mem.r32(frame + FAULT) & 0xffffff;
            if (p == &kStore) mem.w16(a, mem.r16(frame + OUT));
            else mem.w16(frame + IN, mem.r16(a));
            mem.w16(frame + SSW, mem.r16(frame + SSW) | RR);
            cpu.step();
        }
        check(p->name, "address error: errors handled", (unsigned long)steps, p == &kLoadLong ? 2 : 1);
        check(p->name, "address error: PC after it", registers(cpu).pc, CODE + 2);
        if (p == &kStore) check(p->name, "address error: memory", mem.r16(r.a[0]), 0xcdef);
        else check(p->name, "address error: D0", registers(cpu).d[0],
                   p == &kLoad ? (0x89ab0000 | mem.r16(r.a[0])) : mem.r32(r.a[0]));
        for (int i = 0; i < mem.count; i++) {
            const Access& a = mem.log[i];
            expect(p->name, "address error: bus cycle at the odd address", a.addr < DATA || a.addr >= DATA + 0x1000);
        }
    }
    if (continued) return;
    // Jump to an odd address: an instruction fetch
    const Program jump = {"JMP (A0)", {0x4ed0}, 1, 0, 0, 0};
    Registers r = load(mem, jump);
    r.a[0] = DATA + 1;
    start(mem, cpu, r);
    cpu.step();
    check("JMP to an odd address", "PC", registers(cpu).pc, handler(ADDRESS_ERROR));
    check("JMP to an odd address", "SSW", mem.r16(SUPER_STACK - LONG_FRAME + SSW) & (uint16_t)~HB, IF | RW | 2);
    check("JMP to an odd address", "fault address", mem.r32(SUPER_STACK - LONG_FRAME + FAULT) & 0xffffff, r.a[0]);
}

void testAddressErrorFrame() { testAddressErrors(false); }
void testAddressError() { testAddressErrors(true); }

// The only bus cycle of NOP is its last, so nothing is left after the RTE has made it or found RR set: the clocks are
// those of table 9-18, retry read and no retry
void testRteClocks() {
    const Program nop = {"NOP", {NOP}, 1, 2, 0, 0};
    for (int software = 0; software < 2; software++) {
        const Registers r = load(mem, nop);
        start(mem, cpu, r);
        mem.failAt = 0;
        cpu.step();
        const uint32_t frame = registers(cpu).ssp;
        if (!check("RTE of a NOP", "SSP", frame, SUPER_STACK - LONG_FRAME)) return;
        if (software) {
            mem.w16(frame + INSTRUCTION, NOP);
            mem.w16(frame + SSW, mem.r16(frame + SSW) | RR);
        }
        const uint64_t before = cpu.cycles();
        expect("RTE of a NOP", "the program doesn't end", runTo(cpu, CODE + 2));
        const Cost c = cost("9-18", software ? "RTE long, no retry" : "RTE long, retry read", 0);
        checkClocks("RTE of a NOP", software ? "clocks, RR set" : "clocks", (unsigned long)(cpu.cycles() - before),
              (unsigned long)c.clocks);
    }
}

// Brings the CPU to the handler of a bus error in MOVE.W (A0),D0, and returns the frame
uint32_t inHandler(Registers& r) {
    r = load(mem, kLoad);
    start(mem, cpu, r);
    mem.failAddr = r.a[0];
    cpu.step();
    mem.failAddr = 0xffffffff;
    mem.count = 0;
    const uint32_t frame = registers(cpu).ssp;
    return check("handler", "SSP", frame, SUPER_STACK - LONG_FRAME) ? frame : 0;
}

// A wrong version number (bits 10 to 13 of the word at SP + 26) is a format error: SSP isn't changed, so the short
// frame lies below the long one, which stays usable (UM 6.4, step 2)
void testVersion() {
    Registers r;
    for (int bit = 10; bit < 14; bit++) {
        const uint32_t frame = inHandler(r);
        if (!frame) return;
        const uint16_t version = mem.r16(frame + VERSION);
        mem.w16(frame + VERSION, version ^ (uint16_t)(1 << bit));
        mem.w16(handler(FORMAT_ERROR), RTE);
        checkClocks("wrong version", "cycles", (unsigned long)cpu.step(), 70);
        check("wrong version", "PC", registers(cpu).pc, handler(FORMAT_ERROR));
        check("wrong version", "SSP", registers(cpu).ssp, frame - 8);
        check("wrong version", "format/offset word", mem.r16(frame - 2), FORMAT_ERROR * 4);
        check("wrong version", "writes", (unsigned long)mem.writes(0, mem.count), 4);
        // Repair the frame and go back to the RTE of the bus error handler
        mem.w16(frame + VERSION, version);
        mem.w32(frame - 6, handler(BUS_ERROR));
        expect("wrong version", "the program doesn't end", runTo(cpu, CODE + 2));
        check("wrong version", "D0 after the repair", registers(cpu).d[0] & 0xffff, mem.r16(r.a[0]));
        check("wrong version", "SSP after the repair", registers(cpu).ssp, SUPER_STACK);
    }
}

// A bus error while RTE reads the long frame: up to and including the test read of the last word (SP + 56) it is a
// normal bus error, after it a double bus fault (UM 6.4, step 3)
void testFrameNotReadable() {
    Registers r;
    uint32_t frame = inHandler(r);
    if (!frame) return;
    cpu.step();
    int reads = 0, test = -1;
    for (; reads < mem.count && mem.log[reads].addr >= frame && mem.log[reads].addr < SUPER_STACK; reads++)
        if (test < 0 && mem.log[reads].addr == frame + LAST) test = reads;
    if (!expect("RTE", "no read of SP + 56", test >= 0)) return;
    expect("RTE", "SP + 56 is not read before the rest of the frame", test < reads - 1);
    for (int n = 0; n < reads; n++) {
        frame = inHandler(r);
        if (!frame) return;
        mem.failAt = n;
        cpu.step();
        if (n > test) {
            expect("RTE", "not halted by a bus error after the test read", cpu.halted());
            continue;
        }
        expect("RTE", "halted by a bus error up to the test read", !cpu.halted());
        check("RTE, bus error", "PC", registers(cpu).pc, handler(BUS_ERROR));
        check("RTE, bus error", "SSP", registers(cpu).ssp, frame - LONG_FRAME);
        check("RTE, bus error", "fault address", mem.r32(frame - LONG_FRAME + FAULT) & 0xffffff, mem.log[n].addr);
        // The second RTE continues the first one, which continues the MOVE
        expect("RTE, bus error", "the program doesn't end", runTo(cpu, CODE + 2));
        check("RTE, bus error", "D0", registers(cpu).d[0] & 0xffff, mem.r16(r.a[0]));
        check("RTE, bus error", "SSP at the end", registers(cpu).ssp, SUPER_STACK);
    }
}

// A bus error during the processing of a bus error, its stacking and vector fetch, halts the processor (UM 6.3.9.1).
// So does an odd stack pointer: an address error (6.3.10)
void testDoubleFault() {
    Registers r = load(mem, kLoad);
    start(mem, cpu, r);
    const uint32_t frame = SUPER_STACK - LONG_FRAME;
    for (uint32_t a = frame; a < SUPER_STACK + 4; a += 2) {
        const uint32_t o = a - frame;
        if (o == 14 || o == 18 || o == 22) continue; // not written
        r = load(mem, kLoad);
        r.a[0] = o < LONG_FRAME ? a : VECTORS + BUS_ERROR * 4 + (o - LONG_FRAME);
        start(mem, cpu, r);
        mem.failAddr = r.a[0]; // the MOVE fails there, and then the exception
        cpu.step();
        expect("double bus fault", "not halted", cpu.halted());
    }
    r = load(mem, kLoad);
    r.ssp = SUPER_STACK + 1;
    start(mem, cpu, r);
    mem.failAddr = r.a[0];
    cpu.step();
    expect("bus error with an odd SSP", "not halted", cpu.halted());
}

} // namespace

int main(int argc, char** argv) {
    const Group groups[] = {
        {"testFrame", testFrame},
        {"testAddressErrorFrame", testAddressErrorFrame},
        {"testDoubleFault", testDoubleFault},
        {"testContinuation", testContinuation},
        {"testChangedFrame", testChangedFrame},
        {"testAddressError", testAddressError},
        {"testRteClocks", testRteClocks},
        {"testVersion", testVersion},
        {"testFrameNotReadable", testFrameNotReadable},
    };
    return runGroups("fault_test", groups, argc, argv);
}
