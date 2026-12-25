// Bus errors in the middle of a coprocessor instruction, on the MC68020 and the MC68030: after the handler's RTE the
// instruction goes on where it was (issue #222).
//
// The coprocessor is a script (coprocessor_bus.h) that counts what it sees. Each program runs once without a fault.
// Then each of its accesses fails in turn: to memory, to the coprocessor's interface registers, to the program, and
// those of the exceptions that the coprocessor asks for. In the end the registers, the memory and the whole dialog have
// to be as without the fault. A response that is read twice, or a long word that is sent twice, would be seen: the
// coprocessor has changed its state with the first one.
//
// The handler is an RTE (the CPU runs the cycle again); or it does the cycle itself (DF cleared); or it uses another
// coprocessor first; or the RTE runs in another Cpu object, which knows nothing but the registers and the frame (as in
// another task); or the cycle, or one of the next ones, fails again.
//
// Sources: MC68030 User's Manual (UM30) 10-72 (10.5.2.8: a bus error on the first access to the coprocessor is line F,
// any other one is a bus error, and "the main processor can return to the point in the coprocessor instruction at which
// the fault occurred"), 8-25 to 8-34 (frames, RTE); section 7 of the design on yac68k issue #89 (the frame holds the
// position in the dialog). Choices, not from the manuals:
// - an access that fails has no effect on the coprocessor, and the CPU makes it again as it was;
// - every completed access is made once, also those to memory (issue #40);
// - a bus error at the first access after a "busy" (the instruction starts again) or "not ready" may be line F or a bus
//   error: the program goes on in the same way;
// - RTE needs nothing outside of the frame.
//
// The control: an interrupt at each access instead of the bus error, with the same comparison. Frame $9 has continued
// from a position since M10.12, so that shows that the comparison is right without a bus error frame.
#include <stdio.h>
#include <string.h>

#include "coprocessor_bus.h"

using namespace coprocessor;

namespace {

int failures = 0;
char test[160];

bool check(const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 100) printf("  %s: %s: got %lx, want %lx\n", test, what, got, want);
    return false;
}
bool expect(const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 100) printf("  %s: %s\n", test, what);
    return false;
}
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)

const uint32_t kCode = 0x1000, kData = 0x8000, kStack = 0x20000, kMaster = 0x28000, kUserStack = 0x30000;
const uint32_t kUsed = 0x40000, kHandlers = 0x6000; // + 16 * vector
const uint16_t kNop = 0x4e71, kRte = 0x4e73;
const uint16_t kWord = 0x1234, kCond = 0x0034;
const uint16_t kGen = 0xf200, kDone = 0x0802, kFalse = 0x0800, kTrue = 0x0801;
const int kBusError = 2, kLineF = 11, kFormatError = 14, kAutovector3 = 27;

// Frame $B (UM30 8-34) and the special status word (8-28), as on the 68020
const uint32_t kSsw = 0x0a, kFault = 0x10, kDob = 0x18, kDib = 0x2c, kVersion = 0x36, kLong = 92;
const uint16_t kDf = 0x0100, kRw = 0x0040;

typedef std::vector<uint16_t> Words;
typedef std::vector<Access> Dialog;

uint32_t handler(int vector) { return kHandlers + 16 * (uint32_t)vector; }

// ScriptedBus with more ways to fail
class FaultBus : public ScriptedBus {
public:
    long failNumber = -1;       // the access with this number in the log fails
    int countdown = -1;         // the access after this many others fails: not counting `ignored` and the program
    uint32_t ignoredFrom = 0;   // the frame that RTE reads
    std::vector<size_t> failed; // their places in the log

    void clearAll() {
        clear();
        failNumber = -1;
        countdown = -1;
        ignoredFrom = 0;
        failed.clear();
    }
    uint8_t read8(uint32_t a, int fc) override {
        test(a, 1, false, fc, 0);
        return ScriptedBus::read8(a, fc);
    }
    uint16_t read16(uint32_t a, int fc) override {
        test(a, 2, false, fc, 0);
        return ScriptedBus::read16(a, fc);
    }
    uint32_t read32(uint32_t a, int fc) override {
        test(a, 4, false, fc, 0);
        return ScriptedBus::read32(a, fc);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        test(a, 1, true, fc, v);
        ScriptedBus::write8(a, v, fc);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        test(a, 2, true, fc, v);
        ScriptedBus::write16(a, v, fc);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        test(a, 4, true, fc, v);
        ScriptedBus::write32(a, v, fc);
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& value) override {
        return !test(a, size, false, 7, 0) && ScriptedBus::cpuSpaceRead(a, size, value);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t value) override {
        return !test(a, size, true, 7, value) && ScriptedBus::cpuSpaceWrite(a, size, value);
    }

private:
    bool test(uint32_t a, int size, bool write, int fc, uint32_t value) {
        const bool program = fc == 2 || fc == 6;
        if (program && !logProgram) return false;
        bool now = (long)log.size() == failNumber;
        if (countdown >= 0 && !program && !(ignoredFrom && fc == 5 && a >= ignoredFrom && a < ignoredFrom + kLong))
            now = countdown-- == 0 || now;
        if (!now) return false;
        failNumber = -1;
        failed.push_back(log.size());
        log.push_back(Access{a, size, write, fc, value});
        if (fc != 7 || failByCall) cpu->busError(a, write, fc);
        return true;
    }
};

FaultBus bus;
m68k::Cpu first(&bus), second(&bus);
m68k::Cpu* cpu = &first;
m68k::Registers begin; // the registers of the program; a script may change them
std::vector<uint8_t> image;

m68k::Registers registers() {
    m68k::Registers r;
    cpu->getRegisters(r);
    return r;
}
void answers(std::initializer_list<uint32_t> values) { bus.answer(kResponse, values); }
// The operand that the coprocessor gives: long words, then the rest (3 bytes: a word at $10 and a byte at $12)
void give(int length) {
    for (int i = 0; i < length;) {
        const int left = length - i, n = left >= 4 ? 4 : left >= 2 ? 2 : 1;
        uint32_t v = 0;
        for (int j = 0; j < n; j++, i++) v = v << 8 | ((0xc3u + 0x1d * (uint32_t)i) & 0xff);
        bus.reads[kOperand + ((i - n) & 3)].push_back(v);
    }
}

// ---- The programs: one coprocessor instruction ----

struct Case {
    const char* name;
    Words words;
    uint16_t sr;
    uint32_t end; // PC after it
    void (*script)();
};

template <int N> void operandIn() { answers({0xd700 | N, kDone}); }
template <int N> void operandOut() {
    answers({0xf700 | N, kDone});
    give(N);
}
template <int N> void oddOperandIn() {
    begin.a[0]++;
    operandIn<N>();
}
template <int N> void oddOperandOut() {
    begin.a[0]++;
    operandOut<N>();
}
void registersIn() {
    answers({0xc10c, kDone});
    bus.answer(kSelect, {0x8101});
}
void registersOut() {
    answers({0xe10c, kDone});
    bus.answer(kSelect, {0x8101});
    give(12);
    give(12);
    give(12);
}
void oddRegistersIn() {
    begin.a[0]++;
    registersIn();
}
void condition(uint32_t result) { answers({0xc900, 0x8900, result}); }
void isTrue() { condition(kTrue); }
void isFalse() { condition(kFalse); }

const uint16_t kUserMode = 0x0000, kSuper = 0x2000;

const std::vector<Case>& cases() {
    static const std::vector<Case> list = {
        // Evaluate effective address and transfer data (UM 7.4.9)
        {"1 byte from (A0)", {kGen | 0x10, kWord}, kSuper, kCode + 4, operandIn<1>},
        {"2 bytes from (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, operandIn<2>},
        {"3 bytes from (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, operandIn<3>},
        {"4 bytes from -(A0), user", {kGen | 0x20, kWord}, kUserMode, kCode + 4, operandIn<4>},
        {"12 bytes from (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, operandIn<12>},
        {"12 bytes from -(A0)", {kGen | 0x20, kWord}, kSuper, kCode + 4, operandIn<12>},
        {"12 bytes from (d16,A0), user", {kGen | 0x28, kWord, 0x20}, kUserMode, kCode + 6, operandIn<12>},
        {"12 bytes from (A0)+, odd address", {kGen | 0x18, kWord}, kSuper, kCode + 4, oddOperandIn<12>},
        {"8 bytes from (A7)+", {kGen | 0x1f, kWord}, kSuper, kCode + 4, operandIn<8>},
        {"4 bytes from D3", {kGen | 0x03, kWord}, kSuper, kCode + 4, operandIn<4>},
        {"8 bytes of #<data>", {kGen | 0x3c, kWord, 1, 2, 3, 4}, kSuper, kCode + 12, operandIn<8>},
        {"1 byte to (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, operandOut<1>},
        {"3 bytes to (A0)", {kGen | 0x10, kWord}, kSuper, kCode + 4, operandOut<3>},
        {"12 bytes to (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, operandOut<12>},
        {"12 bytes to -(A0), user", {kGen | 0x20, kWord}, kUserMode, kCode + 4, operandOut<12>},
        {"12 bytes to -(A7)", {kGen | 0x27, kWord}, kSuper, kCode + 4, operandOut<12>},
        {"12 bytes to (A0), odd address", {kGen | 0x10, kWord}, kSuper, kCode + 4, oddOperandOut<12>},
        {"4 bytes to D3", {kGen | 0x03, kWord}, kSuper, kCode + 4, operandOut<4>},
        {"in from (A0)+ and again", {kGen | 0x18, kWord}, kSuper, kCode + 4,
         [] { answers({0x9704, 0x9708, kDone}); }},
        // Transfer multiple coprocessor registers (7.4.16)
        {"registers from (A0)+", {kGen | 0x18, kWord}, kSuper, kCode + 4, registersIn},
        {"registers from (A0), user", {kGen | 0x10, kWord}, kUserMode, kCode + 4, registersIn},
        {"registers from (A0)+, odd address", {kGen | 0x18, kWord}, kSuper, kCode + 4, oddRegistersIn},
        {"registers to -(A0)", {kGen | 0x20, kWord}, kSuper, kCode + 4, registersOut},
        {"registers to (d16,A0)", {kGen | 0x28, kWord, 0x40}, kSuper, kCode + 6, registersOut},
        // The other primitives (7.4.3 to 7.4.17)
        {"D3 to the coprocessor", {kGen, kWord}, kSuper, kCode + 4, [] { answers({0xcc03, kDone}); }},
        {"A2 from the coprocessor", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0xac0a, kDone});
             give(4);
         }},
        {"operation word", {kGen, kWord}, kSuper, kCode + 4, [] { answers({0x8700, kDone}); }},
        {"instruction stream", {kGen, kWord, 1, 2, 3}, kSuper, kCode + 10, [] { answers({0x8f06, kDone}); }},
        {"evaluated address, write there", {kGen | 0x28, kWord, 0x10}, kSuper, kCode + 6,
         [] {
             answers({0x8a00, 0xa007, kDone});
             give(7);
         }},
        {"take address, in", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0x8505, kDone});
             bus.answer(kOperandAddress, {0x9000});
         }},
        {"take address, out", {kGen, kWord}, kUserMode, kCode + 4,
         [] {
             answers({0xa508, kDone});
             bus.answer(kOperandAddress, {0x9000});
             give(8);
         }},
        {"top of stack, in", {kGen, kWord}, kSuper, kCode + 4, [] { answers({0x8e04, kDone}); }},
        {"top of stack, out", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0xae04, kDone});
             give(4);
         }},
        {"top of stack, a byte out, user", {kGen, kWord}, kUserMode, kCode + 4,
         [] {
             answers({0xae01, kDone});
             give(1);
         }},
        {"control register to the coprocessor", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0x8d00, kDone});
             bus.answer(kSelect, {0x800});
         }},
        {"control register from the coprocessor", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0xad00, kDone});
             bus.answer(kSelect, {0x800});
             bus.answer(kOperand, {0x00012344});
         }},
        {"CPU registers to the coprocessor", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0x8600, kDone});
             bus.answer(kSelect, {0x4181});
         }},
        {"CPU registers from the coprocessor", {kGen, kWord}, kSuper, kCode + 4,
         [] {
             answers({0xa600, kDone});
             bus.answer(kSelect, {0x4181});
             bus.answer(kOperand, {0x1111, 0x2222, 0x3333, 0x4444});
         }},
        {"SR and scanPC to the coprocessor", {kGen, kWord}, kSuper, kCode + 4, [] { answers({0x8300, kDone}); }},
        {"SR and scanPC from the coprocessor", {kGen, kWord}, kSuper, 0x1200,
         [] {
             answers({0xa300, kDone});
             bus.answer(kOperand, {0x2004});
             bus.answer(kInstructionAddress, {0x1200});
         }},
        {"supervisor check", {kGen, kWord}, kSuper, kCode + 4, [] { answers({0x8400, kDone}); }},
        {"waits", {kGen | 0x18, kWord}, kSuper, kCode + 4, [] { answers({0x8900, 0x9704, 0x8900, 0x8800, kDone}); }},
        {"busy, then an operand", {kGen | 0x18, kWord}, kSuper, kCode + 4, [] { answers({0xe400, 0x9704, kDone}); }},
        // Exceptions (7.4.18 to 7.4.20). Pre-instruction: the RTE starts the instruction again; mid-instruction: it
        // reads the response again
        {"pre-instruction exception", {kGen | 0x18, kWord}, kSuper, kCode + 4,
         [] { answers({0x5c31, 0x9704, kDone}); }},
        {"mid-instruction exception", {kGen | 0x20, kWord}, kSuper, kCode + 4,
         [] {
             answers({0xb704, 0x5d32, kDone});
             give(4);
         }},
        {"mid-instruction exception, then an operand", {kGen | 0x18, kWord}, kUserMode, kCode + 4,
         [] { answers({0x1d32, 0x970c, kDone}); }},
        {"post-instruction exception", {kGen | 0x18, kWord}, kSuper, kCode + 4, [] { answers({0x9704, 0x1e33}); }},
        {"traced", {kGen | 0x18, kWord}, 0xa000, kCode + 4, [] { answers({0x1708, 0x0900, kDone}); }},
        // Conditional instructions (7.2.2)
        {"cpBcc.W, taken", {0xf295, 0x0100}, kSuper, kCode + 0x102, isTrue},
        {"cpBcc.W, not taken", {0xf295, 0x0100}, kSuper, kCode + 4, isFalse},
        {"cpBcc.L, taken", {0xf2d5, 0, 0x0100}, kUserMode, kCode + 0x102, isTrue},
        {"cpDBcc, taken", {0xf24b, kCond, 0x0100}, kSuper, kCode + 0x104, isFalse},
        {"cpDBcc, not taken", {0xf24b, kCond, 0x0100}, kSuper, kCode + 6, isTrue},
        {"cpScc (A0)+", {0xf258, kCond}, kSuper, kCode + 4, isTrue},
        {"cpScc -(A0), user", {0xf260, kCond}, kUserMode, kCode + 4, isFalse},
        {"cpTRAPcc.W", {0xf27a, kCond, 0x5555}, kSuper, kCode + 6, isTrue},
        // cpSAVE and cpRESTORE (7.2.3)
        {"cpSAVE -(A0)", {0xf320}, kSuper, kCode + 2,
         [] {
             bus.answer(kSave, {0x1f10});
             give(16);
         }},
        {"cpSAVE (A0), not ready at first", {0xf310}, kSuper, kCode + 2,
         [] {
             bus.answer(kSave, {0x0100, 0x1f08});
             give(8);
         }},
        {"cpRESTORE (A0)+", {0xf358}, kSuper, kCode + 2,
         [] {
             bus.poke(kData, 2, 0x1f10);
             bus.answer(kRestore, {0x1f10});
         }},
        {"cpRESTORE (d16,A0), not ready at first", {0xf368, 0x0020}, kSuper, kCode + 4,
         [] {
             bus.poke(kData + 0x20, 2, 0x1f08);
             bus.answer(kRestore, {0x0100, 0x1f08});
         }},
    };
    return list;
}

// ---- Running ----

int visits[256];
int inside; // the handler that has begun and may not have returned

// Counts the handlers that run. One that comes back after a bus error or an interrupt at its RTE is the same one
void visit(uint32_t at) {
    if (at < kHandlers || at >= kHandlers + 16 * 256 || at % 16) {
        inside = 0;
        return;
    }
    const int v = (int)(at - kHandlers) / 16;
    if (v == inside) return;
    visits[v]++;
    if (v != kBusError && v != kLineF && v != kAutovector3) inside = v;
}

void makeImage() {
    for (uint32_t a = 0; a < kUsed; a++) bus.memory[a] = (uint8_t)(a * 7 + (a >> 8) * 3 + 1);
    for (int v = 0; v < 256; v++) {
        bus.poke(4 * (uint32_t)v, 4, handler(v));
        for (uint32_t i = 0; i < 16; i += 2) bus.poke(handler(v) + i, 2, i ? kNop : kRte);
    }
    for (uint32_t a = kCode; a < kCode + 0x400; a += 2) bus.poke(a, 2, kNop);
    image.assign(bus.memory, bus.memory + kUsed);
}

void setControl(m68k::Cpu& c) {
    m68k::ControlRegisters r;
    c.getControlRegisters(r);
    r.vbr = 0;
    r.isp = kStack;
    r.msp = kMaster;
    check("setControlRegisters()", c.setControlRegisters(r), true);
}

void start(const Case& c, bool program = false) {
    cpu = &first;
    bus.cpu = cpu;
    bus.clearAll();
    bus.present = 6;
    memcpy(bus.memory, image.data(), kUsed);
    for (size_t i = 0; i < c.words.size(); i++) bus.poke(kCode + 2 * (uint32_t)i, 2, c.words[i]);
    memset(visits, 0, sizeof visits);
    inside = 0;
    cpu->setIPL(0);
    setControl(*cpu);
    memset(&begin, 0, sizeof begin);
    for (int i = 0; i < 8; i++) begin.d[i] = i ? 0x80a1b2c0u + 0x01010101u * (uint32_t)i : 4;
    for (uint32_t& a : begin.a) a = kData;
    begin.usp = kUserStack;
    begin.ssp = kStack;
    begin.sr = c.sr;
    begin.pc = kCode;
    c.script();
    begin.prefetch[0] = c.words[0];
    begin.prefetch[1] = (uint16_t)bus.peek(kCode + 2, 2);
    cpu->setRegisters(begin);
    bus.logProgram = program;
    bus.log.clear();
}

enum Stop { kEnd, kFaulted, kNoCoprocessor, kHalted, kLost };
const char* const kStops[] = {"at the end", "bus error", "line F", "halted", "lost"};

// Until the PC is at the end, or in the handler of a bus error or of line F. Other handlers run
Stop go(uint32_t end) {
    for (int i = 0; i < 60; i++) {
        if (cpu->halted()) return kHalted;
        const uint32_t at = registers().pc;
        if (at == end) return kEnd;
        visit(at);
        if (at == handler(kBusError)) return kFaulted;
        if (at == handler(kLineF)) return kNoCoprocessor;
        if (bus.log.size() > 4000) return kLost;
        cpu->step();
    }
    return kLost;
}

// A frame may lie above kStack, after an operand from (A7)+
bool onStack(const Access& a) {
    return a.fc == 5 && ((a.address >= kStack - 0x400 && a.address < kStack + 0x10) || a.address < 0x400);
}

// The accesses to memory and to the coprocessor that did not fail. Not the stacking of exceptions, whose cycles the
// memory and the handlers show, and not those of the handler's own coprocessor (2). A fault on an exception's frame or
// vector takes that exception again after RTE, its accesses all made again (README, choices): so they are not
// compared, and a handler does not complete them (failOne(): kSoftware skips them)
Dialog completed() {
    Dialog d;
    size_t next = 0;
    for (size_t i = 0; i < bus.log.size(); i++) {
        if (next < bus.failed.size() && bus.failed[next] == i) {
            next++;
            continue;
        }
        const Access& a = bus.log[i];
        if (a.fc == 2 || a.fc == 6 || onStack(a) || (a.fc == 7 && (a.address >> 13 & 7) == 2)) continue;
        d.push_back(a);
    }
    return d;
}

struct Outcome {
    m68k::Registers r;
    m68k::ControlRegisters c;
    std::vector<uint8_t> memory;
    Dialog dialog, log;
    int visits[256];
};

Outcome outcome() {
    Outcome o;
    o.r = registers();
    cpu->getControlRegisters(o.c);
    o.memory.assign(bus.memory, bus.memory + kUsed);
    o.dialog = completed();
    o.log = bus.log;
    memcpy(o.visits, visits, sizeof visits);
    return o;
}

void printAccess(const Dialog& d, size_t i) {
    if (i >= d.size()) printf("%-28s", "-");
    else
        printf("%s %5lx.%d fc %d %8lx", d[i].write ? "write" : "read ", (unsigned long)d[i].address, d[i].size, d[i].fc,
               (unsigned long)d[i].value);
}

// Compares the end with that of the run without a fault. repeats: an access to memory may be there twice (one bus cycle
// of two calls, or the format word of a cpRESTORE that starts again)
void compare(const Outcome& want, const Dialog& dialog, bool repeats) {
    const m68k::Registers r = registers();
    for (int i = 0; i < 8; i++) check("Dn", r.d[i], want.r.d[i]);
    for (int i = 0; i < 7; i++) check("An", r.a[i], want.r.a[i]);
    check("USP", r.usp, want.r.usp);
    check("SSP", r.ssp, want.r.ssp);
    check("SR", r.sr, want.r.sr);
    check("PC", r.pc, want.r.pc);
    m68k::ControlRegisters c;
    cpu->getControlRegisters(c);
    check("VBR", c.vbr, want.c.vbr);
    check("MSP", c.msp, want.c.msp);
    for (uint32_t a = 0; a < kUsed; a++) {
        if (a >= kStack - 0x400 && a < want.r.ssp) continue;
        if (a == handler(kBusError)) a += 6; // another handler
        if (bus.memory[a] == want.memory[a]) continue;
        char what[32];
        snprintf(what, sizeof what, "memory at %lx", (unsigned long)a);
        check(what, bus.memory[a], want.memory[a]);
        break;
    }
    for (int v = 0; v < 256; v++) {
        if (v == kBusError || v == kLineF || v == kAutovector3) continue;
        if (visits[v] != want.visits[v]) {
            char what[40];
            snprintf(what, sizeof what, "exceptions with vector %d", v);
            check(what, (unsigned long)visits[v], (unsigned long)want.visits[v]);
        }
    }
    const Dialog got = completed();
    size_t i = 0, j = 0;
    while (j < got.size() || i < dialog.size()) {
        if (i < dialog.size() && j < got.size() && got[j] == dialog[i]) i++, j++;
        else if (repeats && j && j < got.size() && got[j].fc != 7 && got[j] == got[j - 1]) j++;
        else break;
    }
    if (i < dialog.size() || j < got.size()) {
        if (++failures <= 100) {
            printf("  %s: the accesses differ, from number %d on\n", test, (int)i);
            for (size_t k = 0; k < 3; k++) {
                printf("    want ");
                printAccess(dialog, i + k);
                printf("   got ");
                printAccess(got, j + k);
                printf("\n");
            }
        }
        return;
    }
    check("script used up", bus.finished(), true);
}

// ---- The frame ----

// Whether the access is a whole bus cycle and the only one of its part of the operand: address and SIZE are known then.
// Else (3 bytes at the operand register, which are two calls; misaligned operands) only the place is near
bool exact(const Dialog& log, size_t n) {
    const Access& a = log[n];
    if (a.fc == 7) {
        const uint32_t reg = a.address & 0x1f;
        return reg != 0x12 && !(reg == kOperand && n + 1 < log.size() && (log[n + 1].address & 0x2001f) == 0x20012);
    }
    if (a.address % (uint32_t)a.size) return false;
    for (size_t k : {n - 1, n + 1}) // a neighbour smaller than a long word can be a part of the same operand
        if (k < log.size() && log[k].fc == a.fc && log[k].write == a.write && (log[k].size != 4 || a.size != 4))
            return false;
    return true;
}

bool checkFrame(const Access& f, bool isExact) {
    const uint32_t sp = registers().ssp, format = bus.peek(sp + 6, 2);
    if (!expect("the frame is neither $A nor $B", format >> 12 == 0xa || format >> 12 == 0xb)) return false;
    check("vector offset", format & 0xfff, kBusError * 4);
    const uint32_t ssw = bus.peek(sp + kSsw, 2), size = bus.peek(sp + kSsw, 2) >> 4 & 3;
    if (!f.write) check("format of a read", format >> 12, 0xb);
    check("DF, RW and function code", ssw & (kDf | kRw | 7), (unsigned long)(kDf | (f.write ? 0 : kRw) | f.fc));
    const uint32_t address = bus.peek(sp + kFault, 4);
    if (!isExact) return expect("data fault address", address - (f.address & ~3u) < 8);
    check("SIZE", size, (unsigned long)(f.size & 3));
    check("data fault address", address, f.address);
    if (f.write) {
        const uint32_t mask = f.size == 4 ? 0xffffffff : (1u << 8 * f.size) - 1;
        check("data output buffer", bus.peek(sp + kDob, 4) & mask, f.value & mask);
    }
    return true;
}

// The handler does the cycle. For a register of the coprocessor it reads, or writes, that itself: once
void complete(const Access& f) {
    const uint32_t sp = registers().ssp;
    if (f.fc == 7) {
        if (!f.write) {
            std::deque<uint32_t>& script = bus.reads[f.address & 0x1f];
            if (!expect("the script is at its end", !script.empty())) return;
            bus.poke(sp + kDib, 4, script.front());
            script.pop_front();
        }
    } else if (f.write) {
        bus.poke(f.address, f.size, bus.peek(sp + kDob, 4));
    } else {
        bus.poke(sp + kDib, 4, bus.peek(f.address, f.size));
    }
    bus.poke(sp + kSsw, 2, bus.peek(sp + kSsw, 2) & ~(uint32_t)kDf);
}

// ---- The sweep ----

enum Mode { kRerun, kByCall, kSoftware, kOtherCpu, kOtherCoprocessor, kAgain, kNext, kNextButOne, kFifth, kModes };
const char* const kModeNames[] = {"", ", by busError()", ", completed by the handler", ", RTE in another Cpu",
                                  ", another coprocessor in the handler", ", fails again", ", the next one too",
                                  ", the next but one too", ", the fifth after it too"};
long runs = 0, faults = 0;

void toOtherCpu() {
    const m68k::Registers r = registers();
    m68k::ControlRegisters c;
    cpu->getControlRegisters(c);
    cpu = &second;
    bus.cpu = cpu;
    check("setControlRegisters()", cpu->setControlRegisters(c), true);
    cpu->setRegisters(r);
}

void failOne(const Case& c, const Outcome& clean, size_t n, size_t firstAccess, int mode) {
    const Access& f = clean.log[n];
    NAME("%s, access %d%s", c.name, (int)n, kModeNames[mode]);
    const bool stacking = onStack(f) && f.address >= 0x400 ? f.address < clean.r.ssp : onStack(f);
    const uint32_t reg = f.address & 0x1f;
    const bool initial = n == firstAccess;
    // The first access of an instruction that starts again
    const bool selects = f.write ? reg == kCommand || reg == kCondition || reg == kRestore : reg == kSave;
    const bool again = !initial && f.fc == 7 && selects;
    const bool isExact = !stacking && exact(clean.log, n);
    if (mode == kSoftware && (stacking || initial || again || !isExact)) return;
    if (mode == kByCall && f.fc != 7) return;
    start(c);
    bus.failNumber = (long)n;
    bus.failByCall = mode == kByCall;
    runs++;
    Stop stop = go(c.end);
    if (initial || (again && stop == kNoCoprocessor)) {
        // No coprocessor: line F, frame $0, and the RTE starts the instruction again
        if (!check(kStops[stop], stop, kNoCoprocessor)) return;
        const uint32_t sp = registers().ssp;
        check("format and vector offset", bus.peek(sp + 6, 2), kLineF * 4);
        check("stacked PC", bus.peek(sp + 2, 4), kCode);
        if (mode == kSoftware || mode == kOtherCoprocessor) return;
        if (mode == kOtherCpu) toOtherCpu();
    } else {
        if (!check(kStops[stop], stop, kFaulted)) return;
        faults++;
        if (!stacking && onStack(f)) {
            if (!checkFrame(f, false)) return;
        } else if (!checkFrame(f, isExact)) {
            return;
        }
        if (f.fc == 7 && !again) {
            bool more = false;
            for (size_t i = n + 1; i < bus.log.size(); i++) more = more || bus.log[i].fc == 7;
            expect("an access to the coprocessor after the one that failed", !more);
        }
        if (mode == kSoftware) complete(f);
        if (mode == kOtherCpu) toOtherCpu();
        if (mode == kOtherCoprocessor) {
            bus.poke(handler(kBusError), 4, 0xf4001234); // cpGEN for coprocessor 2
            bus.poke(handler(kBusError) + 4, 2, kRte);
            bus.reads[kResponse].push_front(kDone);
            m68k::Registers r = registers();
            r.prefetch[0] = 0xf400;
            r.prefetch[1] = 0x1234;
            cpu->setRegisters(r);
        }
    }
    const uint32_t sp = registers().ssp;
    if (mode >= kAgain) {
        bus.ignoredFrom = sp;
        bus.countdown = mode == kAgain ? 0 : mode == kNext ? 1 : mode == kNextButOne ? 2 : 5;
    }
    cpu->step();
    stop = go(c.end);
    if (mode >= kAgain && (stop == kFaulted || stop == kNoCoprocessor)) {
        if (mode == kAgain && stop == kFaulted && !initial && !again && !stacking) {
            check("SSP of the second frame", registers().ssp, sp);
            if (!checkFrame(f, isExact)) return;
        }
        cpu->step();
        stop = go(c.end);
    }
    if (!check(kStops[stop], stop, kEnd)) return;
    if (mode == kOtherCoprocessor && !initial)
        expect("no access to the other coprocessor", bus.reads[kResponse].empty());
    Dialog want = clean.dialog;
    if (mode == kSoftware && !onStack(f)) { // the dialog has no accesses to the stack
        size_t k = 0;
        for (size_t i = 0; i < n; i++) k += !onStack(clean.log[i]);
        want.erase(want.begin() + (long)k);
    }
    const bool parts = f.fc != 7 && !isExact;
    compare(clean, want, initial || again || parts || mode > kAgain);
}

void testFaults() {
    for (const Case& c : cases()) {
        NAME("%s", c.name);
        start(c);
        if (!check("the run without a fault", go(c.end), kEnd)) continue;
        const Outcome clean = outcome();
        check("script used up", bus.finished(), true);
        size_t firstAccess = 0;
        while (clean.log[firstAccess].fc != 7) firstAccess++;
        for (int mode = kRerun; mode < kModes; mode++)
            for (size_t n = 0; n < clean.log.size(); n++) failOne(c, clean, n, firstAccess, mode);
    }
    NAME("faults");
    expect("no bus errors", faults > 0);
}

// The control: an interrupt, level 3, after each access
void testInterrupts() {
    int middle = 0;
    for (const Case& c : cases()) {
        NAME("%s", c.name);
        start(c);
        if (!check("the run without an interrupt", go(c.end), kEnd)) continue;
        const Outcome clean = outcome();
        for (int other = 0; other < 2; other++)
            for (size_t n = 1; n <= clean.log.size(); n++) {
                NAME("%s, interrupt after access %d%s", c.name, (int)n, other ? ", RTE in another Cpu" : "");
                start(c);
                bus.interruptAfter = (int)n;
                bus.interruptLevel = 3;
                runs++;
                for (int i = 0; other && i < 60 && registers().pc != handler(kAutovector3); i++) {
                    if (registers().pc == c.end) break;
                    visit(registers().pc);
                    cpu->step();
                }
                if (other && registers().pc == handler(kAutovector3)) toOtherCpu();
                const Stop stop = go(c.end);
                middle += visits[kAutovector3];
                cpu->setIPL(0);
                if (!check(kStops[stop], stop, kEnd)) continue;
                compare(clean, clean.dialog, false);
            }
    }
    NAME("interrupts");
    expect("none in the middle of an instruction", middle > 0);
}

// Each fetch of the program fails. The CPU takes the bus error when it needs the word, which may be in the middle of
// the dialog (extension words of the effective address, the instruction stream), or never
void testFetches() {
    int taken = 0, inDialog = 0;
    for (const Case& c : cases()) {
        NAME("%s", c.name);
        start(c);
        if (go(c.end) != kEnd) continue;
        const Outcome clean = outcome();
        start(c, true);
        if (!check("the run without a fault", go(c.end), kEnd)) continue;
        const Dialog log = bus.log;
        for (int other = 0; other < 2; other++)
            for (size_t n = 0; n < log.size(); n++) {
                if (log[n].fc != 2 && log[n].fc != 6) continue;
                NAME("%s, fetch at %lx (access %d) fails%s", c.name, (unsigned long)log[n].address, (int)n,
                     other ? ", RTE in another Cpu" : "");
                start(c, true);
                bus.failNumber = (long)n;
                runs++;
                Stop stop = go(c.end);
                if (stop == kFaulted) {
                    taken++;
                    for (size_t i = 0; i < bus.log.size(); i++) {
                        if (bus.log[i].fc != 7) continue;
                        inDialog++;
                        break;
                    }
                    const uint32_t sp = registers().ssp, format = bus.peek(sp + 6, 2);
                    if (!expect("the frame is neither $A nor $B", format >> 13 == 5)) continue;
                    check("vector offset", format & 0xfff, kBusError * 4);
                    if (other) toOtherCpu();
                    cpu->step();
                    stop = go(c.end);
                }
                if (check(kStops[stop], stop, kEnd)) compare(clean, clean.dialog, false);
            }
    }
    NAME("fetches");
    expect("no bus errors", taken > 0);
    expect("none in the middle of a dialog", inDialog > 0);
}

// A handler that changes the operand and a register (issue #40): the coprocessor gets the new bytes of what was not
// read yet, and only those; the program sees the new value of the register
void testChanges() {
    int changes = 0;
    for (const Case& c : cases()) {
        if (c.script != operandIn<12> && c.script != registersIn) continue;
        start(c);
        NAME("%s", c.name);
        if (!check("the run without a fault", go(c.end), kEnd)) continue;
        const Dialog log = bus.log;
        size_t n = 0;
        while (log[n].fc != 7) n++;
        while (++n < log.size()) {
            NAME("%s, access %d, data changed in the handler", c.name, (int)n);
            // The lowest address that is still to be read
            uint32_t from = 0;
            for (size_t i = n; i < log.size(); i++)
                if (log[i].fc != 7 && (!from || log[i].address < from)) from = log[i].address;
            const uint32_t kFrom = kData - 0x40, kTo = kData + 0x80;
            // As if the later bytes had been so from the start
            start(c);
            for (uint32_t a = kFrom; a < kTo; a++)
                if (from && a >= from) bus.memory[a] ^= 0x5a;
            if (!check("the run without a fault", go(c.end), kEnd)) continue;
            Outcome want = outcome();
            for (uint32_t a = kFrom; a < kTo; a++)
                if (!from || a < from) want.memory[a] ^= 0x5a;
            want.r.d[7] ^= 0x5a5a5a5a;

            start(c);
            bus.failNumber = (long)n;
            runs++;
            Stop stop = go(c.end);
            if (!check(kStops[stop], stop, kFaulted)) continue;
            for (uint32_t a = kFrom; a < kTo; a++) bus.memory[a] ^= 0x5a;
            m68k::Registers r = registers();
            r.d[7] ^= 0x5a5a5a5a;
            cpu->setRegisters(r);
            cpu->step();
            stop = go(c.end);
            if (!check(kStops[stop], stop, kEnd)) continue;
            compare(want, want.dialog, false);
            changes += from != 0;
        }
    }
    NAME("changes");
    expect("no operand changed", changes > 0);
}

// ---- Damaged frames ----

// Brings the CPU into the handler of a bus error at access n
bool inHandler(const Case& c, long n) {
    start(c);
    bus.failNumber = n;
    const Stop stop = go(c.end);
    if (!check(kStops[stop], stop, kFaulted)) return false;
    return expect("the frame is not $B", bus.peek(registers().ssp + 6, 2) >> 12 == 0xb);
}

void testDamaged() {
    const Case* const kinds[] = {&cases()[4], &cases()[19], &cases()[22]}; // 12 bytes in, registers in, registers out
    for (const Case* c : kinds) {
        for (long n = 4; n < 12; n += 3) {
            // Another version, or the opcode of the step (+$54) not that of the instruction: a format error, without an
            // access to the coprocessor. Repaired, the frame is good
            NAME("%s", c->name);
            start(*c);
            if (go(c->end) != kEnd) return;
            const Outcome clean = outcome();
            if ((size_t)n >= clean.log.size()) break; // no such access in this case
            for (uint32_t field : {kVersion, 0x54u}) {
                NAME("%s, access %ld, another %s", c->name, n, field == kVersion ? "version" : "opcode");
                if (!inHandler(*c, n)) return;
                const uint32_t sp = registers().ssp, good = bus.peek(sp + field, 2);
                bus.poke(sp + field, 2, good ^ 0x8000);
                const size_t before = bus.log.size();
                cpu->step();
                check("PC", registers().pc, handler(kFormatError));
                check("SSP", registers().ssp, sp - 8);
                for (size_t i = before; i < bus.log.size(); i++)
                    expect("an access to the coprocessor", bus.log[i].fc != 7);
                bus.poke(sp + field, 2, good);
                cpu->step(); // back to the RTE
                cpu->step();
                const Stop stop = go(c->end);
                if (check(kStops[stop], stop, kEnd)) compare(clean, clean.dialog, true);
            }

            // Any other damage: what happens is not defined, but the CPU does not hang in one step
            for (uint32_t o = 8; o < kLong; o += 2)
                for (uint32_t bits : {0xffffu, 0x0001u, 0x8000u, 0x00ffu, 0xff00u}) {
                    NAME("%s, access %ld, word %lx of the frame changed by %lx", c->name, n, (unsigned long)o,
                         (unsigned long)bits);
                    if (!inHandler(*c, n)) return;
                    const uint32_t at = registers().ssp + o;
                    bus.poke(at, 2, bus.peek(at, 2) ^ bits);
                    runs++;
                    const size_t accesses = bus.log.size();
                    cpu->step();
                    expect("too many accesses in one step", bus.log.size() - accesses < 1000);
                    for (int i = 0; i < 20 && !cpu->halted() && bus.log.size() < 4000; i++) cpu->step();
                }
        }
    }
}

} // namespace

// Argument "68030": on the MC68030, which has the same interface (UM30 section 10)
int main(int argc, char** argv) {
    const bool m68030 = argc > 1 && strcmp(argv[1], "68030") == 0;
    const m68k::Model model = m68030 ? m68k::Model::M68030 : m68k::Model::M68020;
    if (!first.setModel(model) || !second.setModel(model)) {
        printf("no %s\n", m68030 ? "68030" : "68020");
        return 1;
    }
    makeImage();
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {{"control: interrupts", testInterrupts},
                  {"bus errors", testFaults},
                  {"bus errors on fetches", testFetches},
                  {"data changed in the handler", testChanges},
                  {"damaged frames", testDamaged}};
    int total = 0;
    for (const auto& t : kTests) {
        failures = 0;
        t.run();
        printf("%-28s %d failures\n", t.name, failures);
        total += failures;
    }
    printf("%ld runs, %ld bus errors\n", runs, faults);
    printf(total ? "%d failures\n" : "OK\n", total);
    return total ? 1 : 0;
}
