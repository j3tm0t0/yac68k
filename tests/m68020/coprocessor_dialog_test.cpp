// Tests of the MC68020's coprocessor dialogs (M10.12): what the CPU does for each response primitive, the conditional
// instructions, cpSAVE and cpRESTORE, exceptions with the frames $0, $2 and $9, RTE, trace and interrupts. The
// coprocessor is a script (coprocessor_bus.h), so nothing here depends on an FPU.
//
// The expected values come from the MC68020/MC68EC020 User's Manual (UM), section 7. "Choice" marks what the manual
// leaves open and the design of this library decides (issue #89, "M11.9 design").
//
// Compared: all accesses to the coprocessor, in their order; the registers; the operands and frames in memory. Not
// compared, as the manual does not fix them: the order of the accesses to memory among those to the coprocessor, how a
// frame is written, and clocks.
#include <stdio.h>
#include <string.h>

#include "coprocessor_bus.h"

using namespace coprocessor;

namespace {

int failures = 0;
char test[96]; // the name of the running test

bool check(const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 100) printf("  %s: %s: got %lx, want %lx\n", test, what, got, want);
    return false;
}
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)

const uint32_t kCode = 0x1000, kData = 0x8000, kStack = 0x20000, kMaster = 0x28000, kUserStack = 0x30000;
const uint32_t kHandlers = 0x6000; // + 16 * vector
const uint16_t kNop = 0x4e71, kRte = 0x4e73;
const uint16_t kWord = 0x1234, kCond = 0x0034; // the command; the condition, which has only bits 5-0 (UM 7.2.2)
const uint16_t kGen = 0xf200, kDone = 0x0802, kFalse = 0x0800, kTrue = 0x0801, kBusy = 0x8900, kExecuting = 0x0900;
const int kLineFVector = 11, kTrapVector = 7, kTrace = 9, kViolation = 13, kFormatError = 14;
const int kAutovector3 = 27;

ScriptedBus bus;
m68k::Cpu cpu(&bus);

typedef std::vector<uint16_t> Words;
typedef std::vector<Access> Dialog;

uint32_t handler(int vector) { return kHandlers + 16 * (uint32_t)vector; }

m68k::Registers registers() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// The words at kCode, then NOPs. Every handler is an RTE. A0-A6 = kData, D0 = 4, the other data registers different
void start(const Words& words, uint16_t sr = 0x2700) {
    bus.clear();
    // Filled once and copied: start() runs thousands of times, and with MSVC the loop is up to 90 times slower on some
    // CPUs
    static uint8_t fill[0x40000];
    static bool filled = false;
    for (uint32_t a = 0; !filled && a < sizeof fill; a++) fill[a] = (uint8_t)(a * 7 + (a >> 8) * 3 + 1);
    filled = true;
    memcpy(bus.memory, fill, sizeof fill);
    for (int v = 0; v < 256; v++) {
        bus.poke(4 * (uint32_t)v, 4, handler(v));
        bus.poke(handler(v), 2, kRte);
        for (uint32_t i = 2; i < 16; i += 2) bus.poke(handler(v) + i, 2, kNop);
    }
    bus.poke(0, 4, kStack);
    bus.poke(4, 4, kCode);
    for (uint32_t a = kCode; a < kCode + 0x400; a += 2) bus.poke(a, 2, kNop);
    for (size_t i = 0; i < words.size(); i++) bus.poke(kCode + 2 * (uint32_t)i, 2, words[i]);
    cpu.setIPL(0);
    cpu.reset();
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.isp = kStack;
    c.msp = kMaster;
    check("setControlRegisters()", cpu.setControlRegisters(c), true);
    m68k::Registers r = registers();
    for (int i = 0; i < 8; i++) r.d[i] = i ? 0x80a1b2c0u + 0x01010101u * (uint32_t)i : 4;
    for (uint32_t& a : r.a) a = kData;
    r.usp = kUserStack;
    r.ssp = sr & 0x1000 ? kMaster : kStack;
    r.sr = sr;
    cpu.setRegisters(r);
    bus.log.clear();
}

// Expected accesses, for the coprocessor with ID 1
Access to(uint32_t reg, int size, uint32_t value) { return Access{0x22000 | reg, size, true, 7, value}; }
Access from(uint32_t reg, int size, uint32_t value) { return Access{0x22000 | reg, size, false, 7, value}; }
Access response(uint32_t value) { return from(kResponse, 2, value); }
Access command() { return to(kCommand, 2, kWord); }
const Access kAbort = {0x22002, 2, true, 7, 1}, kAcknowledge = {0x22002, 2, true, 7, 2};

// all: the script must be used up as well
void checkDialog(const Dialog& want, bool all = true) {
    const Dialog got = bus.dialog();
    bool same = got.size() == want.size();
    for (size_t i = 0; same && i < want.size(); i++) {
        Access a = got[i];
        // The bits of the control register besides XA and AB are undefined (UM 7.3.2)
        if (a.write && a.address == kAbort.address) a.value &= 3;
        same = a == want[i];
    }
    if (!same && ++failures <= 100) {
        printf("  %s: the dialog differs\n", test);
        for (size_t i = 0; i < want.size() || i < got.size(); i++) {
            for (const Dialog* d : {&want, &got}) {
                printf(d == &want ? "    want " : "  got ");
                if (i < d->size()) {
                    const Access& a = (*d)[i];
                    printf("%s $%02lx.%d %8lx", a.write ? "write" : "read ", (unsigned long)a.address & 0x1fff, a.size,
                           (unsigned long)a.value);
                } else {
                    printf("%-20s", "-");
                }
            }
            printf("\n");
        }
    }
    if (same && all) check("script used up", bus.finished(), true);
}

void checkPc(uint32_t want) { check("PC", registers().pc, want); }

// Steps until the instruction is over, with its PC there. A busy response may end a step (choice, see testBusy()): the
// PC is then the address of the instruction. Handlers may run before (in one test with an RTE at + 4). Any other PC on
// the way is wrong, so that an instruction that ends at the wrong place cannot reach the right one through the NOPs.
void runTo(uint32_t pc, int limit = 40) {
    uint32_t at = 0;
    for (int i = 0; i < limit; i++) {
        cpu.step();
        at = registers().pc;
        const bool inHandler = at >= kHandlers && at < kHandlers + 16 * 256 && (at % 16 == 0 || at % 16 == 4);
        if (at == pc || (at != kCode && !inHandler)) break;
    }
    check("PC", at, pc);
}

// An operand register transfer in long words, then the rest (UM 7.3.8 and 7.4.9: "long-word transfers whenever
// possible"). The bytes come from `bytes`. A rest of 3 bytes begins at the most significant byte as well (UM Figure
// 7-21). Choice: it is a word at $10 and a byte at $12, the bus cycles on a 16-bit port, as Bus has no size 3.
void addTransfers(Dialog& d, const std::vector<uint8_t>& bytes, bool toCoprocessor) {
    for (size_t i = 0; i < bytes.size();) {
        const size_t left = bytes.size() - i, n = left >= 4 ? 4 : left >= 2 ? 2 : 1;
        const uint32_t reg = kOperand + (uint32_t)(i & 3);
        uint32_t v = 0;
        for (size_t j = 0; j < n; j++) v = v << 8 | bytes[i++];
        d.push_back(toCoprocessor ? to(reg, (int)n, v) : from(reg, (int)n, v));
        if (!toCoprocessor) bus.reads[reg].push_back(v);
    }
}

std::vector<uint8_t> pattern(int length) {
    std::vector<uint8_t> v;
    for (int i = 0; i < length; i++) v.push_back((uint8_t)(0xc3 + 0x1d * i));
    return v;
}

void answers(std::initializer_list<uint32_t> values) { bus.answer(kResponse, values); }

// ---- Frames ----

const uint32_t kAnyPc = 1; // the stacked PC is not compared

// SP is where the frame begins, which must be the top of the stack
void checkFrame(int format, int vector, uint16_t sr, uint32_t pc, uint32_t top = kStack) {
    const uint32_t size = format == 0 ? 8 : format == 2 ? 12 : 20;
    const uint32_t sp = registers().ssp;
    checkPc(handler(vector));
    check("SP", sp, top - size);
    check("stacked SR", bus.peek(sp, 2), sr);
    if (pc != kAnyPc) check("stacked PC", bus.peek(sp + 2, 4), pc);
    check("format and vector offset", bus.peek(sp + 6, 2), (unsigned long)(format << 12 | vector * 4));
    if (format != 0) check("instruction address", bus.peek(sp + 8, 4), kCode);
}

// Format $9 (UM Figure 7-43). ea: 0 if none was evaluated, the field is then undefined
void checkMidFrame(int vector, uint16_t sr, uint32_t scanPc, uint16_t word, uint32_t ea, uint32_t top = kStack) {
    checkFrame(9, vector, sr, scanPc, top);
    check("operation word", bus.peek(top - 20 + 0x0e, 2), word);
    if (ea) check("effective address", bus.peek(top - 20 + 0x10, 4), ea);
}

// ---- Addressing modes ----

struct Ea {
    const char* name;
    int field; // bits 5-0
    Words extension;
    uint32_t address; // 0: a register or immediate data
    int kind;         // the column of Form::modes
};

// D0 = 4, A0 = kData, and the extension words begin at kCode + 4
const Ea kEas[] = {
    {"D3", 0x03, {}, 0, 0},
    {"A3", 0x0b, {}, 0, 1},
    {"(A0)", 0x10, {}, kData, 2},
    {"(A0)+", 0x18, {}, kData, 3},
    {"-(A0)", 0x20, {}, kData, 4}, // before it is decremented
    {"(d16,A0)", 0x28, {0xfff0}, kData - 0x10, 5},
    {"(d8,A0,D0.W)", 0x30, {0x0010}, kData + 0x14, 6},
    {"(bd.W,A0,D0.W*2)", 0x30, {0x0320, 0x0100}, kData + 0x108, 6},
    {"(xxx).W", 0x38, {0x7ffe}, 0x7ffe, 7},
    {"(xxx).L", 0x39, {0x0000, 0x9002}, 0x9002, 8},
    {"(d16,PC)", 0x3a, {0x0200}, kCode + 0x204, 9},
    {"(d8,PC,D0.W)", 0x3b, {0x0070}, kCode + 0x78, 10},
    {"#<data>", 0x3c, {}, 0, 11},
    {"(A7)+", 0x1f, {}, kStack, 3},
    {"-(A7)", 0x27, {}, kStack, 4},
};

// Categories (UM Table 7-4), in the order of the codes
const char* const kClasses[] = {
    "--1--1111---", // control alterable
    "1-1111111---", // data alterable
    "--1111111---", // memory alterable
    "111111111---", // alterable
    "--1--111111-", // control
    "1-1111111111", // data
    "--1111111111", // memory
    "111111111111", // any
};
const char* const kAlterable = kClasses[3];

int stepOf(const Ea& ea, int length) { return (ea.field & 7) == 7 && length == 1 ? 2 : length; } // A7 stays even

uint32_t addressRegister(const Ea& ea, const m68k::Registers& r) { return (ea.field & 7) == 7 ? r.ssp : r.a[0]; }

// ---- Evaluate effective address and transfer data (UM 7.4.9) ----

void testTransferIn(const Ea& ea, int length, bool again, bool pass) {
    NAME("%d bytes from %s, CA %d, PC %d", length, ea.name, again, pass);
    Words words = {(uint16_t)(kGen | ea.field), kWord};
    words.insert(words.end(), ea.extension.begin(), ea.extension.end());
    std::vector<uint8_t> operand = pattern(length);
    if (ea.kind == 11) { // a byte is the lower half of a word
        if (length == 1) words.push_back((uint16_t)(0xee00 | operand[0]));
        for (int i = 0; i + 1 < length; i += 2) words.push_back((uint16_t)(operand[i] << 8 | operand[i + 1]));
    }
    start(words);
    if (ea.address) {
        const uint32_t a = ea.address - (ea.kind == 4 ? (uint32_t)stepOf(ea, length) : 0);
        for (int i = 0; i < length; i++) operand[i] = bus.memory[a + (uint32_t)i];
        if (ea.address < kCode + 0x400 && ea.address >= kCode) { // NOPs there: use the pattern
            operand = pattern(length);
            for (int i = 0; i < length; i++) bus.memory[a + (uint32_t)i] = operand[i];
        }
    } else if (ea.kind < 2) {
        const uint32_t v = ea.kind ? kData : registers().d[3];
        for (int i = 0; i < length; i++) operand[i] = (uint8_t)(v >> 8 * (length - 1 - i));
    }
    const m68k::Registers before = registers();
    const uint32_t primitive = 0x1700u | (uint32_t)length | (again ? 0x8000 : 0) | (pass ? 0x4000 : 0);
    Dialog want = {command(), response(primitive)};
    answers({primitive});
    if (pass) want.push_back(to(kInstructionAddress, 4, kCode));
    addTransfers(want, operand, true);
    if (again) {
        answers({kDone});
        want.push_back(response(kDone));
    }
    cpu.step();
    checkDialog(want);
    checkPc(kCode + 2 * (uint32_t)words.size());
    const m68k::Registers r = registers();
    const int step = ea.kind == 3 ? stepOf(ea, length) : ea.kind == 4 ? -stepOf(ea, length) : 0;
    check("An", addressRegister(ea, r), addressRegister(ea, before) + (uint32_t)step);
    check("D3", r.d[3], before.d[3]);
    check("SR", r.sr, 0x2700);
}

void testTransferOut(const Ea& ea, int length, bool again, bool pass) {
    NAME("%d bytes to %s, CA %d, PC %d", length, ea.name, again, pass);
    Words words = {(uint16_t)(kGen | ea.field), kWord};
    words.insert(words.end(), ea.extension.begin(), ea.extension.end());
    start(words);
    const m68k::Registers before = registers();
    const std::vector<uint8_t> operand = pattern(length); // the first byte has its sign bit set
    const uint32_t primitive = 0x3700u | (uint32_t)length | (again ? 0x8000 : 0) | (pass ? 0x4000 : 0);
    Dialog want = {command(), response(primitive)};
    answers({primitive});
    if (pass) want.push_back(to(kInstructionAddress, 4, kCode));
    addTransfers(want, operand, false);
    if (again) {
        answers({kDone});
        want.push_back(response(kDone));
    }
    const uint32_t a = ea.address - (ea.kind == 4 ? (uint32_t)stepOf(ea, length) : 0);
    const uint32_t below = bus.peek(a - 4, 4), above = bus.peek(a + (uint32_t)length, 4);
    cpu.step();
    checkDialog(want);
    checkPc(kCode + 2 * (uint32_t)words.size());
    const m68k::Registers r = registers();
    if (ea.kind < 2) {
        uint32_t v = 0;
        for (uint8_t b : operand) v = v << 8 | b;
        const uint32_t mask = length == 4 ? 0xffffffff : (1u << 8 * length) - 1;
        // An gets the operand with its sign extended, Dn keeps the upper bytes
        check("register", ea.kind ? r.a[3] : r.d[3], v | (ea.kind ? ~mask : before.d[3] & ~mask));
        return;
    }
    for (int i = 0; i < length; i++) check("operand in memory", bus.memory[a + (uint32_t)i], operand[(size_t)i]);
    check("memory below", bus.peek(a - 4, 4), below);
    check("memory above", bus.peek(a + (uint32_t)length, 4), above);
    const int step = ea.kind == 3 ? stepOf(ea, length) : ea.kind == 4 ? -stepOf(ea, length) : 0;
    check("An", addressRegister(ea, r), addressRegister(ea, before) + (uint32_t)step);
}

void testTransfers() {
    static const int kLengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 96, 255};
    for (const Ea& ea : kEas) {
        for (int length : kLengths) {
            // See testViolations(). 0 bytes of immediate data: the manual does not say whether 0 is "an even number"
            if (ea.kind < 2 && length != 1 && length != 2 && length != 4) continue;
            if (ea.kind == 11 && length != 1 && (length % 2 || !length)) continue;
            for (int bits = 0; bits < 4; bits++) {
                testTransferIn(ea, length, bits & 1, bits & 2);
                if (ea.kind < 9) testTransferOut(ea, length, bits & 1, bits & 2);
            }
        }
    }
    // Two of them in one instruction: the address is calculated again, with new extension words (UM 7-38)
    NAME("two transfers");
    start({(uint16_t)(kGen | 0x28), kWord, 0x0010, 0x0020});
    answers({0x9504, 0x9504, kDone});
    const uint32_t first = bus.peek(kData + 0x10, 4), second = bus.peek(kData + 0x20, 4);
    cpu.step();
    checkDialog({command(), response(0x9504), to(kOperand, 4, first), response(0x9504), to(kOperand, 4, second),
                 response(kDone)});
    checkPc(kCode + 8);
}

// Every class of modes with every mode: allowed, line F, or a protocol violation (UM 7-37)
void testClasses() {
    for (int field = 0; field < 64; field++) {
        const int column = field < 0x38 ? field >> 3 : 7 + (field & 7);
        for (int c = 0; c < 8; c++) {
            // A mode that does not exist is in no category. For "any" the manual does not say what happens
            if (column >= 12 && c == 7) continue;
            for (int out = 0; out < 2; out++) {
                NAME("class %d, mode %02x, DR %d", c, field, out);
                const uint16_t word = (uint16_t)(kGen | field);
                start({word, kWord, 0x0000, 0x0000});
                bus.answer(kOperand, {0x12345678});
                const uint32_t primitive = 0x9004u | (uint32_t)c << 8 | (out ? 0x2000 : 0);
                answers({primitive, kDone});
                const m68k::Registers before = registers();
                cpu.step();
                const Dialog d = bus.dialog();
                if (column >= 12 || kClasses[c][column] != '1') {
                    checkDialog({command(), response(primitive), kAbort}, false);
                    checkFrame(0, kLineFVector, 0x2700, kCode);
                    check("A0", registers().a[0], before.a[0]);
                } else if (out && kAlterable[column] != '1') {
                    checkDialog({command(), response(primitive)}, false); // the CPU writes nothing (UM 7-55)
                    // scanPC is not compared: the manual does not say whether the address was evaluated before
                    checkMidFrame(kViolation, 0x2700, kAnyPc, word, 0);
                } else {
                    if (!check("accesses", d.size(), 4)) continue;
                    check("operand", d[2].address, 0x22000 | kOperand);
                    check("operand size", (unsigned long)d[2].size, 4);
                    check("operand direction", d[2].write, !out);
                    check("no exception", registers().ssp >= kStack - 4, true);
                }
            }
        }
    }
}

// ---- Protocol violations that the CPU finds (UM Table 7-6), with frame $9 ----

void testViolations() {
    const struct {
        const char* name;
        Words words;
        uint32_t primitive;
        uint32_t scanPc;
    } kCases[] = {
        {"0 bytes from Dn", {kGen, kWord}, 0x9700, kCode + 4},
        {"3 bytes from Dn", {kGen, kWord}, 0x9703, kCode + 4},
        {"8 bytes from Dn", {kGen, kWord}, 0x9708, kCode + 4},
        {"8 bytes to An", {kGen | 0x08, kWord}, 0xb708, kCode + 4},
        {"3 bytes of immediate data", {kGen | 0x3c, kWord, 1, 2}, 0x9703, kCode + 4},
        {"registers of 11 bytes", {kGen | 0x10, kWord}, 0x810b, kCode + 4},
        {"an operand for cpBcc", {0xf280, 0x0010}, 0x9504, kCode + 2},
        {"an operand for cpScc", {0xf250, kCond}, 0x9504, kCode + 4},
        {"registers for cpDBcc", {0xf248, kCond, 0x0010}, 0x810c, kCode + 4},
        {"registers for cpTRAPcc", {0xf27c, kCond}, 0xa10c, kCode + 4},
        {"a CPU register for cpBcc without CA", {0xf280, 0x0010}, 0x0c00, kCode + 2},
        // Primitives that a conditional instruction may not use, or only with CA = 1 (UM 7.4.5 to 7.4.17)
        {"supervisor check for cpBcc without CA", {0xf280, 0x0010}, 0x0400, kCode + 2},
        {"operation word for cpScc without CA", {0xf250, kCond}, 0x0700, kCode + 4},
        {"instruction stream for cpBcc without CA", {0xf280, 0x0010}, 0x0f02, kCode + 2},
        {"evaluate the address for cpScc", {0xf250, kCond}, 0x8a00, kCode + 4},
        {"write to the evaluated address for cpScc", {0xf250, kCond}, 0xa004, kCode + 4},
        {"take address for cpBcc without CA", {0xf280, 0x0010}, 0x0504, kCode + 2},
        {"top of stack for cpScc without CA", {0xf250, kCond}, 0x0e04, kCode + 4},
        {"control register for cpBcc without CA", {0xf280, 0x0010}, 0x0d00, kCode + 2},
        {"CPU registers for cpDBcc without CA", {0xf248, kCond, 0x0010}, 0x0600, kCode + 4},
        {"SR for cpTRAPcc", {0xf27c, kCond}, 0x8200, kCode + 4},
        {"SR and scanPC for cpBcc", {0xf280, 0x0010}, 0x8300, kCode + 2},
        // Lengths that are not allowed
        {"3 bytes of the instruction stream", {kGen, kWord}, 0x8f03, kCode + 4},
        {"0 bytes of top of stack", {kGen, kWord}, 0x8e00, kCode + 4},
        {"3 bytes of top of stack", {kGen, kWord}, 0x8e03, kCode + 4},
        {"8 bytes of top of stack", {kGen, kWord}, 0xae08, kCode + 4},
        // Bits 13-8 that have no meaning (UM 7.6)
        {"$8000", {kGen, kWord}, 0x8000, kCode + 4},
        {"$8b00", {kGen, kWord}, 0x8b00, kCode + 4},
        {"$9800", {kGen, kWord}, 0x9800, kCode + 4},
        {"$9f00", {kGen, kWord}, 0x9f00, kCode + 4},
        {"$a800", {kGen, kWord}, 0xa800, kCode + 4},
        {"$a700", {kGen, kWord}, 0xa700, kCode + 4}, // DR = 1 with a primitive that has DR = 0
        {"$aa00", {kGen, kWord}, 0xaa00, kCode + 4},
        {"$af02", {kGen, kWord}, 0xaf02, kCode + 4},
        {"$b800", {kGen, kWord}, 0xb800, kCode + 4},
        {"$bf00", {kGen, kWord}, 0xbf00, kCode + 4},
    };
    for (const auto& c : kCases) {
        for (int pass = 0; pass < 2; pass++) {
            NAME("violation: %s, PC %d", c.name, pass);
            const uint32_t primitive = c.primitive | (pass ? 0x4000 : 0);
            start(c.words);
            answers({primitive});
            const bool branch = (c.words[0] & 0x180) == 0x080;
            const Access first = branch ? to(kCondition, 2, c.words[0])
                                        : to(c.words[0] & 0x40 ? kCondition : kCommand, 2, c.words[1]);
            Dialog want = {first, response(primitive)};
            if (pass) want.push_back(to(kInstructionAddress, 4, kCode)); // before the exception (UM 7-30)
            cpu.step();
            checkDialog(want);
            checkMidFrame(kViolation, 0x2700, c.scanPc, c.words[0], 0);
        }
    }
}

// ---- Transfer single main processor register (UM 7.4.13) ----

void testSingleRegister() {
    for (int reg = 0; reg < 16; reg++) {
        for (int out = 0; out < 2; out++) {
            for (int conditional = 0; conditional < 2; conditional++) {
                NAME("register %d, DR %d, conditional %d", reg, out, conditional);
                start({(uint16_t)(conditional ? 0xf280 : kGen), conditional ? (uint16_t)0x0040 : kWord});
                m68k::Registers r = registers();
                for (int i = 0; i < 7; i++) r.a[i] = kData + 0x100 * (uint32_t)i;
                cpu.setRegisters(r);
                bus.log.clear();
                const uint32_t primitive = 0x8c00u | (uint32_t)reg | (out ? 0x2000 : 0);
                const uint32_t end = conditional ? kFalse : kDone;
                answers({primitive, end});
                const uint32_t old = reg < 8 ? r.d[reg] : reg < 15 ? r.a[reg - 8] : r.ssp;
                if (out) bus.answer(kOperand, {0x0001fffc});
                cpu.step();
                checkDialog({conditional ? to(kCondition, 2, 0xf280) : command(), response(primitive),
                             out ? from(kOperand, 4, 0x0001fffc) : to(kOperand, 4, old), response(end)});
                r = registers();
                check("register", reg < 8 ? r.d[reg] : reg < 15 ? r.a[reg - 8] : r.ssp, out ? 0x0001fffc : old);
                checkPc(kCode + 4);
            }
        }
    }
}

// ---- Transfer multiple coprocessor registers (UM 7.4.16) ----

int ones(uint32_t mask) {
    int n = 0;
    for (; mask; mask &= mask - 1) n++;
    return n;
}

void testRegisters() {
    static const uint16_t kMasks[] = {0x0000, 0x0100, 0x8100, 0xff00, 0xffff, 0x0a05};
    static const int kLengths[] = {12, 4, 6};
    for (const Ea& ea : kEas) {
        for (int out = 0; out < 2; out++) {
            // Control and (An)+ to the coprocessor, control alterable and -(An) from it
            const bool valid = (out ? "--1-11111---" : "--11-111111-")[ea.kind] == '1';
            for (uint16_t mask : kMasks) {
                for (int length : kLengths) {
                    NAME("registers of %d bytes, mask %04x, %s, DR %d", length, mask, ea.name, out);
                    Words words = {(uint16_t)(kGen | ea.field), kWord};
                    words.insert(words.end(), ea.extension.begin(), ea.extension.end());
                    start(words);
                    const m68k::Registers before = registers();
                    const uint32_t primitive = 0x8100u | (uint32_t)length | (out ? 0x2000 : 0);
                    answers({primitive});
                    Dialog want = {command(), response(primitive)};
                    if (!valid) {
                        want.push_back(kAbort);
                        cpu.step();
                        checkDialog(want);
                        checkFrame(0, kLineFVector, 0x2700, kCode);
                        continue;
                    }
                    const int count = ones(mask);
                    bus.answer(kSelect, {mask});
                    answers({kDone});
                    want.push_back(from(kSelect, 2, mask));
                    std::vector<uint8_t> all = pattern(count * length);
                    for (int i = 0; i < count; i++) {
                        std::vector<uint8_t> one(all.begin() + i * length, all.begin() + (i + 1) * length);
                        const uint32_t a = ea.address + (uint32_t)(i * length);
                        for (int j = 0; !out && j < length; j++) bus.memory[a + (uint32_t)j] = one[(size_t)j];
                        addTransfers(want, one, !out);
                    }
                    want.push_back(response(kDone));
                    // The program is in the way of a long list for the PC-relative modes, which have no more than 192
                    // bytes from kCode + $78: nothing runs there
                    cpu.step();
                    checkDialog(want);
                    checkPc(kCode + 2 * (uint32_t)words.size());
                    const int total = count * length;
                    check("An", addressRegister(ea, registers()),
                          addressRegister(ea, before) + (uint32_t)(ea.kind == 3 ? total : ea.kind == 4 ? -total : 0));
                    for (int i = 0; out && i < count; i++) {
                        // -(An): the first operand is at the highest address, its bytes go up (UM Figure 7-38)
                        const uint32_t a = ea.address + (uint32_t)(ea.kind == 4 ? -(i + 1) * length : i * length);
                        for (int j = 0; j < length; j++) {
                            check("register in memory", bus.memory[a + (uint32_t)j], all[(size_t)(i * length + j)]);
                        }
                    }
                }
            }
        }
    }
}

// ---- Conditional instructions (UM 7.2.2) ----

void testConditional() {
    // before: responses that come before the result
    for (int before = 0; before < 2; before++) {
        for (int result = 0; result < 2; result++) {
            const uint32_t end = result ? kTrue : kFalse;
            // The selector goes to the condition register, the PC bit asks for the address of the instruction
            const auto dialog = [&](uint32_t selector) {
                Dialog d = {to(kCondition, 2, selector)};
                if (before) {
                    answers({0xc900, kBusy});
                    d.push_back(response(0xc900));
                    d.push_back(to(kInstructionAddress, 4, kCode));
                    d.push_back(response(kBusy));
                }
                answers({end});
                d.push_back(response(end));
                return d;
            };
            // cpBcc: the displacement counts from its own address
            for (int isLong = 0; isLong < 2; isLong++) {
                for (int back = 0; back < 2; back++) {
                    NAME("cpBcc.%c, result %d, before %d", isLong ? 'L' : 'W', result, before);
                    const uint16_t word = (uint16_t)(isLong ? 0xf2d5 : 0xf295);
                    const uint16_t offset = back ? 0xff00 : 0x0100;
                    start(isLong ? Words{word, (uint16_t)(back ? 0xffff : 0), offset} : Words{word, offset});
                    const Dialog want = dialog(word);
                    const uint32_t next = kCode + (isLong ? 6 : 4), target = kCode + 2 + (back ? -0x100 : 0x100);
                    runTo(result ? target : next);
                    checkDialog(want);
                }
            }
            // cpDBcc
            for (uint32_t counter : {0x00010000u, 0x00010001u, 0xffff8000u}) {
                NAME("cpDBcc, counter %lx, result %d, before %d", (unsigned long)counter, result, before);
                start({0xf24b, kCond, 0xff00});
                m68k::Registers r = registers();
                r.d[3] = counter;
                cpu.setRegisters(r);
                bus.log.clear();
                const Dialog want = dialog(kCond);
                const bool loop = !result && (counter & 0xffff) != 0;
                runTo(loop ? kCode + 4 - 0x100 : kCode + 6);
                checkDialog(want);
                check("counter", registers().d[3],
                      result ? counter : (counter & 0xffff0000) | ((counter - 1) & 0xffff));
            }
            // cpTRAPcc, without and with operand words
            for (int words = 0; words < 3; words++) {
                NAME("cpTRAPcc with %d words, result %d, before %d", words, result, before);
                start({(uint16_t)(words ? 0xf279 + words : 0xf27c), kCond});
                const Dialog want = dialog(kCond);
                const uint32_t next = kCode + 4 + 2 * (uint32_t)words;
                runTo(result ? handler(kTrapVector) : next);
                checkDialog(want);
                if (result) checkFrame(2, kTrapVector, 0x2700, next);
            }
            // cpScc
            for (const Ea& ea : kEas) {
                if (ea.kind == 1 || ea.kind > 8) continue;
                NAME("cpScc %s, result %d, before %d", ea.name, result, before);
                Words words = {(uint16_t)(0xf240 | ea.field), kCond};
                words.insert(words.end(), ea.extension.begin(), ea.extension.end());
                start(words);
                const m68k::Registers old = registers();
                const Dialog want = dialog(kCond);
                runTo(kCode + 2 * (uint32_t)words.size());
                checkDialog(want);
                const uint8_t flag = result ? 0xff : 0;
                const m68k::Registers r = registers();
                const uint32_t step = (uint32_t)stepOf(ea, 1);
                if (ea.kind == 0) {
                    check("D3", r.d[3], (old.d[3] & 0xffffff00) | flag);
                } else {
                    check("flag", bus.memory[ea.address - (ea.kind == 4 ? step : 0)], flag);
                    check("An", addressRegister(ea, r),
                          addressRegister(ea, old) + (ea.kind == 3 ? step : ea.kind == 4 ? 0 - step : 0));
                }
            }
        }
    }
}

// ---- Exceptions that the coprocessor asks for (UM 7.4.18 to 7.4.20), and RTE ----

struct Instruction {
    const char* name;
    Words words;
    Register reg;
    uint16_t selector;
    uint32_t scanPc;
    uint32_t end, next; // the response that ends it, and where it goes on
};

const Instruction kInstructions[] = {
    {"cpGEN", {kGen | 0x18, kWord}, kCommand, kWord, kCode + 4, kDone, kCode + 4},
    {"cpBcc.W", {0xf295, 0x0100}, kCondition, 0xf295, kCode + 2, kTrue, kCode + 0x102},
    {"cpBcc.L", {0xf2d5, 0x0000, 0x0100}, kCondition, 0xf2d5, kCode + 2, kTrue, kCode + 0x102},
    {"cpScc (A0)+", {0xf258, kCond}, kCondition, kCond, kCode + 4, kTrue, kCode + 4},
    {"cpDBcc", {0xf24b, kCond, 0x0100}, kCondition, kCond, kCode + 4, kFalse, kCode + 0x104},
    {"cpTRAPcc.W", {0xf27a, kCond, 0}, kCondition, kCond, kCode + 4, kFalse, kCode + 6},
};

void testExceptions() {
    for (const Instruction& in : kInstructions) {
        for (int kind = 0; kind < 3; kind++) { // before, in the middle of and after the instruction
            for (int pass = 0; pass < 2; pass++) {
                for (int vector : {48, 52, 64, 255}) {
                    NAME("%s, exception %d, vector %d, PC %d", in.name, kind, vector, pass);
                    start(in.words);
                    const m68k::Registers before = registers();
                    const uint32_t primitive = 0x1c00u | (uint32_t)kind << 8 | (uint32_t)vector | (pass ? 0x4000 : 0);
                    answers({primitive});
                    Dialog want = {to(in.reg, 2, in.selector), response(primitive)};
                    if (pass) want.push_back(to(kInstructionAddress, 4, kCode));
                    want.push_back(kAcknowledge);
                    cpu.step();
                    checkDialog(want);
                    if (kind == 0) checkFrame(0, vector, 0x2700, kCode);
                    if (kind == 1) checkMidFrame(vector, 0x2700, in.scanPc, in.words[0], 0);
                    if (kind == 2) checkFrame(2, vector, 0x2700, in.scanPc);
                    check("A0", registers().a[0], before.a[0]); // cpScc: the address comes after the condition
                    check("D3", registers().d[3], before.d[3]);
                    if (kind == 2) {
                        cpu.step(); // goes on at scanPC, with whatever is there
                        checkPc(in.scanPc);
                        checkDialog(want);
                        continue;
                    }
                    // RTE: begins again after $0, reads the response again after $9
                    answers({in.end});
                    if (kind == 0) want.push_back(to(in.reg, 2, in.selector));
                    want.push_back(response(in.end));
                    runTo(in.next);
                    checkDialog(want);
                    check("SP", registers().ssp, kStack);
                }
            }
        }
    }

    // In the middle, after the effective address: scanPC is after the extension words, and the address is in the frame
    NAME("exception after a store");
    start({kGen | 0x28, kWord, 0x0040});
    answers({0xb504, 0x1d34, kDone});
    bus.answer(kOperand, {0x11223344});
    Dialog want = {command(), response(0xb504), from(kOperand, 4, 0x11223344), response(0x1d34), kAcknowledge};
    cpu.step();
    check("operand", bus.peek(kData + 0x40, 4), 0x11223344);
    checkMidFrame(0x34, 0x2700, kCode + 6, kGen | 0x28, kData + 0x40);
    runTo(kCode + 6);
    want.push_back(response(kDone));
    checkDialog(want);

    // The program runs in user mode, the frame is on the supervisor stack. The CPU keeps nothing outside of the frame:
    // another cpBcc in the handler does not disturb the first one
    NAME("a coprocessor instruction in the handler");
    start({0xf295, 0x0100}, 0x0015);
    bus.poke(handler(0x34), 2, 0xf28e); // cpBcc.W, not taken
    bus.poke(handler(0x34) + 2, 2, 0x0004);
    bus.poke(handler(0x34) + 4, 2, kRte);
    answers({0x1d34, kFalse, kTrue});
    cpu.step();
    checkMidFrame(0x34, 0x0015, kCode + 2, 0xf295, 0);
    runTo(kCode + 0x102);
    checkDialog({to(kCondition, 2, 0xf295), response(0x1d34), kAcknowledge, to(kCondition, 2, 0xf28e),
                 response(kFalse), response(kTrue)});
    check("SR", registers().sr, 0x0015);

    // Another coprocessor: the ID comes from the operation word in the frame
    NAME("ID 5 in the frame");
    start({0xfa95, 0x0100});
    bus.present = 0x22;
    answers({0x1d34, kTrue});
    cpu.step();
    runTo(kCode + 0x102);
    const Dialog d = bus.dialog();
    for (const Access& a : d) check("address", a.address & 0xfffe000, 0x2a000);
    check("accesses", d.size(), 4);
    bus.present = 0x02;

    // The words of the frame decide, also if the handler has changed them
    NAME("a changed scanPC");
    start({0xf295, 0x0100});
    answers({0x1d34, kTrue});
    cpu.step();
    bus.poke(kCode + 0x20, 2, 0x0200); // the displacement
    bus.poke(kStack - 18, 4, kCode + 0x20);
    runTo(kCode + 0x220);

    // Choice (README, "MC68020"): a change of flow empties the cache holding register, so the instruction goes on
    // with the words in memory, not with a long word that was fetched before
    NAME("the holding register and RTE");
    start({0xf295, 0x0100});
    answers({0x1d34, kTrue});
    cpu.step();
    m68k::CpuState state;
    cpu.saveState(state);
    state.holdValid = true;
    state.holdAddr = kCode | 1; // supervisor program space
    state.holdData = 0xf2950200; // another displacement
    check("loadState()", cpu.loadState(state), true);
    runTo(kCode + 0x102);

    // Choice: a format $9 frame of no cpGEN or conditional instruction is a format error, without an access
    for (uint16_t word : {0x4e71, 0xf310, 0xf350, 0xf380, 0xf27d, 0xf3fa}) {
        NAME("frame $9 with $%04x", word);
        start({kGen, kWord});
        answers({0x1d34});
        cpu.step();
        bus.poke(kStack - 6, 2, word);
        cpu.step();
        checkPc(handler(kFormatError));
        check("SP", registers().ssp, kStack - 28); // the frame at fault stays (UM 6.1.12)
        check("format and vector offset", bus.peek(kStack - 22, 2), kFormatError * 4);
        check("stacked PC", bus.peek(kStack - 26, 4), handler(0x34));
        checkDialog({command(), response(0x1d34), kAcknowledge});
    }
}

// A protocol violation that the CPU found: RTE reads the response again, so the handler can do the service (UM 7-55)
void testViolationReturn() {
    NAME("return from a protocol violation");
    start({kGen, kWord});
    answers({0x8000, 0x8c03, kDone});
    cpu.step();
    checkFrame(9, kViolation, 0x2700, kCode + 4);
    const uint32_t d3 = registers().d[3];
    runTo(kCode + 4);
    checkDialog({command(), response(0x8000), response(0x8c03), to(kOperand, 4, d3), response(kDone)});
}

// ---- cpSAVE and cpRESTORE (UM 7.2.3) ----

// $00FF: UM Table 7-2 gives the empty/reset format no length ("$xx"), so the low byte is stored and passed on as it is
// (choice), and moves nothing.
void testSave() {
    for (const Ea& ea : kEas) {
        if ("--1-11111---"[ea.kind] != '1') continue;
        for (uint16_t format : {0x0000, 0x00ff, 0x1f18, 0x1fd4, 0xff04, 0x3000}) {
            NAME("cpSAVE %s, format %04x", ea.name, format);
            Words words = {(uint16_t)(0xf300 | ea.field)};
            words.insert(words.end(), ea.extension.begin(), ea.extension.end());
            start(words);
            const m68k::Registers before = registers();
            const uint32_t length = format >> 8 ? format & 0xff : 0;
            const uint32_t a = ea.address - (ea.kind == 4 ? length + 4 : 0);
            bus.answer(kSave, {0x0100, 0x0100, format}); // not ready at first
            Dialog want = {from(kSave, 2, 0x0100), from(kSave, 2, 0x0100), from(kSave, 2, format)};
            for (uint32_t i = 0; i < length; i += 4) {
                bus.answer(kOperand, {0x5a000000 | i});
                want.push_back(from(kOperand, 4, 0x5a000000 | i));
            }
            const uint32_t above = bus.peek(a + length + 4, 4);
            runTo(kCode + 2 * (uint32_t)words.size());
            checkDialog(want);
            check("format word", bus.peek(a, 2), format);
            // The first long word is at the highest address
            for (uint32_t i = 0; i < length; i += 4) check("frame", bus.peek(a + length - i, 4), 0x5a000000 | i);
            check("memory above", bus.peek(a + length + 4, 4), above);
            check("An", addressRegister(ea, registers()),
                  addressRegister(ea, before) - (ea.kind == 4 ? length + 4 : 0));
        }
    }
    // $02 is invalid, and so is a length that is no multiple of 4. $03 to $0F are reserved (UM Table 7-2)
    for (uint16_t format : {0x0200, 0x0218, 0x0304, 0x0f18, 0x1f17, 0x1f1a}) {
        NAME("cpSAVE, invalid format %04x", format);
        start({0xf320});
        bus.answer(kSave, {format});
        const uint32_t old = bus.peek(kData - 4, 4);
        cpu.step();
        checkDialog({from(kSave, 2, format), kAbort});
        checkFrame(0, kFormatError, 0x2700, kCode);
        check("A0", registers().a[0], kData);
        check("memory", bus.peek(kData - 4, 4), old);
    }
}

void testRestore() {
    for (const Ea& ea : kEas) {
        if ("--11-111111-"[ea.kind] != '1') continue;
        for (uint16_t format : {0x0000, 0x00ff, 0x1f18, 0x1fd4}) {
            NAME("cpRESTORE %s, format %04x", ea.name, format);
            Words words = {(uint16_t)(0xf340 | ea.field)};
            words.insert(words.end(), ea.extension.begin(), ea.extension.end());
            start(words);
            // The extension words come right after the operation word here
            const uint32_t a = ea.address - (ea.kind == 9 || ea.kind == 10 ? 2 : 0);
            const m68k::Registers before = registers();
            const uint32_t length = format >> 8 ? format & 0xff : 0;
            bus.poke(a, 2, format);
            bus.answer(kRestore, {0x0100, format}); // not ready: read again (UM 7-20)
            Dialog want = {to(kRestore, 2, format), from(kRestore, 2, 0x0100), from(kRestore, 2, format)};
            for (uint32_t i = 0; i < length; i += 4) want.push_back(to(kOperand, 4, bus.peek(a + 4 + i, 4)));
            runTo(kCode + 2 * (uint32_t)words.size());
            checkDialog(want);
            check("An", addressRegister(ea, registers()),
                  addressRegister(ea, before) + (ea.kind == 3 ? length + 4 : 0));
        }
    }
    const struct {
        uint16_t memory, answer;
    } kInvalid[] = {{0x1f18, 0x0200}, {0x1f1a, 0x1f1a}, {0x1f17, 0x0200}};
    for (const auto& f : kInvalid) {
        NAME("cpRESTORE, format %04x, answer %04x", f.memory, f.answer);
        start({0xf358});
        bus.poke(kData, 2, f.memory);
        bus.answer(kRestore, {f.answer});
        cpu.step();
        checkDialog({to(kRestore, 2, f.memory), from(kRestore, 2, f.answer), kAbort});
        checkFrame(0, kFormatError, 0x2700, kCode);
        check("A0", registers().a[0], kData);
    }
}

// ---- Trace (UM 7.5.2.5) ----

void testTrace() {
    const uint16_t kT1 = 0xa700, kT0 = 0x6700;
    // Every instruction: the CPU reads on until the coprocessor has finished, also after a primitive without CA
    const struct {
        const char* name;
        std::initializer_list<uint32_t> responses;
        bool operand;
    } kCases[] = {{"at once", {kDone}, false},
                  {"executing", {kExecuting, kExecuting, 0x0800, kDone}, false},
                  {"an operand without CA", {0x1504, kExecuting, kDone}, true}};
    for (const auto& c : kCases) {
        NAME("T1, cpGEN, %s", c.name);
        start({kGen | 0x10, kWord}, kT1);
        const uint32_t operand = bus.peek(kData, 4);
        answers(c.responses);
        Dialog want = {command()};
        for (uint32_t r : c.responses) {
            want.push_back(response(r));
            if (r == 0x1504) want.push_back(to(kOperand, 4, operand));
        }
        runTo(handler(kTrace));
        checkDialog(want);
        checkFrame(2, kTrace, kT1, kCode + 4);

        // On a change of flow only: cpGEN is none, and ends with the first response without CA
        NAME("T0, cpGEN, %s", c.name);
        start({kGen | 0x10, kWord}, kT0);
        const uint32_t first = *c.responses.begin();
        answers({first});
        want = {command(), response(first)};
        if (c.operand) want.push_back(to(kOperand, 4, operand));
        cpu.step();
        checkDialog(want);
        checkPc(kCode + 4);
    }
    for (int t0 = 0; t0 < 2; t0++) {
        const uint16_t sr = t0 ? kT0 : kT1;
        for (const Instruction& in : kInstructions) {
            if (in.reg == kCommand) continue;
            for (int result = 0; result < 2; result++) {
                NAME("T%d, %s, result %d", t0 ? 0 : 1, in.name, result);
                start(in.words, sr);
                const uint32_t end = result ? kTrue : kFalse;
                answers({end});
                const bool trap = in.words[0] == 0xf27a;
                if (trap && result) continue; // M10.7 has the trace of a TRAPcc that is taken
                const bool other = end == in.end && !trap && in.words[0] != 0xf258; // the PC changes
                const uint32_t last = kCode + 2 * (uint32_t)in.words.size();
                cpu.step();
                if (!t0 || other) {
                    checkFrame(2, kTrace, sr, other ? in.next : last);
                } else {
                    checkPc(last);
                }
                checkDialog({to(in.reg, 2, in.selector), response(end)});
            }
        }
        // The same when the instruction waits between two steps: the trace bits are those from its start
        for (const Instruction& in : kInstructions) {
            for (int result = 0; result < 2; result++) {
                const uint32_t end = in.reg == kCommand ? kDone : result ? kTrue : kFalse;
                const bool trap = in.words[0] == 0xf27a;
                if (trap && result) continue;
                NAME("T%d, %s after a wait, result %d", t0 ? 0 : 1, in.name, result);
                start(in.words, sr);
                answers({kBusy, end});
                const bool other = end == in.end && in.reg != kCommand && !trap && in.words[0] != 0xf258;
                const uint32_t last = kCode + 2 * (uint32_t)in.words.size();
                cpu.step();
                checkPc(kCode);
                cpu.step();
                if (!t0 || other) {
                    checkFrame(2, kTrace, sr, other ? in.next : last);
                } else {
                    checkPc(last);
                    check("SR", registers().sr, sr);
                }
                checkDialog({to(in.reg, 2, in.selector), response(kBusy), response(end)});
            }
        }
        NAME("T%d, cpSAVE", t0 ? 0 : 1);
        start({0xf320}, sr);
        bus.answer(kSave, {0});
        cpu.step();
        if (t0) checkPc(kCode + 2);
        else checkFrame(2, kTrace, sr, kCode + 2);
    }

    // A post-instruction exception (UM 7.4.20) under trace. README: "With T1 set ... a post-instruction exception is
    // stacked below the trace frame, as a trap is" (its frame first, the trace frame on top, whose PC is the handler);
    // "With T0 only, cpGEN is traced only after a transfer status register and scanPC primitive with DR = 1 ..., and a
    // conditional instruction is traced when it ... takes a trap (cpTRAPcc, a post-instruction exception)"; here there
    // is no such primitive (testStatus() has one). One step: README, step() takes the trace that follows
    for (int t0 = 0; t0 < 2; t0++) {
        const uint16_t sr = t0 ? kT0 : kT1;
        for (const Instruction& in : kInstructions) {
            NAME("T%d, %s, post-instruction exception", t0 ? 0 : 1, in.name);
            start(in.words, sr);
            answers({0x1e34});
            cpu.step();
            checkDialog({to(in.reg, 2, in.selector), response(0x1e34), kAcknowledge});
            const bool traced = !t0 || in.reg != kCommand;
            if (!traced) {
                checkFrame(2, 0x34, sr, in.scanPc);
                continue;
            }
            checkPc(handler(kTrace));
            const uint32_t sp = registers().ssp;
            check("SP (two frames)", sp, kStack - 24);
            check("exception frame: stacked SR", bus.peek(kStack - 12, 2), sr);
            check("exception frame: stacked PC", bus.peek(kStack - 10, 4), in.scanPc);
            check("exception frame: format / vector", bus.peek(kStack - 6, 2), 0x2000 | 0x34 * 4);
            check("trace frame: stacked SR", bus.peek(sp, 2), 0x2700);
            check("trace frame: stacked PC", bus.peek(sp + 2, 4), handler(0x34));
            check("trace frame: format / vector", bus.peek(sp + 6, 2), 0x2000 | kTrace * 4);
        }
        // cpTRAPcc that is taken: the trap's frame $2 (vector 7, the next instruction), then the trace frame
        NAME("T%d, cpTRAPcc.W taken", t0 ? 0 : 1);
        start({0xf27a, kCond, 0}, sr);
        answers({kTrue});
        cpu.step();
        checkDialog({to(kCondition, 2, kCond), response(kTrue)});
        checkPc(handler(kTrace));
        const uint32_t sp = registers().ssp;
        check("SP (two frames)", sp, kStack - 24);
        check("trap frame: stacked SR", bus.peek(kStack - 12, 2), sr);
        check("trap frame: stacked PC", bus.peek(kStack - 10, 4), kCode + 6);
        check("trap frame: format / vector", bus.peek(kStack - 6, 2), 0x2000 | kTrapVector * 4);
        check("trap frame: instruction address", bus.peek(kStack - 4, 4), kCode);
        check("trace frame: stacked SR", bus.peek(sp, 2), 0x2700);
        check("trace frame: stacked PC", bus.peek(sp + 2, 4), handler(kTrapVector));
        check("trace frame: format / vector", bus.peek(sp + 6, 2), 0x2000 | kTrace * 4);
    }
}

// ---- A busy coprocessor, and interrupts (UM 7.4.4, 7.5.2.6) ----

void testBusy() {
    // Choice: step() returns after each busy response, so that it always ends. The next step only reads the response
    NAME("busy");
    for (int byRun = 0; byRun < 2; byRun++) {
        start({kGen, kWord});
        for (int i = 0; i < 100; i++) answers({kBusy});
        Dialog want = {command(), response(kBusy)};
        for (int i = 0; i < 100; i++) {
            if (byRun) check("run() makes progress", cpu.run(1) > 0, true);
            else check("step() takes time", cpu.step() > 0, true);
            check("accesses", bus.dialog().size(), (unsigned long)i + 2);
        }
        for (int i = 1; i < 100; i++) want.push_back(response(kBusy));
        answers({kDone});
        want.push_back(response(kDone));
        runTo(kCode + 4);
        checkDialog(want);
    }

    // Interrupts, with M = 0 and M = 1, for every instruction
    for (int m = 0; m < 2; m++) {
        const uint16_t sr = m ? 0x3000 : 0x2000;
        for (const Instruction& in : kInstructions) {
            NAME("interrupt while busy, %s, M %d", in.name, m);
            start(in.words, sr);
            bus.interruptAfter = 3;
            bus.interruptLevel = 3;
            answers({kBusy, kBusy, kBusy, in.end});
            for (int i = 0; i < 10 && !bus.acknowledged; i++) cpu.step();
            const size_t reads = bus.dialog().size();
            check("taken in the middle", reads == 3 || reads == 4, true);
            if (m) { // the frame on the master stack, and a throwaway frame on the interrupt stack (UM 6-17)
                checkPc(handler(kAutovector3));
                check("SP", registers().ssp, kStack - 8);
                check("SR in format $1", bus.peek(kStack - 8, 2), sr);
                check("SR in format $9", bus.peek(kMaster - 20, 2), sr);
                check("format $1", bus.peek(kStack - 2, 2), 0x1000 | kAutovector3 * 4);
                check("PC in format $1", bus.peek(kStack - 6, 4), in.scanPc);
                check("format $9", bus.peek(kMaster - 14, 2), 0x9000 | kAutovector3 * 4);
                check("scanPC", bus.peek(kMaster - 18, 4), in.scanPc);
                check("instruction address", bus.peek(kMaster - 12, 4), kCode);
                check("operation word", bus.peek(kMaster - 6, 2), in.words[0]);
            } else {
                checkMidFrame(kAutovector3, sr, in.scanPc, in.words[0], 0);
            }
            runTo(in.next);
            checkDialog({to(in.reg, 2, in.selector), response(kBusy), response(kBusy), response(kBusy),
                         response(in.end)});
            check("SP", registers().ssp, m ? kMaster : kStack);
            check("SR", registers().sr, sr);
        }
    }

    // Without IA the interrupt waits for the end of the instruction
    NAME("interrupt without IA");
    start({kGen, kWord}, 0x2000);
    bus.interruptAfter = 2;
    bus.interruptLevel = 3;
    answers({0x8800, 0x8800, kDone});
    for (int i = 0; i < 10 && !bus.acknowledged; i++) cpu.step();
    checkDialog({command(), response(0x8800), response(0x8800), response(kDone)});
    checkFrame(0, kAutovector3, 0x2000, kCode + 4);

    // A traced cpGEN lets interrupts in while the coprocessor executes, then goes on to the trace exception
    NAME("interrupt while traced");
    start({kGen, kWord}, 0xa000);
    bus.interruptAfter = 2;
    bus.interruptLevel = 3;
    answers({kExecuting, kExecuting, kDone});
    for (int i = 0; i < 10 && !bus.acknowledged; i++) cpu.step();
    checkMidFrame(kAutovector3, 0xa000, kCode + 4, kGen, 0);
    runTo(handler(kTrace));
    checkDialog({command(), response(kExecuting), response(kExecuting), response(kDone)});
    checkFrame(2, kTrace, 0xa000, kCode + 4);

    // cpSAVE that is not ready: a $0 frame, and it begins again
    NAME("interrupt in cpSAVE");
    start({0xf320}, 0x2000);
    bus.interruptAfter = 1;
    bus.interruptLevel = 3;
    bus.answer(kSave, {0x0100, 0x0100, 0x0000});
    for (int i = 0; i < 10 && !bus.acknowledged; i++) cpu.step();
    checkFrame(0, kAutovector3, 0x2000, kCode);
    runTo(kCode + 2);
    checkDialog({from(kSave, 2, 0x0100), from(kSave, 2, 0x0100), from(kSave, 2, 0x0000)});
    check("A0", registers().a[0], kData - 4);
}

// ---- The other primitives (UM 7.4.3 to 7.4.17) ----

// Busy (UM 7.4.3): the instruction starts again from its operation word. Choice: step() returns there (as for a null
// primitive with CA = 1), with the PC at the instruction; interrupts come in between with frame $0, and the trace waits
// for the end of the instruction
void testBusyPrimitive() {
    for (int pass = 0; pass < 2; pass++) {
        const uint32_t busy = pass ? 0xe400 : 0xa400;
        for (const Instruction& in : kInstructions) {
            NAME("busy, %s, PC %d", in.name, pass);
            start(in.words);
            answers({busy});
            Dialog want = {to(in.reg, 2, in.selector), response(busy)};
            if (pass) want.push_back(to(kInstructionAddress, 4, kCode));
            cpu.step();
            checkDialog(want);
            checkPc(kCode);
            check("SP", registers().ssp, kStack);
            answers({in.end});
            want.push_back(to(in.reg, 2, in.selector));
            want.push_back(response(in.end));
            runTo(in.next);
            checkDialog(want);
        }
    }

    NAME("busy, an interrupt");
    start({kGen, kWord}, 0x2000);
    bus.interruptAfter = 2;
    bus.interruptLevel = 3;
    answers({0xa400});
    cpu.step();
    cpu.step();
    checkFrame(0, kAutovector3, 0x2000, kCode);
    answers({kDone});
    runTo(kCode + 4);
    checkDialog({command(), response(0xa400), command(), response(kDone)});

    // An instruction that a breakpoint acknowledge cycle gave (UM 7.4.3): it starts again without a new cycle; after
    // an interrupt the RTE goes back to the BKPT, whose cycle comes again
    for (int interrupt = 0; interrupt < 2; interrupt++) {
        NAME("busy, from a breakpoint cycle, interrupt %d", interrupt);
        start({0x4848, kWord}, 0x2000);
        bus.breakpoint = kGen;
        const Access cycle = {0, 2, false, 7, kGen};
        if (interrupt) {
            bus.interruptAfter = 3;
            bus.interruptLevel = 3;
        }
        answers({0xa400});
        cpu.step();
        checkPc(kCode);
        check("IRD", registers().prefetch[0], kGen);
        answers({kDone});
        runTo(kCode + 4);
        if (interrupt) {
            check("interrupt", bus.acknowledged, 1);
            checkDialog({cycle, command(), response(0xa400), cycle, command(), response(kDone)});
        } else {
            checkDialog({cycle, command(), response(0xa400), command(), response(kDone)});
        }
    }

    NAME("busy, traced");
    start({kGen, kWord}, 0xa700);
    answers({0xa400});
    cpu.step();
    checkPc(kCode);
    answers({kDone});
    cpu.step();
    checkFrame(2, kTrace, 0xa700, kCode + 4);
    checkDialog({command(), response(0xa400), command(), response(kDone)});
}

// Supervisor check (UM 7.4.5): in the supervisor state the response again; in the user state abort and a privilege
// violation with frame $0
void testSupervisorCheck() {
    for (const Instruction& in : kInstructions) {
        for (int user = 0; user < 2; user++) {
            NAME("supervisor check, %s, user %d", in.name, user);
            const uint16_t sr = user ? 0x0000 : 0x2700;
            start(in.words, sr);
            answers({0x8400});
            if (!user) answers({in.end});
            Dialog want = {to(in.reg, 2, in.selector), response(0x8400)};
            if (user) {
                want.push_back(kAbort);
                cpu.step();
                checkFrame(0, 8, sr, kCode);
            } else {
                want.push_back(response(in.end));
                runTo(in.next);
            }
            checkDialog(want);
        }
    }
    // CA = 0 in a general instruction: the response CIR all the same
    NAME("supervisor check without CA");
    start({kGen, kWord});
    answers({0x0400, kDone});
    cpu.step();
    checkDialog({command(), response(0x0400), response(kDone)});
    checkPc(kCode + 4);
}

// Transfer operation word (UM 7.4.6), and transfer from instruction stream (UM 7.4.7): long words, then a word; the
// scanPC goes past them
void testStream() {
    for (const Instruction& in : kInstructions) {
        NAME("operation word, %s", in.name);
        start(in.words);
        answers({0x8700, in.end});
        runTo(in.next);
        checkDialog({to(in.reg, 2, in.selector), response(0x8700), to(kOperationWord, 2, in.words[0]),
                     response(in.end)});
    }
    NAME("operation word without CA");
    start({kGen, kWord});
    answers({0x0700});
    cpu.step();
    checkDialog({command(), response(0x0700), to(kOperationWord, 2, kGen)});
    checkPc(kCode + 4);

    for (int length = 0; length <= 10; length += 2) {
        NAME("instruction stream, %d bytes", length);
        Words words = {kGen, kWord};
        for (int i = 0; i < length / 2; i++) words.push_back((uint16_t)(0x1111 * (i + 1)));
        start(words);
        const uint32_t primitive = 0x0f00u | (uint32_t)length;
        answers({primitive});
        Dialog want = {command(), response(primitive)};
        std::vector<uint8_t> bytes;
        for (size_t i = 2; i < words.size(); i++) {
            bytes.push_back((uint8_t)(words[i] >> 8));
            bytes.push_back((uint8_t)words[i]);
        }
        // Long words and a last word, all at the operand CIR (UM 7.4.7)
        for (size_t i = 0; i < bytes.size(); i += 4) {
            const bool word = bytes.size() - i == 2;
            uint32_t v = 0;
            for (size_t j = 0; j < (word ? 2u : 4u); j++) v = v << 8 | bytes[i + j];
            want.push_back(to(kOperand, word ? 2 : 4, v));
        }
        cpu.step();
        checkDialog(want);
        checkPc(kCode + 2 * (uint32_t)words.size());
    }
    // In a cpBcc, before its displacement: the branch counts from the displacement's address
    for (int taken = 0; taken < 2; taken++) {
        NAME("instruction stream in cpBcc, taken %d", taken);
        start({0xf281, 0x5a5a, 0x0010});
        answers({0x8f02, taken ? kTrue : kFalse});
        cpu.step();
        checkDialog({to(kCondition, 2, 0xf281), response(0x8f02), to(kOperand, 2, 0x5a5a),
                     response(taken ? kTrue : kFalse)});
        checkPc(taken ? kCode + 0x14 : kCode + 6);
    }
}

// Evaluate and transfer effective address (UM 7.4.8): control alterable modes only, else abort and line F. Write to
// previously evaluated effective address (UM 7.4.10): to that address, with no register changed
void testAddress() {
    for (const Ea& ea : kEas) {
        NAME("evaluate the address, %s", ea.name);
        Words words = {(uint16_t)(kGen | ea.field), kWord};
        words.insert(words.end(), ea.extension.begin(), ea.extension.end());
        start(words);
        const m68k::Registers before = registers();
        const bool valid = kClasses[0][ea.kind] == '1';
        answers({0x8a00});
        Dialog want = {command(), response(0x8a00)};
        if (!valid) {
            want.push_back(kAbort);
            cpu.step();
            checkDialog(want);
            checkFrame(0, kLineFVector, 0x2700, kCode);
            continue;
        }
        answers({0x2005});
        want.push_back(to(kOperandAddress, 4, ea.address));
        want.push_back(response(0x2005));
        const std::vector<uint8_t> bytes = pattern(5);
        addTransfers(want, bytes, false);
        cpu.step();
        checkDialog(want);
        checkPc(kCode + 2 * (uint32_t)words.size());
        check("A0", registers().a[0], before.a[0]);
        for (int i = 0; i < 5; i++) check("operand in memory", bus.memory[ea.address + (uint32_t)i], bytes[(size_t)i]);
    }
    // After evaluate effective address and transfer data with (A0)+ and -(A0): the address of the operand, and An as
    // that primitive left it (UM 7.4.10)
    for (int dec = 0; dec < 2; dec++) {
        NAME("write after %s", dec ? "-(A0)" : "(A0)+");
        start({(uint16_t)(kGen | (dec ? 0x20 : 0x18)), kWord});
        const uint32_t at = dec ? kData - 4 : kData;
        const uint32_t old = bus.peek(at, 4);
        answers({0x9204, 0x2004});
        Dialog want = {command(), response(0x9204), to(kOperand, 4, old), response(0x2004)};
        addTransfers(want, pattern(4), false);
        cpu.step();
        checkDialog(want);
        check("A0", registers().a[0], dec ? kData - 4 : kData + 4);
        check("operand in memory", bus.peek(at, 4), 0xc3e0fd1a);
    }
    // Take address and transfer data does not change the evaluated address (UM 7.4.10)
    NAME("write after take address");
    start({kGen | 0x10, kWord});
    bus.answer(kOperandAddress, {0x9000});
    answers({0x8a00, 0x8502, 0x2002});
    {
        Dialog want = {command(), response(0x8a00), to(kOperandAddress, 4, kData), response(0x8502),
                       from(kOperandAddress, 4, 0x9000), to(kOperand, 2, bus.peek(0x9000, 2)), response(0x2002)};
        addTransfers(want, pattern(2), false);
        cpu.step();
        checkDialog(want);
        check("operand in memory", bus.peek(kData, 2), 0xc3e0);
    }
}

// Take address and transfer data (UM 7.4.11): the address from the operand address CIR, in the data space of S
void testTakeAddress() {
    static const int kLengths[] = {0, 1, 2, 3, 4, 7, 12};
    for (int user = 0; user < 2; user++) {
        for (int out = 0; out < 2; out++) {
            for (int length : kLengths) {
                NAME("take address, %d bytes, DR %d, user %d", length, out, user);
                start({kGen, kWord}, user ? 0x0000 : 0x2700);
                const uint32_t primitive = (out ? 0x2500u : 0x0500u) | (uint32_t)length;
                answers({primitive});
                bus.answer(kOperandAddress, {0x9001});
                Dialog want = {command(), response(primitive), from(kOperandAddress, 4, 0x9001)};
                const std::vector<uint8_t> bytes = pattern(length);
                if (!out) {
                    for (int i = 0; i < length; i++) bus.memory[0x9001 + i] = bytes[(size_t)i];
                }
                addTransfers(want, bytes, !out);
                cpu.step();
                checkDialog(want);
                checkPc(kCode + 4);
                for (int i = 0; out && i < length; i++) {
                    check("operand in memory", bus.memory[0x9001 + i], bytes[(size_t)i]);
                }
                bool space = true;
                for (const Access& a : bus.log) {
                    if (a.fc != 7 && a.address >= 0x9000 && a.address < 0x9010) space &= a.fc == (user ? 1 : 5);
                }
                check("data space of S", space, true);
            }
        }
    }
    NAME("take address in cpScc");
    start({0xf240, kCond});
    bus.answer(kOperandAddress, {0x9000});
    answers({0x8502, kTrue});
    cpu.step();
    checkDialog({to(kCondition, 2, kCond), response(0x8502), from(kOperandAddress, 4, 0x9000),
                 to(kOperand, 2, bus.peek(0x9000, 2)), response(kTrue)});
    check("D0", registers().d[0], 0xff);
}

// Transfer to / from top of stack (UM 7.4.12): (A7)+ or -(A7) of the active stack, a byte moves A7 by 2
void testTopOfStack() {
    for (int user = 0; user < 2; user++) {
        for (int out = 0; out < 2; out++) {
            for (int length : {1, 2, 4}) {
                NAME("top of stack, %d bytes, DR %d, user %d", length, out, user);
                start({kGen, kWord}, user ? 0x0000 : 0x2700);
                const uint32_t top = user ? kUserStack : kStack;
                const uint32_t primitive = (out ? 0x2e00u : 0x0e00u) | (uint32_t)length;
                answers({primitive});
                const uint32_t step = length == 1 ? 2 : (uint32_t)length;
                const uint32_t at = out ? top - step : top;
                const std::vector<uint8_t> bytes = pattern(length);
                Dialog want = {command(), response(primitive)};
                if (!out) {
                    for (int i = 0; i < length; i++) bus.memory[at + (uint32_t)i] = bytes[(size_t)i];
                }
                addTransfers(want, bytes, !out);
                cpu.step();
                checkDialog(want);
                const m68k::Registers r = registers();
                check("A7", user ? r.usp : r.ssp, out ? top - step : top + step);
                check("other stack", user ? r.ssp : r.usp, user ? kStack : kUserStack);
                for (int i = 0; out && i < length; i++) {
                    check("operand in memory", bus.memory[at + (uint32_t)i], bytes[(size_t)i]);
                }
            }
        }
    }
}

// Top of stack, a control register and CPU registers in conditional instructions, with CA = 1 (UM 7.4.12, 7.4.14,
// 7.4.15)
void testConditionalTransfers() {
    NAME("top of stack in cpScc");
    start({0xf240, kCond});
    answers({0x8e02, kTrue});
    cpu.step();
    checkDialog({to(kCondition, 2, kCond), response(0x8e02), to(kOperand, 2, bus.peek(kStack, 2)), response(kTrue)});
    check("SSP", registers().ssp, kStack + 2);
    check("D0", registers().d[0], 0xff);

    NAME("control register in cpBcc");
    start({0xf281, 0x0010});
    answers({0x8d00, kFalse});
    bus.answer(kSelect, {0x801});
    cpu.step();
    checkDialog({to(kCondition, 2, 0xf281), response(0x8d00), from(kSelect, 2, 0x801), to(kOperand, 4, 0), response(kFalse)});
    checkPc(kCode + 4);

    NAME("CPU registers in cpDBcc");
    start({0xf248, kCond, 0x0010});
    answers({0x2600 | 0x8000, kTrue});
    bus.answer(kSelect, {0x0001});
    bus.answer(kOperand, {0x12345678});
    cpu.step();
    checkDialog({to(kCondition, 2, kCond), response(0xa600), from(kSelect, 2, 0x0001), from(kOperand, 4, 0x12345678),
                 response(kTrue)});
    check("D0", registers().d[0], 0x12345678);
    checkPc(kCode + 6);
}

// Transfer main processor control register (UM 7.4.14, Table 7-5): the select code, bits 15-12 not looked at
void testControlRegister() {
    const struct {
        uint16_t code;
        const char* name;
    } kCodes[] = {{0x000, "SFC"},  {0x001, "DFC"}, {0xf002, "CACR"}, {0x800, "USP"},
                  {0x801, "VBR"},  {0x802, "CAAR"}, {0x803, "MSP"},  {0x7804, "ISP"}};
    const uint16_t kStates[] = {0x2700, 0x3700, 0x0700}; // M = 0, M = 1, user
    for (uint16_t sr : kStates) {
        for (const auto& c : kCodes) {
            for (int in = 0; in < 2; in++) {
                NAME("control register %s, DR %d, SR %04x", c.name, in, sr);
                start({kGen, kWord}, sr);
                m68k::ControlRegisters before;
                cpu.getControlRegisters(before);
                before.sfc = 3;
                before.dfc = 5;
                before.caar = 0x12345678;
                check("setControlRegisters()", cpu.setControlRegisters(before), true);
                cpu.getControlRegisters(before);
                const uint32_t primitive = in ? 0x2d00 : 0x0d00;
                answers({primitive});
                bus.answer(kSelect, {c.code});
                const m68k::Registers r = registers();
                const uint32_t values[] = {before.sfc, before.dfc, before.cacr, r.usp,
                                           before.vbr, before.caar, before.msp, before.isp};
                const int index = (int)(&c - kCodes);
                // The value written: a cache that stays off, a VBR that keeps the handlers
                const uint32_t v = index == 2 ? 0x00000008 : index == 4 ? 0 : 0x00012340u + (uint32_t)index * 4;
                if (in) bus.answer(kOperand, {v});
                cpu.step();
                checkDialog({command(), response(primitive), from(kSelect, 2, c.code),
                             in ? from(kOperand, 4, v) : to(kOperand, 4, values[index])});
                checkPc(kCode + 4);
                if (!in) continue;
                m68k::ControlRegisters after;
                cpu.getControlRegisters(after);
                const m68k::Registers r2 = registers();
                const uint32_t got[] = {after.sfc, after.dfc, after.cacr, r2.usp,
                                        after.vbr, after.caar, after.msp, after.isp};
                const uint32_t want = index <= 1 ? (v & 7) : index == 2 ? 0 : v; // CACR: C reads as 0
                check("register", got[index], want);
                check("SR", r2.sr, sr);
            }
        }
    }
    NAME("control register, a code that does not exist");
    start({kGen, kWord});
    answers({0x8d00});
    bus.answer(kSelect, {0x003});
    cpu.step();
    checkDialog({command(), response(0x8d00), from(kSelect, 2, 0x003)});
    checkMidFrame(kViolation, 0x2700, kCode + 4, kGen, 0);
}

// Transfer multiple main processor registers: D0-D7, then A0-A7, a long word each, as UM30 10.4.15 (10-52) says;
// UM 7.4.15 (7-44) says D7-D0, then A7-A0 (README: a choice)
void testMainRegisters() {
    static const uint16_t kMasks[] = {0x0000, 0x0001, 0x8000, 0x8181, 0xffff};
    for (uint16_t mask : kMasks) {
        for (int in = 0; in < 2; in++) {
            NAME("CPU registers, mask %04x, DR %d", mask, in);
            start({kGen, kWord});
            const m68k::Registers before = registers();
            const uint32_t primitive = in ? 0x2600 : 0x0600;
            answers({primitive});
            bus.answer(kSelect, {mask});
            Dialog want = {command(), response(primitive), from(kSelect, 2, mask)};
            uint32_t values[16];
            for (int i = 0; i < 16; i++) {
                const uint32_t old = i < 8 ? before.d[i] : i < 15 ? before.a[i - 8] : before.ssp;
                values[i] = in && (mask >> i & 1) ? 0x10000 + 0x100 * (uint32_t)i : old;
                if (!(mask >> i & 1)) continue;
                if (in) {
                    bus.answer(kOperand, {values[i]});
                    want.push_back(from(kOperand, 4, values[i]));
                } else {
                    want.push_back(to(kOperand, 4, old));
                }
            }
            cpu.step();
            checkDialog(want);
            const m68k::Registers r = registers();
            for (int i = 0; i < 16; i++) {
                check("register", i < 8 ? r.d[i] : i < 15 ? r.a[i - 8] : r.ssp, values[i]);
            }
        }
    }
}

// Transfer status register and scanPC (UM 7.4.17)
void testStatus() {
    for (int sp = 0; sp < 2; sp++) {
        NAME("SR to the coprocessor, SP %d", sp);
        start({kGen, kWord}, 0x2715);
        const uint32_t primitive = sp ? 0x0300 : 0x0200;
        answers({primitive});
        Dialog want = {command(), response(primitive)};
        if (sp) want.push_back(to(kInstructionAddress, 4, kCode + 4));
        want.push_back(to(kOperand, 2, 0x2715));
        cpu.step();
        checkDialog(want);
        checkPc(kCode + 4);

        for (int user = 0; user < 2; user++) {
            NAME("SR from the coprocessor, SP %d, user %d", sp, user);
            start({kGen, kWord});
            const uint16_t sr = user ? 0x0008 : 0x2304;
            bus.answer(kOperand, {sr});
            if (sp) bus.answer(kInstructionAddress, {0x1200});
            const uint32_t primitive = sp ? 0x2300 : 0x2200;
            answers({primitive});
            want = {command(), response(primitive), from(kOperand, 2, sr)};
            if (sp) want.push_back(from(kInstructionAddress, 4, 0x1200));
            bus.poke(0x1200, 2, 0x7001); // MOVEQ #1,D0
            bus.logProgram = true;
            cpu.step();
            bus.logProgram = false;
            checkDialog(want);
            const m68k::Registers r = registers();
            checkPc(sp ? 0x1200 : kCode + 4);
            check("SR", r.sr, sr);
            check("IRD", r.prefetch[0], sp ? 0x7001 : kNop);
            // The pipe is fetched again, in the program space of the new S (UM30 10.4.17)
            bool space = false;
            for (const Access& a : bus.log) {
                if (a.address == (sp ? 0x1200u : kCode + 4) && !a.write) space = a.fc == (user ? 2 : 6);
            }
            check("program space of the new S", space, true);
            check("USP", r.usp, kUserStack);
            check("SSP", r.ssp, kStack);
        }
    }
    // The words prefetched past the scanPC are fetched again (UM30 10.4.17): here the coprocessor has just written a new
    // word there, so a word fetched before would be the old one
    for (int sp = 0; sp < 2; sp++) {
        NAME("SR from the coprocessor after a write to the scanPC, SP %d", sp);
        start({kGen, kWord});
        bus.answer(kOperandAddress, {kCode + 4});
        bus.answer(kOperand, {0x7001, 0x2700});
        if (sp) bus.answer(kInstructionAddress, {kCode + 4});
        answers({0xa502, sp ? 0x2300u : 0x2200u});
        cpu.step();
        checkPc(kCode + 4);
        check("IRD", registers().prefetch[0], 0x7001);
        check("script used up", bus.finished(), true);
    }

    NAME("an odd scanPC");
    start({kGen, kWord});
    bus.answer(kOperand, {0x2700});
    bus.answer(kInstructionAddress, {0x1201});
    answers({0x2300});
    cpu.step();
    checkPc(handler(3));

    // Trace on change of flow (UM 7.5.2.5): only after this primitive with DR = 1
    for (int in = 0; in < 2; in++) {
        NAME("T0, SR %s the coprocessor", in ? "from" : "to");
        start({kGen, kWord}, 0x6700);
        const uint32_t primitive = in ? 0x2300 : 0x0300;
        answers({primitive});
        if (in) {
            bus.answer(kOperand, {0x6700});
            bus.answer(kInstructionAddress, {0x1200});
        }
        cpu.step();
        if (in) checkFrame(2, kTrace, 0x6700, 0x1200);
        else checkPc(kCode + 4);
    }
    // The same when the instruction waits after it, between two steps, also with an interrupt and RTE in between
    for (int interrupt = 0; interrupt < 2; interrupt++) {
        NAME("T0, SR from the coprocessor, then a wait, interrupt %d", interrupt);
        start({kGen, kWord}, 0x6000);
        const uint32_t wait = interrupt ? 0x8900 : 0x8800;
        answers({0xa200, wait, kDone});
        bus.answer(kOperand, {0x6000});
        if (interrupt) {
            bus.interruptAfter = 4;
            bus.interruptLevel = 3;
        }
        runTo(handler(kTrace));
        if (interrupt) check("interrupt", bus.acknowledged, 1);
        checkDialog({command(), response(0xa200), from(kOperand, 2, 0x6000), response(wait), response(kDone)});
        checkFrame(2, kTrace, 0x6000, kCode + 4);
    }
    // The same after saveState() and loadState() in the wait (COP_FLOW is in CpuState::copInternal)
    NAME("T0, SR from the coprocessor, then a wait, saved and loaded");
    start({kGen, kWord}, 0x6000);
    answers({0xa200, 0x8800});
    bus.answer(kOperand, {0x6000});
    cpu.step();
    {
        m68k::CpuState saved;
        cpu.saveState(saved);
        cpu.reset(); // gives the waiting instruction up
        check("loadState()", cpu.loadState(saved), true);
    }
    answers({kDone});
    runTo(handler(kTrace));
    checkFrame(2, kTrace, 0x6000, kCode + 4);
    // T0 at the start counts: an SR without it from the coprocessor does not stop the trace
    NAME("T0, SR without T0 from the coprocessor");
    start({kGen, kWord}, 0x6700);
    answers({0x2200});
    bus.answer(kOperand, {0x2700});
    cpu.step();
    checkFrame(2, kTrace, 0x2700, kCode + 4);
    // and then a post-instruction exception: traced as well, after it
    for (int in = 0; in < 2; in++) {
        NAME("T0, SR %s the coprocessor, then a post-instruction exception", in ? "from" : "to");
        start({kGen, kWord}, 0x6700);
        const uint32_t primitive = in ? 0xa200 : 0x8200;
        answers({primitive, 0x1e30});
        if (in) bus.answer(kOperand, {0x6700});
        cpu.step();
        if (in) checkFrame(2, kTrace, 0x2700, handler(48), kStack - 12);
        else checkFrame(2, 48, 0x6700, kCode + 4);
    }
}

// ---- Bus errors, and odd addresses (UM 7.5.2.8) ----

// Which exception is taken, and that the dialog stops there: line F for the first access to the coprocessor, a bus
// error for every other one, also for the format word that cpRESTORE reads from memory before. The frames ($A, $B) and
// going on after RTE belong to the tests of the bus faults of the 68020 (#40).
void testBusErrors() {
    const struct {
        const char* name;
        Words words;
        std::initializer_list<uint32_t> responses;
    } kCases[] = {{"operand in", {kGen | 0x10, kWord}, {0xd50c, kDone}},
                  {"operand out", {kGen | 0x10, kWord}, {0xf50c, kDone}},
                  {"CPU register", {kGen, kWord}, {0x8c03, kDone}},
                  {"registers in", {kGen | 0x18, kWord}, {0x810c, kDone}},
                  {"registers out", {kGen | 0x20, kWord}, {0xa10c, kDone}},
                  {"exception", {kGen, kWord}, {0x1c40}},
                  {"cpBcc", {0xf295, 0x0100}, {0x8900, kTrue}},
                  {"cpScc", {0xf250, kCond}, {kTrue}},
                  {"cpSAVE", {0xf320}, {}},
                  {"cpRESTORE", {0xf350}, {}}};
    for (const auto& c : kCases) {
        // First (-1) without a fault, to count the accesses. A later step has none: the instruction is over
        int count = 0, first = -1;
        for (int i = -1; i < count; i++) {
            for (int byCall = 0; byCall < 2; byCall++) {
                NAME("bus error at access %d, %s, by call %d", i, c.name, byCall);
                start(c.words);
                bus.failByCall = byCall;
                answers(c.responses);
                bus.answer(kSelect, {0x8100});
                bus.answer(kSave, {0x1f08});
                bus.answer(kRestore, {0x1f08});
                bus.answer(kOperand, {1, 2, 3, 4, 5, 6});
                bus.poke(kData, 2, 0x1f08);
                bus.failAt = i;
                for (int s = 0; s < 4 && registers().pc == kCode; s++) cpu.step();
                if (i < 0) {
                    // The frame of the exception that the coprocessor asks for is not an operand of the instruction
                    for (const Access& a : bus.log) {
                        if (a.write && a.fc == 5 && a.address >= kStack - 0x100 && a.address < kStack) break;
                        if (a.fc == 7 && first < 0) first = count;
                        count++;
                    }
                    check("accesses to the coprocessor", first >= 0 && count > first + 1, true);
                    break;
                }
                checkPc(handler(i == first ? kLineFVector : 2));
                if (!check("the access at fault", bus.log.size() > (size_t)i, true)) continue;
                bool more = false;
                for (size_t j = (size_t)i + 1; j < bus.log.size(); j++) more = more || bus.log[j].fc == 7;
                check("coprocessor accesses after the fault", more, false);
            }
        }
    }
    const struct {
        const char* name;
        Words words;
        uint32_t end;
    } kOdd[] = {{"cpBcc.W", {0xf295, 0x0101}, kTrue},
                {"cpBcc.L", {0xf2d5, 0x0000, 0x0101}, kTrue},
                {"cpDBcc", {0xf24b, kCond, 0x0101}, kFalse}};
    for (const auto& c : kOdd) {
        NAME("%s to an odd address", c.name);
        start(c.words);
        answers({c.end});
        cpu.step();
        if (registers().pc != handler(3)) cpu.step(); // the prefetch may belong to the next step
        checkPc(handler(3));
    }
}

// The dialog goes on in another Cpu that has loaded the state (choice: the fields are in CpuState)
void testState() {
    for (const Instruction& in : kInstructions) {
        NAME("saved state, %s", in.name);
        start(in.words);
        answers({kBusy, kBusy, kBusy, in.end});
        m68k::Cpu other(&bus);
        check("setModel()", other.setModel(cpu.model()), true);
        for (int i = 0; i < 3; i++) {
            m68k::CpuState s;
            if (i & 1) {
                other.step();
                other.saveState(s);
                check("loadState()", cpu.loadState(s), true);
            } else {
                cpu.step();
                cpu.saveState(s);
                check("loadState()", other.loadState(s), true);
            }
        }
        other.step();
        m68k::Registers r;
        other.getRegisters(r);
        check("PC", r.pc, in.next);
        checkDialog({to(in.reg, 2, in.selector), response(kBusy), response(kBusy), response(kBusy), response(in.end)});
    }
}

// A Cpu that waits, and its state: cpGEN after `primitive`, or cpRESTORE (A0)+ after "not ready"
m68k::CpuState waiting(uint32_t primitive, uint16_t sr = 0x2700) {
    if (primitive) {
        start({kGen, kWord}, sr);
        answers({primitive});
    } else {
        start({0xf358}, sr);
        bus.poke(kData, 2, 0x1f08);
        bus.answer(kRestore, {0x0100});
    }
    cpu.step();
    checkPc(kCode);
    m68k::CpuState s;
    cpu.saveState(s);
    check("copState", s.copState, primitive ? 1 : 2);
    return s;
}

void testStateOfWaits() {
    // cpRESTORE goes on in another Cpu, with another "not ready" there
    NAME("saved state, cpRESTORE");
    {
        const m68k::CpuState s = waiting(0);
        const uint32_t first = bus.peek(kData + 4, 4), second = bus.peek(kData + 8, 4);
        m68k::Cpu other(&bus);
        check("loadState()", other.loadState(s), true);
        bus.answer(kRestore, {0x0100, 0x1f08});
        m68k::Registers r;
        for (int i = 0; i < 4; i++) {
            other.step();
            other.getRegisters(r);
            if (r.pc != kCode) break;
        }
        check("PC", r.pc, kCode + 2);
        check("A0", r.a[0], kData + 12);
        checkDialog({to(kRestore, 2, 0x1f08), from(kRestore, 2, 0x0100), from(kRestore, 2, 0x0100),
                     from(kRestore, 2, 0x1f08), to(kOperand, 4, first), to(kOperand, 4, second)});
    }

    // Whether interrupts may come in between is a part of the state (IA, UM 7.4.4)
    for (int ia = 0; ia < 2; ia++) {
        NAME("saved state, IA %d", ia);
        const uint32_t busy = ia ? kBusy : 0x8800;
        const m68k::CpuState s = waiting(busy, 0x2000);
        check("copInterrupts", s.copInterrupts, (unsigned long)ia);
        start({kGen, kWord}, 0x2000); // something else
        check("loadState()", cpu.loadState(s), true);
        cpu.setIPL(3);
        answers({busy, kDone});
        for (int i = 0; i < 4 && !bus.acknowledged; i++) cpu.step();
        if (ia) checkMidFrame(kAutovector3, 0x2000, kCode + 4, kGen, 0);
        else checkFrame(0, kAutovector3, 0x2000, kCode + 4);
    }
}

// After RTE of a frame $9 the response is read again before any interrupt (README: "RTE of it reads the response
// register again"; UM 7.4.19, 7.5.2.6): with an interrupt pending when RTE lowers the mask, the coprocessor finishes
// the instruction first, and the interrupt's frame is $0 with the next instruction
void testRteThenInterrupt() {
    NAME("RTE of a frame $9 with an interrupt pending");
    start({kGen, kWord}, 0x2000);
    bus.poke(handler(0x34), 2, 0x46fc); // MOVE #$2700,SR
    bus.poke(handler(0x34) + 2, 2, 0x2700);
    bus.poke(handler(0x34) + 4, 2, kRte);
    answers({0x1d34, kDone});
    cpu.step(); // the mid-instruction exception
    checkMidFrame(0x34, 0x2000, kCode + 4, kGen, 0);
    cpu.step(); // MOVE to SR
    checkPc(handler(0x34) + 4);
    cpu.setIPL(3); // pending from here: RTE lowers the mask
    for (int i = 0; i < 4 && !bus.acknowledged; i++) cpu.step();
    checkDialog({command(), response(0x1d34), kAcknowledge, response(kDone)});
    checkFrame(0, kAutovector3, 0x2000, kCode + 4);
}

// A loaded state that waits has the words of its instruction (README: "While an instruction waits ...
// Registers::prefetch its first two words, and CpuState holds the dialog")
void testLoadedPrefetch() {
    NAME("prefetch of a loaded state that waits");
    const m68k::CpuState s = waiting(kBusy);
    m68k::Cpu other(&bus);
    check("loadState()", other.loadState(s), true);
    m68k::Registers r;
    other.getRegisters(r);
    check("PC", r.pc, kCode);
    check("prefetch[0]", r.prefetch[0], kGen);
    check("prefetch[1]", r.prefetch[1], kWord);
    // Given up by setRegisters() with these registers: it begins again with the same command word
    other.setRegisters(r);
    const size_t before = bus.dialog().size();
    answers({kDone});
    other.step();
    const Dialog d = bus.dialog();
    check("accesses", d.size(), before + 2);
    if (d.size() > before) check("the command word again", d[before] == command(), true);
    other.getRegisters(r);
    check("PC after it", r.pc, kCode + 4);

    // The same after RTE of a frame $9, when the coprocessor is busy again: the instruction waits, with its words
    NAME("prefetch of a wait after RTE of a frame $9");
    start({kGen, kWord});
    answers({0x1d34, kBusy, kDone});
    cpu.step(); // frame $9
    checkPc(handler(0x34));
    for (int i = 0; i < 4 && bus.dialog().size() < 4; i++) cpu.step(); // RTE, until the busy response is read
    check("busy read", bus.dialog().size(), 4);
    r = registers();
    check("PC", r.pc, kCode);
    check("prefetch[0]", r.prefetch[0], kGen);
    check("prefetch[1]", r.prefetch[1], kWord);
    runTo(kCode + 4);
    checkDialog({command(), response(0x1d34), kAcknowledge, response(kBusy), response(kDone)});
}

// Other ways to end a wait: the instruction begins again at its first word
void testGivenUp() {
    for (int restore = 0; restore < 2; restore++) {
        const char* const name = restore ? "cpRESTORE" : "cpGEN";
        const uint32_t primitive = restore ? 0 : kBusy;
        for (m68k::Model model : {m68k::Model::M68000, m68k::Model::M68010}) {
            if (!m68k::Cpu::modelAvailable(model)) continue;
            NAME("setModel(%d) while %s waits", (int)model, name);
            waiting(primitive);
            const size_t before = bus.dialog().size();
            check("setModel()", cpu.setModel(model), true);
            checkPc(kCode);
            m68k::CpuState s;
            cpu.saveState(s);
            check("copState", s.copState, 0);
            cpu.step(); // no coprocessor interface: line F
            checkPc(handler(kLineFVector));
            check("stacked PC", bus.peek(registers().ssp + 2, 4), kCode);
            check("accesses to the coprocessor", bus.dialog().size(), before);
            check("setModel() back", cpu.setModel(m68k::Model::M68020), true);
        }
        NAME("setRegisters() while %s waits", name);
        waiting(primitive);
        const size_t before = bus.dialog().size();
        cpu.setRegisters(registers());
        if (restore) bus.answer(kRestore, {0x0000});
        else answers({kDone});
        if (restore) bus.poke(kData, 2, 0x0000);
        cpu.step();
        const Dialog d = bus.dialog();
        check("accesses to the coprocessor", d.size(), before + 2);
        if (d.size() > before) {
            const Access want = restore ? to(kRestore, 2, 0x0000) : command();
            check("begins again", d[before] == want, true);
        }
        checkPc(restore ? kCode + 2 : kCode + 4);
    }
}

// loadState() refuses a state that no Cpu can save, and changes nothing
void testInvalidStates() {
    typedef m68k::CpuState S;
    struct Change {
        const char* name;
        void (*apply)(S& s);
    };
    const auto refuse = [](const char* base, const S& valid, std::initializer_list<Change> changes) {
        m68k::Cpu other(&bus);
        NAME("%s, unchanged", base);
        check("loadState()", other.loadState(valid), true);
        S before;
        other.saveState(before);
        for (const Change& c : changes) {
            NAME("%s, %s", base, c.name);
            S s = valid;
            c.apply(s);
            check("loadState()", other.loadState(s), false);
            S after;
            other.saveState(after);
            check("model", (unsigned long)after.model, (unsigned long)before.model);
            check("copState", after.copState, before.copState);
            check("copOp", after.copOp, before.copOp);
            check("PC", after.pc, before.pc);
        }
    };

    start({kNop});
    S idle;
    cpu.saveState(idle);
    refuse("no coprocessor instruction", idle,
           {{"copInterrupts", [](S& s) { s.copInterrupts = true; }},
            {"copOp", [](S& s) { s.copOp = kGen; }},
            {"copIrc", [](S& s) { s.copIrc = 1; }},
            {"copInternal", [](S& s) { s.copInternal = 1; }},
            {"copFormat", [](S& s) { s.copFormat = 1; }},
            {"copPc", [](S& s) { s.copPc = kCode; }},
            {"copEa", [](S& s) { s.copEa = kData; }}});

    const std::initializer_list<Change> both = {
        {"68000", [](S& s) { s.model = m68k::Model::M68000; }},
        {"68010", [](S& s) { s.model = m68k::Model::M68010; }},
        {"copState 3", [](S& s) { s.copState = 3; }},
        {"halted", [](S& s) { s.halted = true; }},
        {"stopped", [](S& s) { s.stopped = true; }},
        {"ird", [](S& s) { s.ird ^= 0x0200; }}, // another coprocessor
    };
    const S response = waiting(kBusy);
    refuse("response", response, both);
    refuse("response", response,
           {{"copFormat", [](S& s) { s.copFormat = 0x1f08; }}, {"copInternal", [](S& s) { s.copInternal |= 16; }}});
    const S restore = waiting(0);
    refuse("restore", restore, both);
    refuse("restore", restore,
           {{"copInterrupts", [](S& s) { s.copInterrupts = true; }},
            {"copInternal, an address", [](S& s) { s.copInternal |= 4; }},
            {"copInternal, other bits", [](S& s) { s.copInternal |= 8; }}});
    // In user mode it is taken: S is checked at the start of cpRESTORE, and RTE of $B kind 7 may continue it with S
    // cleared in the frame's SR (README)
    {
        S user = restore;
        user.sflag = false;
        if (!cpu.loadState(user)) {
            NAME("restore, user mode");
            check("loadState()", false, true);
        }
    }

    // The operation word decides: only cpGEN and the conditional instructions read the response register, only
    // cpRESTORE the restore register
    for (int word = 0; word < 0x10000; word++) {
        const uint16_t op = (uint16_t)word;
        const Kind kind = op >> 12 == 15 ? form(op).kind : kLineF;
        for (int state = 1; state <= 2; state++) {
            S s = state == 1 ? response : restore;
            s.ird = s.copOp = op;
            const bool want = state == 2 ? kind == kRestoreState
                                         : kind != kLineF && kind != kSaveState && kind != kRestoreState;
            if (cpu.loadState(s) == want) continue;
            NAME("copState %d with $%04x", state, word);
            check("loadState()", !want, want);
        }
        // A change of flow by the transfer status register and scanPC primitive, which only cpGEN may use
        S s = response;
        s.ird = s.copOp = op;
        s.copInternal |= 8;
        if (cpu.loadState(s) != (kind == kGeneral)) {
            NAME("change of flow with $%04x", word);
            check("loadState()", kind != kGeneral, kind == kGeneral);
        }
    }
    check("loadState()", cpu.loadState(idle), true);
}

} // namespace

// Argument "68030": the same on the MC68030, which has the same interface (MC68030 User's Manual section 10)
int main(int argc, char** argv) {
    const bool m68030 = argc > 1 && strcmp(argv[1], "68030") == 0;
    if (!cpu.setModel(m68030 ? m68k::Model::M68030 : m68k::Model::M68020)) {
        printf("no %s\n", m68030 ? "68030" : "68020");
        return 1;
    }
    bus.cpu = &cpu;
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {{"evaluate and transfer data", testTransfers}, {"classes of modes", testClasses},
                  {"protocol violations", testViolations},       {"single register", testSingleRegister},
                  {"multiple registers", testRegisters},         {"conditional instructions", testConditional},
                  {"exceptions and RTE", testExceptions},        {"violation and RTE", testViolationReturn},
                  {"cpSAVE", testSave},                          {"cpRESTORE", testRestore},
                  {"trace", testTrace},                          {"busy and interrupts", testBusy},
                  {"bus errors", testBusErrors},                 {"saved state", testState},
                  {"saved state of waits", testStateOfWaits},    {"instruction given up", testGivenUp},
                  {"invalid states", testInvalidStates},         {"RTE of $9, then an interrupt", testRteThenInterrupt},
                  {"prefetch of a loaded wait", testLoadedPrefetch}, {"busy primitive", testBusyPrimitive},
                  {"supervisor check", testSupervisorCheck},     {"instruction stream", testStream},
                  {"evaluated address", testAddress},            {"take address", testTakeAddress},
                  {"top of stack", testTopOfStack},              {"control register", testControlRegister},
                  {"CPU registers", testMainRegisters},          {"SR and scanPC", testStatus},
                  {"conditional transfers", testConditionalTransfers}};
    int total = 0;
    for (const auto& t : kTests) {
        failures = 0;
        t.run();
        printf("%-28s %d failures\n", t.name, failures);
        total += failures;
    }
    printf(total ? "%d failures\n" : "OK\n", total);
    return total ? 1 : 0;
}
