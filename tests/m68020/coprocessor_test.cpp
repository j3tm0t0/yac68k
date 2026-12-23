// Tests of the MC68020's coprocessor interface (M10.12), with a scripted coprocessor (coprocessor_bus.h). The expected
// values come from the MC68020/MC68EC020 User's Manual (UM), section 7.
//
// So far: the first access of all 4,096 line F operation words. Not in CMakeLists.txt yet, because the core takes the
// line F exception for all of them until M10.12 is written.
#include <stdio.h>
#include <string.h>

#include "coprocessor_bus.h"

using namespace coprocessor;

namespace {

int failures = 0;

bool check(uint16_t word, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 40) printf("  $%04x (%s): %s: got %lx, want %lx\n", word, form(word).name, what, got, want);
    return false;
}

const uint32_t kCode = 0x1000, kData = 0x8000, kStack = 0x20000, kUserStack = 0x30000;
const uint32_t kHandlers = 0x6000; // + 16 * vector
const uint16_t kNop = 0x4e71, kSecond = 0x0015;
const int kLineFVector = 11, kPrivilege = 8, kFormatError = 14;
// An invalid format word, so that cpSAVE and cpRESTORE end after their first accesses (UM 7.2.3.2.3)
const uint16_t kInvalidFormat = 0x0200;

ScriptedBus bus;
m68k::Cpu cpu(&bus);

void load(uint16_t word, bool supervisor) {
    bus.clear();
    for (uint32_t v = 0; v < 256; v++) {
        bus.poke(4 * v, 4, kHandlers + 16 * v);
        bus.poke(kHandlers + 16 * v, 4, (uint32_t)kNop << 16 | kNop);
    }
    bus.poke(0, 4, kStack);
    bus.poke(4, 4, kCode);
    bus.poke(kCode, 2, word);
    // For cpSAVE and cpRESTORE it is an extension word: (d16,An), (d8,An,D0.W), (xxx).W, (d16,PC), (d8,PC,D0.W)
    const uint32_t second = form(word).privileged ? 0x0010 : kSecond;
    bus.poke(kCode + 2, 2, second);
    for (uint32_t a = kCode + 4; a < kCode + 32; a += 2) bus.poke(a, 2, 0);
    cpu.reset();
    // A format word at each effective address. That of (xxx).L is $100000, which the bus maps to 0
    for (uint32_t a : {kData, kData + second, kStack, kStack + second, kCode + 2 + second, second, (uint32_t)0}) {
        if (form(word).privileged) bus.poke(a, 2, kInvalidFormat);
    }
    m68k::Registers r;
    cpu.getRegisters(r);
    for (uint32_t& d : r.d) d = 0;
    for (uint32_t& a : r.a) a = kData;
    r.usp = kUserStack;
    r.sr = supervisor ? 0x2700 : 0x0000;
    cpu.setRegisters(r);
    bus.log.clear();
}

int vectorTaken() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r.pc >= kHandlers && r.pc < kHandlers + 0x1000 ? (int)(r.pc - kHandlers) / 16 : 0;
}

// The four-word frame of an exception before the instruction (UM Figure 7-41)
void checkFrame(uint16_t word, int vector, uint16_t sr) {
    check(word, "vector", (unsigned long)vectorTaken(), (unsigned long)vector);
    m68k::Registers r;
    cpu.getRegisters(r);
    check(word, "SP", r.ssp, kStack - 8);
    check(word, "stacked SR", bus.peek(kStack - 8, 2), sr);
    check(word, "stacked PC", bus.peek(kStack - 6, 4), kCode);
    check(word, "format and vector offset", bus.peek(kStack - 2, 2), (unsigned long)vector * 4);
}

// The table itself: how many words each instruction has
void testTable() {
    int count[kLineF + 1] = {0};
    for (uint32_t w = 0xf000; w < 0x10000; w++) count[form((uint16_t)w).kind]++;
    // For each of the 8 IDs. Data alterable: 6 modes with 8 registers and 2 more; control alterable and -(An): 4 modes
    // with a register and 2 more; control and (An)+: 4 modes with a register and 4 more
    static const int kWant[] = {64, 8 * 6 + 2, 8, 3, 64, 64, 8 * 4 + 2, 8 * 4 + 4};
    int rest = 512;
    for (int k = 0; k < kLineF; k++) {
        check(0xf000, "words of an instruction", (unsigned long)count[k], (unsigned long)kWant[k] * 8);
        rest -= kWant[k];
    }
    check(0xf000, "words without an instruction", (unsigned long)count[kLineF], (unsigned long)rest * 8);
}

// Without a coprocessor every one is a line F exception, after at most the first access (UM 7.5.2.2)
void testAbsent(uint16_t word, bool byCall) {
    const Form& f = form(word);
    load(word, true);
    bus.present = 0;
    bus.failByCall = byCall;
    cpu.step();
    checkFrame(word, kLineFVector, 0x2700);
    const std::vector<Access> d = bus.dialog();
    check(word, "coprocessor accesses", d.size(), f.first == kNothing ? 0 : 1);
}

// With one: the first access has the right register, size and data
void testPresent(uint16_t word) {
    const Form& f = form(word);
    load(word, true);
    bus.present = 0xff;
    bus.answer(kResponse, {0x1c40});       // take a pre-instruction exception, vector 64 (UM Figure 7-40)
    bus.answer(kSave, {kInvalidFormat});
    bus.answer(kRestore, {kInvalidFormat});
    cpu.step();
    const std::vector<Access> d = bus.dialog();
    if (f.first == kNothing) {
        check(word, "coprocessor accesses", d.size(), 0);
        checkFrame(word, kLineFVector, 0x2700);
        return;
    }
    // The first access, then what ends the instruction
    std::vector<Access> want;
    const uint32_t reg = address(word, f.reg), control = address(word, kControl);
    if (f.first == kReadsFormat) {
        want = {{reg, 2, false, 7, kInvalidFormat}, {control, 2, true, 7, 1}};
    } else if (f.first == kWritesFormat) {
        want = {{reg, 2, true, 7, kInvalidFormat}, {reg, 2, false, 7, kInvalidFormat}, {control, 2, true, 7, 1}};
    } else {
        want = {{reg, 2, true, 7, f.first == kSecondWord ? kSecond : word},
                {address(word, kResponse), 2, false, 7, 0x1c40},
                {control, 2, true, 7, 2}};
    }
    if (!check(word, "coprocessor accesses", d.size(), want.size())) return;
    for (size_t i = 0; i < want.size(); i++) {
        Access got = d[i];
        // The bits of the control register besides XA and AB are undefined (UM 7.3.2)
        if (got.address == control && got.write) got.value &= 3;
        check(word, "address", got.address, want[i].address);
        check(word, "size", (unsigned long)got.size, (unsigned long)want[i].size);
        check(word, "write", got.write, want[i].write);
        check(word, "value", got.value, want[i].value);
    }
    checkFrame(word, f.privileged ? kFormatError : 64, 0x2700);
}

// In user mode cpSAVE and cpRESTORE are privilege violations, before any access (UM 7.5.2.3)
void testUser(uint16_t word) {
    const Form& f = form(word);
    // UM 6-7 gives ID 0 to the PMMU, with rules of its own in user mode
    if ((word >> 9 & 7) == 0) return;
    load(word, false);
    bus.present = 0;
    cpu.step();
    checkFrame(word, f.privileged ? kPrivilege : kLineFVector, 0x0000);
    check(word, "coprocessor accesses", bus.dialog().size(), f.first == kNothing || f.privileged ? 0 : 1);
}

} // namespace

int main() {
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("no 68020\n");
        return 1;
    }
    bus.cpu = &cpu;
    testTable();
    for (uint32_t w = 0xf000; w < 0x10000; w++) {
        testAbsent((uint16_t)w, false);
        testAbsent((uint16_t)w, true);
        testPresent((uint16_t)w);
        testUser((uint16_t)w);
    }
    printf(failures ? "%d failures\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
