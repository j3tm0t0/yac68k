// Tests of src/mc68881.cpp, the MC68881 as a peripheral on a 16-bit bus, with cases derived from the MC68881/MC68882
// User's Manual (UM).
#include <stdio.h>
#include <string.h>

#include "mc68881_sequence.h"

using namespace m68k::fpu;
using m68k::Mc68881;
using m68k::Mc68881State;
using mc68881_sequence::Driver;

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

// The registers (UM Table 7-2)
enum { kResponse = 0x00, kControl = 0x02, kSave = 0x04, kRestore = 0x06, kCommand = 0x0a, kCondition = 0x0e,
       kOperand = 0x10, kSelect = 0x14, kAddress = 0x18 };

Mc68881State stateOf(const Mc68881& d) {
    Mc68881State s;
    memset(&s, 0, sizeof s);
    d.saveState(s);
    return s;
}

bool same(const FpuState& a, const FpuState& b) {
    for (int i = 0; i < 8; i++) {
        if (a.fp[i].signExp != b.fp[i].signExp || a.fp[i].mant != b.fp[i].mant) return false;
    }
    return a.fpcr == b.fpcr && a.fpsr == b.fpsr && a.fpiar == b.fpiar && a.pending == b.pending && a.used == b.used &&
           a.exceptional.signExp == b.exceptional.signExp && a.exceptional.mant == b.exceptional.mant;
}

bool same(const Mc68881State& a, const Mc68881State& b) {
    return a.version == b.version && same(a.fpu, b.fpu) && a.phase == b.phase && a.longs == b.longs &&
           a.registers == b.registers && a.vector == b.vector && a.word == b.word && a.primitive == b.primitive &&
           a.restore == b.restore && a.dn == b.dn && a.data[0] == b.data[0] && a.data[1] == b.data[1] &&
           a.data[2] == b.data[2] && a.fpsr == b.fpsr;
}

void writeLong(Mc68881& d, uint32_t address, uint32_t value) {
    d.write16(address, (uint16_t)(value >> 16));
    d.write16(address + 2, (uint16_t)value);
}

uint32_t readLong(Mc68881& d, uint32_t address) {
    const uint32_t upper = d.read16(address);
    return upper << 16 | d.read16(address + 2);
}

// FMOVE.L <ea>,FPCR
void writeFpcr(Mc68881& d, uint32_t value) {
    d.write16(kCommand, 0x9000);
    CHECK_EQ(d.read16(kResponse), 0x9504);
    writeLong(d, kOperand, value);
    CHECK_EQ(d.read16(kResponse), 0x0802);
}

// FMOVE.L <ea>,FPn
void loadLong(Mc68881& d, int n, uint32_t value) {
    d.write16(kCommand, (uint16_t)(0x4000 | n << 7));
    d.read16(kResponse);
    writeLong(d, kOperand, value);
    CHECK_EQ(d.read16(kResponse), 0x0900);
}

void testReset() {
    Mc68881 d;
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(d.read16(kSave), 0x0000); // the null frame: nothing executed since the reset
    const Mc68881State fresh = stateOf(d);
    loadLong(d, 0, 5);
    d.write16(kCommand, 0x6000);
    d.reset();
    CHECK_EQ(same(stateOf(d), fresh), 1);
}

// The first responses, from UM Tables 7-5 and 7-7, for all command words. x: does not matter; n: data register, which
// goes into the lowest bits of the response. e: bit 14 is set if an arithmetic exception is enabled
void testFirstResponse() {
    static const struct {
        const char* word;
        uint16_t response;
        bool e;
        uint16_t second; // after a null primitive or the data register, else 0
    } kWords[] = {
        {"000xxxxxx0xxxxxx", 0x0900, true, 0x0802}, // FP register to FP register
        {"010111xxxxxxxxxx", 0x0900, true, 0x0802}, // FMOVECR
        {"010000xxx0xxxxxx", 0x9504, true, 0},      // L
        {"010001xxx0xxxxxx", 0x9504, true, 0},      // S
        {"010010xxx0xxxxxx", 0x960c, true, 0},      // X
        {"010011xxx0xxxxxx", 0x960c, true, 0},      // P
        {"010100xxx0xxxxxx", 0x9502, true, 0},      // W
        {"010101xxx0xxxxxx", 0x9608, true, 0},      // D
        {"010110xxx0xxxxxx", 0x9501, true, 0},      // B
        {"011000xxxxxxxxxx", 0x8900, true, 0xb104}, // to memory
        {"011001xxxxxxxxxx", 0x8900, true, 0xb104},
        {"011010xxxxxxxxxx", 0x8900, true, 0xb20c},
        {"011011xxxxxxxxxx", 0x8900, true, 0xb20c},
        {"011100xxxxxxxxxx", 0x8900, true, 0xb102},
        {"011101xxxxxxxxxx", 0x8900, true, 0xb208},
        {"011110xxxxxxxxxx", 0x8900, true, 0xb101},
        {"011111xxxnnnxxxx", 0x8c00, true, 0x8900}, // dynamic k-factor
        {"100000xxxxxxxxxx", 0x9704, false, 0},     // control registers: an empty list is FPIAR
        {"100001xxxxxxxxxx", 0x9704, false, 0},
        {"100010xxxxxxxxxx", 0x9504, false, 0},
        {"100100xxxxxxxxxx", 0x9504, false, 0},
        {"100011xxxxxxxxxx", 0x9608, false, 0},
        {"100101xxxxxxxxxx", 0x9608, false, 0},
        {"100110xxxxxxxxxx", 0x9608, false, 0},
        {"100111xxxxxxxxxx", 0x960c, false, 0},
        {"101000xxxxxxxxxx", 0xb304, false, 0},
        {"101001xxxxxxxxxx", 0xb304, false, 0},
        {"101010xxxxxxxxxx", 0xb104, false, 0},
        {"101100xxxxxxxxxx", 0xb104, false, 0},
        {"101011xxxxxxxxxx", 0xb208, false, 0},
        {"101101xxxxxxxxxx", 0xb208, false, 0},
        {"101110xxxxxxxxxx", 0xb208, false, 0},
        {"101111xxxxxxxxxx", 0xb20c, false, 0},
        {"110x0xxxxxxxxxxx", 0x810c, false, 0},     // FMOVEM
        {"110x1xxxxnnnxxxx", 0x8c00, false, 0x810c},
        {"111x0xxxxxxxxxxx", 0xa10c, false, 0},
        {"111x1xxxxnnnxxxx", 0x8c00, false, 0xa10c},
    };
    for (int enabled = 0; enabled < 2; enabled++) {
        Mc68881 start;
        writeFpcr(start, enabled ? 0x0100 : 0x8000); // BSUN is not an arithmetic exception
        const Mc68881State state = stateOf(start);
        for (int word = 0; word < 0x10000; word++) {
            uint16_t want = 0x5c0b, second = 0x5c0b; // illegal (UM 7-16)
            for (const auto& w : kWords) {
                int n = 0;
                bool match = true;
                for (int i = 0; i < 16; i++) {
                    const int bit = word >> (15 - i) & 1;
                    if (w.word[i] == 'n') n = n << 1 | bit;
                    if (w.word[i] == '0' + (1 - bit)) match = false;
                }
                if (!match) continue;
                want = (uint16_t)(w.response | n | (w.e && enabled ? 0x4000 : 0));
                second = w.second;
            }
            Mc68881 d;
            d.loadState(state);
            d.write16(kCommand, (uint16_t)word);
            const uint16_t got = d.read16(kResponse);
            if (got != want) printf("  command %04x\n", word);
            CHECK_EQ(got, want);
            if ((want & 0x1c00) == 0x0c00) {
                CHECK_EQ(d.read16(kResponse), 0x8900); // still waiting for the register
                writeLong(d, kOperand, 0);
            }
            const uint16_t next = d.read16(kResponse);
            CHECK_EQ(next, second ? second : 0x8900);
            if (failures > 10) return;
        }
    }
}

// Whole instructions with a driver that follows the responses, against Fpu
void testInstructions() {
    Mc68881 device;
    Fpu fpu;
    Driver driver(device);
    fpu_sequence::Generator g(3);
    uint32_t in[24];
    for (uint32_t& v : in) v = 0;
    int counts[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 100000 && failures < 10; i++) {
        const fpu_sequence::Step s = g.next();
        for (int j = 23; j >= 3; j--) in[j] = in[j - 3];
        for (int j = 0; j < 3; j++) in[j] = s.data[j];
        const uint16_t r = driver.run(s.conditional, s.word, s.address, s.dn, in);
        const bool exception = (r & 0x1c00) == 0x1c00;
        const int vector = exception ? r & 0xff : 0;
        const Command c = fpu.decode(s.word);
        if (s.conditional) {
            bool result = false;
            const int pending = fpu.pendingException();
            const int want = fpu.condition(s.word, s.address, result);
            CHECK_EQ(r, want ? (pending ? 0x1c00 : 0x5c00) | want : 0x0800 | (result ? 1 : 0));
            counts[0]++;
        } else if (c.transfer == kRegistersIn || c.transfer == kRegistersOut) {
            uint8_t list[8];
            const int count = fpu.registerList(c, s.dn, list);
            for (int j = 0; j < count; j++) {
                uint32_t data[3];
                fpu.readRegister(list[j], data);
                if (c.transfer == kRegistersIn) fpu.writeRegister(list[j], in + 3 * j);
                for (int k = 0; k < 3 && c.transfer == kRegistersOut; k++) CHECK_EQ(driver.out[3 * j + k], data[k]);
            }
            CHECK_EQ(driver.outLongs, c.transfer == kRegistersOut ? 3 * count : 0);
            CHECK_EQ(r, 0x0802);
            counts[1]++;
        } else {
            // Of an operand of 1 or 2 bytes, only the upper half of the long word is written
            uint32_t data[3] = {c.length <= 2 ? in[0] & 0xffff0000 : in[0], in[1], in[2]};
            const int pending = fpu.pendingException();
            const int want = fpu.execute(c, s.address, s.dn, data);
            CHECK_EQ(vector, want);
            if (want) {
                const bool out = c.transfer == kOperandOut && !pending;
                CHECK_EQ(r & 0xff00, out ? 0x1d00 : c.transfer == kIllegal && !pending ? 0x5c00 : 0x1c00);
                counts[out ? 2 : 3]++;
            }
            if (c.transfer == kControlOut || (c.transfer == kOperandOut && !pending)) {
                CHECK_EQ(driver.outLongs, (c.length + 3) / 4);
                for (int j = 0; j < driver.outLongs; j++) CHECK_EQ(driver.out[j], data[j]);
                counts[4]++;
            }
        }
        if (exception) {
            CHECK_EQ(device.read16(kResponse), r); // stays until the acknowledge
            device.write16(kControl, 2);
            fpu.acknowledgeException();
        }
        CHECK_EQ(device.read16(kResponse), 0x0802);
        CHECK_EQ(same(stateOf(device).fpu, [&fpu] { FpuState f; fpu.saveState(f); return f; }()), 1);
    }
    for (int i = 0; i < 5; i++) CHECK_EQ(counts[i] > 50, 1);
}

// Every access in every phase of the dialogs
struct Situation {
    const char* name;
    void (*enter)(Mc68881& d);
    bool idle;    // a new command may be written
    int operand;  // 1: a write to the operand register is expected, 2: a read
    bool select;  // a read of the register select register is expected
};

const Situation kSituations[] = {
    {"idle", [](Mc68881&) {}, true, 0, false},
    {"command", [](Mc68881& d) { d.write16(kCommand, 0x0400); }, false, 0, false},
    {"condition", [](Mc68881& d) { d.write16(kCondition, 0x0f); }, false, 0, false},
    {"operand to FPU", [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); }, false, 1, false},
    {"second long word",
     [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); writeLong(d, kOperand, 0x3fff0000); },
     false, 1, false},
    {"half of a long word",
     [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); d.write16(kOperand, 0x3fff); }, false, 1, false},
    {"executed",
     [](Mc68881& d) { d.write16(kCommand, 0x5000); d.read16(kResponse); d.write16(kOperand, 1); }, true, 0, false},
    {"converting", [](Mc68881& d) { d.write16(kCommand, 0x7800); d.read16(kResponse); }, false, 0, false},
    {"operand from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0x7800); d.read16(kResponse); d.read16(kResponse); }, false, 2, false},
    {"k-factor", [](Mc68881& d) { d.write16(kCommand, 0x7c10); d.read16(kResponse); }, false, 1, false},
    {"k-factor written",
     [](Mc68881& d) { d.write16(kCommand, 0x7c10); d.read16(kResponse); writeLong(d, kOperand, 3); }, false, 0, false},
    {"control registers to FPU", [](Mc68881& d) { d.write16(kCommand, 0x9800); d.read16(kResponse); }, false, 1, false},
    {"control registers from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xb800); d.read16(kResponse); }, false, 2, false},
    {"register list in Dn", [](Mc68881& d) { d.write16(kCommand, 0xf820); d.read16(kResponse); }, false, 1, false},
    {"register list written",
     [](Mc68881& d) { d.write16(kCommand, 0xf820); d.read16(kResponse); writeLong(d, kOperand, 3); }, false, 0, false},
    {"register list", [](Mc68881& d) { d.write16(kCommand, 0xf003); d.read16(kResponse); }, false, 0, true},
    {"registers to FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xd003); d.read16(kResponse); d.read16(kSelect); }, false, 1, false},
    {"registers from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xf003); d.read16(kResponse); d.read16(kSelect); }, false, 2, false},
    {"no registers",
     [](Mc68881& d) { d.write16(kCommand, 0xf000); d.read16(kResponse); d.read16(kSelect); }, true, 0, false},
    {"exception", [](Mc68881& d) { d.write16(kCommand, 0x2000); d.read16(kResponse); }, true, 0, false},
};

void testAccesses() {
    const uint32_t kFpsr = 0x08000008; // the conversions of the table change it, by OPERR or INEX2
    for (const Situation& t : kSituations) {
        const int before = failures;
        Mc68881 prepared;
        loadLong(prepared, 1, 3);
        loadLong(prepared, 0, 0x01234567);
        prepared.write16(kCommand, 0x8c00); // FPSR and FPIAR
        prepared.read16(kResponse);
        writeLong(prepared, kOperand, kFpsr);
        writeLong(prepared, kOperand, 0xabcdef98);
        const FpuState base = stateOf(prepared).fpu;
        t.enter(prepared);
        const Mc68881State state = stateOf(prepared);
        const bool executed = !strcmp(t.name, "executed"); // that instruction is complete, the others have changed nothing
        FpuState afterAbort = executed ? state.fpu : base;
        afterAbort.exceptional = state.fpu.exceptional; // has no meaning without an exception
        for (int address = 0; address < 0x20; address += 2) {
            for (int write = 0; write < 2; write++) {
                Mc68881 d;
                CHECK_EQ(d.loadState(state), true);
                CHECK_EQ(same(stateOf(d), state), 1);
                uint16_t value = 0;
                const uint32_t high = (uint32_t)address * 0x10000 + 0xfffe00; // the upper address bits do not matter
                if (write) {
                    d.write16(high | (uint32_t)address, 0x0001);
                } else {
                    value = d.read16(high | (uint32_t)address);
                }
                const bool operand = (address & ~2) == kOperand;
                bool violation = false, unchanged = false;
                if (address == kResponse && !write) continue; // the other tests
                if (address == kSave && !write) {
                    CHECK_EQ(value, 0x0200); // no frames yet
                    unchanged = true;
                } else if (address == kRestore) {
                    if (write) {
                        CHECK_EQ(d.read16(kRestore), 0x0001);
                        CHECK_EQ(d.read16(kSave), 0);
                        continue;
                    }
                    unchanged = true;
                } else if (address == kControl && write) {
                    CHECK_EQ(d.read16(kResponse), 0x0802);
                    CHECK_EQ(same(stateOf(d).fpu, afterAbort), 1);
                    continue;
                } else if (address == kCommand || address == kCondition) {
                    violation = write && !t.idle;
                    unchanged = !write;
                    if (write && t.idle) CHECK_EQ(d.read16(kResponse), address == kCommand ? 0x0900 : 0x0800);
                } else if (operand) {
                    violation = t.operand != (write ? 1 : 2);
                } else if (address == kSelect) {
                    violation = write || !t.select;
                    if (!violation) CHECK_EQ(value, 0x0300);
                } else if ((address & ~2) == kAddress && write) {
                    Mc68881State want = state;
                    want.fpu.fpiar = address & 2 ? 0xabcd0001 : 0x0001ef98;
                    CHECK_EQ(same(stateOf(d), want), 1);
                    continue;
                } else {
                    unchanged = true;
                }
                // Write-only, reserved and not implemented registers read as ones, and so does a wrong access
                if (!write && (violation || (unchanged && address != kSave && address != kRestore))) CHECK_EQ(value, 0xffff);
                if (unchanged) CHECK_EQ(same(stateOf(d), state), 1);
                CHECK_EQ(d.read16(kResponse) == 0x1d0d, violation);
                if (violation) {
                    CHECK_EQ(same(stateOf(d).fpu, afterAbort), 1);
                    // It stays until the write to the control register
                    d.write16(kCommand, 0);
                    CHECK_EQ(d.read16(kResponse), 0x1d0d);
                    d.write16(kControl, 0);
                    CHECK_EQ(d.read16(kResponse), 0x0802);
                }
            }
        }
        if (failures != before) printf("  in: %s\n", t.name);
    }
}

void testExceptions() {
    Mc68881 d;
    writeFpcr(d, 0x0400); // divide by zero
    loadLong(d, 0, 1);
    loadLong(d, 1, 0);
    d.write16(kCommand, 0x0420); // FDIV FP1,FP0
    CHECK_EQ(d.read16(kResponse), 0x4900);
    writeLong(d, kAddress, 0x123456);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    // Moves of control registers do not report the exception, the next arithmetic instruction does, before it does
    // anything. It is reported again without an acknowledge.
    writeFpcr(d, 0x0400);
    for (int i = 0; i < 3; i++) {
        d.write16(i == 1 ? kCondition : kCommand, i == 2 ? 0x2000 : 0x0000); // also before a line F exception
        CHECK_EQ(d.read16(kResponse), 0x1c32);
    }
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x123456);
    d.write16(kControl, 0);
    d.write16(kCommand, 0x2000);
    CHECK_EQ(d.read16(kResponse), 0x5c0b);
    // The address may be left out (UM 7-7)
    d.write16(kControl, 0);
    d.write16(kCommand, 0x0422);
    CHECK_EQ(d.read16(kResponse), 0x4900);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x123456);

    // BSUN
    d.reset();
    d.write16(kCommand, 0x9800); // FPCR and FPSR
    CHECK_EQ(d.read16(kResponse), 0x9608);
    writeLong(d, kOperand, 0x8000);
    writeLong(d, kOperand, 0x01000000);
    d.write16(kCondition, 0x12);
    CHECK_EQ(d.read16(kResponse), 0x5c30);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0);
    writeLong(d, kAddress, 0x2468);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x2468);

    // An exception that software made pending (UM 6-33): BSUN before an instruction that cannot cause it
    Mc68881State made = stateOf(d);
    made.phase = 0;
    made.fpu.pending = 1;
    CHECK_EQ(d.loadState(made), true);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x1c30);

    // FMOVE to memory: the operand first, then the exception
    d.reset();
    writeFpcr(d, 0x2000);
    loadLong(d, 0, 300);
    d.write16(kCommand, 0x7800); // FMOVE.B FP0,<ea>
    CHECK_EQ(d.read16(kResponse), 0xc900);
    CHECK_EQ(d.read16(kResponse), 0xb101);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    CHECK_EQ(d.read16(kOperand), 0x7f00);
    CHECK_EQ(d.read16(kResponse), 0x1d34);
    CHECK_EQ(stateOf(d).fpu.fpsr, 0x2080);
    d.write16(kCommand, 0x0000); // accepted without an acknowledge, and nothing is pending
    CHECK_EQ(d.read16(kResponse), 0x4900);
}

void testRestore() {
    Mc68881 d;
    CHECK_EQ(d.read16(kRestore), 0x0200);
    loadLong(d, 0, 7);
    CHECK_EQ(d.read16(kSave), 0x0200);
    d.write16(kCommand, 0x4000);
    d.read16(kResponse);
    d.write16(kRestore, 0x1f18); // an idle frame: not known yet. It ends the dialog
    CHECK_EQ(d.read16(kRestore), 0x0200);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x4001);
    d.write16(kRestore, 0x0018); // the lower byte of a null frame does not matter (UM Table 6-6)
    CHECK_EQ(d.read16(kRestore), 0x0018);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x7fff);
    CHECK_EQ(d.read16(kSave), 0);
    Mc68881 copy;
    CHECK_EQ(copy.loadState(stateOf(d)), true);
    CHECK_EQ(copy.read16(kRestore), 0x0018);
    d.write16(kRestore, 0x0118);
    CHECK_EQ(d.read16(kRestore), 0x0200);
    // A save ends a command that was not started
    d.write16(kCommand, 0x4000);
    CHECK_EQ(d.read16(kSave), 0);
    CHECK_EQ(d.read16(kResponse), 0x0802);
}

// Byte accesses as the comment in mc68881.h says: every one is an access to the whole register
struct ByteBus {
    Mc68881& d;
    uint8_t read8(uint32_t address) {
        return (uint8_t)(address & 1 ? d.read16(address) : d.read16(address) >> 8);
    }
    void write8(uint32_t address, uint8_t value) { d.write16(address, (uint16_t)(value * 0x0101)); }
};

void testBytes() {
    Mc68881 d;
    ByteBus bus = {d};
    loadLong(d, 0, 5);
    // A read of either byte of the response register moves the dialog on. The other byte then belongs to the next
    // response, so a driver has to read the word
    for (uint32_t byte = 0; byte < 2; byte++) {
        d.write16(kCommand, 0x5800); // FMOVE.B <ea>,FP0
        CHECK_EQ(bus.read8(kResponse + byte), byte ? 0x01 : 0x95);
        CHECK_EQ(d.read16(kResponse), 0x8900);
        bus.write8(kOperand + byte, 0xfe); // one byte is the whole operand, on either half of the bus
        CHECK_EQ(bus.read8(kResponse), 0x09);
        CHECK_EQ(bus.read8(kResponse + 1), 0x02);
        d.write16(kCommand, 0x7800); // FMOVE.B FP0,<ea>
        CHECK_EQ(bus.read8(kResponse), 0x89);
        CHECK_EQ(bus.read8(kResponse + 1), 0x01);
        CHECK_EQ(bus.read8(kOperand), 0xfe);
        CHECK_EQ(d.read16(kResponse), 0x0802);
    }
    // While nothing changes, two byte reads give the word
    d.write16(kCommand, 0x2000);
    CHECK_EQ(bus.read8(kResponse), 0x5c);
    CHECK_EQ(bus.read8(kResponse + 1), 0x0b);
    bus.write8(kControl + 1, 0); // any access to the control register counts
    CHECK_EQ(d.read16(kResponse), 0x0802);
}

// The half with the last byte completes a long word
void testHalves() {
    Mc68881 d;
    d.write16(kCommand, 0x4000); // FMOVE.L <ea>,FP0
    d.read16(kResponse);
    d.write16(kOperand, 0x1111);
    d.write16(kOperand, 0x0001); // again: replaces it
    CHECK_EQ(d.read16(kResponse), 0x8900);
    d.write16(kOperand + 2, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x3fff + 16);
    d.write16(kCommand, 0x4000);
    d.read16(kResponse);
    d.write16(kOperand + 2, 0x0004); // without the upper half, which is then 0
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x3fff + 2);
    d.write16(kCommand, 0x5000); // a word: the lower half does nothing
    d.read16(kResponse);
    d.write16(kOperand + 2, 0x7777);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    d.write16(kOperand, 0x0008);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x3fff + 3);
    d.write16(kCommand, 0x6000);
    d.read16(kResponse);
    d.read16(kResponse);
    CHECK_EQ(d.read16(kOperand), 0);
    CHECK_EQ(d.read16(kOperand), 0);
    CHECK_EQ(readLong(d, kOperand), 8);
    CHECK_EQ(d.read16(kResponse), 0x0802);
}

// FMOVEM with values and bus accesses written out
void testRegisters() {
    Mc68881 d;
    d.write16(kCommand, 0xd810); // FMOVEM.X (An)+,D1: the list $A0 is FP0 and FP2
    CHECK_EQ(d.read16(kResponse), 0x8c01);
    writeLong(d, kOperand, 0x123456a0);
    CHECK_EQ(d.read16(kResponse), 0x810c);
    CHECK_EQ(d.read16(kSelect), 0xa000);
    static const uint32_t kValues[] = {0x3fff0000, 0x80000000, 0, 0xc0000000, 0xa0000000, 1};
    for (int i = 0; i < 6; i++) {
        CHECK_EQ(d.read16(kResponse), 0x8900);
        writeLong(d, kOperand, kValues[i]);
        const FpuState s = stateOf(d).fpu; // each register changes with its last long word
        CHECK_EQ(s.fp[0].signExp, i < 2 ? 0x7fff : 0x3fff);
        CHECK_EQ(s.fp[2].signExp, i < 5 ? 0x7fff : 0xc000);
        CHECK_EQ(s.fp[1].signExp, 0x7fff);
    }
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(stateOf(d).fpu.fp[2].mant, 0xa000000000000001ULL);
    d.write16(kCommand, 0xe005); // FMOVEM.X FP0/FP2,-(An): in this order of the list FP2 comes first
    CHECK_EQ(d.read16(kResponse), 0xa10c);
    CHECK_EQ(d.read16(kSelect), 0x0500);
    for (int i = 0; i < 6; i++) CHECK_EQ(readLong(d, kOperand), kValues[(i + 3) % 6]);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    // An abort after the first register: that one stays
    d.write16(kCommand, 0xd0c0); // FP0 and FP1
    d.read16(kResponse);
    d.read16(kSelect);
    for (int i = 0; i < 4; i++) writeLong(d, kOperand, 0);
    d.write16(kControl, 1);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0);
    CHECK_EQ(stateOf(d).fpu.fp[1].signExp, 0x7fff);
}

// Every state that loadState() accepts can go on with any accesses (sanitizers), and stays one that can be loaded
void testArbitraryStates() {
    uint32_t random = 9;
    const auto next = [&random] { return (random = random * 1103515245 + 12345) >> 8; };
    int accepted = 0;
    for (int i = 0; i < 100000 && failures < 10; i++) {
        Mc68881State s = stateOf(Mc68881());
        s.phase = (uint8_t)(next() % 11);
        s.longs = (uint8_t)(next() % 4);
        s.registers = (uint8_t)(next() % 10);
        s.word = (uint16_t)next();
        s.dn = next();
        if (next() % 2) s.vector = 52;
        s.primitive = 0x1d34;
        s.fpsr = next() & 0x0ffffff8;
        s.fpu.fpcr = next() & 0xfff0;
        s.fpu.pending = next() % 4 == 0;
        s.fpu.fpsr = next() & 0xfff8;
        s.fpu.used = next() % 2;
        Mc68881 d;
        if (!d.loadState(s)) continue;
        accepted++;
        for (int j = 0; j < 40; j++) {
            // Mostly the access that the phase expects, so that the dialogs go on, else any access
            const uint32_t r = next();
            const uint8_t phase = stateOf(d).phase;
            uint32_t address = r & 8 ? kResponse : kOperand + (j & 1) * 2;
            bool write = address != kResponse && phase != 10;
            if ((r & 7) == 0) {
                address = r >> 4 & 0x1e;
                write = r >> 3 & 1;
            } else if (phase == 8) {
                address = kSelect;
                write = false;
            }
            if (write) {
                d.write16(address, (uint16_t)(r >> 9));
            } else {
                d.read16(address);
            }
            Mc68881 copy;
            CHECK_EQ(copy.loadState(stateOf(d)), true);
        }
    }
    CHECK_EQ(accepted > 10000, 1);
}

void testState() {
    // After every access of generated dialogs, a copy made with saveState() and loadState() goes on in the same way
    Mc68881 a;
    uint32_t random = 1;
    for (int i = 0; i < 200000 && failures < 10; i++) {
        random = random * 1103515245 + 12345;
        const uint32_t r = random >> 8;
        static const uint8_t kReads[] = {0x00, 0x00, 0x00, 0x10, 0x12, 0x14};
        static const uint8_t kWrites[] = {0x0a, 0x0a, 0x0e, 0x02, 0x10, 0x12};
        const Mc68881State s = stateOf(a);
        Mc68881 b;
        CHECK_EQ(b.loadState(s), true);
        CHECK_EQ(same(stateOf(b), s), 1);
        // Mostly what the phase expects, so that the dialogs get to their end
        uint32_t address = 0x00;
        bool write = false;
        if (s.phase >= 7 && (r & 7)) {
            write = s.phase == 7 || s.phase == 9;
            address = s.phase == 8 ? 0x14 : 0x10 + (r >> 3 & 2);
        } else if (s.phase <= 2 || (r & 7) == 0) {
            write = (r >> 8 & 3) != 0;
            address = write ? kWrites[(r >> 10) % 6] : kReads[(r >> 10) % 6];
        }
        const uint16_t value = (uint16_t)(random >> 15);
        if (write) {
            a.write16(address, value);
            b.write16(address, value);
        } else {
            const uint16_t x = a.read16(address);
            CHECK_EQ(b.read16(address), x);
        }
        CHECK_EQ(same(stateOf(a), stateOf(b)), 1);
    }

    // Values that are not valid
    const auto rejected = [](Mc68881State s) {
        Mc68881 d;
        loadLong(d, 0, 5);
        const Mc68881State old = stateOf(d);
        return !d.loadState(s) && same(stateOf(d), old);
    };
    const Mc68881State good = stateOf(Mc68881());
    Mc68881State s = good;
    s.version++;
    CHECK_EQ(rejected(s), 1);
    s = good;
    s.fpu.fpcr = 1;
    CHECK_EQ(rejected(s), 1);
    s = good;
    s.fpu.fpsr = 1;
    CHECK_EQ(rejected(s), 1);
    s = good;
    s.fpsr = 1; // comes back with an abort
    CHECK_EQ(rejected(s), 1);
    // In the middle of a dialog nothing is pending, except for FMOVEM and the moves of control registers
    s = good;
    s.phase = 7;
    s.word = 0x7c00;
    s.fpu.fpcr = s.fpu.fpsr = 0x8000;
    CHECK_EQ(rejected(s), 0);
    s.fpu.pending = 1;
    CHECK_EQ(rejected(s), 1);
    s.phase = 3;
    CHECK_EQ(rejected(s), 0);
    s.phase = 7;
    s.word = 0xf800;
    CHECK_EQ(rejected(s), 0);
    // The position in the list from an earlier state does not matter before the transfer
    s = good;
    s.phase = 8;
    s.word = 0xd001;
    s.registers = 8;
    Mc68881 d;
    CHECK_EQ(d.loadState(s), true);
    CHECK_EQ(d.read16(kSelect), 0x0100);
    CHECK_EQ(stateOf(d).registers, 0);
    s = good;
    s.phase = 11;
    CHECK_EQ(rejected(s), 1);
    static const int kVectors[] = {1, 48, 55};
    for (int v : kVectors) {
        s = good;
        s.vector = (uint8_t)v;
        CHECK_EQ(rejected(s), 1);
        s.word = 0x6000;
        s.phase = 6;
        CHECK_EQ(rejected(s), 1);
    }
    static const struct {
        uint16_t primitive;
        bool valid;
    } kPrimitives[] = {{0x1d0d, true}, {0x5c0b, true}, {0x5c30, true}, {0x1c31, true}, {0x1d36, true}, {0x1c30, true},
                       {0x1d30, false}, {0x1c37, false}, {0x1e31, false}, {0x5c31, false}, {0x0000, false},
                       {0x9c31, false}, {0x1cb1, false}};
    for (const auto& p : kPrimitives) {
        s = good;
        s.phase = 2;
        s.primitive = p.primitive;
        CHECK_EQ(rejected(s), !p.valid);
    }
    // Phases with the command words they can belong to
    static const struct {
        uint8_t phase;
        uint16_t word;
        uint8_t longs, registers;
        bool valid;
    } kStates[] = {
        {5, 0x7c00, 1, 0, true},  {5, 0x6000, 0, 0, false}, {5, 0xf800, 0, 0, false},  // k-factor written
        {6, 0x6000, 0, 0, true},  {6, 0xf800, 1, 0, true},  {6, 0xd800, 1, 0, true},   // request
        {6, 0xf000, 0, 0, false}, {6, 0x4000, 0, 0, false},
        {7, 0x7c00, 0, 0, true},  {7, 0xf800, 0, 0, true},  {7, 0x7c00, 1, 0, false},  // Dn
        {7, 0x6000, 0, 0, false},
        {8, 0xf000, 0, 0, true},  {8, 0xd000, 0, 0, true},  {8, 0x6000, 0, 0, false},  // register list
        {9, 0x4800, 2, 0, true},  {9, 0x4800, 3, 0, false}, {9, 0x5800, 1, 0, false},  // operand to the FPU
        {9, 0x9c00, 2, 0, true},  {9, 0x8000, 1, 0, false}, {9, 0xd003, 2, 1, true},
        {9, 0xd003, 0, 2, false}, {9, 0xd000, 0, 0, false}, {9, 0x6000, 0, 0, false},
        {10, 0x6800, 2, 0, true}, {10, 0x6800, 3, 0, false}, {10, 0xbc00, 2, 0, true}, // operand from the FPU
        {10, 0xf003, 2, 1, true}, {10, 0xf003, 0, 2, false}, {10, 0x4000, 0, 0, false},
    };
    for (const auto& t : kStates) {
        s = good;
        s.phase = t.phase;
        s.word = t.word;
        s.longs = t.longs;
        s.registers = t.registers;
        CHECK_EQ(rejected(s), !t.valid);
    }
}

} // namespace

int main() {
    testReset();
    testFirstResponse();
    testInstructions();
    testAccesses();
    testExceptions();
    testRestore();
    testBytes();
    testHalves();
    testRegisters();
    testArbitraryStates();
    testState();
    CHECK_EQ(mc68881_sequence::checksum(mc68881_sequence::kSteps), mc68881_sequence::kChecksum);
    printf(failures ? "%d failures\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
