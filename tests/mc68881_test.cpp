// Tests of src/mc68881.cpp, the MC68881 as a peripheral on a 16-bit bus, with cases derived from the MC68881/MC68882
// User's Manual (UM).
#include <stdio.h>
#include <string.h>

#include <vector>

#include "fpu_codes_cases.h"
#include "mc68881_sequence.h"

using namespace m68k::fpu;
using m68k::FpuModel;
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
    return a.version == b.version && a.model == b.model && same(a.fpu, b.fpu) && a.phase == b.phase &&
           a.longs == b.longs && a.registers == b.registers && a.vector == b.vector && a.address == b.address &&
           a.word == b.word && a.primitive == b.primitive && a.restore == b.restore && a.dn == b.dn &&
           a.data[0] == b.data[0] && a.data[1] == b.data[1] && a.data[2] == b.data[2] && a.fpsr == b.fpsr &&
           a.frameLongs == b.frameLongs && a.clocks == b.clocks &&
           a.waitClocks == b.waitClocks && a.written == b.written && a.moved == b.moved && memcmp(a.frame, b.frame, sizeof a.frame) == 0;
}

void writeLong(Mc68881& d, uint32_t address, uint32_t value) {
    d.write16(address, (uint16_t)(value >> 16));
    d.write16(address + 2, (uint16_t)value);
}

uint32_t readLong(Mc68881& d, uint32_t address) {
    const uint32_t upper = d.read16(address);
    return upper << 16 | d.read16(address + 2);
}

// Reads the response, and writes the address of the instruction if the MC68882 insists on it
uint16_t respond(Mc68881& d) {
    const uint16_t r = d.read16(kResponse);
    if ((r & 0x4000) && stateOf(d).model == FpuModel::MC68882) writeLong(d, kAddress, 0x1234);
    return r;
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
    respond(d);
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
            CHECK_EQ(d.loadState(state), true);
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

// FSAVE and FRESTORE as a 68020 does them (UM 6-35 to 6-37). The first long word has the format word.
int saveFrame(Mc68881& d, uint32_t frame[54]) {
    const uint16_t format = d.read16(kSave);
    frame[0] = (uint32_t)format << 16;
    const int longs = format >> 8 ? (format & 0xff) / 4 : 0;
    for (int i = longs; i > 0; i--) frame[i] = readLong(d, kOperand);
    return longs;
}

bool restoreFrame(Mc68881& d, const uint32_t frame[54]) {
    const uint16_t format = (uint16_t)(frame[0] >> 16);
    d.write16(kRestore, format);
    if (d.read16(kRestore) != format) return false;
    const int longs = format >> 8 ? (format & 0xff) / 4 : 0;
    for (int i = 1; i <= longs; i++) writeLong(d, kOperand, frame[i]);
    return true;
}

// The handler that the MC68882 needs (UM Figure 5-6)
void clearException(Mc68881& d) {
    uint32_t f[54];
    const int longs = saveFrame(d, f);
    if (longs) f[longs] |= 0x08000000;
    CHECK_EQ(restoreFrame(d, f), true);
}

// Whole instructions with a driver that follows the responses, against Fpu. clocks: that pass with each access, or 0
// without execution times
// The commands that differ only in the destination register, the constant of FMOVECR, the k-factor or the register list,
// as one number. For arithmetic it has the operation and the format, or the register, of the source.
int commandKind(const Command& c) {
    const bool arithmetic = (c.transfer == kNoTransfer && c.word >> 10 != 0x17) || c.transfer == kOperandIn;
    return (c.word >> 10) << 7 | (arithmetic ? c.word & 0x7f : 0);
}

void testInstructions(FpuModel model, uint32_t clocks) {
    Mc68881 device(model);
    device.setTiming(clocks != 0);
    Fpu fpu;
    Driver driver(device);
    driver.clocks = clocks;
    fpu_sequence::Generator g(3);
    uint32_t in[24];
    for (uint32_t& v : in) v = 0;
    int counts[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    std::vector<bool> executed(64 * 128);
    for (int i = 0; i < (clocks ? 30000 : 100000) && failures < 10; i++) {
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
        if (!s.conditional && !exception) executed[commandKind(c)] = true;
        if (exception) {
            CHECK_EQ(device.read16(kResponse), r); // stays until the acknowledge
            device.write16(kControl, 2);
            if (model == FpuModel::MC68882) clearException(device);
            fpu.acknowledgeException();
        }
        CHECK_EQ(same(stateOf(device).fpu, [&fpu] { FpuState f; fpu.saveState(f); return f; }()), 1);
        // After a request without CA the response was not read yet, and with execution times the FPU may be busy. Often
        // the next command comes before that is over.
        if (clocks && i % 4) {
            counts[5] += stateOf(device).clocks != 0;
            continue;
        }
        if (stateOf(device).phase == 1) CHECK_EQ(device.read16(kResponse), 0x0900);
        while (stateOf(device).clocks) {
            CHECK_EQ(device.read16(kResponse), 0x0900);
            device.addCycles(clocks);
        }
        CHECK_EQ(device.read16(kResponse), 0x0802);
        CHECK_EQ(same(stateOf(device).fpu, [&fpu] { FpuState f; fpu.saveState(f); return f; }()), 1);
    }
    for (int i = 0; i < 5; i++) CHECK_EQ(counts[i] > 50, 1);
    // Every kind of command that is not illegal was executed to the end
    std::vector<bool> kinds(64 * 128);
    int missing = 0;
    for (int word = 0; word < 0x10000; word++) {
        const Command c = fpu.decode((uint16_t)word);
        if (c.transfer == kIllegal || kinds[commandKind(c)]) continue;
        kinds[commandKind(c)] = true;
        missing += !executed[commandKind(c)];
    }
    CHECK_EQ(missing, 0);
    if (clocks < 1000) CHECK_EQ(counts[5] > 50, clocks != 0);
    CHECK_EQ(driver.waits > 10000, clocks != 0 && clocks < 1000);
}

// The execution times of the MC68881: every response while it is busy, and the clock at which it is ready
void testTiming() {
    Mc68881 d;
    const auto busyFor = [&d](uint32_t clocks) { CHECK_EQ(stateOf(d).clocks, clocks); };
    const auto waitFor = [&d](uint32_t clocks) { CHECK_EQ(stateOf(d).waitClocks, clocks); };
    // Without setTiming()
    loadLong(d, 0, 3);
    busyFor(0);
    d.addCycles(5);
    CHECK_EQ(d.read16(kResponse), 0x0802);

    d.setTiming(true);
    d.write16(kCommand, 0x4080); // FMOVE.L #1,FP1: 3 for the transfer, 22 + 2 + 6
    CHECK_EQ(d.read16(kResponse), 0x9504);
    busyFor(0);
    writeLong(d, kOperand, 1);
    busyFor(33);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    d.addCycles(32);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    d.addCycles(1);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    d.addCycles(100);
    busyFor(0);

    d.write16(kCommand, 0x5480); // FMOVE.D: 5 for the transfer, 14 + 2 + 6
    CHECK_EQ(d.read16(kResponse), 0x9608);
    writeLong(d, kOperand, 0x3ff00000);
    writeLong(d, kOperand, 0);
    busyFor(27);
    // The next command waits until the FPU is ready, whatever it is
    const struct {
        uint32_t address;
        uint16_t word, response;
    } kNext[] = {{kCommand, 0x0080, 0x0900}, {kCondition, 0x0f, 0x0801}, {kCommand, 0x6000, 0x8900},
                 {kCommand, 0xb000, 0xb104}, {kCommand, 0x9000, 0x9504}, {kCommand, 0xf001, 0xa10c},
                 {kCommand, 0x2000, 0x5c0b}, {kCommand, 0xf820, 0x8c02},
                 {kCommand, 0x4400, 0x9504}};
    for (const auto& n : kNext) {
        Mc68881 copy;
        copy.setTiming(true);
        CHECK_EQ(copy.loadState(stateOf(d)), true);
        copy.write16(n.address, n.word);
        CHECK_EQ(copy.read16(kResponse), 0x8900);
        copy.addCycles(26);
        CHECK_EQ(copy.read16(kResponse), 0x8900);
        CHECK_EQ(copy.read16(kSave), 0x0100); // also FSAVE
        CHECK_EQ(copy.read16(kResponse), 0x8900);
        copy.addCycles(1);
        Mc68881 other;
        CHECK_EQ(other.loadState(stateOf(copy)), true);
        CHECK_EQ(copy.read16(kResponse), n.response);
        // An idle frame with the command
        CHECK_EQ(other.read16(kSave), 0x1f18);
    }
    {
        // Without setTiming(), a state loses the rest of the time
        Mc68881 copy;
        CHECK_EQ(copy.loadState(stateOf(d)), true);
        CHECK_EQ(copy.read16(kResponse), 0x0900);
        CHECK_EQ(copy.read16(kResponse), 0x0802);
    }
    d.setTiming(false);
    busyFor(0);
    d.setTiming(true);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(d.read16(kResponse), 0x0802);

    // A store: come again during the conversion, and no time for the transfer
    d.write16(kCommand, 0x6080); // FMOVE.L FP1,<ea>
    CHECK_EQ(d.read16(kResponse), 0x8900);
    waitFor(50);
    busyFor(0);
    d.addCycles(49);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    CHECK_EQ(d.read16(kSave), 0x0100);
    d.addCycles(1);
    CHECK_EQ(d.read16(kResponse), 0xb104);
    CHECK_EQ(readLong(d, kOperand), 1);
    busyFor(0);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    d.write16(kCommand, 0x7c90); // FMOVE.P FP1,<ea>{D1}
    CHECK_EQ(d.read16(kResponse), 0x8c01);
    writeLong(d, kOperand, 17);
    waitFor(1942);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    d.addCycles(2000);
    CHECK_EQ(d.read16(kResponse), 0xb20c);
    // The operand register before the request is a protocol violation, also while the FPU is busy
    d.write16(kControl, 1);
    d.write16(kCommand, 0x6080);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    d.read16(kOperand);
    waitFor(0);
    CHECK_EQ(d.read16(kResponse), 0x1d0d);
    d.write16(kControl, 1);

    // No time: conditions, moves of control registers, FMOVEM
    d.write16(kCondition, 0x0f);
    CHECK_EQ(d.read16(kResponse), 0x0801);
    busyFor(0);
    writeFpcr(d, 0);
    d.write16(kCommand, 0xd080);
    CHECK_EQ(d.read16(kResponse), 0x810c);
    d.read16(kSelect);
    for (int i = 0; i < 3; i++) writeLong(d, kOperand, 0);
    CHECK_EQ(d.read16(kResponse), 0x0802);
}

// The total times of UM Table 8-3 for the MC68882, for typical operands. The part of the CPU is subtracted: until the
// first response to the command (11 clocks), or until the last write of the operand.
void testTiming82() {
    enum { kAny, kSmall, kNoInteger };
    static const struct {
        uint8_t operation, operand;
        uint16_t reg, integer, single, packed;
    } kTotals[] = {
        {0x18, kAny, 38, 68, 51, 893},         // FABS
        {0x1c, kSmall, 628, 658, 641, 1483},   // FACOS
        {0x22, kAny, 56, 94, 69, 909},         // FADD
        {0x0c, kSmall, 584, 614, 597, 1439},   // FASIN
        {0x0a, kAny, 406, 436, 419, 1261},     // FATAN
        {0x0d, kSmall, 696, 726, 709, 1551},   // FATANH
        {0x38, kAny, 38, 76, 51, 891},         // FCMP
        {0x1d, kAny, 394, 424, 407, 1249},     // FCOS
        {0x19, kAny, 610, 640, 623, 1465},     // FCOSH
        {0x20, kAny, 108, 146, 121, 961},      // FDIV
        {0x10, kAny, 500, 530, 513, 1355},     // FETOX
        {0x08, kAny, 548, 578, 561, 1403},     // FETOXM1
        {0x1e, kAny, 48, 78, 61, 903},         // FGETEXP
        {0x1f, kAny, 34, 64, 47, 889},         // FGETMAN
        {0x01, kNoInteger, 58, 88, 71, 913},   // FINT
        {0x03, kNoInteger, 58, 88, 71, 913},   // FINTRZ
        {0x14, kAny, 528, 558, 541, 1383},     // FLOGN
        {0x06, kAny, 574, 604, 587, 1429},     // FLOGNP1
        {0x15, kAny, 584, 614, 597, 1439},     // FLOG10
        {0x16, kAny, 584, 614, 597, 1439},     // FLOG2
        {0x21, kAny, 75, 113, 88, 928},        // FMOD
        {0x23, kAny, 76, 114, 89, 929},        // FMUL
        {0x1a, kAny, 38, 68, 51, 893},         // FNEG
        {0x25, kAny, 105, 143, 118, 958},      // FREM
        {0x26, kAny, 46, 84, 59, 899},         // FSCALE
        {0x24, kAny, 74, 112, 87, 927},        // FSGLDIV
        {0x27, kAny, 64, 102, 77, 917},        // FSGLMUL
        {0x0e, kAny, 394, 424, 407, 1249},     // FSIN
        {0x33, kAny, 454, 484, 467, 1309},     // FSINCOS
        {0x02, kAny, 690, 720, 703, 1545},     // FSINH
        {0x04, kAny, 110, 140, 123, 965},      // FSQRT
        {0x28, kAny, 56, 94, 69, 909},         // FSUB
        {0x0f, kAny, 476, 506, 489, 1331},     // FTAN
        {0x09, kAny, 664, 694, 677, 1519},     // FTANH
        {0x12, kAny, 570, 600, 583, 1425},     // FTENTOX
        {0x3a, kAny, 36, 66, 49, 891},         // FTST
        {0x11, kAny, 570, 600, 583, 1425},     // FTWOTOX
        {0x00, kAny, 21, 48, 34, 891},         // FMOVE to an FP register
    };
    // Formats L, S, X, P, D: the operand 3 (L), 2.5 or 0.5, and the clocks until its last write
    static const struct {
        int format, longs;
        uint32_t operand[3], small[3];
        uint32_t start, more; // more: than the total for S
    } kFormats[] = {{0, 1, {3, 0, 0}, {0, 0, 0}, 27, 0},
                    {1, 1, {0x40200000, 0, 0}, {0x3f000000, 0, 0}, 25, 0},
                    {5, 2, {0x40040000, 0, 0}, {0x3fe00000, 0, 0}, 31, 6},
                    {2, 3, {0x40000000, 0xa0000000, 0}, {0x3ffe0000, 0x80000000, 0}, 37, 12},
                    {3, 3, {0x00000002, 0x50000000, 0}, {0x40010005, 0, 0}, 37, 0}};
    for (const auto& t : kTotals) {
        for (int format = -1; format < 5; format++) {
            if (format == 0 && t.operand != kAny) continue;
            Mc68881State s = stateOf(Mc68881(FpuModel::MC68882));
            const bool small = t.operand == kSmall;
            s.fpu.fp[1] = {0x4000, 0xc000000000000000ULL}; // 3
            s.fpu.fp[2] = small ? m68k::FpuExtended{0x3ffe, 0x8000000000000000ULL} : m68k::FpuExtended{0x4000, 0xa000000000000000ULL};
            Mc68881 d(FpuModel::MC68882);
            d.setTiming(true);
            CHECK_EQ(d.loadState(s), true);
            if (format < 0) {
                d.write16(kCommand, (uint16_t)(0x0880 | t.operation));
                CHECK_EQ(d.read16(kResponse), 0x0900);
                CHECK_EQ(stateOf(d).clocks, t.reg - 11);
                CHECK_EQ(stateOf(d).waitClocks, t.operation ? 17 - 11 : 21 - 11); // the head, UM Table 8-3
                continue;
            }
            const auto& f = kFormats[format];
            d.write16(kCommand, (uint16_t)(0x4080 | f.format << 10 | t.operation));
            d.read16(kResponse);
            for (int i = 0; i < f.longs; i++) writeLong(d, kOperand, (small ? f.small : f.operand)[i]);
            const uint32_t total = f.format == 0 ? t.integer : f.format == 3 ? t.packed : t.single + f.more;
            CHECK_EQ(stateOf(d).clocks, total - f.start);
            const bool real = f.format != 0 && f.format != 3;
            CHECK_EQ(stateOf(d).waitClocks, !real ? 0 : t.operation ? 30 - 25 : 34 - 25); // the head
            CHECK_EQ(d.read16(kResponse), 0x0900);
        }
    }
}

// Clocks until an MC68882 that is busy can go on
struct Busy {
    uint32_t clocks, wait;
};

const uint32_t kThree[3] = {0x40400000, 0, 0};

// An MC68882 with FP0 = 2, FP1 = 3, FP2 = 5, FP3 = NAN, FP4 denormalized. FMUL FP1,FP0 has begun, and its operand is in
// the arithmetic unit: 59 clocks to go
void beginMultiplication(Mc68881& d, uint32_t fpcr = 0, uint16_t command = 0x0423) {
    Mc68881State s = stateOf(Mc68881(FpuModel::MC68882));
    s.fpu.fp[0] = {0x4000, 0x8000000000000000ULL};
    s.fpu.fp[1] = {0x4000, 0xc000000000000000ULL};
    s.fpu.fp[2] = {0x4001, 0xa000000000000000ULL};
    s.fpu.fp[3] = {0x7fff, 0xc000000000000000ULL};
    s.fpu.fp[4] = {0x0000, 0x4000000000000000ULL};
    s.fpu.fpcr = fpcr;
    d.setTiming(true);
    CHECK_EQ(d.loadState(s), true);
    d.write16(kCommand, command);
    respond(d);
    s = stateOf(d);
    CHECK_EQ(s.waitClocks, 6);
    s.waitClocks = 0;
    s.clocks = 59; // the same for each first command
    CHECK_EQ(d.loadState(s), true);
}

// The second instruction of the MC68882 while the first one is in its arithmetic unit (UM 5.1.1.2, Tables 5-1 to 5-5)
void testOverlap() {
    const struct {
        uint16_t word;     // of the second command
        uint32_t fpcr;
        uint16_t response; // to it, or 0x8900 if it waits
        Busy after;        // its operand, or its first response if there is none
        uint16_t first;    // the first command, or 0 for FMUL FP1,FP0
    } kCases[] = {
        // Partially concurrent: converted at once, then the arithmetic unit
        {0x44a2, 0, 0x1504, {59 + 20 + 19, 59}, 0},    // FADD.S <ea>,FP1
        {0x4422, 0, 0x1504, {59 + 20 + 19, 59}, 0},    // FADD.S <ea>,FP0
        {0x08a2, 0, 0x0900, {59 + 20 + 19, 59}, 0},    // FADD FP2,FP1
        {0x00a2, 0, 0x0900, {59 + 20 + 19, 59}, 0},    // FADD FP0,FP1
        {0x443a, 0, 0x1504, {59 + 8 + 11, 59}, 0},     // FTST.S
        // Integers wait with their operand
        {0x40a2, 0, 0x9504, {59 + 24 + 20 + 6 + 14, 59}, 0}, // FADD.L <ea>,FP1
        {0x4100, 0, 0x9504, {59 + 22 + 2 + 6 - 12, 59}, 0},  // FMOVE.L <ea>,FP2
        // FMOVE without the arithmetic unit
        {0x4500, 0, 0x1504, {59, 9}, 0},               // FMOVE.S <ea>,FP2
        {0x4400, 0, 0x1504, {59 + 6, 59 + 6}, 0},      // FMOVE.S <ea>,FP0: the other one writes it
        {0x0900, 0, 0x0900, {59, 10}, 0},              // FMOVE FP2,FP2
        {0x0100, 0, 0x0900, {59 + 10, 59 + 10}, 0},    // FMOVE FP0,FP2
        {0x0800, 0, 0x0900, {59 + 10, 59 + 10}, 0},    // FMOVE FP2,FP0
        {0x0d00, 0, 0x0900, {59 + 18 + 28 - 14 + 11, 59}, 0}, // FMOVE FP3,FP2: a NAN
        {0x1100, 0, 0x0900, {59 + 30 + 2 + 34 - 14 + 11, 59}, 0}, // FMOVE FP4,FP2: denormalized
        {0x4500, 0x40, 0x1504, {59 + 2 + 24 + 11, 59}, 0}, // FMOVE.S <ea>,FP2, rounding to single
        {0x4500, 0x80, 0x1504, {59 + 2 + 24 + 11, 59}, 0}, // to double
        // What the first instruction writes
        {0x4500, 0, 0x1504, {59, 9}, 0x0438},          // FCMP FP1,FP0 writes nothing
        {0x4400, 0, 0x1504, {59, 9}, 0x0438},
        {0x4400, 0, 0x1504, {59, 9}, 0x043a},          // FTST FP1
        {0x4500, 0, 0x1504, {59 + 6, 59 + 6}, 0x0432}, // FSINCOS FP1,FP2:FP0
        {0x4400, 0, 0x1504, {59 + 6, 59 + 6}, 0x0432},
        {0x4480, 0, 0x1504, {59, 9}, 0x0432},
        {0x4780, 0, 0x1504, {59 + 6, 59 + 6}, 0x0437}, // FSINCOS FP1,FP7:FP0
        {0x4700, 0, 0x1504, {59, 9}, 0x0437},
        // No concurrency
        {0x4d22, 0, 0x8900, {0, 0}, 0},                // FADD.P <ea>,FP2
        {0x5d00, 0, 0x8900, {0, 0}, 0},                // FMOVECR
        {0x6100, 0, 0x8900, {0, 0}, 0},                // FMOVE.L FP2,<ea>
        {0x6d00, 0, 0x8900, {0, 0}, 0},                // FMOVE.P FP2,<ea>
        {0x9000, 0, 0x8900, {0, 0}, 0},                // FMOVE.L <ea>,FPCR
        {0xa800, 0, 0x8900, {0, 0}, 0},                // FMOVE.L FPSR,<ea>
        {0xd004, 0, 0x8900, {0, 0}, 0},                // FMOVEM
        {0xf004, 0, 0x8900, {0, 0}, 0},
        {0x2000, 0, 0x8900, {0, 0}, 0},                // not a command
        {0x44a2, 0x0400, 0x8900, {0, 0}, 0},           // an exception is enabled
        {0x0900, 0x8000, 0x8900, {0, 0}, 0},
    };
    for (const auto& t : kCases) {
        Mc68881 d(FpuModel::MC68882);
        if (t.first) {
            beginMultiplication(d, t.fpcr, t.first);
        } else {
            beginMultiplication(d, t.fpcr);
        }
        d.write16(kCommand, t.word);
        CHECK_EQ(d.read16(kResponse), t.response);
        if (t.response == 0x8900) {
            d.addCycles(58);
            CHECK_EQ(d.read16(kResponse), 0x8900);
            d.addCycles(1);
            CHECK_EQ(d.read16(kResponse) == 0x8900 && !stateOf(d).waitClocks, false);
            continue;
        }
        const int length = t.response & 0xff;
        if (t.response != 0x0900) writeLong(d, kOperand, length == 4 && (t.word >> 10 & 7) == 0 ? 3 : kThree[0]);
        CHECK_EQ(stateOf(d).clocks, t.after.clocks);
        CHECK_EQ(stateOf(d).waitClocks, t.after.wait);
        // An integer keeps the CPU until the arithmetic unit has it
        const bool integer = t.response == 0x9504;
        if (integer) {
            CHECK_EQ(d.read16(kResponse), 0x8900);
            d.addCycles(t.after.wait - 1);
            CHECK_EQ(d.read16(kResponse), 0x8900);
            d.addCycles(1);
            CHECK_EQ(d.read16(kResponse), 0x0900);
        } else {
            // The third instruction waits until the second one has left the conversion unit
            d.write16(kCommand, 0x0b18); // FABS FP2,FP6
            d.addCycles(t.after.wait - 1);
            CHECK_EQ(d.read16(kResponse), 0x8900);
            d.addCycles(1);
            CHECK_EQ(d.read16(kResponse), 0x0900);
        }
        d.addCycles(stateOf(d).clocks - 1);
        CHECK_EQ(d.read16(kResponse), 0x0900);
        d.addCycles(1);
        CHECK_EQ(d.read16(kResponse), 0x0802);
    }
    // An FMOVE in between does not change which registers the first instruction writes
    Mc68881 d(FpuModel::MC68882);
    beginMultiplication(d);
    d.write16(kCommand, 0x0900); // FMOVE FP2,FP2
    CHECK_EQ(d.read16(kResponse), 0x0900);
    d.addCycles(10);
    Mc68881 other(FpuModel::MC68882);
    other.setTiming(true);
    CHECK_EQ(other.loadState(stateOf(d)), true);
    d.write16(kCommand, 0x0980); // FMOVE FP2,FP3
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).waitClocks, 10);
    other.write16(kCommand, 0x0180); // FMOVE FP0,FP3
    CHECK_EQ(other.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(other).waitClocks, 49 + 10);

    // Conditions and FSAVE wait for everything
    beginMultiplication(d);
    d.write16(kCommand, 0x08a2);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    d.write16(kCondition, 0x0f);
    d.addCycles(59 + 38);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    CHECK_EQ(d.read16(kSave), 0x0100);
    d.addCycles(1);
    CHECK_EQ(d.read16(kResponse), 0x0801);

    // FMOVE to memory
    const struct {
        uint16_t word, request;
        uint32_t wait; // for the request
    } kStores[] = {{0x6500, 0x3104, 8},      // FMOVE.S FP2,<ea>
                   {0x7500, 0x3208, 8},      // FMOVE.D
                   {0x6900, 0x320c, 8},      // FMOVE.X
                   {0x6400, 0x3104, 59 + 8}, // FP0, which the other one writes
                   {0x6800, 0x320c, 59 + 8},
                   {0x6580, 0xb104, 59 + 22},  // a NAN
                   {0x7580, 0xb208, 59 + 22},
                   {0x6a00, 0xb20c, 59 + 56}}; // denormalized
    for (const auto& t : kStores) {
        beginMultiplication(d);
        d.write16(kCommand, t.word);
        CHECK_EQ(d.read16(kResponse), 0x8900);
        CHECK_EQ(stateOf(d).waitClocks, t.wait);
        CHECK_EQ(stateOf(d).clocks, 59);
        d.addCycles(t.wait - 1);
        CHECK_EQ(d.read16(kResponse), 0x8900);
        CHECK_EQ(d.read16(kSave), 0x0100);
        d.addCycles(1);
        CHECK_EQ(d.read16(kResponse), t.request);
        for (int i = t.request & 0xff; i > 0; i -= 4) readLong(d, kOperand);
        CHECK_EQ(d.read16(kResponse), t.wait < 59 ? 0x0900 : 0x0802);
        CHECK_EQ(stateOf(d).clocks, t.wait < 59 ? 59 - t.wait : 0);
    }
    // The other formats have no concurrency, but times of their own: 10 and 4 clocks more than on the MC68881
    const uint16_t kOthers[] = {0x6100, 0x6d11, 0x7d10};
    for (int i = 0; i < 3; i++) {
        beginMultiplication(d);
        d.addCycles(59);
        d.write16(kCommand, kOthers[i]);
        if (i == 2) { // the k-factor comes from a data register
            CHECK_EQ(d.read16(kResponse), 0x8c01);
            writeLong(d, kOperand, 17);
        }
        CHECK_EQ(d.read16(kResponse), 0x8900);
        CHECK_EQ(stateOf(d).waitClocks, i ? 1942 + 4 : 50 + 10);
    }
    beginMultiplication(d);
    d.addCycles(59);
    d.write16(kCommand, 0x5d00); // FMOVECR
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).clocks, 18 + 3);
}

// An abort and a protocol violation with two instructions in progress: FMUL FP1,FP0 and another one
void testOverlapAbort() {
    for (int violation = 0; violation < 2; violation++) {
        const uint16_t end = violation ? kSelect : kControl;
        Mc68881 d(FpuModel::MC68882);
        // Before the operand
        beginMultiplication(d);
        const uint32_t fpsr = stateOf(d).fpu.fpsr;
        d.write16(kCommand, 0x4522); // FADD.S <ea>,FP2
        CHECK_EQ(d.read16(kResponse), 0x1504);
        d.write16(end, 1);
        CHECK_EQ(stateOf(d).clocks, violation ? 0 : 59);
        CHECK_EQ(stateOf(d).fpu.fpsr, fpsr);
        // During FMOVE to memory, which clears INEX2 in the exception byte of FPSR
        beginMultiplication(d);
        d.write16(kCommand, 0x4522);
        d.read16(kResponse);
        writeLong(d, kOperand, 0x33800001); // 2^-24: FP2 is not a single any more
        d.addCycles(59);
        const Mc68881State s = stateOf(d);
        CHECK_EQ(s.clocks, 20 + 19);
        d.write16(kCommand, 0x6480); // FMOVE.S FP1,<ea>
        CHECK_EQ(d.read16(kResponse), 0x8900);
        CHECK_EQ(stateOf(d).waitClocks, 8);
        d.write16(end, 1);
        CHECK_EQ(stateOf(d).waitClocks, 0);
        CHECK_EQ(stateOf(d).clocks, violation ? 0 : 20 + 19);
        CHECK_EQ(stateOf(d).fpu.fpsr, s.fpu.fpsr);
        // After an FMOVE, to FP2 or to memory, that is complete before FMUL
        for (int out = 0; out < 2; out++) {
            beginMultiplication(d);
            Mc68881State t = stateOf(d);
            t.fpu.fp[1].mant |= 1; // not a single: the store sets INEX2
            CHECK_EQ(d.loadState(t), true);
            d.write16(kCommand, out ? 0x6480 : 0x4500); // FMOVE.S FP1,<ea>; FMOVE.S #0,FP2
            d.read16(kResponse);
            if (!out) writeLong(d, kOperand, 0);
            d.addCycles(9);
            if (out) {
                CHECK_EQ(d.read16(kResponse), 0x3104);
                readLong(d, kOperand);
            }
            Mc68881 copy(FpuModel::MC68882);
            copy.setTiming(true);
            const Mc68881State s = stateOf(d);
            CHECK_EQ(s.clocks, 50);
            CHECK_EQ(s.waitClocks, 0);
            CHECK_EQ(s.moved, 1);
            CHECK_EQ(s.fpu.fpsr != t.fpu.fpsr, 1);
            CHECK_EQ(copy.loadState(s), true);
            copy.write16(end, 1);
            CHECK_EQ(stateOf(copy).clocks, violation ? 0 : 50);
            CHECK_EQ(stateOf(copy).fpu.fpsr, s.fpu.fpsr);
        }
        // An integer that waits for the arithmetic unit: only the first instruction is left
        beginMultiplication(d);
        d.write16(kCommand, 0x40a0); // FDIV.L #0,FP1
        d.read16(kResponse);
        writeLong(d, kOperand, 0);
        CHECK_EQ(stateOf(d).fpu.fpsr, 0x02000410);
        d.write16(end, 1);
        CHECK_EQ(stateOf(d).clocks, violation ? 0 : 59);
        CHECK_EQ(stateOf(d).waitClocks, 0);
        CHECK_EQ(stateOf(d).fpu.fpsr, fpsr);
        if (!violation) {
            // It still writes FP0, and nothing writes FP1
            for (int n = 0; n < 2; n++) {
                Mc68881 copy(FpuModel::MC68882);
                copy.setTiming(true);
                CHECK_EQ(copy.loadState(stateOf(d)), true);
                copy.write16(kCommand, (uint16_t)(0x6400 | n << 7)); // FMOVE.S FPn,<ea>
                CHECK_EQ(copy.read16(kResponse), 0x8900);
                CHECK_EQ(stateOf(copy).waitClocks, n ? 8 : 59 + 8);
            }
        }
        // An S operand has no access left, so both complete
        beginMultiplication(d);
        d.write16(kCommand, 0x44a0);
        d.read16(kResponse);
        writeLong(d, kOperand, 0);
        const uint32_t clocks = stateOf(d).clocks;
        d.write16(end, 1);
        CHECK_EQ(stateOf(d).clocks, violation ? 0 : clocks);
        CHECK_EQ(stateOf(d).waitClocks, violation ? 0 : 59);
        CHECK_EQ(stateOf(d).fpu.fpsr, violation ? fpsr : 0x02000410);
    }
}

// The first instruction ends soon after the start of the second one, which still takes the time of its own
void testOverlapShort() {
    for (uint32_t left = 0; left <= 10; left++) {
        Mc68881 d(FpuModel::MC68882);
        beginMultiplication(d);
        d.addCycles(59 - left);
        d.write16(kCommand, 0x4400); // FMOVE.S <ea>,FP0
        d.read16(kResponse);
        writeLong(d, kOperand, 0);
        CHECK_EQ(stateOf(d).waitClocks, left > 3 ? left + 6 : 9);
        beginMultiplication(d);
        d.addCycles(59);
        d.write16(kCommand, 0x40a2); // FADD.L <ea>,FP1
        d.read16(kResponse);
        writeLong(d, kOperand, 1);
        const uint32_t alone = stateOf(d).clocks;
        beginMultiplication(d);
        d.addCycles(59 - left);
        d.write16(kCommand, 0x40a2);
        d.read16(kResponse);
        writeLong(d, kOperand, 1);
        CHECK_EQ(stateOf(d).clocks, left > 3 ? alone + left - 3 : alone);
    }
}

// The registers that an integer instruction writes count from the end of its dialog: the read of the response, or the
// next command
void testOverlapInteger() {
    for (int skip = 0; skip < 2; skip++) {
        for (int n = 0; n < 2; n++) {
            Mc68881 d(FpuModel::MC68882);
            beginMultiplication(d);
            d.write16(kCommand, 0x40a2); // FADD.L <ea>,FP1
            CHECK_EQ(d.read16(kResponse), 0x9504);
            writeLong(d, kOperand, 1);
            CHECK_EQ(stateOf(d).written, 1);
            d.addCycles(59);
            if (!skip) {
                CHECK_EQ(d.read16(kResponse), 0x0900);
                CHECK_EQ(stateOf(d).written, 2);
            }
            const uint32_t clocks = stateOf(d).clocks;
            d.write16(kCommand, (uint16_t)(0x6400 | n << 7)); // FMOVE.S FPn,<ea>
            CHECK_EQ(stateOf(d).written, 2);
            CHECK_EQ(d.read16(kResponse), 0x8900);
            CHECK_EQ(stateOf(d).waitClocks, n ? clocks + 8 : 8);
        }
    }
    // FMOVECR writes a register, also with bits 5-3 like those of FTST
    Mc68881 d(FpuModel::MC68882);
    d.setTiming(true);
    d.write16(kCommand, 0x5cba);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).written, 2);
    // The registers of other commands
    static const struct {
        uint16_t word;
        uint8_t written;
    } kCommands[] = {{0x41b0, 1 | 1 << 3}, {0x41b7, 1 << 3 | 1 << 7},              // FSINCOS.L
                     {0x41b8, 0}, {0x41ba, 0}, {0x1db8, 0}, {0x1da2, 1 << 3}, {0x1db1, 1 << 3 | 1 << 1}}; // FCMP, FTST
    for (const auto& c : kCommands) {
        Mc68881 e(FpuModel::MC68882);
        e.setTiming(true);
        e.write16(kCommand, c.word);
        if (e.read16(kResponse) == 0x9504) {
            writeLong(e, kOperand, 1);
            e.read16(kResponse);
        }
        CHECK_EQ(stateOf(e).written, c.written);
        CHECK_EQ(stateOf(e).clocks != 0, 1);
    }
}

// Saved states with two instructions in progress
void testOverlapState() {
    Mc68881 d(FpuModel::MC68882);
    beginMultiplication(d);
    d.write16(kCommand, 0x4522);
    CHECK_EQ(d.read16(kResponse), 0x1504);
    const Mc68881State transfer = stateOf(d);
    CHECK_EQ(transfer.written, 1);
    const auto accepted = [](const Mc68881State& s) {
        Mc68881 copy(s.model);
        copy.setTiming(true);
        return copy.loadState(s);
    };
    CHECK_EQ(accepted(transfer), true);
    Mc68881State out = transfer;
    out.phase = 10;
    out.word = 0x6500;
    CHECK_EQ(accepted(out), true);
    out.phase = 11; // FSAVE waits for the end of everything
    out.frameLongs = 14;
    CHECK_EQ(accepted(out), false);
    out.clocks = out.written = 0;
    CHECK_EQ(accepted(out), true);
    Mc68881State s = transfer;
    s.waitClocks = 1; // the operand is requested only when the conversion unit is free
    CHECK_EQ(accepted(s), false);
    s = transfer;
    s.fpu.fpcr = 0x0400; // no overlap
    CHECK_EQ(accepted(s), false);
    s = transfer;
    s.word = 0x9000; // FMOVE.L <ea>,FPCR never overlaps
    CHECK_EQ(accepted(s), false);
    s.clocks = 0;
    CHECK_EQ(accepted(s), false); // no register without an instruction
    s.written = 0;
    CHECK_EQ(accepted(s), true);
    s.waitClocks = 1;
    CHECK_EQ(accepted(s), false);
    s = transfer;
    s.phase = 9;
    s.written = 0;
    s.clocks = 0;
    s.waitClocks = 1;
    CHECK_EQ(accepted(s), false);
    // FMOVE to memory with the instruction address missing, and with a k-factor, which comes after the address
    s.phase = 6;
    s.word = 0x6500;
    s.address = 1;
    CHECK_EQ(accepted(s), true);
    s.word = 0x7d10;
    CHECK_EQ(accepted(s), false);
    s.address = 0;
    CHECK_EQ(accepted(s), true);
    s = transfer;
    s.phase = 0;
    s.waitClocks = s.clocks;
    CHECK_EQ(accepted(s), true);
    s.waitClocks++;
    CHECK_EQ(accepted(s), false);
    s = transfer;
    s.phase = 0;
    s.model = FpuModel::MC68881;
    CHECK_EQ(accepted(s), false);
    s.written = 0;
    CHECK_EQ(accepted(s), false);
    s.waitClocks = s.clocks;
    CHECK_EQ(accepted(s), true);
    // At most two registers (FSINCOS)
    for (int written = 0; written < 256; written++) {
        int bits = 0;
        for (int n = 0; n < 8; n++) bits += written >> n & 1;
        s = transfer;
        s.word = 0x4522;
        s.phase = 0;
        s.written = (uint8_t)written;
        CHECK_EQ(accepted(s), bits <= 2);
    }
    // The flag of a complete FMOVE, and no exception of an FMOVE to memory that overlaps
    s = transfer;
    s.phase = 0;
    s.moved = 1;
    CHECK_EQ(accepted(s), true);
    s.moved = 2;
    CHECK_EQ(accepted(s), false);
    s.moved = 1;
    s.phase = 1;
    s.word = 0x4100;
    CHECK_EQ(accepted(s), false);
    s.word = 0x4500;
    CHECK_EQ(accepted(s), true);
    s = transfer;
    s.phase = 10;
    s.word = 0x6680; // FMOVE.S FP5,<ea>
    s.written = 1;
    s.fpu.fp[5].signExp = 0x3fff;
    s.fpu.fp[5].mant = 1ULL << 63;
    CHECK_EQ(accepted(s), true);
    s.vector = 50;
    CHECK_EQ(accepted(s), false);
    // The address of an instruction is needed only with an exception enabled
    s.vector = 0;
    s.address = 1;
    CHECK_EQ(accepted(s), false);
    s.address = 0;
    // A NAN needs the arithmetic unit, so the first instruction is complete before the transfer
    s.fpu.fp[5].signExp = 0x7fff;
    s.fpu.fp[5].mant = ~0ULL;
    CHECK_EQ(accepted(s), false);
    s.phase = 6;
    s.waitClocks = s.clocks + 22;
    CHECK_EQ(accepted(s), true);
    s.waitClocks = s.clocks;
    CHECK_EQ(accepted(s), false);
    // An integer has its own time after the wait, an S operand of FMOVE need not
    s = transfer;
    s.phase = 1;
    s.waitClocks = s.clocks;
    s.word = 0x4500;
    CHECK_EQ(accepted(s), true);
    s.word = 0x4100;
    CHECK_EQ(accepted(s), false);
    s.clocks++;
    CHECK_EQ(accepted(s), true);
    // FMOVE.S FP0,<ea> waits for the instruction that writes FP0
    s = transfer;
    s.phase = 10;
    s.word = 0x6400;
    CHECK_EQ(accepted(s), false);
    s.phase = 6;
    s.waitClocks = s.clocks;
    CHECK_EQ(accepted(s), false);
    s.waitClocks++;
    CHECK_EQ(accepted(s), true);
    s.waitClocks--;
    s.word = 0x6680; // FMOVE.S FP5,<ea>
    s.fpu.fp[5].signExp = 0x3fff;
    s.fpu.fp[5].mant = 1ULL << 63;
    s.written = 1 << 5;
    CHECK_EQ(accepted(s), false);
    s.written = 1 << 6;
    CHECK_EQ(accepted(s), true);
    // The longest times: FMOVE.P to memory, and two instructions
    s = transfer;
    s.phase = 0;
    s.waitClocks = 1946;
    s.clocks = 2 * 1946;
    CHECK_EQ(accepted(s), true);
    s.clocks++;
    CHECK_EQ(accepted(s), false);
    s.waitClocks++;
    CHECK_EQ(accepted(s), false);
    s.waitClocks = 0xffffffff;
    CHECK_EQ(accepted(s), false);
    // A register that the first instruction writes, also after loadState()
    Mc68881 copy(FpuModel::MC68882);
    copy.setTiming(true);
    beginMultiplication(d);
    CHECK_EQ(copy.loadState(stateOf(d)), true);
    copy.write16(kCommand, 0x0100); // FMOVE FP0,FP2
    CHECK_EQ(copy.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(copy).waitClocks, 59 + 10);
    d.setTiming(false);
    CHECK_EQ(stateOf(d).clocks, 0);
    CHECK_EQ(stateOf(d).written, 0);
}

// The example of UM Table 8-5, with a CPU that needs the clocks of the tables. The manual adds the times and, for the
// MC68882, subtracts the overlaps. Here the responses decide when the CPU goes on. For the MC68881 the manual has 593:
// its sum of the column, 557, leaves out one of the two FMOVE of 33 clocks.
void testExample() {
    static const uint16_t kProgram[] = {0x54a3, 0x7500, 0x54a2, 0x0100,  // FMUL.D, FMOVE.D FP2, FADD.D, FMOVE FP0,FP2
                                        0x5523, 0x7480, 0x5522, 0x0080}; // the same with FP1 and FP2 exchanged
    for (int m = 0; m < 2; m++) {
        Mc68881 d(m ? FpuModel::MC68882 : FpuModel::MC68881);
        d.setTiming(true);
        Mc68881State s = stateOf(d);
        for (m68k::FpuExtended& x : s.fpu.fp) x = {0x4000, 0xc000000000000000ULL};
        CHECK_EQ(d.loadState(s), true);
        uint32_t time = 0;
        const auto pass = [&](uint32_t clocks) {
            d.addCycles(clocks);
            time += clocks;
        };
        for (uint16_t word : kProgram) {
            // The table assumes that the MC68881 is ready before the next command
            while (!m && stateOf(d).clocks) pass(1);
            d.write16(kCommand, word);
            pass(11);
            uint16_t r;
            for (int guard = 0; (r = d.read16(kResponse)) == 0x8900 && guard < 1000; guard++) pass(1);
            const bool out = (r & 0x2000) != 0;
            if (r == 0x0900) {
                if (m) pass(10); // until the next instruction begins: the total less the tail
                continue;
            }
            pass(out ? 31 : 26); // 6 for the address, and the transfer
            for (int i = 0; i < 2; i++) {
                if (out) {
                    readLong(d, kOperand);
                } else {
                    writeLong(d, kOperand, i ? 0 : 0x3ff80000);
                }
            }
            if (!m) d.read16(kResponse);
            if (out && !m) pass(12); // more responses than on the MC68882
            if (!out && m) pass(6);  // the total less the tail
        }
        while (stateOf(d).clocks) pass(1);
        CHECK_EQ(time, m ? 331 : 626);
    }
}

// The condition codes after an exception, through the dialogs. The next instruction reports what is pending
void testConditionCodes(FpuModel model) {
    for (const fpu_codes::Case& t : fpu_codes::kCases) {
        const int before = failures;
        const bool store = t.word >> 13 == 3;
        Mc68881 d(model);
        Mc68881State s = stateOf(d);
        s.fpu.fp[1] = t.src;
        s.fpu.fp[2] = t.dst;
        s.fpu.fpcr = t.fpcr;
        s.fpu.fpsr = t.before;
        s.fpu.used = 1;
        CHECK_EQ(d.loadState(s), true);
        Driver driver(d);
        uint32_t in[24] = {t.data[0], t.data[1], t.data[2]};
        const uint16_t r = driver.run(false, t.word, 0x1234, 0, in);
        if (store) {
            CHECK_EQ(r, 0x1d00 | t.mc68881.vector); // take mid-instruction exception (UM 7-16)
        } else {
            CHECK_EQ(r & 0x1c00, 0x0800); // null
            CHECK_EQ(stateOf(d).fpu.pending, t.mc68881.vector != 0);
        }
        s = stateOf(d);
        CHECK_EQ(s.fpu.fpsr, t.mc68881.after);
        const m68k::FpuExtended want = t.mc68881.stored ? t.result : t.dst;
        CHECK_EQ(s.fpu.fp[2].signExp, want.signExp);
        CHECK_EQ(s.fpu.fp[2].mant, want.mant);
        if (!store && t.mc68881.vector) {
            d.write16(kCommand, 0x0080); // FMOVE FP0,FP1
            CHECK_EQ(d.read16(kResponse), 0x1c00 | t.mc68881.vector); // take pre-instruction exception
            CHECK_EQ(stateOf(d).fpu.fpsr, t.mc68881.after);
        }
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
}

// An abort, a protocol violation, FRESTORE and a reset while the FPU is busy with FDIV by zero
void testTimingAbort(FpuModel model) {
    const uint32_t busy = 3 + 22 + 20 + (model == FpuModel::MC68881 ? 0 : 14);
    for (int enabled = 0; enabled < 2; enabled++) {
        for (int waiting = 0; waiting < 2; waiting++) {
            for (int action = 0; action < 5; action++) {
                Mc68881 d(model);
                d.setTiming(true);
                loadLong(d, 0, 1);
                d.addCycles(100);
                CHECK_EQ(d.read16(kResponse), 0x0802);
                writeFpcr(d, enabled ? 0x0400 : 0);
                d.write16(kCommand, 0x8800); // FMOVE.L <ea>,FPSR
                CHECK_EQ(d.read16(kResponse), 0x9504);
                writeLong(d, kOperand, 0x40);
                const uint32_t fpsr = stateOf(d).fpu.fpsr;
                CHECK_EQ(fpsr, 0x40);
                d.write16(kCommand, 0x4020); // FDIV.L #0,FP0
                respond(d);
                writeLong(d, kOperand, 0);
                CHECK_EQ(d.read16(kResponse), 0x0900);
                CHECK_EQ(stateOf(d).clocks, busy);
                CHECK_EQ(stateOf(d).fpu.pending, enabled);
                if (waiting) d.write16(kCommand, 0x0080);
                bool ended = true;
                switch (action) {
                case 0:
                    d.write16(kControl, 1);
                    ended = model == FpuModel::MC68881; // the MC68882 completes the instruction
                    break;
                case 1: d.read16(kOperand); break;
                case 2: d.write16(kRestore, (uint16_t)(model == FpuModel::MC68881 ? 0x1f18 : 0x1f38)); break;
                case 3: d.write16(kRestore, 0x1234); break;
                default: d.reset(); break;
                }
                const Mc68881State s = stateOf(d);
                CHECK_EQ(s.clocks, ended ? 0 : busy);
                CHECK_EQ(s.fpu.pending, ended ? 0 : enabled);
                CHECK_EQ(s.fpu.fpsr, action == 4 ? 0 : ended ? fpsr : 0x02000450); // +infinity (UM 2-4)
                CHECK_EQ(s.phase, action == 1 ? 2 : action == 2 ? 12 : 0);
                if (action == 4) {
                    d.write16(kCommand, 0x4080); // still with execution times
                    respond(d);
                    writeLong(d, kOperand, 1);
                    CHECK_EQ(stateOf(d).clocks, model == FpuModel::MC68881 ? 33 : 21);
                }
            }
        }
    }
    // An abort before the read of the response after the operand. That is the end of the dialog of an L operand on both
    // models, but an S operand on the MC68882 has none, so that instruction is complete.
    for (int single = 0; single < 2; single++) {
        Mc68881 d(model);
        d.setTiming(true);
        loadLong(d, 0, 1);
        d.addCycles(100);
        writeFpcr(d, 0x0400);
        const uint32_t fpsr = stateOf(d).fpu.fpsr;
        d.write16(kCommand, single ? 0x4420 : 0x4020);
        respond(d);
        writeLong(d, kOperand, 0);
        CHECK_EQ(stateOf(d).fpu.pending, true);
        d.write16(kControl, 1);
        const bool completes = single && model == FpuModel::MC68882;
        CHECK_EQ(stateOf(d).clocks != 0, completes);
        CHECK_EQ(stateOf(d).fpu.pending, completes);
        CHECK_EQ(stateOf(d).fpu.fpsr == fpsr, !completes);
    }
    // The same between the first response and the write of the instruction address, which only the MC68882 insists on
    for (int halves = 0; halves < 3; halves++) {
        Mc68881 d(model);
        d.setTiming(true);
        loadLong(d, 0, 1);
        d.addCycles(100);
        CHECK_EQ(d.read16(kResponse), 0x0802);
        loadLong(d, 1, 0);
        d.addCycles(100);
        writeFpcr(d, 0x0400);
        const uint32_t fpsr = stateOf(d).fpu.fpsr;
        d.write16(kCommand, 0x0420); // FDIV FP1,FP0
        CHECK_EQ(d.read16(kResponse), 0x4900);
        if (halves > 0) d.write16(kAddress, 0);
        if (halves > 1) d.write16(kAddress + 2, 0x1234);
        CHECK_EQ(stateOf(d).fpu.pending, true);
        d.write16(kControl, 1);
        const bool completes = halves == 2 && model == FpuModel::MC68882;
        CHECK_EQ(stateOf(d).clocks != 0, completes);
        CHECK_EQ(stateOf(d).fpu.pending, completes);
        CHECK_EQ(stateOf(d).fpu.fpsr == fpsr, !completes);
        CHECK_EQ(stateOf(d).address, 0);
    }
    // The exception is reported when the instruction is complete, to the command that waits
    Mc68881 d(model);
    d.setTiming(true);
    loadLong(d, 0, 1);
    d.addCycles(100);
    writeFpcr(d, 0x0400);
    d.write16(kCommand, 0x4020);
    respond(d);
    writeLong(d, kOperand, 0);
    d.write16(kCommand, 0x0080);
    d.addCycles(busy - 1);
    CHECK_EQ(d.read16(kResponse), 0x8900);
    d.addCycles(1);
    CHECK_EQ(d.read16(kResponse), 0x1c32);
}

// Every access in every phase of the dialogs
struct Situation {
    const char* name;
    void (*enter)(Mc68881& d);
    bool idle;    // a new command may be written
    int operand;  // 1: a write to the operand register is expected, 2: a read
    bool select;  // a read of the register select register is expected
    uint16_t frame; // the format word of FSAVE
};

const Situation kSituations[] = {
    {"idle", [](Mc68881&) {}, true, 0, false, 0x1f18},
    {"command", [](Mc68881& d) { d.write16(kCommand, 0x0400); }, false, 0, false, 0x1f18},
    {"condition", [](Mc68881& d) { d.write16(kCondition, 0x0f); }, false, 0, false, 0x1f18},
    {"operand to FPU", [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); }, false, 1, false, 0x1fb4},
    {"second long word",
     [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); writeLong(d, kOperand, 0x3fff0000); },
     false, 1, false, 0x1fb4},
    {"half of a long word",
     [](Mc68881& d) { d.write16(kCommand, 0x4822); d.read16(kResponse); d.write16(kOperand, 0x3fff); },
     false, 1, false, 0x1fb4},
    {"executed",
     [](Mc68881& d) { d.write16(kCommand, 0x5000); d.read16(kResponse); d.write16(kOperand, 1); },
     true, 0, false, 0x1f18},
    {"converting", [](Mc68881& d) { d.write16(kCommand, 0x7800); d.read16(kResponse); }, false, 0, false, 0x1fb4},
    {"operand from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0x7800); d.read16(kResponse); d.read16(kResponse); },
     false, 2, false, 0x1fb4},
    {"k-factor", [](Mc68881& d) { d.write16(kCommand, 0x7c10); d.read16(kResponse); }, false, 1, false, 0x1fb4},
    {"k-factor written",
     [](Mc68881& d) { d.write16(kCommand, 0x7c10); d.read16(kResponse); writeLong(d, kOperand, 3); },
     false, 0, false, 0x1fb4},
    {"control registers to FPU", [](Mc68881& d) { d.write16(kCommand, 0x9800); d.read16(kResponse); },
     false, 1, false, 0x1fb4},
    {"control registers from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xb800); d.read16(kResponse); }, false, 2, false, 0x1fb4},
    {"register list in Dn", [](Mc68881& d) { d.write16(kCommand, 0xf820); d.read16(kResponse); },
     false, 1, false, 0x1fb4},
    {"register list written",
     [](Mc68881& d) { d.write16(kCommand, 0xf820); d.read16(kResponse); writeLong(d, kOperand, 3); },
     false, 0, false, 0x1fb4},
    {"register list", [](Mc68881& d) { d.write16(kCommand, 0xf003); d.read16(kResponse); }, false, 0, true, 0x1fb4},
    {"registers to FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xd003); d.read16(kResponse); d.read16(kSelect); }, false, 1, false, 0x1fb4},
    {"registers from FPU",
     [](Mc68881& d) { d.write16(kCommand, 0xf003); d.read16(kResponse); d.read16(kSelect); }, false, 2, false, 0x1fb4},
    {"no registers",
     [](Mc68881& d) { d.write16(kCommand, 0xf000); d.read16(kResponse); d.read16(kSelect); }, true, 0, false, 0x1f18},
    {"exception", [](Mc68881& d) { d.write16(kCommand, 0x2000); d.read16(kResponse); }, true, 0, false, 0x1f18},
    {"saving", [](Mc68881& d) { d.read16(kSave); readLong(d, kOperand); }, false, 2, false, 0x0200},
    {"restoring", [](Mc68881& d) { d.write16(kRestore, 0x1fb4); writeLong(d, kOperand, 1); }, false, 1, false, 0x0200},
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
                    CHECK_EQ(value, t.frame);
                    if (t.frame != 0x0200) {
                        CHECK_EQ(stateOf(d).phase, 11);
                        continue; // testFrames
                    }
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
    d.write16(kCommand, 0x4000);
    d.read16(kResponse);
    d.write16(kRestore, 0x1f38); // an idle frame of the MC68882: not valid here. It ends the dialog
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
}

// Byte accesses as the comment in mc68881.h says: every one is an access to the whole register
struct ByteBus {
    Mc68881& d;
    uint8_t read8(uint32_t address) {
        return (uint8_t)(address & 1 ? d.read16(address) : d.read16(address) >> 8);
    }
    void write8(uint32_t address, uint8_t value) { d.write16(address, (uint16_t)(value * 0x0101)); }
};

// The registers of the programmer's model, with FMOVEM (UM Figure 6-7)
struct Model {
    uint32_t control[3], fp[24];
};

void saveModel(Mc68881& d, Model& c) {
    d.write16(kCommand, 0xf0ff);
    d.read16(kResponse);
    d.read16(kSelect);
    for (uint32_t& x : c.fp) x = readLong(d, kOperand);
    d.write16(kCommand, 0xbc00);
    d.read16(kResponse);
    for (uint32_t& x : c.control) x = readLong(d, kOperand);
}

void loadModel(Mc68881& d, const Model& c) {
    d.write16(kCommand, 0x9c00);
    d.read16(kResponse);
    for (uint32_t x : c.control) writeLong(d, kOperand, x);
    d.write16(kCommand, 0xd0ff);
    d.read16(kResponse);
    d.read16(kSelect);
    for (uint32_t x : c.fp) writeLong(d, kOperand, x);
}

void testFrames() {
    uint32_t f[54] = {};
    // Null: nothing was executed (UM 6-31). It changes nothing
    Mc68881 d;
    CHECK_EQ(saveFrame(d, f), 0);
    CHECK_EQ(f[0], 0);
    CHECK_EQ(d.read16(kResponse), 0x0802);

    // Idle, with the layout of UM Figure 6-4 and the flags of UM Figure 6-6 and Table 6-4
    loadLong(d, 0, 1);
    loadLong(d, 1, 0);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[0], 0x1f180000);
    CHECK_EQ(f[1], 0x4080ffff); // the last command
    CHECK_EQ(f[5], 0);
    CHECK_EQ(f[6], 0x7c00ffff);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    writeFpcr(d, 0x0400);
    d.write16(kCommand, 0x0420); // FDIV FP1,FP0: 1 / 0
    CHECK_EQ(d.read16(kResponse), 0x4900);
    d.read16(kResponse);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[1], 0x0420ffff);
    CHECK_EQ(f[2], 0); // the exceptional operand is the source, 0
    CHECK_EQ(f[3], 0);
    CHECK_EQ(f[4], 0);
    CHECK_EQ(f[6], 0x7400ffff);
    // FSAVE cleared the exception (a condition does not change EXC)
    d.write16(kCondition, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x0800);
    // FRESTORE brings it back
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x1c32);
    // Saved again before the acknowledge it is still pending, and the refused command is not
    uint32_t again[54];
    CHECK_EQ(saveFrame(d, again), 6);
    CHECK_EQ(again[6], 0x7400ffff);
    // The handler of UM Figure 5-6 sets bit 27
    f[6] |= 0x08000000;
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x4900);
    // Software can make another exception pending, through FPSR and FPCR (UM 6-33)
    writeFpcr(d, 0x4000);
    d.write16(kCommand, 0x8800); // FPSR
    d.read16(kResponse);
    writeLong(d, kOperand, 0x4000);
    f[2] = 0x7fff1234; // only the upper half has a meaning
    f[3] = 0x80000001;
    f[4] = 2;
    f[6] = 0x74000000;
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(stateOf(d).fpu.exceptional.signExp, 0x7fff);
    CHECK_EQ(stateOf(d).fpu.exceptional.mant, 0x8000000100000002ULL);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x1c36);
    d.write16(kControl, 1);

    // A command and a condition whose response was not read yet
    d.write16(kCommand, 0x4000);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[1], 0x4000ffff);
    CHECK_EQ(f[6], 0x3c00ffff);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(d.read16(kResponse), 0xd504);
    d.write16(kControl, 1);
    d.write16(kCondition, 0x000f); // true
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[1], 0x000fffff);
    CHECK_EQ(f[6], 0x1c00ffff);
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(d.read16(kResponse), 0x0801);
    // Also if nothing was executed before
    d.reset();
    d.write16(kCommand, 0x4000);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(d.read16(kResponse), 0x9504);
    // After an idle frame the FPU counts as used, and any null frame resets it
    d.reset();
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kControl, 1);
    CHECK_EQ(d.read16(kSave), 0x1f18);
    d.write16(kRestore, 0x00ff);
    CHECK_EQ(d.read16(kRestore), 0x00ff);
    CHECK_EQ(d.read16(kSave), 0);
    // The other values of Table 6-4 start nothing
    for (uint32_t bits = 0; bits < 8; bits++) {
        d.reset();
        f[6] = bits << 28 | 0x0c00ffff;
        CHECK_EQ(restoreFrame(d, f), true);
        CHECK_EQ(stateOf(d).phase, bits == 3 ? 3 : bits == 1 ? 4 : 0);
    }
    // A protocol violation
    d.write16(kSelect, 0);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[6], 0xfc00ffff);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(d.read16(kResponse), 0x1d0d);
    d.write16(kControl, 1);
    // Line F is an exception of the instruction alone
    d.write16(kCommand, 0x2000);
    d.read16(kResponse);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[6], 0x7c00ffff);
    // The exception after a store
    writeFpcr(d, 0x2000);
    loadLong(d, 0, 1000);
    d.write16(kCommand, 0x7800); // FMOVE.B FP0,<ea>
    CHECK_EQ(d.read16(kResponse), 0xc900);
    CHECK_EQ(d.read16(kResponse), 0xb101);
    d.read16(kOperand);
    CHECK_EQ(d.read16(kResponse), 0x1d34);
    CHECK_EQ(saveFrame(d, f), 6);
    CHECK_EQ(f[2], 0x40080000); // 1000
    CHECK_EQ(f[3], 0xfa000000);
    CHECK_EQ(f[6], 0x7400ffff);

    // Busy: in the middle of an operand
    d.reset();
    d.write16(kCommand, 0x4800);
    d.read16(kResponse);
    writeLong(d, kOperand, 0x40000000);
    d.write16(kOperand, 0xc000);
    CHECK_EQ(saveFrame(d, f), 45);
    CHECK_EQ(f[0], 0x1fb40000);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    loadLong(d, 0, 77);
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kOperand + 2, 0);
    writeLong(d, kOperand, 0);
    CHECK_EQ(d.read16(kResponse), 0x0900);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x4000); // 3
    CHECK_EQ(stateOf(d).fpu.fp[0].mant, 0xc000000000000000ULL);

    // Damaged: nothing is in progress, and nothing pending
    static const struct {
        int position;
        uint32_t value;
    } kDamages[] = {{1, 0}, {1, 0x0b000000}, {1, 0x0c000000}, {1, 0x02000000}, {1, 0x04000000}, {1, 0x09030000},
                    {1, 0x09000100}, {1, 0x09000001}, {2, 0x60000000}, {7, 1}, {1, 0xffffffff}};
    for (const auto& t : kDamages) {
        uint32_t damaged[54];
        memcpy(damaged, f, sizeof damaged);
        damaged[t.position] = t.value;
        CHECK_EQ(restoreFrame(d, damaged), true);
        CHECK_EQ(stateOf(d).phase, 0);
        CHECK_EQ(stateOf(d).fpu.pending, 0);
        CHECK_EQ(d.read16(kResponse), 0x0802);
    }

    // An unfinished FRESTORE has removed the pending exception
    d.reset();
    writeFpcr(d, 0x0400);
    d.write16(kCommand, 0x0020); // FDIV FP0,FP0: a NAN, no exception
    d.read16(kResponse);
    loadLong(d, 0, 0);
    loadLong(d, 1, 1);
    d.write16(kCommand, 0x00a0); // FDIV FP0,FP1
    d.read16(kResponse);
    CHECK_EQ(stateOf(d).fpu.pending, 1);
    d.write16(kRestore, 0x1f18);
    CHECK_EQ(stateOf(d).fpu.pending, 0);
    d.write16(kControl, 1);

    // Format words
    static const uint16_t kInvalid[] = {0x0100, 0x0118, 0x0200, 0x1f00, 0x1f14, 0x1f1c, 0x1f38, 0x1fd4, 0x1fb0, 0x3f18,
                                        0x3fb4, 0xff18};
    for (uint16_t format : kInvalid) {
        d.write16(kRestore, format);
        CHECK_EQ(d.read16(kRestore), 0x0200);
        CHECK_EQ(d.read16(kResponse), 0x0802);
        CHECK_EQ(stateOf(d).phase, 0);
    }
    // A save during a transfer (UM 6-35), which goes on; and an abort, after which the FPU is idle
    for (int restore = 0; restore < 2; restore++) {
        loadLong(d, 0, 5);
        if (restore) {
            d.write16(kRestore, 0x1f18);
        } else {
            CHECK_EQ(d.read16(kSave), 0x1f18);
        }
        for (int i = 0; i < 6; i++) {
            CHECK_EQ(d.read16(kSave), 0x0200);
            CHECK_EQ(stateOf(d).phase, restore ? 12 : 11);
            if (restore) {
                writeLong(d, kOperand, 0xffffffff);
            } else {
                readLong(d, kOperand);
            }
        }
        d.write16(kControl, 1);
        if (restore) {
            d.write16(kRestore, 0x1fb4);
        } else {
            d.read16(kSave);
        }
        d.write16(kControl, 1);
        CHECK_EQ(d.read16(kResponse), 0x0802);
        CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x4001);
        // Another access is a protocol violation
        d.read16(kSave);
        d.write16(kCommand, 0);
        CHECK_EQ(d.read16(kResponse), 0x1d0d);
        d.write16(kControl, 1);
        // A new FRESTORE replaces an unfinished one
        d.write16(kRestore, 0x1fb4);
        writeLong(d, kOperand, 1);
        d.write16(kRestore, 0x0000);
        CHECK_EQ(d.read16(kSave), 0);
    }
}

// A state that is saved in the middle of a frame: another device goes on after every access
void testFrameState(FpuModel model) {
    const int unit = model == FpuModel::MC68882 ? 8 : 0;
    for (int busy = 0; busy < 2; busy++) {
        Mc68881 d(model);
        loadLong(d, 0, 9);
        d.write16(kCommand, busy ? 0x4822 : 0x0004);
        if (busy) {
            d.read16(kResponse);
            writeLong(d, kOperand, 0x40010000);
            writeLong(d, kOperand, 0x87654321);
        }
        const Mc68881State before = stateOf(d);
        uint32_t want[54], got[54];
        const int longs = saveFrame(d, want);
        CHECK_EQ(longs, (busy ? 45 : 6) + unit);
        CHECK_EQ(d.loadState(before), true);
        d.read16(kSave);
        const auto move = [&d] {
            const Mc68881State s = stateOf(d);
            d.reset();
            CHECK_EQ(d.loadState(s), true);
        };
        for (int i = longs; i > 0; i--) {
            move();
            got[i] = (uint32_t)d.read16(kOperand) << 16;
            move();
            got[i] |= d.read16(kOperand + 2);
            CHECK_EQ(got[i], want[i]);
        }
        CHECK_EQ(stateOf(d).phase, 0);
        d.write16(kRestore, (uint16_t)(want[0] >> 16));
        for (int i = 1; i <= longs; i++) {
            move();
            d.write16(kOperand, (uint16_t)(want[i] >> 16));
            move();
            CHECK_EQ(d.read16(kRestore), want[0] >> 16);
            d.write16(kOperand + 2, (uint16_t)want[i]);
        }
        const Mc68881State after = stateOf(d);
        CHECK_EQ(after.phase, before.phase);
        CHECK_EQ(after.word, before.word);
        if (busy) CHECK_EQ(after.longs, before.longs);
        for (int i = 0; i < 3; i++) CHECK_EQ(after.data[i], before.data[i]);
        CHECK_EQ(same(after.fpu, before.fpu), 1);
    }
}

// What differs on the MC68882 (UM 5.2.2, 7.2.2 and Figure 6-5)
void testMc68882() {
    Mc68881 d(FpuModel::MC68882), other = {};
    CHECK_EQ(other.loadState(stateOf(d)), false);
    CHECK_EQ(d.loadState(stateOf(other)), false);
    uint32_t f[54];
    CHECK_EQ(saveFrame(d, f), 0);

    // The frame of a pending exception
    writeFpcr(d, 0x2000);
    loadLong(d, 0, -5u);
    d.write16(kCommand, 0x0004); // FSQRT FP0
    CHECK_EQ(respond(d), 0x4900);
    CHECK_EQ(respond(d), 0x0802);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x1c34);
    // The acknowledge does not clear it (UM 7-29)
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x1c34);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x1c34);
    d.write16(kControl, 2);
    CHECK_EQ(saveFrame(d, f), 14);
    CHECK_EQ(f[0], 0x1f380000);
    CHECK_EQ(f[1], 0x0000ffff);
    for (int i = 2; i < 10; i++) CHECK_EQ(f[i], 0);
    CHECK_EQ(f[10], 0xc0010000); // -5
    CHECK_EQ(f[11], 0xa0000000);
    CHECK_EQ(f[12], 0);
    CHECK_EQ(f[13], 0);
    CHECK_EQ(f[14], 0x7400ffff);
    CHECK_EQ(respond(d), 0x0802);
    // FRESTORE brings it back, unless the handler sets bit 27 (UM Figure 5-6). The other long words do not matter.
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x1c34);
    d.write16(kControl, 2);
    CHECK_EQ(saveFrame(d, f), 14);
    for (int i = 3; i < 10; i++) f[i] = 0xffffffff;
    f[14] |= 0x08000000;
    CHECK_EQ(restoreFrame(d, f), true);
    CHECK_EQ(stateOf(d).fpu.exceptional.signExp, 0xc001);
    CHECK_EQ(stateOf(d).fpu.exceptional.mant, 0xa000000000000000ULL);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x4900);

    // The exception of a store is pending as well
    loadLong(d, 0, 1000);
    d.write16(kCommand, 0x7800); // FMOVE.B FP0,<ea>
    respond(d);
    respond(d);
    d.read16(kOperand);
    CHECK_EQ(respond(d), 0x1d34);
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x1d34);
    // Every instruction gets the same response, also those that do not report a pending exception (UM 7-30)
    static const uint16_t kAny[] = {0x0000, 0x4000, 0x7800, 0x9000, 0xb000, 0xd0ff, 0xf0ff, 0x2000};
    for (uint16_t word : kAny) {
        d.write16(kCommand, word);
        CHECK_EQ(respond(d), 0x1d34);
        d.write16(kCondition, 0x0000);
        CHECK_EQ(respond(d), 0x1d34);
        d.write16(kControl, 2);
    }
    CHECK_EQ(saveFrame(d, f), 14);
    CHECK_EQ(f[14], 0x7400ffff);
    // Before the first report they run (UM 4-68), and an abort leaves the exception pending
    CHECK_EQ(restoreFrame(d, f), true);
    writeFpcr(d, 0x2000);
    d.write16(kCommand, 0x9000);
    respond(d);
    d.write16(kControl, 1);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x1c34);
    CHECK_EQ(saveFrame(d, f), 14);
    // The acknowledge of a protocol violation clears it (UM 6-20)
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kSelect, 0);
    CHECK_EQ(respond(d), 0x1d0d);
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x0802);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x4900);
    // That of an illegal command does not. The pending exception is reported first, unless it is not enabled just then
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kCommand, 0x8800); // FPSR: OPERR again, which the last instruction has cleared
    respond(d);
    writeLong(d, kOperand, 0x2000);
    writeFpcr(d, 0);
    d.write16(kCommand, 0x2000);
    CHECK_EQ(respond(d), 0x5c0b);
    d.write16(kControl, 2);
    writeFpcr(d, 0x2000);
    d.write16(kCommand, 0x2000);
    CHECK_EQ(respond(d), 0x1c34);
    CHECK_EQ(saveFrame(d, f), 14);
    writeFpcr(d, 0x8000);
    // BSUN
    d.write16(kCommand, 0x8800); // FPSR: NAN
    respond(d);
    writeLong(d, kOperand, 0x01000000);
    d.write16(kCondition, 0x0010);
    CHECK_EQ(respond(d), 0x5c30);
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x5c30);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x5c30);
    d.write16(kControl, 2);
    CHECK_EQ(saveFrame(d, f), 14);
    CHECK_EQ(f[14], 0x7400ffff);
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x1c30);
    clearException(d);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(respond(d), 0x0900);
    d.write16(kCommand, 0x8800); // the NAN again
    respond(d);
    writeLong(d, kOperand, 0x01000000);
    // Any FRESTORE ends the response
    d.write16(kCondition, 0x0010);
    respond(d);
    d.write16(kRestore, 0x1f18);
    CHECK_EQ(respond(d), 0x0802);
    d.write16(kCondition, 0x0000);
    CHECK_EQ(respond(d), 0x0800);
    // A null frame ends it too
    d.write16(kCondition, 0x0010);
    respond(d);
    d.write16(kRestore, 0);
    CHECK_EQ(respond(d), 0x0802);
    CHECK_EQ(d.read16(kSave), 0);

    // The acknowledge ends the other exceptions and a dialog
    d.write16(kCommand, 0x2000);
    CHECK_EQ(respond(d), 0x5c0b);
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x0802);
    d.write16(kSelect, 0);
    CHECK_EQ(respond(d), 0x1d0d);
    d.write16(kControl, 2);
    CHECK_EQ(respond(d), 0x0802);
    CHECK_EQ(stateOf(d).fpu.pending, 0);
    d.write16(kCommand, 0x4800);
    respond(d);
    d.write16(kControl, 1);
    CHECK_EQ(respond(d), 0x0802);

    // Busy
    d.write16(kCommand, 0x4000);
    respond(d);
    d.write16(kOperand, 0x0001);
    CHECK_EQ(saveFrame(d, f), 53);
    CHECK_EQ(f[0], 0x1fd40000);
    CHECK_EQ(restoreFrame(d, f), true);
    d.write16(kOperand + 2, 0);
    CHECK_EQ(respond(d), 0x0900);
    CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0x3fff + 16);
    // The frames of the MC68881 are not valid
    static const uint16_t kOtherFormats[] = {0x1f18, 0x1fb4};
    for (uint16_t format : kOtherFormats) {
        d.write16(kRestore, format);
        CHECK_EQ(d.read16(kRestore), 0x0200);
    }
    d.reset();
    CHECK_EQ((int)stateOf(d).model, (int)FpuModel::MC68882);
}

// The dialogs of the MC68882 (UM 6-20, 7-7, 7.5.1.2 and 7.5.1.3)
void testDialogs82() {
    // Operands to the FPU: S, D and X without CA
    static const struct {
        uint16_t word, response;
    } kRequests[] = {{0x4000, 0x9504}, {0x4400, 0x1504}, {0x4800, 0x160c}, {0x4c00, 0x960c}, {0x5000, 0x9502},
                     {0x5400, 0x1608}, {0x5800, 0x9501}, {0x9000, 0x9504}, {0x9800, 0x9608}, {0x9c00, 0x960c},
                     {0x8400, 0x9704}, {0x8800, 0x9504}, {0x9400, 0x9608},
                     {0xb000, 0xb104}, {0xb800, 0xb208}, {0xa400, 0xb304}, {0xa800, 0xb104}, {0xb400, 0xb208},
                     {0xd0ff, 0x810c}, {0xf0ff, 0xa10c}};
    for (int enabled = 0; enabled < 2; enabled++) {
        for (const auto& t : kRequests) {
            Mc68881 d(FpuModel::MC68882);
            writeFpcr(d, enabled ? 0x0400 : 0);
            d.write16(kCommand, t.word);
            CHECK_EQ(d.read16(kResponse), t.response | (enabled && t.word < 0x8000 ? 0x4000 : 0));
        }
    }
    // From the FPU: without CA too, unless there can be an exception (UM 7-24)
    static const struct {
        uint16_t signExp;
        uint64_t mant;
        uint16_t fpcr;
        bool ca[3]; // S, X, D
    } kValues[] = {
        {0x3fff, 0x8000000000000000ULL, 0, {false, false, false}},
        {0x3fff, 0x8000000000000001ULL, 0, {false, false, false}},     // inexact
        {0x3fff, 0x8000000000000000ULL, 0x0200, {true, false, true}},  // INEX2 is enabled
        {0x3fff, 0x8000000000000000ULL, 0x0100, {false, false, false}},
        {0x0000, 0, 0, {false, false, false}},
        {0x3fff, 0, 0, {true, true, true}},                            // an unnormalized 0
        {0x3fff, 0x4000000000000000ULL, 0, {true, true, true}},
        {0x7fff, 0, 0, {false, false, false}},
        {0xffff, 0x8000000000000000ULL, 0, {false, false, false}},     // infinity, whatever the integer bit
        {0x7fff, 0xc000000000000000ULL, 0, {true, true, true}},
        {0x7fff, 0x0000000000000001ULL, 0, {true, true, true}},
        {0x0000, 0x4000000000000000ULL, 0, {true, true, true}},
        {0x0000, 0x0000000000000001ULL, 0, {true, true, true}},
        {0x5fff, 0x8000000000000000ULL, 0, {true, false, true}},       // overflow
        {0x2000, 0x8000000000000000ULL, 0, {true, false, true}},       // underflow
        {0x43fe, 0x8000000000000000ULL, 0, {true, false, false}},
        {0x3f80, 0x8000000000000000ULL, 0, {true, false, false}},
    };
    static const uint16_t kWords[] = {0x6400, 0x6800, 0x7400}, kWithCa[] = {0xb104, 0xb20c, 0xb208};
    for (const auto& t : kValues) {
        for (int i = 0; i < 3; i++) {
            Mc68881 d(FpuModel::MC68882);
            d.write16(kCommand, 0xd080); // FMOVEM.X <ea>,FP0
            d.read16(kResponse);
            CHECK_EQ(d.read16(kSelect), 0x8000);
            writeLong(d, kOperand, (uint32_t)t.signExp << 16);
            writeLong(d, kOperand, (uint32_t)(t.mant >> 32));
            writeLong(d, kOperand, (uint32_t)t.mant);
            writeFpcr(d, t.fpcr);
            d.write16(kCommand, kWords[i]);
            CHECK_EQ(respond(d), t.fpcr & 0x0200 || t.fpcr & 0x0100 ? 0xc900 : 0x8900);
            CHECK_EQ(d.read16(kResponse), t.ca[i] ? kWithCa[i] : kWithCa[i] & 0x7fff);
        }
    }

    // The address of the instruction: accepted once, and only if it was requested
    Mc68881 d(FpuModel::MC68882);
    writeLong(d, kAddress, 0x1234);
    CHECK_EQ(d.read16(kResponse), 0x1d0d);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0);
    d.write16(kControl, 1);
    writeFpcr(d, 0x0400);
    d.write16(kCommand, 0x0000);
    CHECK_EQ(d.read16(kResponse), 0x4900);
    CHECK_EQ(d.read16(kResponse), 0x0802); // a read is always valid
    writeLong(d, kAddress, 0x12345678);
    CHECK_EQ(d.read16(kResponse), 0x0802);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x12345678);
    d.write16(kAddress + 2, 0);
    CHECK_EQ(d.read16(kResponse), 0x1d0d);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x12345678);
    d.write16(kControl, 1);
    // Not requested, in every phase of the dialog
    for (const Situation& t : kSituations) {
        for (int lower = 0; lower < 2; lower++) {
            Mc68881 e(FpuModel::MC68882);
            loadLong(e, 0, 5);
            t.enter(e);
            if (stateOf(e).address) continue; // an illegal command
            e.write16(kAddress + 2 * lower, 0x5555);
            CHECK_EQ(e.read16(kResponse), 0x1d0d);
            CHECK_EQ(stateOf(e).fpu.fpiar, 0);
        }
    }
    // Every other access while the FPU waits for it (UM 6-20)
    static const struct {
        uint16_t address;
        bool write, valid;
    } kAccesses[] = {{0x0a, true, false}, {0x0e, true, false}, {0x10, true, false}, {0x12, true, false},
                     {0x14, true, false}, {0x10, false, false}, {0x12, false, false}, {0x14, false, false},
                     {0x00, false, true}, {0x18, false, true}, {0x02, true, true}, {0x08, true, true},
                     {0x18, true, true}, {0x1a, true, true}};
    static const uint16_t kAsking[] = {0x0000, 0x4000, 0x4400, 0x7c00, 0x6000};
    for (uint16_t word : kAsking) {
        for (const auto& t : kAccesses) {
            Mc68881 e(FpuModel::MC68882);
            writeFpcr(e, 0x0400);
            e.write16(kCommand, word);
            CHECK_EQ(e.read16(kResponse) & 0x4000, 0x4000);
            if (t.write) {
                e.write16(t.address, 0);
            } else {
                const uint16_t value = e.read16(t.address);
                if (!t.valid) CHECK_EQ(value, 0xffff);
            }
            CHECK_EQ(e.read16(kResponse) == 0x1d0d, !t.valid);
            CHECK_EQ(stateOf(e).address, t.valid && t.address != 0x02 && t.address != 0x1a);
        }
    }
    // The request of an exception is repeated with the response, and the acknowledge ends it
    writeFpcr(d, 0);
    d.write16(kCommand, 0x2000);
    for (int i = 0; i < 2; i++) {
        CHECK_EQ(d.read16(kResponse), 0x5c0b);
        CHECK_EQ(stateOf(d).address, 1);
        writeLong(d, kAddress, 4);
        CHECK_EQ(stateOf(d).address, 0);
    }
    d.read16(kResponse);
    d.write16(kControl, 2);
    CHECK_EQ(stateOf(d).address, 0);
    writeFpcr(d, 0x8000);
    d.write16(kCommand, 0x8800);
    d.read16(kResponse);
    writeLong(d, kOperand, 0x01000000);
    d.write16(kCondition, 0x0010);
    CHECK_EQ(d.read16(kResponse), 0x5c30);
    d.write16(kControl, 2);
    CHECK_EQ(stateOf(d).address, 0);
    clearException(d);

    // The request is in the first long word of the unit in both frames. The other bits do not matter
    for (int busy = 0; busy < 2; busy++) {
        uint32_t f[54];
        writeFpcr(d, 0x0400);
        d.write16(kCommand, busy ? 0x4000 : 0x0000);
        d.read16(kResponse);
        const int longs = saveFrame(d, f);
        CHECK_EQ(longs, busy ? 53 : 14);
        for (int i = 2; i < 10; i++) CHECK_EQ(f[i], i == 2);
        CHECK_EQ(stateOf(d).address, 0);
        f[2] = 0xfffffffe;
        CHECK_EQ(restoreFrame(d, f), true);
        CHECK_EQ(stateOf(d).address, 0);
        f[2] = 0xffffffff;
        CHECK_EQ(restoreFrame(d, f), true);
        CHECK_EQ(stateOf(d).address, 1);
        writeLong(d, kAddress, 8);
        CHECK_EQ(stateOf(d).phase, busy ? 9 : 0);
        d.write16(kControl, 1);
    }
    // A busy frame that is rejected leaves no request either
    uint32_t rejected[54] = {0x1fd40000, 0xff000000, 1};
    CHECK_EQ(restoreFrame(d, rejected), true);
    CHECK_EQ(stateOf(d).phase, 0);
    CHECK_EQ(stateOf(d).address, 0);
    // saveState()
    Mc68881State s = stateOf(Mc68881(FpuModel::MC68882));
    s.address = 1; // a null frame has no place for it
    CHECK_EQ(d.loadState(s), true);
    CHECK_EQ(d.read16(kSave), 0);
    CHECK_EQ(stateOf(d).address, 0);
    s = stateOf(d);
    s.address = 1;
    CHECK_EQ(d.loadState(s), true);
    s.address = 2;
    CHECK_EQ(d.loadState(s), false);
    s.address = 1;
    s.phase = 12;
    s.frameLongs = 14;
    s.longs = 0;
    CHECK_EQ(d.loadState(s), false);
    s.address = 0;
    CHECK_EQ(d.loadState(s), true);
    s.phase = 0;
    s.address = 1;
    s.model = FpuModel::MC68881;
    CHECK_EQ(Mc68881().loadState(s), false);
}

// Generated dialogs on two devices. On one of them, another program uses the FPU between any two accesses, with the
// context switch of UM Figure 6-7
void testContextSwitch(FpuModel model) {
    const int idleLongs = model == FpuModel::MC68882 ? 14 : 6;
    Mc68881 a(model), b(model);
    uint32_t random = 1, f[54];
    Model registers;
    int frames[3] = {};
    for (int i = 0; i < 100000 && failures < 10; i++) {
        random = random * 1103515245 + 12345;
        const uint32_t r = random >> 8;
        const Mc68881State s = stateOf(a);
        const int longs = saveFrame(b, f);
        frames[longs == 0 ? 0 : longs == idleLongs ? 1 : 2]++;
        if (longs) saveModel(b, registers);
        if (r & 1) b.write16(kRestore, 0); // a new program, or one that goes on
        loadLong(b, r >> 4 & 7, r);
        writeFpcr(b, r & 0xfff0);
        if (r & 2) b.write16(kCommand, 0x4822);
        if (r & 4) b.read16(kResponse); // may ask for the address
        b.write16(kRestore, 0);
        if (longs) loadModel(b, registers);
        CHECK_EQ(restoreFrame(b, f), true);

        // As in testState()
        uint32_t address = kResponse;
        bool write = false;
        if (s.phase >= 7 && (r & 7)) {
            write = s.phase == 7 || s.phase == 9;
            address = s.phase == 8 ? (uint32_t)kSelect : kOperand + (r >> 3 & 2);
        } else if (s.phase <= 2 || (r & 7) == 0) {
            static const uint8_t kReads[] = {0x00, 0x00, 0x00, 0x10, 0x12, 0x14};
            static const uint8_t kWrites[] = {0x0a, 0x0a, 0x0e, 0x02, 0x10, 0x12};
            write = (r >> 8 & 3) != 0;
            address = write ? kWrites[(r >> 10) % 6] : kReads[(r >> 10) % 6];
        }
        if (s.address && (r & 15)) { // the MC68882 waits for it
            write = true;
            address = kAddress + (r >> 4 & 2);
        }
        // The exceptions that FSAVE does not keep: line F, and the vector of the others is reported by the next command
        const bool reported = s.phase == 2 && s.primitive != 0x1d0d;
        if (reported) {
            if (idleLongs == 14) { // the handler that the MC68882 needs
                clearException(a);
                clearException(b);
            }
            write = true;
            address = kControl;
        }
        const uint16_t value = (uint16_t)(random >> 15);
        if (write) {
            a.write16(address, value);
            b.write16(address, value);
        } else {
            const uint16_t x = a.read16(address), y = b.read16(address);
            const bool complete = s.phase == 1 && address == kResponse; // 'executing' becomes 'idle'
            CHECK_EQ(y, complete ? 0x0802 : x);
        }
        FpuState fa = stateOf(a).fpu, fb = stateOf(b).fpu;
        fa.used = fb.used;
        CHECK_EQ(same(fa, fb), 1);
    }
    for (int n : frames) CHECK_EQ(n > 0, 1);
    CHECK_EQ(frames[2] > 10000, 1);
}

// Frames that a program changed or invented (sanitizers)
void testArbitraryFrames(FpuModel model) {
    const uint32_t unit = model == FpuModel::MC68882 ? 8 : 0;
    uint32_t random = 5, f[54] = {};
    const auto next = [&random] { return (random = random * 1103515245 + 12345) >> 8; };
    int busy = 0;
    for (int i = 0; i < 100000 && failures < 10; i++) {
        Mc68881 d(model);
        d.write16(kCommand, (uint16_t)next());
        for (uint32_t n = next() % 8; n > 0; n--) d.read16(next() % 2 ? kResponse : kSelect);
        saveFrame(d, f);
        if (f[0] == 0 || next() % 8 == 0) f[0] = (next() % 2 ? 0x1f180000 : 0x1fb40000) + (unit << 18);
        for (uint32_t n = next() % 4; n > 0; n--) {
            f[1 + next() % (11 + unit)] ^= next() % 2 ? 1u << (next() % 32) : next() << 8;
        }
        CHECK_EQ(restoreFrame(d, f), true);
        busy += stateOf(d).phase >= 5;
        for (int j = 0; j < 20; j++) {
            Mc68881 copy(model);
            CHECK_EQ(copy.loadState(stateOf(d)), true);
            const uint32_t expected = next() % 2 ? (uint32_t)kResponse : kOperand + (j & 1) * 2;
            const uint32_t address = next() % 4 ? expected : next() & 0x1e;
            if (stateOf(d).phase == 9 || next() % 4 == 0) {
                const uint16_t value = (uint16_t)next();
                d.write16(address, value);
                copy.write16(address, value);
            } else {
                const uint16_t value = d.read16(address);
                CHECK_EQ(copy.read16(address), value);
            }
            CHECK_EQ(same(stateOf(copy), stateOf(d)), 1);
        }
    }
    CHECK_EQ(busy > 1000, 1);
}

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
void testArbitraryStates(FpuModel model) {
    const int unit = model == FpuModel::MC68882 ? 8 : 0;
    uint32_t random = 9;
    const auto next = [&random] { return (random = random * 1103515245 + 12345) >> 8; };
    int accepted = 0;
    for (int i = 0; i < 100000 && failures < 10; i++) {
        Mc68881State s = stateOf(Mc68881(model));
        s.phase = (uint8_t)(next() % 13);
        s.longs = (uint8_t)(next() % (s.phase > 10 ? 46 + unit : 4));
        s.frameLongs = (uint8_t)((next() % 2 ? 6 : 45) + unit);
        for (uint32_t& x : s.frame) x = next() << 8 ^ next();
        if (next() % 2) s.frame[0] = (next() % 11) << 24 | (next() % 4) << 16 | (next() % 9) << 8 | (next() % 2) * 52;
        s.registers = (uint8_t)(next() % 10);
        s.address = unit && next() % 4 == 0;
        s.word = (uint16_t)next();
        s.dn = next();
        s.clocks = next() % 2 ? next() % 200 : 0;
        s.waitClocks = unit && next() % 2 ? next() % 200 : s.clocks;
        if (next() % 8 == 0) s.clocks = 0;
        s.written = unit && s.clocks ? (uint8_t)(1 << next() % 8 | 1 << next() % 8) : 0;
        s.moved = unit && s.clocks && next() % 2;
        const bool timing = next() % 4 != 0;
        if (next() % 2) s.vector = 52;
        s.primitive = 0x1d34;
        s.fpsr = next() & 0x0ffffff8;
        s.fpu.fpcr = next() & (next() % 2 ? 0xfff0 : 0xf0);
        s.fpu.pending = next() % 4 == 0;
        s.fpu.fpsr = next() & 0xfff8;
        s.fpu.used = next() % 2;
        Mc68881 d(model);
        d.setTiming(timing);
        if (!d.loadState(s)) continue;
        accepted++;
        CHECK_EQ(stateOf(d).clocks, timing ? s.clocks : 0);
        CHECK_EQ(stateOf(d).waitClocks, timing ? s.waitClocks : 0);
        for (int j = 0; j < 40; j++) {
            // Mostly the access that the phase expects, so that the dialogs go on, else any access
            const uint32_t r = next();
            const uint8_t phase = stateOf(d).phase;
            uint32_t address = r & 8 ? kResponse : kOperand + (j & 1) * 2;
            bool write = address != kResponse && phase != 10 && phase != 11;
            if ((r & 7) == 0) {
                address = r >> 4 & 0x1e;
                write = r >> 3 & 1;
            } else if (phase == 8) {
                address = kSelect;
                write = false;
            }
            if (stateOf(d).address && (r & 0x700)) {
                address = kAddress + (r >> 6 & 2);
                write = true;
            }
            if (write) {
                d.write16(address, (uint16_t)(r >> 9));
            } else {
                d.read16(address);
            }
            d.addCycles(next() % 4 ? next() % 30 : 0);
            Mc68881 copy(model);
            copy.setTiming(timing);
            CHECK_EQ(copy.loadState(stateOf(d)), true);
            CHECK_EQ(same(stateOf(copy), stateOf(d)), 1);
        }
    }
    CHECK_EQ(accepted > 10000, 1);
}

// clocks: that pass with each access, or 0 without execution times
void testState(FpuModel model, uint32_t clocks) {
    // After every access of generated dialogs, a copy made with saveState() and loadState() goes on in the same way
    Mc68881 a(model);
    int overlaps = 0;
    a.setTiming(clocks != 0);
    uint32_t random = 1;
    for (int i = 0; i < 200000 && failures < 10; i++) {
        random = random * 1103515245 + 12345;
        const uint32_t r = random >> 8;
        static const uint8_t kReads[] = {0x00, 0x00, 0x00, 0x10, 0x12, 0x14};
        static const uint8_t kWrites[] = {0x0a, 0x0a, 0x0e, 0x02, 0x10, 0x12};
        a.addCycles(clocks);
        if (i % 64 == 0) { // often without enabled exceptions, for overlapping instructions
            Mc68881State t = stateOf(a);
            t.fpu.fpcr &= 0xf0;
            t.fpu.pending = 0;
            for (int n = 0; n < 8; n++) {
                t.fpu.fp[n].signExp = (uint16_t)(0x3fff + n);
                t.fpu.fp[n].mant = 0xc000000000000001ULL;
            }
            if (!a.loadState(t)) a.reset();
        }
        const Mc68881State s = stateOf(a);
        if (s.moved && s.clocks > s.waitClocks) overlaps++;
        Mc68881 b(model);
        b.setTiming(clocks != 0);
        CHECK_EQ(b.loadState(s), true);
        CHECK_EQ(same(stateOf(b), s), 1);
        // Mostly what the phase expects, so that the dialogs get to their end
        uint32_t address = 0x00;
        bool write = false;
        if (s.address && (r & 7)) {
            write = true;
            address = kAddress + (r >> 3 & 2);
        } else if (s.phase >= 7 && (r & 7)) {
            write = s.phase == 7 || s.phase == 9;
            address = s.phase == 8 ? 0x14 : 0x10 + (r >> 3 & 2);
        } else if (s.phase <= 2 || (r & 7) == 0) {
            write = (r >> 8 & 3) != 0;
            address = write ? kWrites[(r >> 10) % 6] : kReads[(r >> 10) % 6];
        }
        uint16_t value = (uint16_t)(random >> 15);
        // FDIV FP1,FP0; FMUL FP2,FP3; FADD.L <ea>,FP2; FMOVE.S <ea>,FP4; FMOVE FP5,FP6; FMOVE.S and .D to memory
        static const uint16_t kOverlapping[] = {0x0420, 0x09a3, 0x4122, 0x4600, 0x1700, 0x6480, 0x7480, 0x6400};
        if (address == kCommand && (r & 0x30000)) value = kOverlapping[r >> 18 & 7];
        if (write) {
            a.write16(address, value);
            b.write16(address, value);
        } else {
            const uint16_t x = a.read16(address);
            CHECK_EQ(b.read16(address), x);
        }
        CHECK_EQ(same(stateOf(a), stateOf(b)), 1);
    }
    CHECK_EQ(overlaps > 100, model == FpuModel::MC68882 && clocks != 0);

    // Values that are not valid
    const auto rejected = [clocks](Mc68881State s) {
        Mc68881 d;
        d.setTiming(clocks != 0);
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
    s.phase = 13;
    CHECK_EQ(rejected(s), 1);
    s.phase = 1; // needs an operand to the FPU
    s.word = 0;
    CHECK_EQ(rejected(s), 1);
    // An instruction address that is missing, only before other accesses
    for (int phase = 0; phase <= 4; phase++) {
        if (phase == 2) continue;
        s = stateOf(Mc68881(FpuModel::MC68882));
        s.phase = (uint8_t)phase;
        s.word = 0x4000;
        s.fpu.used = true;
        s.clocks = 1;
        Mc68881 d(FpuModel::MC68882);
        CHECK_EQ(d.loadState(s), true);
        s.address = 1;
        CHECK_EQ(d.loadState(s), phase == 0);
    }
    // FMOVE.L to memory asks for the address during the conversion, and the state is valid without it
    s = stateOf(Mc68881(FpuModel::MC68882));
    s.phase = 6;
    s.word = 0x6000;
    s.fpu.used = true;
    s.waitClocks = 1;
    s.address = 1;
    CHECK_EQ(Mc68881(FpuModel::MC68882).loadState(s), true);
    // Clocks only where the FPU can be busy
    static const struct {
        uint8_t phase;
        uint16_t word;
        bool valid;
    } kBusy[] = {{0, 0, true}, {1, 0x4000, true}, {2, 0, false}, {3, 0, true}, {4, 0, true}, {5, 0x7c00, true},
                 {6, 0x6000, true}, {6, 0xf800, false}, {7, 0x7c00, false}, {8, 0xd001, false}, {9, 0x4000, false},
                 {10, 0x6000, false}, {11, 0, false}, {12, 0, false}};
    for (const auto& b : kBusy) {
        s = good;
        s.phase = b.phase;
        s.word = b.word;
        s.primitive = 0x1d0d;
        s.frameLongs = 6;
        CHECK_EQ(rejected(s), 0);
        s.waitClocks = 1;
        s.clocks = b.phase >= 5 ? 0 : 1; // FMOVE to memory
        CHECK_EQ(rejected(s), 1); // no instruction since the reset
        s.fpu.used = true;
        CHECK_EQ(rejected(s), !b.valid);
        // The longest time is that of FMOVE.P to memory
        static const uint32_t kLongest[] = {1942, 1943, 0xffffffff};
        for (uint32_t clocks : kLongest) {
            s.waitClocks = clocks;
            if (s.clocks) s.clocks = clocks;
            CHECK_EQ(rejected(s), !b.valid || clocks != 1942);
        }
    }
    for (int phase = 11; phase <= 12; phase++) {
        static const struct {
            uint8_t size, longs;
            bool valid;
        } kFrames[] = {{6, 0, true}, {6, 5, true}, {6, 6, false}, {45, 44, true}, {45, 45, false},
                       {0, 0, false}, {7, 0, false}};
        for (const auto& f : kFrames) {
            s = good;
            s.phase = (uint8_t)phase;
            s.frameLongs = f.size;
            s.longs = f.longs;
            CHECK_EQ(rejected(s), !f.valid);
        }
    }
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

// The registers on the 32-bit bus of a 68020 (UM 7.2, Tables 7-2 and 9-3; MC68020 User's Manual 7.1.4)
void testCpuSpace() {
    Mc68881 d;
    uint32_t v = 0x55;
    // Only CPU space type 2 with the ID, with any value in A31-A20 and A12-A5
    for (uint32_t bits = 0; bits < 128; bits++) {
        for (int id = 0; id < 8; id++) {
            const bool hit = bits == (0x10u | (uint32_t)id);
            v = 0x55;
            CHECK_EQ(d.cpuSpaceRead(bits << 13, 2, v, id), hit);
            CHECK_EQ(v, hit ? 0x0802 : 0x55);
            const Mc68881State before = stateOf(d);
            CHECK_EQ(d.cpuSpaceWrite(bits << 13 | kSelect, 2, 0, id), hit); // a protocol violation
            CHECK_EQ(same(before, stateOf(d)), !hit);
            d.reset();
        }
    }
    for (int id : {-1, 8, 16}) CHECK_EQ(d.cpuSpaceRead(0x20000 | (uint32_t)id << 13, 2, v, id), false);
    CHECK_EQ(d.cpuSpaceRead(0xfff23fe0, 2, v), true);
    CHECK_EQ(d.cpuSpaceRead(0x20000, 2, v), false); // the default is ID 1
    CHECK_EQ(d.cpuSpaceWrite(0x20000, 2, 0), false);

    // An operand of 1 or 2 bytes is in the upper part of the operand register, whatever the size of the access
    const auto read = [&d](uint32_t address, int size) {
        uint32_t value = 0;
        CHECK_EQ(d.cpuSpaceRead(0x22000 | address, size, value), true);
        return value;
    };
    const auto write = [&d](uint32_t address, int size, uint32_t value) {
        CHECK_EQ(d.cpuSpaceWrite(0x22000 | address, size, value), true);
    };
    const struct {
        int size;
        uint32_t byte, word; // -2 as the operand
    } kSizes[] = {{1, 0xfe, 0}, {2, 0xfe00, 0xfffe}, {4, 0xfe000000, 0xfffe0000}};
    for (const auto& s : kSizes) {
        for (int word = 0; word < 2; word++) {
            if (word && s.size == 1) continue;
            write(kCommand, 2, word ? 0x5000 : 0x5800); // FMOVE.W or FMOVE.B <ea>,FP0
            CHECK_EQ(read(kResponse, 2), word ? 0x9502 : 0x9501);
            write(kOperand, s.size, word ? s.word : s.byte);
            CHECK_EQ(read(kResponse, 2), 0x0900);
            CHECK_EQ(stateOf(d).fpu.fp[0].signExp, 0xc000);
            CHECK_EQ(stateOf(d).fpu.fp[0].mant, 0x8000000000000000);
            write(kCommand, 2, word ? 0x7000 : 0x7800);
            CHECK_EQ(read(kResponse, 2), 0x8900);
            CHECK_EQ(read(kResponse, 2), word ? 0xb102 : 0xb101);
            const uint32_t got = read(kOperand, s.size);
            CHECK_EQ(word ? got >> 8 * (s.size - 2) : got >> 8 * (s.size - 1), word ? 0xfffe : 0xfe);
            CHECK_EQ(read(kResponse, 2), 0x0802);
        }
    }
    // A long word is one bus cycle, of any size. The other bytes: MC68020 User's Manual, Table 5-5
    const struct {
        uint32_t address;
        int size;
        uint32_t value, operand;
    } kWrites[] = {{0x10, 4, 0x12345678, 0x12345678}, {0x10, 2, 0x1234, 0x12341234}, {0x12, 2, 0x1234, 0x12341234},
                   {0x10, 1, 0x12, 0x12121212},       {0x13, 1, 0x12, 0x12121212},
                   {0x11, 3, 0x345678, 0x34345678}};
    for (const auto& w : kWrites) {
        write(kCommand, 2, 0x8400); // FMOVE.L <ea>,FPIAR
        CHECK_EQ(read(kResponse, 2), 0x9704);
        write(w.address, w.size, w.value);
        CHECK_EQ(read(kResponse, 2), 0x0802);
        CHECK_EQ(stateOf(d).fpu.fpiar, w.operand);
        write(kAddress, 4, 0);
        write(w.address + 8, w.size, w.value);
        CHECK_EQ(stateOf(d).fpu.fpiar, w.operand);
    }
    const struct {
        uint32_t address;
        int size;
        uint32_t value;
    } kReads[] = {{0x10, 4, 0x12345678}, {0x10, 2, 0x1234}, {0x12, 2, 0x5678}, {0x10, 1, 0x12},
                  {0x11, 1, 0x34},       {0x12, 1, 0x56},   {0x13, 1, 0x78},   {0x11, 3, 0x345678}};
    write(kAddress, 4, 0x12345678);
    for (const auto& r : kReads) {
        write(kCommand, 2, 0xa400); // FMOVE.L FPIAR,<ea>
        CHECK_EQ(read(kResponse, 2), 0xb304);
        CHECK_EQ(read(r.address, r.size), r.value);
        CHECK_EQ(read(kResponse, 2), 0x0802);
    }
    // What the CPU puts on the bytes that a write does not address: MC68020 User's Manual, Table 5-5, with the bytes
    // OP0 to OP3 as $12 to $78. By size, then by A1-A0
    static const uint32_t kBus[4][4] = {
        {0x78787878, 0x78787878, 0x78787878, 0x78787878},
        {0x56785678, 0x56567856, 0x56785678, 0x56567856},
        {0x34567812, 0x34345678, 0x34563456, 0x34345634},
        {0x12345678, 0x12123456, 0x12341234, 0x12123412},
    };
    for (int size = 1; size <= 4; size++) {
        for (uint32_t offset = 0; offset < 4; offset++) {
            write(kAddress, 4, 0);
            write(kAddress + offset, size, 0x12345678); // any other bus cycle is at $1C, which has no register
            CHECK_EQ(stateOf(d).fpu.fpiar, kBus[size - 1][offset]);
            write(0x14 + offset, size, 0x12345678); // up to $1A: a violation, and maybe a second bus cycle at $18
            const int left = size - 4 + (int)offset;
            CHECK_EQ(stateOf(d).fpu.fpiar, left > 0 ? kBus[left - 1][0] : kBus[size - 1][offset]);
            write(kControl, 2, 1);
        }
    }
    write(kCommand + 1, 2, 0x2034); // a 16-bit register at an odd address: the upper byte on both halves
    CHECK_EQ(stateOf(d).word, 0x2020);
    CHECK_EQ(read(kResponse, 2), 0x5c0b);
    write(kControl, 2, 1);

    // From one coprocessor to the next: the bus cycles up to there count
    v = 0x55;
    CHECK_EQ(d.cpuSpaceWrite(0x23ffa, 4, 0x11223344), true);
    CHECK_EQ(stateOf(d).fpu.fpiar, 0x11221122);
    for (int coprocessor = 1; coprocessor < 3; coprocessor++) {
        Mc68881 other;
        other.write16(kCommand, 0x2000);
        const bool second = coprocessor == 2; // its registers come after the end
        CHECK_EQ(other.cpuSpaceRead(0x23fff, 4, v, coprocessor), false);
        CHECK_EQ(v, 0x55);
        CHECK_EQ(other.cpuSpaceWrite(0x23fff, 4, 0x12345678, coprocessor), false);
        CHECK_EQ(stateOf(other).phase, 3); // the command still waits for the first response
        CHECK_EQ(other.cpuSpaceRead(0x24000, 2, v, coprocessor), second);
        CHECK_EQ(v, second ? 0x5c0b : 0x55);
        v = 0x55;
    }
    for (int size : {-1, 0, 5}) {
        const Mc68881State before = stateOf(d);
        v = 0x55;
        CHECK_EQ(d.cpuSpaceRead(0x22014, size, v), false);
        CHECK_EQ(d.cpuSpaceWrite(0x22014, size, 0), false);
        CHECK_EQ(v, 0x55);
        CHECK_EQ(same(before, stateOf(d)), true);
    }

    // 16-bit registers: bytes, and more than one register
    write(kCommand, 1, 0x20); // on both halves: $2020
    CHECK_EQ(read(kResponse, 1), 0x5c);
    CHECK_EQ(read(kResponse + 1, 1), 0x0b);
    CHECK_EQ(read(kResponse, 4), 0x5c0bffff);
    write(kControl + 1, 1, 0);
    CHECK_EQ(read(kResponse, 2), 0x0802);
    CHECK_EQ(read(kResponse + 1, 2), 0x02ff);
    write(kCommand, 4, 0x20001234); // the command, and a register that does not exist
    CHECK_EQ(read(kResponse, 2), 0x5c0b);
    write(kControl, 2, 1);
    write(0x08, 4, 0x12342000); // the other way round
    CHECK_EQ(read(kResponse, 2), 0x5c0b);
    write(0x00, 4, 0x00000001); // read-only, then the control register
    CHECK_EQ(read(kResponse, 2), 0x0802);
    write(kCondition, 4, 0x000f0000); // a condition, then the operand register: a protocol violation
    CHECK_EQ(read(kResponse, 2), 0x1d0d);
    write(kControl, 2, 2);
    // The register list
    for (uint32_t address : {0x14u, 0x15u, 0x16u}) {
        write(kCommand, 2, 0xf081); // FMOVEM FP0/FP7,<ea>
        CHECK_EQ(read(kResponse, 2), 0xa10c);
        const uint32_t list = read(address, 1);
        CHECK_EQ(list, address == 0x14 ? 0x81 : address == 0x15 ? 0 : 0xff);
        CHECK_EQ(stateOf(d).phase == 10, address != 0x16); // kTransferOut
        write(kControl, 2, 1);
    }
    write(kCommand, 2, 0xf081);
    CHECK_EQ(read(kResponse, 2), 0xa10c);
    CHECK_EQ(read(kSelect, 4), 0x8100ffff);
    write(kControl, 2, 1);
    CHECK_EQ(read(0x0c, 2), 0xffff);
    CHECK_EQ(read(kAddress, 4), 0xffffffff);
    CHECK_EQ(read(0x1c, 4), 0xffffffff);
    write(0x1c, 4, 0);
    write(0x16, 2, 0);
    CHECK_EQ(read(kResponse, 2), 0x0802);
}

// The dialogs of a 68020 give the same results as those on a 16-bit bus
void testCpuSpaceDialogs(FpuModel model) {
    Mc68881 a(model), b(model);
    Driver narrow(a), wide(b);
    wide.coprocessor = true;
    fpu_sequence::Generator g(11);
    uint32_t in[24];
    for (uint32_t& v : in) v = 0;
    for (int i = 0; i < 100000 && !failures; i++) {
        const fpu_sequence::Step s = g.next();
        for (int j = 23; j >= 3; j--) in[j] = in[j - 3];
        for (int j = 0; j < 3; j++) in[j] = s.data[j];
        const uint16_t r = narrow.run(s.conditional, s.word, s.address, s.dn, in);
        CHECK_EQ(wide.run(s.conditional, s.word, s.address, s.dn, in), r);
        CHECK_EQ(wide.outLongs, narrow.outLongs);
        for (int j = 0; j < narrow.outLongs; j++) CHECK_EQ(wide.out[j], narrow.out[j]);
        const bool exception = (r & 0x1c00) == 0x1c00;
        for (Driver* driver : {&narrow, &wide}) {
            if (i % 5 == 0) driver->saveAndRestore(false);
            if (exception) driver->write(0x02, 1);
            if (exception && model == FpuModel::MC68882) driver->saveAndRestore(true);
        }
        CHECK_EQ(wide.sum, narrow.sum);
        CHECK_EQ(same(stateOf(a), stateOf(b)), true);
    }
}

// An access that the dialog does not expect does the same on both buses. A long word is two accesses on the 16-bit one.
void testCpuSpaceViolations(FpuModel model) {
    static const uint16_t kWords[] = {0x4000, 0x5800, 0x4800, 0x6000, 0x7800, 0x6800, 0x7c90, 0x9c00, 0xbc00,
                                      0xd0c0, 0xf0c0, 0xd810, 0xf810, 0x0422, 0x2000};
    for (uint16_t word : kWords) {
        for (int accesses = 0; accesses < 8; accesses++) {
            Mc68881 start(model);
            start.write16(kCommand, word);
            // Goes on with the dialog, up to this access
            for (int i = 0; i < accesses; i++) {
                const uint8_t phase = stateOf(start).phase;
                if (stateOf(start).address) {
                    writeLong(start, kAddress, 0x1234);
                } else if (phase == 8) { // kSelect
                    start.read16(kSelect);
                } else if (phase == 7 || phase == 9) { // kRegister, kTransferIn
                    writeLong(start, kOperand, 0x01000000);
                } else if (phase == 10) {
                    readLong(start, kOperand);
                } else {
                    start.read16(kResponse);
                }
            }
            const Mc68881State s = stateOf(start);
            const Command c = Fpu().decode(s.word);
            const bool transfer = s.phase == 9 || s.phase == 10;
            const bool upperOnly = transfer && c.length - 4 * s.longs <= 2;
            for (uint32_t address = 0; address < 0x20; address += 2) {
                const bool isLong = address >= 0x10 && (address & 6) == 0;
                if (address >= 0x10 && (address & 2)) continue;
                for (int write = 0; write < 2; write++) {
                    Mc68881 narrow = start, wide = start;
                    const int size = isLong ? 4 : 2;
                    const bool both = isLong && !(address == kOperand && upperOnly);
                    uint32_t got = 0, want = 0;
                    if (write) {
                        narrow.write16(address, 0x0100);
                        if (both) narrow.write16(address + 2, 0);
                        CHECK_EQ(wide.cpuSpaceWrite(0x22000 | address, size, isLong ? 0x01000000 : 0x0100), true);
                    } else {
                        want = narrow.read16(address);
                        if (isLong) want = want << 16 | (both ? narrow.read16(address + 2) : 0xffff);
                        CHECK_EQ(wide.cpuSpaceRead(0x22000 | address, size, got), true);
                        CHECK_EQ(got, want);
                    }
                    CHECK_EQ(same(stateOf(narrow), stateOf(wide)), true);
                }
            }
        }
    }
}

} // namespace

int main() {
    testReset();
    testFirstResponse();
    testAccesses();
    testExceptions();
    testRestore();
    testBytes();
    testHalves();
    testCpuSpace();
    testRegisters();
    testFrames();
    testMc68882();
    testDialogs82();
    testTiming();
    testTiming82();
    testOverlap();
    testOverlapAbort();
    testOverlapShort();
    testOverlapInteger();
    testOverlapState();
    testExample();
    static const FpuModel kModels[] = {FpuModel::MC68881, FpuModel::MC68882};
    for (FpuModel model : kModels) {
        testInstructions(model, 0);
        testInstructions(model, 8);
        testInstructions(model, 100000);
        testConditionCodes(model);
        testTimingAbort(model);
        testCpuSpaceDialogs(model);
        testCpuSpaceViolations(model);
        testFrameState(model);
        testArbitraryStates(model);
        testContextSwitch(model);
        testArbitraryFrames(model);
    }
    testState(FpuModel::MC68881, 0);
    testState(FpuModel::MC68881, 8);
    testState(FpuModel::MC68882, 0);
    testState(FpuModel::MC68882, 8);
    using mc68881_sequence::kSteps;
    CHECK_EQ(mc68881_sequence::checksum(kSteps, FpuModel::MC68881), mc68881_sequence::kChecksum);
    CHECK_EQ(mc68881_sequence::checksum(kSteps, FpuModel::MC68882), mc68881_sequence::kChecksum82);
    printf(failures ? "%d failures\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
