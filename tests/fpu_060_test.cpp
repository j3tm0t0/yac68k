// Tests of the FPU of the MC68060 as a unit without a CPU (yac68k/detail/fpu_060.h). Written from the manuals and the
// design in issue #18, without src/fpu_060.cpp, by another author. fpu_060_model.h has the sources, a model of the
// whole unit, and what "choice" means. The tables here have literal values, so that an error in the model would be
// seen.
#include <stdio.h>

#include "fpu_060_model.h"
#include "fpu_cases.h"
#include "fpu_codes_cases.h"

using namespace m68k::fpu;
using namespace fpu_cases;
using model060::State;

namespace {

int failures = 0;
unsigned long cases = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

const uint32_t kAddress = 0x00123456;
const uint32_t kUnwritten = 0xa5a5a5a5;

void set(Fpu060& fpu, int n, Extended x) { fpu.writeRegister(n, wordsOf(x).w); }
Extended get(const Fpu060& fpu, int n) {
    uint32_t d[3] = {kUnwritten, kUnwritten, kUnwritten};
    fpu.readRegister(n, d);
    return Extended{(uint16_t)(d[0] >> 16), (uint64_t)d[1] << 32 | d[2]};
}
bool equal(Extended a, Extended b) { return a.signExp == b.signExp && a.mant == b.mant; }

int run(Fpu060& fpu, uint16_t word, uint32_t* data = nullptr, uint32_t address = kAddress) {
    uint32_t none[3] = {0, 0, 0};
    return fpu.execute(fpu.decode(word), address, data ? data : none);
}
void writeControl(Fpu060& fpu, uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    uint32_t data[3] = {fpcr, fpsr, fpiar};
    run(fpu, 0x9c00, data);
}

// --- The unit against the model

// The name of what differs, or null
const char* difference(const Fpu060& fpu, const State& s) {
    for (int i = 0; i < 8; i++) {
        if (!equal(get(fpu, i), s.fp[i])) return "FP register";
    }
    if (fpu.control() != s.fpcr) return "FPCR";
    if (fpu.status() != s.fpsr) return "FPSR";
    if (fpu.instructionAddress() != s.fpiar) return "FPIAR";
    if (fpu.used() != s.used) return "used()";
    if (fpu.pendingException() != s.pending) return "pendingException()";
    if (!equal(fpu.exceptionOperand(), s.operand)) return "exceptionOperand()";
    uint32_t w[Fpu060::kFrameLength] = {kUnwritten, kUnwritten, kUnwritten};
    fpu.saveFrame(w);
    const model060::Frame f = model060::frameOf(s);
    if (w[0] != f.w[0] || w[1] != f.w[1] || w[2] != f.w[2]) return "saveFrame()";
    return nullptr;
}

void report(const char* what, uint16_t word, const uint32_t data[3], const State& before, const Fpu060& fpu,
            const State& want) {
    if (++failures > 60) return;
    printf("  %s: word %04x (%s) data %08x %08x %08x FPCR %04x\n", what, word,
           word >> 13 == 3 ? "FMOVE to memory" : model040::opmode(word & 0x7f).name, (unsigned)data[0],
           (unsigned)data[1], (unsigned)data[2], (unsigned)before.fpcr);
    const int shown[] = {word >> 7 & 7, word >> 10 & 7};
    for (int i : shown) {
        const Extended a = before.fp[i], b = get(fpu, i), c = want.fp[i];
        printf("    FP%d %04x %016llx, then %04x %016llx, want %04x %016llx\n", i, a.signExp,
               (unsigned long long)a.mant, b.signExp, (unsigned long long)b.mant, c.signExp,
               (unsigned long long)c.mant);
    }
    const Extended a = fpu.exceptionOperand();
    printf("    FPSR %08x, then %08x, want %08x; FPIAR %x want %x; pending %d want %d; used %d want %d\n"
           "    operand %04x %016llx want %04x %016llx\n",
           (unsigned)before.fpsr, (unsigned)fpu.status(), (unsigned)want.fpsr, (unsigned)fpu.instructionAddress(),
           (unsigned)want.fpiar, fpu.pendingException(), want.pending, fpu.used(), want.used, a.signExp,
           (unsigned long long)a.mant, want.operand.signExp, (unsigned long long)want.operand.mant);
}

void load(Fpu060& fpu, State& s) {
    for (int i = 0; i < 8; i++) set(fpu, i, s.fp[i]);
    writeControl(fpu, s.fpcr, s.fpsr, s.fpiar);
    s.used = true;
}

// One command word of the opclasses 0, 2 or 3 on both. Returns whether they agree
bool compareStep(Fpu060& fpu, State& s, uint16_t word, const uint32_t in[3], uint32_t address) {
    cases++;
    const State before = s;
    const int opclass = word >> 13, length = kLengths[word >> 10 & 7];
    uint32_t data[3] = {in[0], in[1], in[2]};
    for (int i = 0; i < 3 && opclass == 3; i++) data[i] = kUnwritten;
    const int vector = fpu.execute(fpu.decode(word), address, data);
    const char* wrong = nullptr;
    if (s.pending) { // nothing happens
        if (vector != s.pending) wrong = "vector of a pending exception";
    } else {
        const model060::Outcome out =
            opclass == 3 ? model060::store(s, word, address) : model060::operate(s, word, address, in);
        if (vector != out.vector) wrong = "vector";
        else if (vector && fpu.frameFormat() != out.frame) wrong = "frameFormat()";
        else if (opclass == 3 && fpu.storesData() != out.stores) wrong = "storesData()";
        else if (out.stores) {
            for (int i = 0; i * 4 < length; i++) {
                if (data[i] == out.data[i]) continue;
                wrong = "stored data";
                printf("  long word %d: %08x, want %08x\n", i, (unsigned)data[i], (unsigned)out.data[i]);
            }
        }
    }
    if (!wrong) wrong = difference(fpu, s);
    if (!wrong) return true;
    report(wrong, word, in, before, fpu, s);
    return false;
}

// --- Reset

const Extended kX1 = {0x3fff, kOne}, kX0 = {0, 0}, kInf = {0x7fff, 0};
const Extended kSn = {0x7fff, 0x8000000000000001ULL};
const Extended k3 = {0x4000, 0xc000000000000000ULL};

void testReset() {
    Fpu060 fpu;
    for (int round = 0; round < 2; round++) {
        cases++;
        for (int i = 0; i < 8; i++) {
            CHECK_EQ(get(fpu, i).signExp & 0x7fff, 0x7fff); // nonsignaling NANs (UM 6-36)
            CHECK_EQ(get(fpu, i).mant >> 62 & 1, 1);
        }
        CHECK_EQ(fpu.control(), 0);
        CHECK_EQ(fpu.status(), 0);
        CHECK_EQ(fpu.instructionAddress(), 0);
        CHECK_EQ(fpu.used(), 0);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(equal(fpu.exceptionOperand(), kX0), 1);
        set(fpu, 0, kX1);
        set(fpu, 1, Extended{0, 1});
        writeControl(fpu, 0xff00, 0x0ffffff8, 7);
        run(fpu, 1 << 10);
        CHECK_EQ(fpu.pendingException(), 55);
        fpu.reset();
    }
}

// --- decode(), readsOperand(), unimplementedAddress()

void testDecode() {
    static const uint8_t kCount[8] = {1, 1, 1, 2, 1, 2, 2, 3}; // control registers (PRM 5-85, 5-90)
    int hardware = 0, software = 0, illegal = 0;
    for (uint32_t w = 0; w < 0x10000 && failures < 20; w++) {
        cases++;
        Fpu060 fpu;
        const Command c = fpu.decode((uint16_t)w);
        const int opclass = w >> 13, format = w >> 10 & 7;
        const model060::Kind kind = model060::kindOf(w & 0x7f);
        Transfer transfer = kIllegal;
        int length = 0, ea = -1, dn = kNoRegister;
        bool address = false; // vector 60 in every addressing mode
        bool immediate = false;
        switch (opclass) {
        case 0:
            transfer = kind == model060::kIllegalWord ? kIllegal
                     : kind == model060::kHardware ? kNoTransfer : kUnimplemented;
            if (w < 0x80) (transfer == kIllegal ? illegal : transfer == kNoTransfer ? hardware : software)++;
            break;
        case 2:
            if (format == 7) {
                transfer = kUnimplemented; // FMOVECR
                break;
            }
            if (kind == model060::kIllegalWord) break;
            transfer = kind == model060::kHardware ? kOperandIn : kUnimplemented;
            length = kLengths[format];
            ea = length > 4 ? kEaMemory : kEaData;
            immediate = length == 12;
            break;
        case 3:
            transfer = kOperandOut;
            length = kLengths[format];
            ea = length > 4 ? kEaMemoryAlterable : kEaDataAlterable;
            if (format == 7) dn = w >> 4 & 7;
            break;
        case 4:
        case 5: {
            const bool out = opclass == 5, one = kCount[format] == 1, fpiar = format < 2;
            transfer = out ? kControlOut : kControlIn;
            length = 4 * kCount[format];
            ea = one ? fpiar ? (out ? kEaAlterable : kEaAny) : (out ? kEaDataAlterable : kEaData)
                     : (out ? kEaMemoryAlterable : kEaMemory);
            immediate = !out && !one;
            break;
        }
        case 6:
        case 7:
            transfer = opclass == 7 ? kRegistersOut : kRegistersIn;
            length = 12;
            ea = opclass == 7 ? kEaControlAlterable : kEaControl;
            if (w & 0x800) dn = w >> 4 & 7;
            address = dn != kNoRegister;
            break;
        default: break;
        }
        const bool legal = transfer != kIllegal;
        if (c.word != w || c.transfer != transfer || (legal && c.length != length) || (ea >= 0 && c.ea != ea) ||
            c.passAddress || (legal && c.dataRegister != dn)) {
            printf("  command word %04x: transfer %d (want %d) length %d (%d) ea %d (%d) Dn %d (%d) address %d\n",
                   (unsigned)w, c.transfer, transfer, c.length, length, c.ea, ea, c.dataRegister, dn, c.passAddress);
            failures++;
        }
        // UM Table 6-11 and 6-22
        if (legal && (Fpu060::unimplementedAddress(c, false) != address ||
                      Fpu060::unimplementedAddress(c, true) != (address || immediate))) {
            printf("  command word %04x: unimplementedAddress()\n", (unsigned)w);
            failures++;
        }
        // The software fetches the operand of the others itself (UM 6-21)
        if ((transfer == kOperandIn || transfer == kUnimplemented) &&
            Fpu060::readsOperand(c) != (transfer == kOperandIn && format != 3)) {
            printf("  command word %04x: readsOperand()\n", (unsigned)w);
            failures++;
        }
        if (fpu.used()) {
            printf("  command word %04x: decode() changes the FPU\n", (unsigned)w);
            failures++;
        }
    }
    // Two more than on the MC68040: FINT and FINTRZ. The 24 other names of the MC68881, FSINCOS with 8 codes
    CHECK_EQ(hardware, 30);
    CHECK_EQ(software, 31);
    CHECK_EQ(illegal, 67);
    CHECK_EQ(Fpu060::unimplementedAddress(Fpu060().decode(0x0029), true), 0);
}

// --- Every opmode with every pair of operand types

const uint32_t kEnables[] = {0x0000, 0x0200, 0xff00};

void testOperandTypes() {
    static const Extended kIntegers[] = { // for FINT: ties, and more bits than single and double precision
        {0x3ffe, kOne}, {0xbffe, kOne}, {0x3ffd, kOne}, {0xbffd, kOne}, {0x3fff, 0xc000000000000000ULL},
        {0x4000, 0xa000000000000000ULL}, {0xc000, 0xa000000000000000ULL}, {0x403d, ~(uint64_t)0},
        {0x403e, ~(uint64_t)0}, {0xc016, 0xffffff8000000000ULL}, {0x4017, 0xffffff8000000000ULL},
        {0x4034, 0xfffffffffffffc00ULL}, {0x403d, 0x8000000000000401ULL},
    };
    const int integers = (int)(sizeof kIntegers / sizeof kIntegers[0]);
    const int memory = (int)(sizeof kMemory / sizeof kMemory[0]);
    for (const model040::Opmode& o : model040::kOpmodes) {
        const int modes = model060::kindOf(o.code) == model060::kHardware ? 12 : 1;
        for (uint32_t enable : kEnables) {
            for (int mode = 0; mode < modes; mode++) {
                for (int d = 0; d < kOperandCount; d++) {
                    const int registers = kOperandCount + integers;
                    for (int i = 0; i < 2 * registers + memory && failures < 30; i++) {
                        Fpu060 fpu;
                        State s = model060::resetState();
                        s.fp[2] = kOperands[d];
                        s.fpcr = enable | (uint32_t)(mode / 4) << 6 | (uint32_t)(mode % 4) << 4;
                        s.fpsr = 0x0a5aff00;
                        s.fpiar = 5;
                        uint32_t data[3] = {0, 0, 0};
                        uint16_t word = (uint16_t)(2 << 7 | o.code);
                        const int k = i % registers;
                        const Extended x = k < kOperandCount ? kOperands[k] : kIntegers[k - kOperandCount];
                        if (i < registers) { // FP5,FP2
                            s.fp[5] = x;
                            word |= 5 << 10;
                        } else if (i < 2 * registers) { // .X, with the unused word not zero
                            const Words w = wordsOf(x);
                            data[0] = w.w[0] | 0x1234;
                            data[1] = w.w[1];
                            data[2] = w.w[2];
                            word |= 0x4000 | 2 << 10;
                        } else {
                            const int m = i - 2 * registers;
                            for (int j = 0; j < 3; j++) data[j] = kMemory[m].data[j];
                            word = (uint16_t)(word | 0x4000 | kMemory[m].format << 10);
                        }
                        load(fpu, s);
                        compareStep(fpu, s, word, data, kAddress);
                    }
                }
            }
        }
    }
}

void testStoreTypes() {
    for (int format = 0; format < 8; format++) {
        for (uint32_t enable = 0; enable < 0x10000; enable += 0x0100) { // every combination
            for (int mode = 0; mode < 4; mode++) {
                for (int i = 0; i < kOperandCount + kMoreCount && failures < 30; i++) {
                    Fpu060 fpu;
                    State s = model060::resetState();
                    s.fp[3] = i < kOperandCount ? kOperands[i] : kMore[i - kOperandCount];
                    s.fpcr = enable | (uint32_t)(i % 3) << 6 | (uint32_t)mode << 4;
                    s.fpsr = 0x0533ff00;
                    load(fpu, s);
                    const uint32_t none[3] = {0, 0, 0};
                    compareStep(fpu, s, (uint16_t)(0x6000 | format << 10 | 3 << 7 | 0x15), none, kAddress);
                }
            }
        }
    }
}

// --- Literal cases, worked out by hand from the manual

struct Case {
    const char* name;
    uint16_t word;
    Extended dst, src;    // FP2 and FP1
    uint32_t data[3];     // the operand in memory, or what is stored
    uint32_t fpcr;
    int vector, returned; // pending afterwards, and the result of execute()
    int frame;            // stack frame
    uint32_t status;      // FPSR; before: codes N and Z, the quotient $5a, all of EXC
    Extended result;      // FP2 afterwards
    uint32_t saved[3];    // FSAVE
};

void testLiteral() {
    const uint16_t r = 1 << 10 | 2 << 7;                               // FP1,FP2
    const uint16_t s = 0x4000 | 1 << 10 | 2 << 7, d = 0x4000 | 5 << 10 | 2 << 7, l = 0x4000 | 2 << 7; // <ea>,FP2
    const uint16_t x = 0x4000 | 2 << 10 | 2 << 7, p = 0x4000 | 3 << 10 | 2 << 7;
    const uint16_t out = 0x6000 | 1 << 7;                              // FP1,<ea>
    static const Extended kNan = {0x7fff, ~(uint64_t)0};
    const Case kCases[] = {
        {"FADD", (uint16_t)(r | 0x22), kX1, k3, {0, 0, 0}, 0xff00, 0, 0, 0, 0x005a0000, {0x4001, kOne}, {0x6000, 0, 0}},
        // FINT and FINTRZ are in the hardware (UM Table 6-11): 2.5
        {"FINT to even", (uint16_t)(r | 0x01), kX1, {0x4000, 0xa000000000000000ULL}, {0, 0, 0}, 0, 0, 0, 0,
         0x005a0208, {0x4000, kOne}, {0x6000, 0, 0}},
        {"FINTRZ, although the mode is to plus infinity", (uint16_t)(r | 0x03), kX1, {0x4000, 0xa000000000000000ULL},
         {0, 0, 0}, 0x30, 0, 0, 0, 0x005a0208, {0x4000, kOne}, {0x6000, 0, 0}},
        // UM 6-20: at once, frame $2, nothing stays pending
        {"FSIN", (uint16_t)(r | 0x0e), kX1, {0, 1}, {0, 0, 0}, 0xff00, 0, 11, 2, 0x0c5a0000, kX1, {0x6000, 0, 0}},
        {"FSIN.P", (uint16_t)(p | 0x0e), kX1, kX1, {1, 2, 3}, 0, 0, 11, 2, 0x0c5a0000, kX1, {0x6000, 0, 0}},
        {"FMOVECR", 0x5c00 | 2 << 7, kX1, kX1, {0, 0, 0}, 0, 0, 11, 2, 0x0c5a0000, kX1, {0x6000, 0, 0}},
        // UM 6-21
        {"FADD.P (choice: at once)", (uint16_t)(p | 0x22), {0, 1}, kX1, {1, 2, 3}, 0, 55, 55, 2, 0x0c5a0000, {0, 1},
         {0xe007, 0, 0}},
        {"denormalized source", (uint16_t)(r | 0x00), kX1, {0x8000, 5}, {0, 0, 0}, 0, 55, 0, 0, 0x0c5a0000, kX1,
         {0x8000e007, 0, 5}},
        {"denormalized destination before a signaling NAN", (uint16_t)(r | 0x22), {0, 1}, kSn, {0, 0, 0}, 0xff00, 55, 0,
         0, 0x0c5a0000, {0, 1}, {0x7fffe007, 0x80000000, 1}},
        {"denormalized destination that is not read", (uint16_t)(r | 0x00), {0, 1}, k3, {0, 0, 0}, 0, 0, 0, 0,
         0x005a0000, k3, {0x6000, 0, 0}},
        // 2^-149 and 2^-1074, normalized (choice)
        {"denormalized single", (uint16_t)(s | 0x00), kX1, kX1, {0x80000001, 0, 0}, 0, 55, 0, 0, 0x0c5a0000, kX1,
         {(0xbfffu - 149) << 16 | 0xe007, 0x80000000, 0}},
        {"denormalized double", (uint16_t)(d | 0x00), kX1, kX1, {0, 1, 0}, 0, 55, 0, 0, 0x0c5a0000, kX1,
         {(0x3fffu - 1074) << 16 | 0xe007, 0x80000000, 0}},
        // UM 6-25 to 6-33: maskable, before the next instruction, the register stays. The condition codes are those of
        // the result (UM 6-5)
        {"SNAN off", (uint16_t)(r | 0x22), kX1, kSn, {0, 0, 0}, 0xbf00, 0, 0, 0, 0x015a4080,
         {0x7fff, 0xc000000000000001ULL}, {0x6000, 0, 0}},
        {"SNAN.S", (uint16_t)(s | 0x22), kX1, kX1, {0xff800001, 0, 0}, 0x4000, 54, 0, 0, 0x095a4080, kX1,
         {0xffffe006, 0x80000100, 0}},
        {"OPERR, FSQRT", (uint16_t)(r | 0x04), kX1, {0xc000, kOne}, {0, 0, 0}, 0x2000, 52, 0, 0, 0x015a2080, kX1,
         {0xc000e004, 0x80000000, 0}},
        {"OPERR off", (uint16_t)(r | 0x23), kX0, kInf, {0, 0, 0}, 0, 0, 0, 0, 0x015a2080, kNan, {0x6000, 0, 0}},
        {"DZ", (uint16_t)(r | 0x20), k3, {0x8000, 0}, {0, 0, 0}, 0x0400, 50, 0, 0, 0x0a5a0410, k3,
         {0x8000e002, 0, 0}},
        // UM 6-28, 6-30: always. The operand is a choice, and that the condition codes stay, because software makes the
        // result
        {"OVFL", (uint16_t)(r | 0x23), {0x7ffe, kOne}, {0x4000, kOne}, {0, 0, 0}, 0, 53, 0, 0, 0x0c5a1048,
         {0x7ffe, kOne}, {0x4000e005, 0x80000000, 0}},
        {"UNFL, FDDIV", (uint16_t)(r | 0x64), {0x3fff - 1022, kOne}, {0xc000, kOne}, {0, 0, 0}, 0, 51, 0, 0,
         0x0c5a0800, {0x3fff - 1022, kOne}, {0xc000e003, 0x80000000, 0}},
        // The fault of 6-31 and C-17: 1 * 2^-16383 is normalized. FMOVE and FDIV give the same number without it
        {"FMUL with the exponent 0", (uint16_t)(r | 0x23), {0x0001, kOne}, {0x3ffe, kOne}, {0, 0, 0}, 0, 51, 0, 0,
         0x0c5a0800, {0x0001, kOne}, {0x3ffee003, 0x80000000, 0}},
        {"FSGLMUL with the exponent 0 (choice)", (uint16_t)(r | 0x27), {0x0001, kOne}, {0x3ffe, kOne}, {0, 0, 0}, 0, 51,
         0, 0, 0x0c5a0800, {0x0001, kOne}, {0x3ffee003, 0x80000000, 0}},
        {"FDIV with the exponent 0", (uint16_t)(r | 0x20), {0x0001, kOne}, {0x4000, kOne}, {0, 0, 0}, 0, 0, 0, 0,
         0x005a0000, {0x0000, kOne}, {0x6000, 0, 0}},
        {"FMUL with the exponent 1", (uint16_t)(r | 0x23), {0x0001, kOne}, kX1, {0, 0, 0}, 0, 0, 0, 0, 0x005a0000,
         {0x0001, kOne}, {0x6000, 0, 0}},
        {"FMUL, zero", (uint16_t)(r | 0x23), {0x0001, kOne}, kX0, {0, 0, 0}, 0, 0, 0, 0, 0x045a0000, kX0,
         {0x6000, 0, 0}},
        // INEX, the choice in storesInexact(): 1 / 3. The condition codes are set in either case (UM 6-5)
        {"INEX, register: stored", (uint16_t)(r | 0x20), kX1, k3, {0, 0, 0}, 0x0200, 49, 0, 0, 0x005a0208,
         {0x3ffd, 0xaaaaaaaaaaaaaaabULL}, {0x4000e001, 0xc0000000, 0}},
        {"INEX, memory: not stored (C-19)", (uint16_t)(l | 0x20), kX1, kX1, {3, 0, 0}, 0x0200, 49, 0, 0, 0x005a0208,
         kX1, {0x4000e001, 0xc0000000, 0}},
        {"INEX, extended in memory: not stored", (uint16_t)(x | 0x20), kX1, kX1, {0x40001234, 0xc0000000, 0}, 0x0200,
         49, 0, 0, 0x005a0208, kX1, {0x4000e001, 0xc0000000, 0}},
        {"FCMP, denormalized", (uint16_t)(r | 0x38), kX1, {0, 1}, {0, 0, 0}, 0, 55, 0, 0, 0x0c5a0000, kX1,
         {0x0000e007, 0, 1}},
        {"FTST of a NAN", (uint16_t)(r | 0x3a), kX1, {0xffff, 0xc000000000000000ULL}, {0, 0, 0}, 0, 0, 0, 0,
         0x095a0000, kX1, {0x6000, 0, 0}},
        // FMOVE to memory: at once, frame $3 (UM 6-26 to 6-34)
        {"the largest negative integer is no error (C-17)", (uint16_t)(out | 6 << 10), kX1, {0xc006, kOne},
         {0x80000000, 0, 0}, 0xff00, 0, 0, 0, 0x0c5a0000, kX1, {0x6000, 0, 0}},
        {"B, OPERR off", (uint16_t)(out | 6 << 10), kX1, {0x4006, kOne}, {0x7f000000, 0, 0}, 0, 0, 0, 0, 0x0c5a2080,
         kX1, {0x6000, 0, 0}},
        {"W, OPERR: stored too (choice)", (uint16_t)(out | 4 << 10), kX1, {0xffff, 0}, {0x80000000, 0, 0}, 0x2000, 52,
         52, 3, 0x0c5a2080, kX1, {0xffffe004, 0, 0}},
        {"L, SNAN off", (uint16_t)(out | 0 << 10), kX1, kSn, {0xc0000000, 0, 0}, 0, 0, 0, 0, 0x0c5a4080, kX1,
         {0x6000, 0, 0}},
        {"L, SNAN", (uint16_t)(out | 0 << 10), kX1, kSn, {0xc0000000, 0, 0}, 0x4000, 54, 54, 3, 0x0c5a4080, kX1,
         {0x7fffe006, 0x80000000, 1}},
        {"S, OVFL", (uint16_t)(out | 1 << 10), kX1, {0xc7ff, kOne}, {0xff800000, 0, 0}, 0, 53, 53, 3, 0x0c5a1048, kX1,
         {0xc7ffe005, 0x80000000, 0}},
        {"D, UNFL", (uint16_t)(out | 5 << 10), kX1, {0x3fff - 1074, kOne}, {0, 1, 0}, 0, 51, 51, 3, 0x0c5a0800, kX1,
         {(0x3fffu - 1074) << 16 | 0xe003, 0x80000000, 0}},
        {"S, INEX", (uint16_t)(out | 1 << 10), kX1, {0x3fff, 0x8000018000000000ULL}, {0x3f800002, 0, 0}, 0x0200, 49, 49,
         3, 0x0c5a0208, kX1, {0x3fffe001, 0x80000180, 0}},
        {"X, denormalized", (uint16_t)(out | 2 << 10), kX1, {0, 7}, {0, 0, 0}, 0, 55, 55, 3, 0x0c5a0000, kX1,
         {0x0000e007, 0, 7}},
        {"P: frame $2", (uint16_t)(out | 3 << 10), kX1, k3, {0, 0, 0}, 0, 55, 55, 2, 0x0c5a0000, kX1,
         {0x4000e007, 0xc0000000, 0}},
        {"P with the factor in Dn, denormalized", (uint16_t)(out | 7 << 10), kX1, {0, 7}, {0, 0, 0}, 0, 55, 55, 2,
         0x0c5a0000, kX1, {0x0000e007, 0, 7}},
    };
    for (const Case& t : kCases) {
        cases++;
        const int before = failures;
        const bool store = t.word >> 13 == 3;
        Fpu060 fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, 0x0c5aff00, 7);
        uint32_t data[3] = {t.data[0], t.data[1], t.data[2]};
        for (int i = 0; i < 3 && store; i++) data[i] = kUnwritten;
        CHECK_EQ(run(fpu, t.word, data), t.returned);
        if (t.returned) CHECK_EQ(fpu.frameFormat(), t.frame);
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(fpu.status(), t.status);
        CHECK_EQ(fpu.instructionAddress(), kAddress);
        CHECK_EQ(get(fpu, 2).signExp, t.result.signExp);
        CHECK_EQ(get(fpu, 2).mant, t.result.mant);
        CHECK_EQ(equal(get(fpu, 1), t.src), 1);
        if (store) CHECK_EQ(fpu.storesData(), t.vector != 55);
        for (int i = 0; store && t.vector != 55 && i * 4 < kLengths[t.word >> 10 & 7]; i++) {
            CHECK_EQ(data[i], t.data[i]);
        }
        uint32_t w[Fpu060::kFrameLength] = {kUnwritten, kUnwritten, kUnwritten};
        fpu.saveFrame(w);
        for (int i = 0; i < 3; i++) CHECK_EQ(w[i], t.saved[i]);
        if (store && fpu.storesData()) { // the store fails, and the instruction starts again
            fpu.undoStore();
            CHECK_EQ(fpu.pendingException(), 0);
            CHECK_EQ(equal(fpu.exceptionOperand(), kX0), 1);
            CHECK_EQ(fpu.status(), 0x0c5aff00);
            CHECK_EQ(fpu.instructionAddress(), 7);
            CHECK_EQ(fpu.used(), 1);
        }
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
    // The first instruction after a reset
    cases++;
    Fpu060 fpu;
    set(fpu, 0, k3);
    uint32_t data[3];
    run(fpu, 0x6000, data);
    CHECK_EQ(fpu.used(), 1);
    fpu.undoStore();
    CHECK_EQ(fpu.used(), 0);
    // Exceptions whose frame cannot be written (UM 8-17: the instruction starts again)
    cases += 2;
    CHECK_EQ(fpu.unimplementedCondition(0x1234), 11);
    fpu.undoStore();
    CHECK_EQ(fpu.used(), 0);
    CHECK_EQ(fpu.instructionAddress(), 0);
    writeControl(fpu, 0x8000, 0x01000000, 7);
    bool result = false;
    CHECK_EQ(fpu.condition(0x12, 0x5678, result), 48);
    fpu.undoStore();
    CHECK_EQ(fpu.pendingException(), 0);
    CHECK_EQ(fpu.status(), 0x01000000);
    CHECK_EQ(fpu.instructionAddress(), 7);
}

// The table that all models have in common
void testConditionCodes() {
    for (const fpu_codes::Case& t : fpu_codes::kCases) {
        cases++;
        const int before = failures;
        const fpu_codes::Want& want = t.mc68060;
        Fpu060 fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, t.before, 0);
        uint32_t data[3] = {t.data[0], t.data[1], t.data[2]};
        const bool atOnce = t.word >> 13 == 3 || want.vector == 11;
        CHECK_EQ(run(fpu, t.word, data), atOnce ? want.vector : 0);
        CHECK_EQ(fpu.pendingException(), want.vector == 11 ? 0 : want.vector);
        CHECK_EQ(fpu.status(), want.after);
        CHECK_EQ(equal(get(fpu, 2), want.stored ? t.result : t.dst), 1);
        CHECK_EQ(equal(get(fpu, 1), t.src), 1);
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
}

// --- Pending exceptions, words that execute() does not know, control registers

void testPending() {
    static const uint16_t kWords[] = {0x0000, 0x0022, 0x000e, 0x4000, 0x4c22, 0x5c00, 0x6000,
                                      0x6c00, 0x9c00, 0xbc00, 0x9000, 0x0029, 0xd001, 0xf001};
    const struct {
        int code;
        Extended dst, src;
        int vector;
    } kTraps[] = {
        {0x22, kX1, kSn, 54}, {0x23, kX0, kInf, 52}, {0x23, {0x7ffe, kOne}, {0x7ffe, kOne}, 53},
        {0x23, {0, kOne}, {0, kOne}, 51}, {0x20, kX1, kX0, 50}, {0x20, kX1, k3, 49}, {0x00, kX1, {0, 1}, 55},
    };
    const uint32_t none[3] = {0, 0, 0};
    for (const auto& t : kTraps) {
        cases++;
        Fpu060 fpu;
        State s = model060::resetState();
        s.fp[1] = t.src;
        s.fp[2] = t.dst;
        s.fpcr = 0xff00;
        load(fpu, s);
        compareStep(fpu, s, (uint16_t)(1 << 10 | 2 << 7 | t.code), none, kAddress);
        CHECK_EQ(fpu.pendingException(), t.vector);
        for (int round = 0; round < 2; round++) { // reported until FSAVE (UM 6-35)
            for (uint16_t w : kWords) {
                uint32_t data[3] = {1, 2, 3};
                CHECK_EQ(run(fpu, w, data, 9), t.vector);
                CHECK_EQ(data[0] == 1 && data[1] == 2 && data[2] == 3, 1);
                CHECK_EQ(difference(fpu, s) == nullptr, 1);
            }
            bool result = false;
            CHECK_EQ(fpu.condition(0x00, 0x5678, result), t.vector);
            CHECK_EQ(fpu.condition(0x12, 0x5678, result), t.vector);
            CHECK_EQ(fpu.unimplementedCondition(9), t.vector);
            CHECK_EQ(difference(fpu, s) == nullptr, 1);
        }
        fpu.frameSaved();
        s.frameSaved();
        CHECK_EQ(difference(fpu, s) == nullptr, 1);
        // Neither old bits in EXC nor new ones in ENABLE cause an exception (UM 6-23)
        uint32_t data[3] = {0xff00, 0x0000ff00, 0};
        CHECK_EQ(run(fpu, 0x9c00, data), 0);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(run(fpu, 0x0000 | 3 << 10 | 4 << 7), 0); // FMOVE of a NAN
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.status(), 0x01000000);
    }
    // No instruction, and FMOVEM of FP registers, which the CPU executes: nothing changes, also not after a reset
    const struct {
        uint16_t word;
        int vector;
    } kNothing[] = {{0x0029, 11}, {0xd001, 0}, {0xf001, 0}};
    for (const auto& t : kNothing) {
        for (int used = 0; used < 2; used++) {
            cases++;
            Fpu060 fpu;
            State s = model060::resetState();
            if (used) {
                for (int i = 0; i < 8; i++) s.fp[i] = Extended{(uint16_t)(0x4000 + i), kOne + (uint64_t)i};
                s.fpcr = 0x5af0;
                s.fpsr = 0x05a55aa8;
                s.fpiar = 0x89abcdef;
                load(fpu, s);
            }
            uint32_t data[3] = {1, 2, 3};
            CHECK_EQ(run(fpu, t.word, data, 9), t.vector);
            CHECK_EQ(data[0] == 1 && data[1] == 2 && data[2] == 3, 1);
            CHECK_EQ(difference(fpu, s) == nullptr, 1);
        }
    }
}

void testMoves() {
    Fpu060 fpu;
    writeControl(fpu, 0xffffffff, 0xffffffff, 0xffffffff);
    CHECK_EQ(fpu.control(), 0xfff0);
    CHECK_EQ(fpu.status(), 0x0ffffff8);
    CHECK_EQ(fpu.instructionAddress(), 0xffffffff);
    for (int list = 0; list < 8; list++) {
        cases++;
        State s = model060::resetState();
        s.fpcr = 0x1230;
        s.fpsr = 0x04567800;
        s.fpiar = 0x89abcdef;
        load(fpu, s);
        for (int i = 0; i < 2; i++) { // in, then out
            uint32_t a[3] = {0x40, 0x80, 0x100}, b[3] = {0x40, 0x80, 0x100};
            for (int k = 0; k < 3 && i; k++) a[k] = b[k] = kUnwritten + (uint32_t)k;
            const uint16_t word = (uint16_t)((i ? 0xa000 : 0x8000) | list << 10);
            CHECK_EQ(run(fpu, word, a), 0);
            model060::moveControl(s, word, b);
            CHECK_EQ(a[0] == b[0] && a[1] == b[1] && a[2] == b[2], 1);
            CHECK_EQ(difference(fpu, s) == nullptr, 1);
        }
    }
    fpu.reset();
    writeControl(fpu, 0xff00, 0, 7);
    for (const Extended& x : kOperands) { // FMOVEM moves any 80 bits without an exception (UM 6-25)
        cases++;
        set(fpu, 6, x);
        CHECK_EQ(equal(get(fpu, 6), x), 1);
        CHECK_EQ(fpu.pendingException(), 0);
    }
    // The list in the instruction: bit 7 is FP0, but bit 0 for -(An), where the addresses descend (PRM, FMOVEM)
    const struct {
        uint16_t word;
        uint8_t order[3];
    } kLists[] = {{0xf00b, {4, 6, 7}}, {0xd00b, {4, 6, 7}}, {0xe00b, {3, 1, 0}},
                  {0xf0c2, {0, 1, 6}}, {0xd0c2, {0, 1, 6}}, {0xe0c2, {7, 6, 1}}};
    for (const auto& t : kLists) {
        cases++;
        uint8_t list[8] = {9, 9, 9, 9, 9, 9, 9, 9};
        fpu.reset();
        CHECK_EQ(fpu.registerList(fpu.decode(t.word), 0xff, list), 3); // Dn does not matter
        CHECK_EQ(list[0] == t.order[0] && list[1] == t.order[1] && list[2] == t.order[2], 1);
        CHECK_EQ(fpu.used(), 1);
    }
}

// --- Conditions

void testConditions() {
    for (int predicate = 0; predicate < 32; predicate++) {
        for (uint32_t codes = 0; codes < 16; codes++) {
            for (uint32_t enable : kEnables) {
                cases++;
                Fpu060 fpu;
                State s = model060::resetState();
                s.fpcr = enable;
                s.fpsr = codes << 24 | 0x00124600; // other bits of EXC stay
                s.fpiar = 5;
                load(fpu, s);
                bool want = false;
                const int wanted = model060::conditional(s, predicate, 0x1234, want);
                bool result = !want;
                CHECK_EQ(fpu.condition((uint16_t)predicate, 0x1234, result), wanted);
                if (!wanted) CHECK_EQ(result, want);
                const char* wrong = difference(fpu, s);
                if (wrong && ++failures < 60) {
                    printf("  condition %02x with codes %x, FPCR %x: %s\n", predicate, (unsigned)codes,
                           (unsigned)enable, wrong);
                }
            }
        }
    }
    // BSUN (UM 6-24): FPIAR has the address of the instruction (UM 6-7). The operand is 0 (choice; "undefined" in UM
    // 6-37)
    cases += 4;
    Fpu060 fpu;
    bool result = false;
    writeControl(fpu, 0x8000, 0x01000000, 7);
    CHECK_EQ(fpu.condition(0x12, 0x1234, result), 48);
    CHECK_EQ(fpu.instructionAddress(), 0x1234);
    CHECK_EQ(fpu.status(), 0x01008080);
    uint32_t w[Fpu060::kFrameLength] = {kUnwritten, kUnwritten, kUnwritten};
    fpu.saveFrame(w);
    CHECK_EQ(w[0] == 0xe000 && !w[1] && !w[2], 1);
    fpu.frameSaved();
    CHECK_EQ(fpu.condition(0x02, 0x5678, result), 0);
    // FNOP and FBcc end the NULL state (choice), unlike on the MC68040
    fpu.reset();
    CHECK_EQ(fpu.condition(0, 0x5678, result), 0);
    CHECK_EQ(result, 0);
    CHECK_EQ(fpu.used(), 1);
    // FScc, FDBcc and FTRAPcc are not in the hardware (UM 6-20). FPIAR is for the software, EXC stays
    fpu.reset();
    CHECK_EQ(fpu.unimplementedCondition(0x1234), 11);
    CHECK_EQ(fpu.frameFormat(), 2);
    CHECK_EQ(fpu.instructionAddress(), 0x1234);
    CHECK_EQ(fpu.used(), 1);
    writeControl(fpu, 0xff00, 0x0100ff00, 7);
    CHECK_EQ(fpu.unimplementedCondition(0x5678), 11);
    CHECK_EQ(fpu.status(), 0x0100ff00);
    CHECK_EQ(fpu.instructionAddress(), 0x5678);
    CHECK_EQ(fpu.pendingException(), 0);
}

// --- State frames (UM 6-35 to 6-37)

void testFrames() {
    static const uint32_t kOthers[] = {0x00000000, 0xffff00ff, 0x7fff0007};
    for (uint32_t format = 0; format < 0x100; format++) {
        for (uint32_t others : kOthers) {
            cases++;
            const bool valid = format == 0x00 || format == 0x60 || format == 0xe0;
            CHECK_EQ(Fpu060::frameLength(others | format << 8), valid ? 3 : 0);
        }
    }
    // The first word of a frame of the MC68881 or MC68040 is in the upper half and is not looked at
    CHECK_EQ(Fpu060::frameLength(0x41600000), 3);
    CHECK_EQ(Fpu060::frameLength(0x41004100), 0);
    Generator g(189);
    for (int i = 0; i < 20000 && failures < 40; i++) {
        cases++;
        Fpu060 fpu;
        State s = model060::resetState();
        for (int n = 0; n < 8; n++) s.fp[n] = g.operand();
        s.fpcr = g.below(256) << 8;
        s.fpsr = g.below(256) << 8;
        s.fpiar = 5;
        load(fpu, s);
        if (g.below(2)) { // something may be pending before
            const uint32_t none[3] = {0, 0, 0};
            const uint32_t word = g.below(8) << 10 | 0x23;
            compareStep(fpu, s, (uint16_t)word, none, kAddress);
        }
        uint32_t w[3];
        for (uint32_t& v : w) v = (uint32_t)(g.random() >> 32);
        const uint32_t kind = g.below(8);
        w[0] = (w[0] & 0xffff00ff) | (kind == 0 ? 0 : kind == 1 ? 0x6000 : 0xe000);
        fpu.restoreFrame(w);
        model060::restore(s, w);
        const char* wrong = difference(fpu, s); // with saveFrame()
        if (wrong) {
            printf("  frame %08x %08x %08x: %s\n", (unsigned)w[0], (unsigned)w[1], (unsigned)w[2], wrong);
            failures++;
        }
        if (kind < 2) continue;
        CHECK_EQ(fpu.pendingException(), 48 + (int)(w[0] & 7)); // V, whatever FPSR and FPCR contain (D-14)
        // UM 6-37: the handler makes an IDLE frame of it
        w[0] &= ~(uint32_t)0x8000;
        fpu.restoreFrame(w);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(run(fpu, 0x9000), 0);
    }
}

// --- Generated sequences on one FPU that keeps its state

unsigned long vectorCount[64];
unsigned long opCount[128][2]; // without and with an exception

// FSAVE, another program, FRESTORE
void changeTask(Fpu060& fpu, const State& s) {
    uint32_t frame[Fpu060::kFrameLength] = {kUnwritten, kUnwritten, kUnwritten};
    uint32_t other[Fpu060::kFrameLength] = {0, 0, 0};
    fpu.saveFrame(frame);
    fpu.frameSaved();
    fpu.restoreFrame(other);
    set(fpu, 0, kX0);
    set(fpu, 1, kSn);
    writeControl(fpu, 0xff00, 0x0f00ff00, 0x77777777);
    run(fpu, 0x0022 | 1 << 10 | 1 << 7);
    CHECK_EQ(fpu.pendingException(), 54);
    fpu.restoreFrame(other);
    for (int i = 0; i < 8; i++) set(fpu, i, s.fp[i]);
    if (s.used) {
        writeControl(fpu, s.fpcr, s.fpsr, s.fpiar);
        fpu.restoreFrame(frame);
    }
}

void testSequence() {
    Generator g(188);
    Fpu060 fpu;
    State s = model060::resetState();
    int wrong = 0;
    for (long i = 0; i < 1500000 && wrong < 20; i++) {
        const int stage = failures;
        const uint32_t kind = g.below(32);
        const uint32_t address = (uint32_t)g.random();
        const uint64_t r = g.random();
        const uint32_t system = g.below(64);
        if (system < 8) {
            changeTask(fpu, s);
        } else if (system == 8) { // a frame from elsewhere
            uint32_t w[3];
            for (uint32_t& v : w) v = (uint32_t)(g.random() >> 32);
            const uint32_t format = g.below(8);
            w[0] = (w[0] & 0xffff00ff) | (format == 0 ? 0 : format == 1 ? 0x6000 : 0xe000);
            fpu.restoreFrame(w);
            model060::restore(s, w);
        }
        if (s.pending && g.below(4)) { // FSAVE of the handler
            fpu.frameSaved();
            s.frameSaved();
        }
        if (kind == 0) {
            const uint32_t enable = g.below(2) ? g.below(256) : 0;
            const uint32_t precision = g.below(3);
            uint32_t data[3] = {enable << 8 | precision << 6 | g.below(4) << 4, (uint32_t)r & 0x0ffffff8, 0};
            uint32_t copy[3] = {data[0], data[1], data[2]};
            const uint16_t word = r >> 63 ? 0x9800 : 0x9000;
            CHECK_EQ(run(fpu, word, data, address), s.pending);
            if (!s.pending) model060::moveControl(s, word, copy);
        } else if (kind == 1) {
            const int n = (int)(r & 7);
            s.fp[n] = g.operand();
            set(fpu, n, s.fp[n]);
        } else if (kind < 4) { // conditional instructions
            const bool software = g.below(4) == 0;
            bool want = false, result = true;
            int wanted = s.pending;
            if (!wanted && software) {
                model060::unimplementedConditional(s, address);
                wanted = 11;
            } else if (!wanted) {
                wanted = model060::conditional(s, (int)(r & 31), address, want);
                result = !want;
            }
            CHECK_EQ(software ? fpu.unimplementedCondition(address)
                              : fpu.condition((uint16_t)(r & 31), address, result),
                     wanted);
            if (!wanted) CHECK_EQ(result, want);
            vectorCount[wanted]++;
        } else if (kind < 9) { // FMOVE to memory
            if (g.below(2)) {
                const int n = (int)(r >> 7 & 7);
                s.fp[n] = g.below(3) ? g.operand() : g.number(0x3fff + (int)g.below(36) - 2);
                set(fpu, n, s.fp[n]);
            }
            const State before = s;
            const uint32_t none[3] = {0, 0, 0};
            compareStep(fpu, s, (uint16_t)(0x6000 | (r & 0x1fff)), none, address);
            vectorCount[s.pending]++;
            if (!before.pending && fpu.storesData() && g.below(8) == 0) { // the store failed
                fpu.undoStore();
                s = before;
            }
        } else {
            const int count = (int)(sizeof model040::kOpmodes / sizeof model040::kOpmodes[0]);
            model040::Opmode o = model040::kOpmodes[g.below((uint32_t)count)];
            while (model060::kindOf(o.code) != model060::kHardware && g.below(16)) {
                o = model040::kOpmodes[g.below((uint32_t)count)];
            }
            const int n = (int)(r & 7);
            if (g.below(2)) {
                s.fp[n] = g.operand();
                set(fpu, n, s.fp[n]);
            }
            const Extended src = o.op == model040::kNone && g.below(2) ? g.number(0x3fff + (int)g.below(68) - 2)
                               : g.below(4) ? g.partner(o.op, s.fp[n]) : g.operand();
            uint32_t data[3] = {0, 0, 0};
            uint16_t word = (uint16_t)(n << 7 | o.code);
            const int field = (int)(r >> 8 & 7);
            if (r >> 16 & 1) {
                g.memory(field, src, data);
                word = (uint16_t)(word | 0x4000 | field << 10);
            } else {
                word = (uint16_t)(word | field << 10);
                if (r >> 17 & 3) {
                    set(fpu, field, src);
                    s.fp[field] = src;
                }
            }
            const bool pending = s.pending != 0;
            compareStep(fpu, s, word, data, address);
            if (!pending) {
                vectorCount[s.pending]++;
                if (word >> 10 != 0x17) opCount[o.code][s.pending ? 1 : 0]++;
            }
        }
        if (failures == stage) {
            const char* what = difference(fpu, s);
            if (what) {
                printf("  step %ld, kind %u: %s\n", i, (unsigned)kind, what);
                failures++;
            }
        }
        if (failures != stage) { // start again
            wrong++;
            fpu.reset();
            s = model060::resetState();
        }
    }
    if (wrong) return;
    static const int kVectors[] = {0, 11, 48, 49, 50, 51, 52, 53, 54, 55};
    for (int v : kVectors) CHECK_EQ(vectorCount[v] > 200, 1);
    for (const model040::Opmode& o : model040::kOpmodes) {
        if (model060::kindOf(o.code) != model060::kHardware) continue;
        if (opCount[o.code][0] < 1000 || opCount[o.code][1] < 1000) {
            printf("  %s: only %lu cases without and %lu with an exception\n", o.name, opCount[o.code][0],
                   opCount[o.code][1]);
            failures++;
        }
    }
}

// setControlRegisters() (for the M68060Fpu of a Cpu): no other bits than the registers have, all three or nothing. A
// pending exception stays
void testSetControl() {
    static const uint32_t kBad[][2] = {{0x00010000, 0}, {0x00000001, 0}, {0x00000008, 0}, {0x80000000, 0},
                                       {0, 0x10000000}, {0, 0x80000000}, {0, 0x00000001}, {0, 0x00000004}};
    for (int pending = 0; pending < 2; pending++) {
        Fpu060 fpu;
        if (pending) {
            uint32_t packed[3] = {0, 0, 0};
            CHECK_EQ(run(fpu, 0x4c00, packed), 55); // FMOVE.P: the operand is not read
        }
        const uint32_t fpcr = fpu.control(), fpsr = fpu.status(), fpiar = fpu.instructionAddress();
        for (const uint32_t* bad : kBad) {
            cases++;
            CHECK_EQ(fpu.setControlRegisters(bad[0], bad[1], 5), 0);
            CHECK_EQ(fpu.control(), fpcr);
            CHECK_EQ(fpu.status(), fpsr);
            CHECK_EQ(fpu.instructionAddress(), fpiar);
        }
        cases++;
        CHECK_EQ(fpu.setControlRegisters(0xfff0, 0x0ffffff8, 0xffffffff), 1);
        CHECK_EQ(fpu.control(), 0xfff0);
        CHECK_EQ(fpu.status(), 0x0ffffff8);
        CHECK_EQ(fpu.instructionAddress(), 0xffffffff);
        CHECK_EQ(fpu.used(), 1);
        CHECK_EQ(fpu.pendingException(), pending ? 55 : 0);
    }
}

} // namespace

int main() {
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {
        {"reset", testReset},           {"decode", testDecode},
        {"literal", testLiteral},       {"condition codes", testConditionCodes},
        {"pending", testPending},
        {"moves", testMoves},           {"conditions", testConditions},
        {"frames", testFrames},         {"operand types", testOperandTypes},
        {"store types", testStoreTypes}, {"sequence", testSequence},
        {"set control", testSetControl},
    };
    int all = 0;
    for (const auto& t : kTests) {
        failures = 0;
        const unsigned long before = cases;
        t.run();
        printf("%-16s %9lu cases, %d failures\n", t.name, cases - before, failures);
        all += failures;
    }
    if (all) {
        printf("%d failures\n", all);
        return 1;
    }
    printf("OK, %lu cases\n", cases);
    return 0;
}
