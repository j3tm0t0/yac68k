// Tests of the FPU of the MC68040 as a unit without a CPU (yac68k/detail/fpu_040.h). Written from the manuals and the
// design in issue #17, without src/fpu_040.cpp, by another author. fpu_040_model.h has the sources, a model of the
// whole
// unit, and what "choice" means. The tables here have literal values, so that an error in the model would be seen.
#include <stdio.h>

#include "fpu_040_model.h"

using namespace m68k::fpu;
using model040::State;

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
const uint64_t kOne = 0x8000000000000000ULL;

struct Words {
    uint32_t w[3];
};

Words wordsOf(Extended x) { return Words{{(uint32_t)x.signExp << 16, (uint32_t)(x.mant >> 32), (uint32_t)x.mant}}; }
void set(Fpu040& fpu, int n, Extended x) { fpu.writeRegister(n, wordsOf(x).w); }
Extended get(const Fpu040& fpu, int n) {
    uint32_t d[3] = {0x5a5a5a5a, 0x5a5a5a5a, 0x5a5a5a5a};
    fpu.readRegister(n, d);
    return Extended{(uint16_t)(d[0] >> 16), (uint64_t)d[1] << 32 | d[2]};
}
bool equal(Extended a, Extended b) { return a.signExp == b.signExp && a.mant == b.mant; }

int run(Fpu040& fpu, uint16_t word, uint32_t* data = nullptr, uint32_t address = kAddress) {
    uint32_t none[3] = {0, 0, 0};
    return fpu.execute(fpu.decode(word), address, data ? data : none);
}
void writeControl(Fpu040& fpu, uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    uint32_t data[3] = {fpcr, fpsr, fpiar};
    run(fpu, 0x9c00, data); // FMOVEM.L <ea>,FPCR/FPSR/FPIAR
}

// --- The unit against the model

// The names of what differs, or null
const char* difference(const Fpu040& fpu, const State& s) {
    for (int i = 0; i < 8; i++) {
        if (!equal(get(fpu, i), s.fp[i])) return "FP register";
    }
    if (fpu.control() != s.fpcr) return "FPCR";
    if (fpu.status() != s.fpsr) return "FPSR";
    if (fpu.instructionAddress() != s.fpiar) return "FPIAR";
    if (fpu.used() != s.used) return "used()";
    if (fpu.pendingException() != s.pending) return "pendingException()";
    if (fpu.frameKind() != s.frameKind()) return "frameKind()";
    if (s.frame == kFrameNull) return nullptr;
    const TrapState &a = fpu.trapState(), &b = s.trap;
    if (a.cmdreg1b != b.cmdreg1b) return "CMDREG1B";
    if (a.cmdreg3b != b.cmdreg3b) return "CMDREG3B";
    if (a.e1 != b.e1 || a.e3 != b.e3 || a.t != b.t) return "E1, E3, T";
    if (a.stag != b.stag) return "STAG"; // choice for a packed source: 0
    if (a.dtag != b.dtag) return "DTAG"; // choice for a packed source: that of the destination register
    if (s.packed) { // undefined: sign and exponent, the upper half of FPTEMP (UM 9-42, 9-43)
        if (a.etemp.mant != b.etemp.mant) return "ETEMP (packed)";
        if ((uint32_t)a.fptemp.mant != (uint32_t)b.fptemp.mant) return "FPTEMP (packed)";
    } else {
        if (!equal(a.etemp, b.etemp)) return "ETEMP";
        if (!equal(a.fptemp, b.fptemp)) return "FPTEMP";
    }
    if (!equal(a.wbtemp, b.wbtemp)) return "WBTEMP";
    if (a.wbte15 != b.wbte15 || a.wbtm66 != b.wbtm66) return "WBTE15, WBTM66";
    if (a.guard != b.guard || a.round != b.round || a.sticky != b.sticky) return "guard, round, sticky";
    if (s.frame == kFrameBusy && (a.fpiarcu != b.fpiarcu || a.cuSavepc != b.cuSavepc)) return "FPIARCU, CU_SAVEPC";
    return nullptr;
}

void print(const char* name, const TrapState& t) {
    printf("    %s: 1B %04x 3B %04x tags %d %d E1 %d E3 %d T %d ETEMP %04x %016llx FPTEMP %04x %016llx "
           "WBTEMP %d %04x %016llx %d%d%d\n",
           name, t.cmdreg1b, t.cmdreg3b, t.stag, t.dtag, t.e1, t.e3, t.t, t.etemp.signExp,
           (unsigned long long)t.etemp.mant, t.fptemp.signExp, (unsigned long long)t.fptemp.mant, t.wbte15,
           t.wbtemp.signExp, (unsigned long long)t.wbtemp.mant, t.guard, t.round, t.sticky);
}

void report(const char* what, uint16_t word, const uint32_t data[3], const State& before, const Fpu040& fpu,
            const State& want) {
    if (++failures > 60) return;
    const int n = word >> 7 & 7, m = word >> 10 & 7;
    printf("  %s: word %04x (%s) data %08x %08x %08x FPCR %04x\n", what, word,
           word >> 13 == 3 ? "FMOVE to memory" : model040::opmode(word & 0x7f).name, (unsigned)data[0],
           (unsigned)data[1], (unsigned)data[2], (unsigned)before.fpcr);
    const int shown[] = {n, m};
    for (int i : shown) {
        const Extended a = before.fp[i], b = get(fpu, i), c = want.fp[i];
        printf("    FP%d %04x %016llx, then %04x %016llx, want %04x %016llx\n", i, a.signExp,
               (unsigned long long)a.mant, b.signExp, (unsigned long long)b.mant, c.signExp,
               (unsigned long long)c.mant);
    }
    printf("    FPSR %08x, then %08x, want %08x; FPIAR %x want %x; pending %d want %d; frame %d want %d\n",
           (unsigned)before.fpsr, (unsigned)fpu.status(), (unsigned)want.fpsr, (unsigned)fpu.instructionAddress(),
           (unsigned)want.fpiar, fpu.pendingException(), want.pending, fpu.frameKind(), want.frameKind());
    print("got ", fpu.trapState());
    print("want", want.trap);
}

void load(Fpu040& fpu, State& s) {
    for (int i = 0; i < 8; i++) set(fpu, i, s.fp[i]);
    writeControl(fpu, s.fpcr, s.fpsr, s.fpiar);
    s.used = true;
}

// Bytes of an operand by its format (PRM 5-27, 5-79)
const uint8_t kLengths[8] = {4, 4, 12, 12, 2, 8, 1, 12};

// One command word of the opclasses 0, 2 or 3 on both. Returns whether they agree
bool compareStep(Fpu040& fpu, State& s, uint16_t word, const uint32_t in[3], uint32_t address) {
    cases++;
    const State before = s;
    uint32_t data[3] = {in[0], in[1], in[2]};
    for (int i = 0; i < 3 && word >> 13 == 3; i++) data[i] = 0xa5a5a5a5; // to see what a store writes
    const int length = kLengths[word >> 10 & 7];
    const Command c = fpu.decode(word);
    const int vector = fpu.execute(c, address, data);
    const char* wrong = nullptr;
    if (s.pending) { // nothing happens
        if (vector != s.pending) wrong = "vector of a pending exception";
    } else if (word >> 13 == 3) {
        const model040::Outcome out = model040::store(s, word, address);
        if (vector != out.vector) wrong = "vector";
        else if (fpu.storesData() != out.stores) wrong = "storesData()";
        else if (out.stores && (data[0] != out.data[0] || (length > 4 && data[1] != out.data[1]) ||
                                (length > 8 && data[2] != out.data[2]))) {
            wrong = "stored data";
            printf("  got %08x %08x %08x, want %08x %08x %08x\n", (unsigned)data[0], (unsigned)data[1],
                   (unsigned)data[2], (unsigned)out.data[0], (unsigned)out.data[1], (unsigned)out.data[2]);
        }
    } else {
        const int want = model040::operate(s, word, address, in);
        if (vector != want) wrong = "vector";
    }
    if (!wrong) wrong = difference(fpu, s);
    if (!wrong) return true;
    report(wrong, word, in, before, fpu, s);
    return false;
}

// --- Reset

void testReset() {
    Fpu040 fpu;
    for (int round = 0; round < 2; round++) {
        for (int i = 0; i < 8; i++) {
            CHECK_EQ(get(fpu, i).signExp, 0x7fff); // positive nonsignaling NANs (UM 9-3)
            CHECK_EQ(get(fpu, i).mant >> 62 & 1, 1);
        }
        CHECK_EQ(fpu.control(), 0);
        CHECK_EQ(fpu.status(), 0);
        CHECK_EQ(fpu.instructionAddress(), 0);
        CHECK_EQ(fpu.used(), 0);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.frameKind(), kFrameNull);
        cases++;
        set(fpu, 0, Extended{0x3fff, kOne});
        writeControl(fpu, 0xff00, 0x0ffffff8, 7);
        set(fpu, 1, Extended{0, 1});
        run(fpu, 1 << 10); // vector 55 is pending
        CHECK_EQ(fpu.pendingException(), 55);
        fpu.reset();
    }
}

// --- decode() (2.1)

void testDecode() {
    // The control registers, as on the MC68881 (PRM 5-85, 5-90): number of registers in the list; none means FPIAR
    static const uint8_t kCount[8] = {1, 1, 1, 2, 1, 2, 2, 3};
    int hardware = 0, software = 0, illegal = 0;
    for (uint32_t w = 0; w < 0x10000 && failures < 20; w++) {
        cases++;
        Fpu040 fpu;
        const Command c = fpu.decode((uint16_t)w);
        const int opclass = w >> 13, format = w >> 10 & 7;
        const model040::Hardware where = model040::opmode(w & 0x7f).where;
        Transfer transfer = kIllegal;
        int length = 0, ea = -1, dn = kNoRegister; // ea -1: no operand in memory or a data register
        switch (opclass) {
        case 0:
            transfer = where == model040::kIllegalCode ? kIllegal
                     : where == model040::kInHardware ? kNoTransfer : kUnimplemented;
            if (w < 0x80) (transfer == kIllegal ? illegal : transfer == kNoTransfer ? hardware : software)++;
            break;
        case 2:
            if (format == 7) { // FMOVECR: all 128 offsets
                transfer = kUnimplemented;
                break;
            }
            if (where == model040::kIllegalCode) break;
            transfer = where == model040::kInHardware ? kOperandIn : kUnimplemented;
            length = kLengths[format];
            ea = length > 4 ? kEaMemory : kEaData;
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
            break;
        }
        case 6:
        case 7:
            transfer = opclass == 7 ? kRegistersOut : kRegistersIn;
            length = 12;
            ea = opclass == 7 ? kEaControlAlterable : kEaControl;
            if (w & 0x800) dn = w >> 4 & 7;
            break;
        default: break;
        }
        if (c.word != w || c.transfer != transfer || (transfer != kIllegal && c.length != length) ||
            (ea >= 0 && c.ea != ea) || c.passAddress || (transfer != kIllegal && c.dataRegister != dn)) {
            printf("  command word %04x: transfer %d (want %d) length %d (%d) ea %d (%d) Dn %d (%d) address %d\n",
                   (unsigned)w, c.transfer, transfer, c.length, length, c.ea, ea, c.dataRegister, dn, c.passAddress);
            failures++;
        }
        if (fpu.used()) {
            printf("  command word %04x: decode() changes the FPU\n", (unsigned)w);
            failures++;
        }
    }
    // The table of 2.1: 12 codes below $40 and 16 above; the 26 names of PRM Table 5-2
    // besides FMOVECR, FSINCOS with 8 codes (UM Table 9-10 leaves out FLOG2)
    CHECK_EQ(hardware, 28);
    CHECK_EQ(software, 33);
    CHECK_EQ(illegal, 67);
}

// --- Every opmode with every pair of operand types (2.3, 2.4), exceptions all off and all on

const Extended kOperands[] = {
    {0x3fff, kOne}, {0xc000, 0xc000000000000000ULL},           // 1, -3
    {0x4000, 0xaaaaaaaaaaaaaaabULL},                           // needs all 64 bits
    {0x7ffe, ~(uint64_t)0}, {0x8000, kOne},                    // the largest; the smallest normalized, exponent 0
    {0x3fff + 128, 0xc000000000000000ULL}, {0x3fff - 127, 0xc000000000000001ULL}, // not single
    {0x3fff + 1024, kOne}, {0xbfff - 1023, kOne},              // not double
    {0, 0}, {0x8000, 0},                                       // zeros
    {0x7fff, 0}, {0xffff, 0}, {0x7fff, kOne},                  // infinities
    {0x7fff, 0xc000000000000001ULL}, {0xffff, 0x4000000000000000ULL}, // nonsignaling NANs
    {0x7fff, 0x8123456789abcdefULL}, {0xffff, 0x0000000000000001ULL}, // signaling NANs
    {0, 0x7fffffffffffffffULL}, {0x8000, 1},                   // denormalized
    {0x3fff, 0x7fffffffffffffffULL}, {0xc000, 1}, {0x0001, 0}, // unnormalized. Choice: also a mantissa of zero
};
const int kOperandCount = (int)(sizeof kOperands / sizeof kOperands[0]);

const struct {
    int format;
    uint32_t data[3];
} kMemory[] = {
    {0, {0, 9, 9}},          {0, {0x80000000, 9, 9}},          {0, {0x7fffffff, 9, 9}},
    {4, {0x8000ffff, 9, 9}}, {4, {0x0000ffff, 9, 9}},          {6, {0xffffffff, 9, 9}},
    {6, {0x00ffffff, 9, 9}}, {1, {0x3f800000, 9, 9}},          {1, {0x80800000, 9, 9}}, // the smallest normalized
    {1, {0x80000000, 9, 9}}, {1, {0xff800000, 9, 9}},          {1, {0x7fc00001, 9, 9}},
    {1, {0xff800001, 9, 9}}, {1, {0x00000001, 9, 9}},          {1, {0x807fffff, 9, 9}},
    {5, {0xbff00000, 1, 9}}, {5, {0x00100000, 0, 9}},          {5, {0x00000000, 0, 9}},
    {5, {0x7ff00000, 0, 9}}, {5, {0xfff80000, 1, 9}},          {5, {0x7ff00000, 1, 9}}, // signaling: the last bit
    {5, {0x00000000, 1, 9}}, {5, {0x800fffff, 0xffffffff, 9}},
    {3, {0x00000003, 0, 0}}, {3, {0xc0011234, 0x56789012, 0x34567890}}, {3, {0x7fff0000, 0, 1}},
    {3, {0, 0, 0}},
};

const uint32_t kEnables[] = {0x0000, 0xff00};

void testOperandTypes() {
    for (const model040::Opmode& o : model040::kOpmodes) {
        // The precision and the mode change nothing for software
        const int modes = o.where == model040::kInHardware ? 12 : 1;
        for (uint32_t enable : kEnables) {
            for (int mode = 0; mode < modes; mode++) {
                for (int d = 0; d < kOperandCount; d++) {
                    const int sources = kOperandCount * 2 + (int)(sizeof kMemory / sizeof kMemory[0]);
                    for (int i = 0; i < sources && failures < 30; i++) {
                        Fpu040 fpu;
                        State s = model040::resetState();
                        s.fp[2] = kOperands[d];
                        s.fpcr = enable | (uint32_t)(mode / 4) << 6 | (uint32_t)(mode % 4) << 4;
                        s.fpsr = 0x0a5aff00; // old EXC, codes and quotient, and no accrued exception
                        s.fpiar = 5;
                        uint32_t data[3] = {0, 0, 0};
                        uint16_t word = (uint16_t)(2 << 7 | o.code);
                        if (i < kOperandCount) { // FP5,FP2
                            s.fp[5] = kOperands[i];
                            word |= 5 << 10;
                        } else if (i < 2 * kOperandCount) { // .X, with the unused word not zero
                            const Words x = wordsOf(kOperands[i - kOperandCount]);
                            data[0] = x.w[0] | 0x1234;
                            data[1] = x.w[1];
                            data[2] = x.w[2];
                            word |= 0x4000 | 2 << 10;
                        } else {
                            const int k = i - 2 * kOperandCount;
                            for (int j = 0; j < 3; j++) data[j] = kMemory[k].data[j];
                            word = (uint16_t)(word | 0x4000 | kMemory[k].format << 10);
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
    // Around the limits of the integers and of single and double precision
    static const Extended kMore[] = {
        {0x4005, 0xfe00000000000000ULL}, {0x4005, 0xff00000000000000ULL}, {0x4006, kOne},            // 127, 127.5, 128
        {0xc005, 0xff00000000000000ULL}, {0xc005, 0xfeffffffffffffffULL}, {0xc006, kOne},            // -127.5, -128
        // -128.5, -129
        {0xc006, 0x8080000000000000ULL}, {0xc006, 0x8080000000000001ULL}, {0xc006, 0x8100000000000000ULL},
        {0xc00d, 0xfffeffffffffffffULL}, {0xc00d, 0xffff000000000000ULL}, {0xc00e, kOne},            // -32767.5, -32768
        {0xc00e, 0x8000800000000000ULL}, {0xc00e, 0x8001000000000000ULL}, {0x400d, 0xfffe000000000000ULL},
        // -2^31 + 0.5, -2^31
        {0xc01d, 0xfffffffeffffffffULL}, {0xc01d, 0xffffffff00000000ULL}, {0xc01e, kOne},
        {0xc01e, 0x8000000080000000ULL}, {0xc01e, 0x8000000100000000ULL}, {0x401d, 0xfffffffe00000000ULL},
        {0x3ffe, kOne}, {0xbffe, kOne}, {0x3ffe, 0x8000000000000001ULL}, {0x3fff, 0xc000000000000000ULL}, // 0.5, 1.5
        {0x3000, kOne}, {0xb000, kOne}, {0x403e, kOne}, {0x4025, ~(uint64_t)0},
        {0x3fff + 127, 0xffffff7fffffffffULL}, {0x3fff + 127, 0xffffff8000000000ULL},                 // single
        {0xbfff - 126, kOne}, {0x3fff - 127, kOne}, {0xbfff - 149, kOne}, {0x3fff - 150, kOne},
        {0x3fff - 151, ~(uint64_t)0},
        // rounds to 2^-126
        {0x3fff - 127, ~(uint64_t)0},
        {0x3fff + 1023, 0xfffffffffffffbffULL}, {0x3fff + 1023, 0xfffffffffffffc00ULL},               // double
        {0xbfff - 1022, kOne}, {0x3fff - 1023, kOne}, {0xbfff - 1074, kOne}, {0x3fff - 1075, kOne},
        {0x3fff - 1023, ~(uint64_t)0},
    };
    const int more = (int)(sizeof kMore / sizeof kMore[0]);
    for (int format = 0; format < 8; format++) {
        for (uint32_t enable = 0; enable < 0x10000; enable += 0x0100) { // every combination
            for (int mode = 0; mode < 4; mode++) {
                for (int i = 0; i < kOperandCount + more && failures < 30; i++) {
                    if (enable != 0 && enable != 0xff00 && i < kOperandCount) continue;
                    Fpu040 fpu;
                    State s = model040::resetState();
                    s.fp[3] = i < kOperandCount ? kOperands[i] : kMore[i - kOperandCount];
                    // The precision of FPCR does not matter for a store (UM 9-13)
                    s.fpcr = enable | (uint32_t)(i % 3) << 6 | (uint32_t)mode << 4;
                    s.fpsr = 0x0533ff00;
                    load(fpu, s);
                    const uint32_t data[3] = {0, 0, 0};
                    compareStep(fpu, s, (uint16_t)(0x6000 | format << 10 | 3 << 7 | 0x15), data, kAddress);
                }
            }
        }
    }
}

// --- Literal cases, worked out by hand from the manual

struct Fields { // of the frame; what is not given is 0
    uint16_t cmdreg1b, cmdreg3b;
    int stag, dtag, e1, e3, t;
    Extended etemp, fptemp, wbtemp;
    int wbte15, grs; // guard, round, sticky as three bits
};

void checkFields(const char* name, const TrapState& a, const Fields& b) {
    const int before = failures;
    CHECK_EQ(a.cmdreg1b, b.cmdreg1b);
    CHECK_EQ(a.cmdreg3b, b.cmdreg3b);
    CHECK_EQ(a.stag, b.stag);
    CHECK_EQ(a.dtag, b.dtag);
    CHECK_EQ(a.e1, b.e1);
    CHECK_EQ(a.e3, b.e3);
    CHECK_EQ(a.t, b.t);
    CHECK_EQ(a.etemp.signExp, b.etemp.signExp);
    CHECK_EQ(a.etemp.mant, b.etemp.mant);
    CHECK_EQ(a.fptemp.signExp, b.fptemp.signExp);
    CHECK_EQ(a.fptemp.mant, b.fptemp.mant);
    CHECK_EQ(a.wbtemp.signExp, b.wbtemp.signExp);
    CHECK_EQ(a.wbtemp.mant, b.wbtemp.mant);
    CHECK_EQ(a.wbte15, b.wbte15);
    CHECK_EQ(a.wbtm66, 0);
    CHECK_EQ((a.guard ? 4 : 0) | (a.round ? 2 : 0) | (a.sticky ? 1 : 0), b.grs);
    if (failures != before) printf("  in \"%s\"\n", name);
}

const Extended kX1 = {0x3fff, kOne}, kX0 = {0, 0}, kInf = {0x7fff, 0};
const Extended kSn = {0x7fff, 0x8000000000000001ULL};
const Extended k3 = {0x4000, 0xc000000000000000ULL};

// Operations to a register. FP1 is the source, FP2 the destination
void testRegisterTraps() {
    const uint16_t w = 1 << 10 | 2 << 7;
    // CMDREG3B has the destination register in bits 9-7 and the code with its bits exchanged (UM Figure 9-11)
    const uint16_t d = 2 << 7;
    const struct {
        const char* name;
        int code;
        Extended dst, src;
        uint32_t fpcr;
        int vector;
        FrameKind frame;
        uint32_t exc; // EXC and AEXC
        bool stored;
        Extended result;
        Fields f;
    } kCases[] = {
        // SNAN, OPERR and DZ trap only if enabled; UNIMP frame with E1 (UM 9-27 to 9-36, 9-44, 9-46)
        {"SNAN off", 0x22, kX1, kSn, 0, 0, kFrameIdle, 0x4080, true, {0x7fff, 0xc000000000000001ULL}, {}},
        {"SNAN", 0x22, kX1, kSn, 0x4000, 54, kFrameUnimplemented, 0x4080, false, kX0,
         {w | 0x22, 0, 3, 0, 1, 0, 0, kSn, kX1, kX0, 0, 0}},
        {"SNAN in the destination", 0x20, kSn, kX0, 0x4400, 54, kFrameUnimplemented, 0x4080, false, kX0,
         {w | 0x20, 0, 1, 3, 1, 0, 0, kX0, kSn, kX0, 0, 0}},
        {"SNAN, FTST: no destination operand", 0x3a, k3, kSn, 0x4000, 54, kFrameUnimplemented, 0x4080, false, kX0,
         {w | 0x3a, 0, 3, 0, 1, 0, 0, kSn, kX0, kX0, 0, 0}},
        {"SNAN, FCMP", 0x38, k3, kSn, 0x4000, 54, kFrameUnimplemented, 0x4080, false, kX0,
         {w | 0x38, 0, 3, 0, 1, 0, 0, kSn, k3, kX0, 0, 0}},
        {"OPERR off", 0x28, kInf, kInf, 0, 0, kFrameIdle, 0x2080, true, {0x7fff, ~(uint64_t)0}, {}},
        {"OPERR", 0x28, kInf, kInf, 0x2000, 52, kFrameUnimplemented, 0x2080, false, kX0,
         {w | 0x28, 0, 2, 2, 1, 0, 0, kInf, kInf, kX0, 0, 0}},
        {"OPERR, FSQRT: $04 becomes $05", 0x04, k3, {0xbfff, kOne}, 0x2000, 52, kFrameUnimplemented, 0x2080, false, kX0,
         {w | 0x05, 0, 0, 0, 1, 0, 0, {0xbfff, kOne}, kX0, kX0, 0, 0}},
        {"OPERR, FDSQRT", 0x45, k3, {0xbfff, kOne}, 0x2000, 52, kFrameUnimplemented, 0x2080, false, kX0,
         {w | 0x45, 0, 0, 0, 1, 0, 0, {0xbfff, kOne}, kX0, kX0, 0, 0}},
        {"DZ off", 0x20, {0xbfff, kOne}, kX0, 0, 0, kFrameIdle, 0x0410, true, {0xffff, 0}, {}},
        {"DZ", 0x64, k3, kX0, 0x0400, 50, kFrameUnimplemented, 0x0410, false, kX0,
         {w | 0x64, 0, 1, 0, 1, 0, 0, kX0, k3, kX0, 0, 0}},
        {"only another exception is enabled", 0x20, k3, kX0, 0xfb00, 0, kFrameIdle, 0x0410, true, kInf, {}},
        // Unsupported types, whatever is enabled: BUSY with E1. EXC is cleared, AEXC stays (choice)
        {"denormalized source", 0x00, kX1, {0x8000, 1}, 0, 55, kFrameBusy, 0, false, kX0,
         {w | 0x00, 0, 4, 0, 1, 0, 0, {0x8000, 1}, kX0, kX0, 0, 0}},
        {"denormalized destination", 0x23, {0, 5}, kX1, 0, 55, kFrameBusy, 0, false, kX0,
         {w | 0x23, 0, 0, 4, 1, 0, 0, kX1, {0, 5}, kX0, 0, 0}},
        {"denormalized destination that is not read", 0x04, {0, 5}, kX1, 0, 0, kFrameIdle, 0, true, kX1, {}},
        {"FSQRT, unnormalized", 0x04, kX1, {0x3fff, 1}, 0, 55, kFrameBusy, 0, false, kX0,
         {w | 0x05, 0, 4, 0, 1, 0, 0, {0x3fff, 1}, kX0, kX0, 0, 0}},
        {"unnormalized zero (choice)", 0x22, kX1, {0x3fff, 0}, 0, 55, kFrameBusy, 0, false, kX0,
         {w | 0x22, 0, 4, 0, 1, 0, 0, {0x3fff, 0}, kX1, kX0, 0, 0}},
        {"denormalized with SNAN (choice)", 0x22, kSn, {0, 1}, 0xff00, 55, kFrameBusy, 0, false, kX0,
         {w | 0x22, 0, 4, 3, 1, 0, 0, {0, 1}, kSn, kX0, 0, 0}},
        // OVFL and UNFL always trap. FMOVE, FABS and FNEG: UNIMP, E1, the intermediate result in FPTEMP (UM 9-45 to
        // 9-47)
        {"FSMOVE, OVFL: rounded", 0x40, kX1, {0xbfff + 128, 0x8000018000000000ULL}, 0, 53, kFrameUnimplemented, 0x1248,
         false, kX0,
         {w | 0x40, 0, 0, 0, 1, 0, 0, {0xbfff + 128, 0x8000018000000000ULL}, {0xbfff + 128, 0x8000020000000000ULL}, kX0,
          0, 0}},
        {"FDNEG toward plus infinity: no OVFL", 0x5e, kX1, {0x3fff + 1023, ~(uint64_t)0}, 0x30, 0, kFrameIdle, 0x0208,
         true, {0xbfff + 1023, 0xfffffffffffff800ULL}, {}},
        {"FDABS, OVFL: the carry goes to the exponent", 0x5c, kX1, {0xbfff + 1023, ~(uint64_t)0}, 0x30, 53,
         kFrameUnimplemented, 0x1248, false, kX0,
         {w | 0x5c, 0, 0, 0, 1, 0, 0, {0xbfff + 1023, ~(uint64_t)0}, {0x3fff + 1024, kOne}, kX0, 0, 0}},
        {"FSABS, UNFL: not rounded, exact", 0x58, kX1, {0xbfff - 127, kOne}, 0, 51, kFrameUnimplemented, 0x0800, false,
         kX0, {w | 0x58, 0, 0, 0, 1, 0, 0, {0xbfff - 127, kOne}, {0x3fff - 127, kOne}, kX0, 0, 0}},
        {"FSNEG, UNFL and INEX2", 0x5a, kX1, {0x3fff - 127, ~(uint64_t)0}, 0x0200, 51, kFrameUnimplemented, 0x0a28,
         false, kX0,
         {w | 0x5a, 0, 0, 0, 1, 0, 0, {0x3fff - 127, ~(uint64_t)0}, {0xbfff - 127, ~(uint64_t)0}, kX0, 0, 0}},
        {"FMOVE, INEX2: stored, and the rest not rounded", 0x00, kX1, {0x3fff, 0x80000080ffffffffULL}, 0x0240, 49,
         kFrameUnimplemented, 0x0208, true, {0x3fff, 0x8000010000000000ULL},
         {w | 0x00, 0, 0, 0, 1, 0, 0, {0x3fff, 0x80000080ffffffffULL}, {0x3fff, 0x80000080ffffffffULL}, kX0, 0, 0}},
        // FADD, FSUB, FMUL, FDIV, FSQRT: BUSY, E3, WBTEMP. ETEMP, FPTEMP and the tags have the operands
        // exponent $bffd
        {"FMUL, OVFL: WBTE15 is 0 (UM 9-45)", 0x23, {0x7ffe, kOne}, {0xfffe, k3.mant}, 0, 53, kFrameBusy, 0x1048, false,
         kX0, {0, d | 0x13, 0, 0, 0, 1, 0, {0xfffe, k3.mant}, {0x7ffe, kOne}, {0xbffd, k3.mant}, 0, 0}},
        // exponent -$3fff
        {"FMUL, UNFL", 0x23, {0, kOne}, {0, k3.mant}, 0, 51, kFrameBusy, 0x0a28, false, kX0,
         {0, d | 0x13, 0, 0, 0, 1, 0, {0, k3.mant}, {0, kOne}, {0x4001, k3.mant}, 1, 0}},
        {"FSMUL, UNFL: a positive exponent (choice: WBTE15 0)", 0x63, {0x3fff - 100, kOne}, {0x3fff - 100, k3.mant}, 0,
         51, kFrameBusy, 0x0a28, false, kX0,
         {0, d | 0x53, 0, 0, 0, 1, 0, {0x3fff - 100, k3.mant}, {0x3fff - 100, kOne}, {0x3fff - 200, k3.mant}, 0, 0}},
        {"FDIV, INEX2: 1/3 with guard, round and sticky", 0x20, kX1, k3, 0x0200, 49, kFrameBusy, 0x0208, true,
         {0x3ffd, 0xaaaaaaaaaaaaaaabULL}, {0, d | 0x10, 0, 0, 0, 1, 0, k3, kX1, {0x3ffd, 0xaaaaaaaaaaaaaaaaULL}, 0, 5}},
        {"FSDIV, INEX2: 64 bits, not rounded", 0x60, kX1, k3, 0x0200, 49, kFrameBusy, 0x0208, true,
         {0x3ffd, 0xaaaaab0000000000ULL}, {0, d | 0x50, 0, 0, 0, 1, 0, k3, kX1, {0x3ffd, 0xaaaaaaaaaaaaaaaaULL}, 0, 5}},
        // 1.6a09e667f3bcc908 b2fb1366...
        {"FSQRT(2), INEX2: CMDREG3B $21 (UM 9-42)", 0x04, kX1, {0x4000, kOne}, 0x0200, 49, kFrameBusy, 0x0208, true,
         {0x3fff, 0xb504f333f9de6484ULL},
         {0, d | 0x21, 0, 0, 0, 1, 0, {0x4000, kOne}, kX0, {0x3fff, 0xb504f333f9de6484ULL}, 0, 3}},
        {"INEX1 does not enable INEX2 (UM 9-37)", 0x20, kX1, k3, 0x0100, 0, kFrameIdle, 0x0208, true,
         {0x3ffd, 0xaaaaaaaaaaaaaaabULL}, {}},
        // OVFL before an enabled INEX2 (UM 9-31; the note on UM 9-38 is about what software does)
        {"FSADD, OVFL with INEX2 enabled", 0x62, {0x3fff + 128, kOne}, k3, 0x0200, 53, kFrameBusy, 0x1248, false, kX0,
         {0, d | 0x52, 0, 0, 0, 1, 0, k3, {0x3fff + 128, kOne}, {0x3fff + 128, kOne}, 0, 0}},
        // FSGLMUL and FSGLDIV (choice: E3 as well): 24 bits, the exponent range of extended precision
        {"FSGLMUL in range", 0x27, {0x3fff + 128, kOne}, {0x3fff + 128, kOne}, 0x40, 0, kFrameIdle, 0, true,
         {0x3fff + 256, kOne}, {}},
        {"FSGLDIV, INEX2", 0x24, kX1, k3, 0x0200, 49, kFrameBusy, 0x0208, true, {0x3ffd, 0xaaaaab0000000000ULL},
         {0, d | 0x30, 0, 0, 0, 1, 0, k3, kX1, {0x3ffd, 0xaaaaaaaaaaaaaaaaULL}, 0, 5}},
    };
    for (const auto& t : kCases) {
        cases++;
        const int before = failures;
        Fpu040 fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, 0x0f77ff00, 1);
        CHECK_EQ(run(fpu, (uint16_t)(w | t.code)), 0); // never at once
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(fpu.frameKind(), t.frame);
        CHECK_EQ(fpu.status() & 0x00ffffff, 0x770000 | t.exc);
        CHECK_EQ(fpu.instructionAddress(), kAddress);
        if (t.stored) {
            CHECK_EQ(equal(get(fpu, 2), t.result), 1);
            CHECK_EQ(fpu.status() >> 24, model040::codesOf(t.result));
        } else {
            CHECK_EQ(equal(get(fpu, 2), t.dst), 1);
            CHECK_EQ(fpu.status() >> 24, 0x0f); // choice: with the result
        }
        if (t.vector) checkFields(t.name, fpu.trapState(), t.f);
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
}

// Operands in memory: conversion to ETEMP
void testMemoryTraps() {
    const uint16_t w = 0x4000 | 2 << 7;
    const struct {
        const char* name;
        uint16_t word;
        uint32_t data[3];
        uint32_t fpcr;
        int vector;
        FrameKind frame;
        Fields f;
    } kCases[] = {
        // Denormalized: the exponent field is 0, the fraction starts at bit 62 (UM Figure 9-9)
        {"FADD.S", 0x4422, {0x80400001, 9, 9}, 0, 55, kFrameBusy,
         {w | 1 << 10 | 0x22, 0, 5, 0, 1, 0, 0, {0x8000, 0x4000010000000000ULL}, k3, kX0, 0, 0}},
        {"FMOVE.D", 0x5400, {0x00080000, 1, 9}, 0, 55, kFrameBusy,
         {w | 5 << 10, 0, 5, 0, 1, 0, 0, {0, 0x4000000000000800ULL}, kX0, kX0, 0, 0}},
        {"FDSUB.X: copied without a change (UM 9-23)", 0x486c, {0xc0005678, 1, 2}, 0, 55, kFrameBusy,
         {w | 2 << 10 | 0x6c, 0, 4, 0, 1, 0, 0, {0xc000, 0x100000002ULL}, k3, kX0, 0, 0}},
        // A signaling NAN is stored as it was (choice)
        {"FMUL.S SNAN", 0x4423, {0xff800001, 9, 9}, 0x4000, 54, kFrameUnimplemented,
         {w | 1 << 10 | 0x23, 0, 3, 0, 1, 0, 0, {0xffff, 0x8000010000000000ULL}, k3, kX0, 0, 0}},
        {"FDIV.B #0", 0x5820, {0x00ffffff, 9, 9}, 0x0400, 50, kFrameUnimplemented,
         {w | 6 << 10 | 0x20, 0, 1, 0, 1, 0, 0, kX0, k3, kX0, 0, 0}},
        {"FSDIV.W #-3", 0x5060, {0xfffdffff, 9, 9}, 0x0240, 0, kFrameIdle, {}}, // 3 / -3 = -1
    };
    for (const auto& t : kCases) {
        cases++;
        Fpu040 fpu;
        set(fpu, 2, k3);
        writeControl(fpu, t.fpcr, 0, 1);
        uint32_t data[3] = {t.data[0], t.data[1], t.data[2]};
        CHECK_EQ(run(fpu, (uint16_t)(t.word | 2 << 7), data), 0);
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(fpu.frameKind(), t.frame);
        if (t.vector) checkFields(t.name, fpu.trapState(), t.f);
        else CHECK_EQ(equal(get(fpu, 2), Extended{0xbfff, kOne}), 1);
    }
    // Packed: bits 95-64 in the lower half of FPTEMP, bits 63-0 in ETEMP (UM 9-23). In hardware instructions vector 55,
    // in the others vector 11 at once (UM 9-21). Choice: STAG is 0, and E1 marks a packed source (UM 9-42)
    static const int kCodes[] = {0x22, 0x0e, 0x25};
    for (int code : kCodes) {
        cases++;
        Fpu040 fpu;
        set(fpu, 2, Extended{0, 1});
        uint32_t data[3] = {0xc0011234, 0x56789012, 0x34567890};
        const bool hardware = code == 0x22;
        CHECK_EQ(run(fpu, (uint16_t)(0x4c00 | 2 << 7 | code), data), hardware ? 0 : 11);
        CHECK_EQ(fpu.pendingException(), hardware ? 55 : 0);
        CHECK_EQ(fpu.frameKind(), hardware ? kFrameBusy : kFrameUnimplemented);
        const TrapState& s = fpu.trapState();
        CHECK_EQ(s.cmdreg1b, 0x4c00 | 2 << 7 | code);
        CHECK_EQ(s.etemp.mant, 0x5678901234567890ULL);
        CHECK_EQ((uint32_t)s.fptemp.mant, 0xc0011234);
        CHECK_EQ(s.stag, 0);
        CHECK_EQ(s.e1 && !s.e3 && !s.t, 1);
        CHECK_EQ(equal(get(fpu, 2), Extended{0, 1}), 1); // the destination operand stays in its register
        CHECK_EQ(fpu.status(), 0);
        CHECK_EQ(fpu.instructionAddress(), kAddress);
    }
}

// Unimplemented instructions: vector 11 at once, before any check of the operand types
void testUnimplemented() {
    const uint16_t w = 1 << 10 | 2 << 7;
    const struct {
        const char* name;
        uint16_t word;
        uint32_t data[3];
        Extended dst, src;
        Fields f;
    } kCases[] = {
        // Choice: E1 is 0 (UM 9-42: only for a packed source), although Table 9-16 has "always 1"
        {"FSIN of a denormalized number", w | 0x0e, {0, 0, 0}, k3, {0, 1},
         {w | 0x0e, 0, 4, 0, 0, 0, 0, {0, 1}, kX0, kX0, 0, 0}},
        {"FMOD: both operands", w | 0x21, {0, 0, 0}, kInf, k3, {w | 0x21, 0, 0, 2, 0, 0, 0, k3, kInf, kX0, 0, 0}},
        {"FSCALE", w | 0x26, {0, 0, 0}, {0x8000, 3}, kX0, {w | 0x26, 0, 1, 4, 0, 0, 0, kX0, {0x8000, 3}, kX0, 0, 0}},
        {"FREM.S, denormalized", 0x4425 | 2 << 7, {1, 9, 9}, kSn, kX1,
         {0x4425 | 2 << 7, 0, 5, 3, 0, 0, 0, {0, 0x0000010000000000ULL}, kSn, kX0, 0, 0}},
        {"FINT.L", 0x4001 | 2 << 7, {0xfffffffd, 9, 9}, kSn, kX1,
         {0x4001 | 2 << 7, 0, 0, 0, 0, 0, 0, {0xc000, k3.mant}, kX0, kX0, 0, 0}},
        {"FINTRZ, signaling NAN", w | 0x03, {0, 0, 0}, k3, kSn, {w | 0x03, 0, 3, 0, 0, 0, 0, kSn, kX0, kX0, 0, 0}},
        {"FMOVECR", 0x5c00 | 2 << 7, {9, 9, 9}, k3, kX1, {0x5c00 | 2 << 7, 0, 0, 0, 0, 0, 0, kX0, kX0, kX0, 0, 0}},
        {"FMOVECR, a code of the hardware", 0x5c44 | 2 << 7, {9, 9, 9}, k3, kX1,
         {0x5c44 | 2 << 7, 0, 0, 0, 0, 0, 0, kX0, kX0, kX0, 0, 0}},
    };
    for (const auto& t : kCases) {
        for (uint32_t enable : kEnables) {
            cases++;
            Fpu040 fpu;
            set(fpu, 1, t.src);
            set(fpu, 2, t.dst);
            writeControl(fpu, enable, 0x0f77fff8, 1);
            uint32_t data[3] = {t.data[0], t.data[1], t.data[2]};
            CHECK_EQ(run(fpu, t.word, data), 11);
            CHECK_EQ(fpu.pendingException(), 0); // the exception was taken
            CHECK_EQ(fpu.frameKind(), kFrameUnimplemented);
            CHECK_EQ(fpu.status(), 0x0f7700f8); // choice: EXC is cleared, the rest stays
            CHECK_EQ(fpu.instructionAddress(), kAddress);
            CHECK_EQ(equal(get(fpu, 2), t.dst), 1);
            checkFields(t.name, fpu.trapState(), t.f);
        }
    }
    // The frame of an unimplemented instruction: until FSAVE or the next instruction (UM 9-39: "if the last instruction
    // was an unimplemented floating-point instruction"). Choice: what only reads registers leaves it
    for (int next = 0; next < 7; next++) {
        cases++;
        Fpu040 fpu;
        set(fpu, 0, kX1);
        run(fpu, 0x0001);
        uint32_t data[3] = {0, 0, 0};
        bool result;
        uint8_t list[8];
        bool stays = false;
        switch (next) {
        case 0: run(fpu, 0x0000); break;
        case 1: run(fpu, 0x6400, data); break; // FMOVE.S FP0,<ea>
        case 2: fpu.condition(0, result); break;
        case 3: fpu.frameSaved(); break;
        case 4: run(fpu, 0xbc00, data); stays = true; break;
        case 5: run(fpu, 0x9000, data); break;
        default: fpu.registerList(fpu.decode(0xf0ff), 0, list); stays = true; break;
        }
        CHECK_EQ(fpu.frameKind(), stays ? kFrameUnimplemented : kFrameIdle);
        if (stays) CHECK_EQ(fpu.trapState().cmdreg1b, 0x0001);
    }
}

// FMOVE to memory or to a data register: the exception comes at once and stays until FSAVE
void testStoreTraps() {
    const Extended m128 = {0xc006, kOne};
    const struct {
        const char* name;
        int format;
        Extended x;
        uint32_t fpcr;
        int vector;
        FrameKind frame;
        uint32_t exc;
        bool stores;
        uint32_t data[3];
        Extended fptemp;
        int stag;
    } kCases[] = {
        {"L", 0, k3, 0xff00, 0, kFrameIdle, 0, true, {3, 0, 0}, kX0, 0},
        {"X", 2, k3, 0xff00, 0, kFrameIdle, 0, true, {0x40000000, 0xc0000000, 0}, kX0, 0},
        // Vector 55: packed for every value, denormalized and unnormalized numbers in every format (UM 9-22)
        {"P", 3, k3, 0, 55, kFrameBusy, 0, false, {0, 0, 0}, kX0, 0},
        {"P{Dn} of zero", 7, kX0, 0, 55, kFrameBusy, 0, false, {0, 0, 0}, kX0, 1},
        {"X, denormalized", 2, {0, 1}, 0, 55, kFrameBusy, 0, false, {0, 0, 0}, kX0, 4},
        {"B, unnormalized", 6, {0x4001, 1}, 0, 55, kFrameBusy, 0, false, {0, 0, 0}, kX0, 4},
        {"P, signaling NAN", 3, kSn, 0xff00, 55, kFrameBusy, 0, false, {0, 0, 0}, kX0, 3},
        // The largest negative integer: "erroneous MC68040 condition" (UM 9-30). Choice: OPERR is set, after rounding
        {"B, -128", 6, m128, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 0},
        {"W, -128", 4, m128, 0, 0, kFrameIdle, 0, true, {0xff800000, 0, 0}, kX0, 0},
        {"W, -32768", 4, {0xc00e, kOne}, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 0},
        {"L, -32768", 0, {0xc00e, kOne}, 0, 0, kFrameIdle, 0, true, {0xffff8000, 0, 0}, kX0, 0},
        {"L, -2^31", 0, {0xc01e, kOne}, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 0},
        {"B, -127", 6, {0xc005, 0xfe00000000000000ULL}, 0, 0, kFrameIdle, 0, true, {0x81000000, 0, 0}, kX0, 0},
        {"B, -127.75 to nearest", 6, {0xc005, 0xff80000000000000ULL}, 0, 52, kFrameUnimplemented, 0x2288, false,
         {0, 0, 0}, kX0, 0},
        {"B, -127.75 to zero", 6, {0xc005, 0xff80000000000000ULL}, 0x10, 0, kFrameIdle, 0x0208, true,
         {0x81000000, 0, 0}, kX0, 0},
        {"B, -128.25, INEX2 enabled: OPERR first", 6, {0xc006, 0x8040000000000000ULL}, 0x0200, 52, kFrameUnimplemented,
         0x2288, false, {0, 0, 0}, kX0, 0},
        {"B, 127", 6, {0x4005, 0xfe00000000000000ULL}, 0, 0, kFrameIdle, 0, true, {0x7f000000, 0, 0}, kX0, 0},
        {"B, 128", 6, {0x4006, kOne}, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 0},
        // NANs and infinities to an integer always trap (UM 9-27, 9-30), to S, D, X only if enabled
        {"L, infinity", 0, kInf, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 2},
        {"W, NAN", 4, {0x7fff, 0xc000000000000000ULL}, 0, 52, kFrameUnimplemented, 0x2080, false, {0, 0, 0}, kX0, 3},
        {"L, signaling NAN", 0, kSn, 0, 54, kFrameUnimplemented, 0x4080, false, {0, 0, 0}, kX0, 3},
        {"S, signaling NAN", 1, {0xffff, 0x8123456789abcdefULL}, 0, 0, kFrameIdle, 0x4080, true, {0xffc12345, 0, 0},
         kX0, 0},
        {"D, signaling NAN", 5, {0xffff, 0x8123456789abcdefULL}, 0x4000, 54, kFrameUnimplemented, 0x4080, true,
         {0xfff82468, 0xacf13579, 0}, kX0, 3},
        {"X, signaling NAN", 2, kSn, 0x4000, 54, kFrameUnimplemented, 0x4080, true, {0x7fff0000, 0xc0000000, 1}, kX0,
         3},
        {"X, infinity", 2, kInf, 0xff00, 0, kFrameIdle, 0, true, {0x7fff0000, 0, 0}, kX0, 0},
        // OVFL and UNFL always trap. Choice: the value of the MC68881 is stored
        {"S, OVFL", 1, {0x3fff + 128, 0x8000018000000000ULL}, 0, 53, kFrameUnimplemented, 0x1248, true,
         {0x7f800000, 0, 0}, {0x3fff + 128, 0x8000020000000000ULL}, 0},
        {"S, OVFL to zero", 1, {0xbfff + 128, 0x8000018000000000ULL}, 0x10, 53, kFrameUnimplemented, 0x1248, true,
         {0xff7fffff, 0, 0}, {0xbfff + 128, 0x8000010000000000ULL}, 0},
        {"D, OVFL by rounding", 5, {0x3fff + 1023, ~(uint64_t)0}, 0, 53, kFrameUnimplemented, 0x1248, true,
         {0x7ff00000, 0, 0}, {0x3fff + 1024, kOne}, 0},
        {"S, UNFL, exact", 1, {0x3fff - 128, kOne}, 0, 51, kFrameUnimplemented, 0x0800, true, {0x00200000, 0, 0},
         {0x3fff - 128, kOne}, 0},
        {"D, UNFL and INEX2: not rounded", 5, {0xbfff - 1074, k3.mant}, 0, 51, kFrameUnimplemented, 0x0a28, true,
         {0x80000000, 2, 0}, {0xbfff - 1074, k3.mant}, 0},
        {"S, INEX2", 1, {0x3fff, 0x8000018000000000ULL}, 0x0200, 49, kFrameUnimplemented, 0x0208, true,
         {0x3f800002, 0, 0}, {0x3fff, 0x8000018000000000ULL}, 0},
        {"B, INEX2", 6, {0xc000, 0xa000000000000000ULL}, 0x0230, 49, kFrameUnimplemented, 0x0208, true,
         {0xfe000000, 0, 0}, {0xc000, 0xa000000000000000ULL}, 0},
    };
    for (const auto& t : kCases) {
        cases++;
        const int before = failures;
        Fpu040 fpu;
        set(fpu, 7, t.x);
        writeControl(fpu, t.fpcr, 0x0f77ff00, 1);
        const uint16_t word = (uint16_t)(0x6000 | t.format << 10 | 7 << 7 | 0x12);
        uint32_t data[3] = {0xdead, 0xdead, 0xdead};
        CHECK_EQ(run(fpu, word, data), t.vector);
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(fpu.frameKind(), t.frame);
        CHECK_EQ(fpu.status(), 0x0f770000 | t.exc); // the condition codes stay (UM 9-4)
        CHECK_EQ(fpu.instructionAddress(), kAddress);
        CHECK_EQ(fpu.storesData(), t.stores);
        CHECK_EQ(equal(get(fpu, 7), t.x), 1);
        for (int i = 0; t.stores && i * 4 < kLengths[t.format]; i++) CHECK_EQ(data[i], t.data[i]);
        if (t.vector) checkFields(t.name, fpu.trapState(), Fields{word, 0, t.stag, 0, 1, 0, 1, t.x, t.fptemp, kX0,
                                                                     0, 0});
        if (failures != before) printf("  in \"%s\"\n", t.name);
        if (!t.stores) continue;
        // The bus error in the middle of the store: as if nothing had happened
        fpu.undoStore();
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.frameKind(), kFrameIdle);
        CHECK_EQ(fpu.status(), 0x0f77ff00);
        CHECK_EQ(fpu.instructionAddress(), 1);
    }
    // undoStore() of the first instruction after a reset, and with the frame of an unimplemented instruction: a store
    // without an exception, and one with OVFL
    cases += 3;
    Fpu040 fpu;
    set(fpu, 0, k3);
    uint32_t data[3];
    run(fpu, 0x6000, data);
    CHECK_EQ(fpu.used(), 1);
    fpu.undoStore();
    CHECK_EQ(fpu.used(), 0);
    CHECK_EQ(fpu.frameKind(), kFrameNull);
    set(fpu, 1, Extended{0x7ffe, kOne});
    for (int n = 0; n < 2; n++) {
        run(fpu, 0x000e);
        CHECK_EQ(run(fpu, (uint16_t)(0x6400 | n << 7), data, 2), n ? 53 : 0);
        CHECK_EQ(fpu.storesData(), 1);
        fpu.undoStore();
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.frameKind(), kFrameUnimplemented);
        checkFields("undoStore() after FSIN", fpu.trapState(), Fields{0x000e, 0, 0, 0, 0, 0, 0, k3, kX0, kX0, 0, 0});
        CHECK_EQ(fpu.instructionAddress(), kAddress);
    }
}

// Bits that are lost far below the 67 bits of the intermediate result decide the rounding (UM 9-13: "the sticky bit
// is the logical OR of all the bits in the infinitely precise result to the right of the round bit")
void testStickyBits() {
    const struct {
        const char* name;
        int code;
        Extended dst, src;
        uint32_t fpcr; // the precision is another one than that of the instruction
        int vector;
        Extended wbtemp;
        int grs;
    } kCases[] = {
        // A tie for 24 bits at 2^200, and 2^100 more or less: up to the odd neighbour, or down to it
        {"FSADD above the tie", 0x62, {0x3fff + 200, 0x8000008000000000ULL}, {0x3fff + 100, kOne}, 0x80, 53,
         {0x3fff + 200, 0x8000010000000000ULL}, 0},
        {"FSADD on the tie", 0x62, {0x3fff + 200, 0x8000008000000000ULL}, kX0, 0x80, 53, {0x3fff + 200, kOne}, 0},
        {"FSADD below the tie", 0x62, {0x3fff + 200, 0x8000018000000000ULL}, {0xbfff + 100, kOne}, 0, 53,
         {0x3fff + 200, 0x8000010000000000ULL}, 0},
        {"FSSUB, toward plus infinity", 0x68, {0x3fff + 200, kOne}, {0x8000, kOne}, 0xb0, 53,
         {0x3fff + 200, 0x8000010000000000ULL}, 0},
        {"FSSUB, toward zero", 0x68, {0x3fff + 200, kOne}, {0, kOne}, 0x90, 53, {0x3fff + 199, 0xffffff0000000000ULL},
         0},
        // The same for 53 bits at 2^2000
        {"FDADD above the tie", 0x66, {0x3fff + 2000, 0x8000000000000400ULL}, {0x3fff + 1000, kOne}, 0x40, 53,
         {0x3fff + 2000, 0x8000000000000800ULL}, 0},
        {"FDSUB below the tie", 0x6c, {0xbfff + 2000, 0x8000000000000c00ULL}, {0xbfff + 1000, kOne}, 0, 53,
         {0xbfff + 2000, 0x8000000000000800ULL}, 0},
        // (1 + 2^-23 + 2^-24 + 2^-60) * (1 - 2^-60) is a little less than the tie 1 + 2^-23 + 2^-24
        {"FSMUL below the tie", 0x63, {0x3fff + 100, 0x8000018000000008ULL}, {0x3fff + 100, 0xfffffffffffffff0ULL},
         0x80, 53, {0x3fff + 201, 0x8000010000000000ULL}, 0},
        // For INEX2 and UNFL they are the sticky bit
        {"FADD", 0x22, kX1, {0x3fff - 100, kOne}, 0x0200, 49, kX1, 1},
        {"FSADD, INEX2", 0x62, kX1, {0, kOne}, 0x0280, 49, kX1, 1},
        {"FSUB: 1 - 2^-100", 0x28, kX1, {0x3fff - 100, kOne}, 0x0200, 49, {0x3ffe, ~(uint64_t)0}, 7},
        {"FSADD, UNFL", 0x62, {0x3fff - 200, kOne}, {0x3fff - 400, kOne}, 0x80, 51, {0x3fff - 200, kOne}, 1},
        {"FADD: guard", 0x22, kX1, {0x3fff - 64, kOne}, 0x0200, 49, kX1, 4},
        {"FADD: round", 0x22, kX1, {0x3fff - 65, kOne}, 0x0200, 49, kX1, 2},
        {"FADD: sticky", 0x22, kX1, {0x3fff - 66, kOne}, 0x0200, 49, kX1, 1},
    };
    for (const auto& t : kCases) {
        cases++;
        const int before = failures;
        Fpu040 fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, 0, 0);
        run(fpu, (uint16_t)(1 << 10 | 2 << 7 | t.code));
        const TrapState& s = fpu.trapState();
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(s.wbtemp.signExp, t.wbtemp.signExp & 0xffff);
        CHECK_EQ(s.wbtemp.mant, t.wbtemp.mant);
        CHECK_EQ((s.guard ? 4 : 0) | (s.round ? 2 : 0) | (s.sticky ? 1 : 0), t.grs);
        CHECK_EQ(fpu.status() >> 9 & 1, 1); // INEX2
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
}

// --- What the core needs besides (yac68k #161): undoStore() after other transfers, writes from outside, post-instruction

void testForCore() {
    // An access of FMOVE or FMOVEM of control registers to memory, of FMOVEM of FP registers, or of FScc (here the word
    // 0) fails: the NULL state, the frame of an unimplemented instruction, and a state without a frame are as before
    static const uint16_t kWords[] = {0xa400, 0xa800, 0xb000, 0xbc00, 0xf0ff, 0xe0ff, 0xd0ff, 0xf000, 0};
    for (uint16_t word : kWords) {
        for (int state = word ? 0 : 1; state < 3; state++) {
            cases++;
            Fpu040 fpu;
            State s = model040::resetState();
            if (state) {
                for (Extended& x : s.fp) x = k3;
                s.fpcr = 0x00f0;
                s.fpsr = 0x09345678; // NAN
                s.fpiar = 0x89abcdef;
                load(fpu, s);
            }
            const uint32_t none[3] = {0, 0, 0};
            if (state == 2) compareStep(fpu, s, 0x000e, none, kAddress);
            uint32_t data[3] = {0, 0, 0};
            uint8_t list[8];
            const Command c = fpu.decode(word);
            if (!word) {
                bool result = false;
                CHECK_EQ(fpu.condition(0x1f, result), 0);
                CHECK_EQ(fpu.status() >> 15 & 1, 1); // BSUN
                CHECK_EQ(fpu.frameKind(), kFrameIdle);
            } else if (word >= 0xc000) {
                fpu.registerList(c, 0, list);
            } else {
                CHECK_EQ(fpu.execute(c, 9, data), 0);
            }
            CHECK_EQ(fpu.used(), 1);
            fpu.undoStore();
            const char* wrong = difference(fpu, s);
            if (wrong && ++failures < 60) printf("  undoStore() after %04x, state %d: %s\n", word, state, wrong);
        }
    }
    // setControlRegisters(): no other bits than the registers have; the rule of FMOVE to a control register
    static const uint32_t kBad[][2] = {{0x00010000, 0}, {0x00000001, 0}, {0x00000008, 0}, {0x80000000, 0},
                                       {0, 0x10000000}, {0, 0x80000000}, {0, 0x00000001}, {0, 0x00000004}};
    for (int state = 0; state < 3; state++) { // NULL; the frame of FSIN; a pending exception
        Fpu040 fpu;
        State s = model040::resetState();
        const uint32_t none[3] = {0, 0, 0};
        if (state == 1) compareStep(fpu, s, 0x000e, none, kAddress);
        if (state == 2) {
            set(fpu, 0, k3);
            s.fp[0] = k3;
            compareStep(fpu, s, 0x6c00, none, kAddress);
        }
        for (const uint32_t* bad : kBad) {
            cases++;
            CHECK_EQ(fpu.setControlRegisters(bad[0], bad[1], 5), 0);
            CHECK_EQ(difference(fpu, s) == nullptr, 1);
        }
        cases++;
        CHECK_EQ(fpu.setControlRegisters(0xfff0, 0x0ffffff8, 0xffffffff), 1);
        s.fpcr = 0xfff0;
        s.fpsr = 0x0ffffff8;
        s.fpiar = 0xffffffff;
        s.used = true;
        if (!s.pending) s.frameSaved();
        CHECK_EQ(difference(fpu, s) == nullptr, 1);
        CHECK_EQ(fpu.pendingException(), state == 2 ? 55 : 0);
    }
    // pendingPostInstruction(): only an exception of FMOVE to memory (T, UM 9-43), and only while it is pending
    cases += 4;
    Fpu040 fpu;
    CHECK_EQ(fpu.pendingPostInstruction(), 0);
    set(fpu, 0, kInf);
    CHECK_EQ(run(fpu, 0x6000), 52); // FMOVE.L
    CHECK_EQ(fpu.pendingPostInstruction(), 52);
    uint32_t frame[Fpu040::kLongestFrame];
    fpu.saveFrame(frame);
    fpu.frameSaved();
    CHECK_EQ(fpu.pendingPostInstruction(), 0);
    fpu.restoreFrame(frame);
    CHECK_EQ(fpu.pendingPostInstruction(), 52);
    writeControl(fpu, 0, 0, 0); // reports it, and changes nothing
    CHECK_EQ(fpu.pendingPostInstruction(), 52);
    fpu.frameSaved();
    writeControl(fpu, 0, 0, 0);
    fpu.restoreFrame(frame); // T, but OPERR is no longer in FPSR
    CHECK_EQ(fpu.pendingException(), 0);
    CHECK_EQ(fpu.pendingPostInstruction(), 0);
    writeControl(fpu, 0, 0, 0);
    set(fpu, 1, Extended{0, 1});
    run(fpu, 0x0400); // FMOVE.X FP1,FP0
    CHECK_EQ(fpu.pendingException(), 55);
    CHECK_EQ(fpu.pendingPostInstruction(), 0);
}

// --- Pending exceptions

void testPending() {
    const struct {
        int code;
        Extended dst, src;
        int vector;
    } kTraps[] = {
        {0x22, kX1, kSn, 54}, {0x23, kX0, kInf, 52}, {0x23, {0x7ffe, kOne}, {0x7ffe, kOne}, 53},
        {0x23, {0, kOne}, {0, kOne}, 51}, {0x20, kX1, kX0, 50}, {0x20, kX1, k3, 49}, {0x00, kX1, {0, 1}, 55},
    };
    // Every kind of command (UM 9-39: "any other floating-point instruction causes another exception to be reported")
    static const uint16_t kWords[] = {0x0000, 0x0022, 0x000e, 0x4000, 0x5c00, 0x6000, 0x6c00, 0x9c00, 0xbc00, 0x9000,
                                      0x0029};
    static const uint16_t kPredicates[] = {0x00, 0x01, 0x12};
    for (const auto& t : kTraps) {
        cases++;
        Fpu040 fpu;
        State s = model040::resetState();
        s.fp[1] = t.src;
        s.fp[2] = t.dst;
        s.fpcr = 0xff00;
        load(fpu, s);
        const uint32_t none[3] = {0, 0, 0};
        const uint16_t word = (uint16_t)(1 << 10 | 2 << 7 | t.code);
        compareStep(fpu, s, word, none, kAddress);
        CHECK_EQ(fpu.pendingException(), t.vector);
        for (int round = 0; round < 2; round++) {
            for (uint16_t w : kWords) { // reported again and again, and nothing changes
                uint32_t data[3] = {1, 2, 3};
                CHECK_EQ(run(fpu, w, data, 9), t.vector);
                CHECK_EQ(data[0] == 1 && data[1] == 2 && data[2] == 3, 1);
                const char* wrong = difference(fpu, s);
                if (wrong) report(wrong, w, none, s, fpu, s);
            }
            for (uint16_t predicate : kPredicates) { // conditional instructions too, also FNOP
                bool result = false;
                CHECK_EQ(fpu.condition(predicate, result), t.vector);
                CHECK_EQ(difference(fpu, s) == nullptr, 1);
            }
        }
        fpu.frameSaved();
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.frameKind(), kFrameIdle);
        s.frameSaved();
        CHECK_EQ(difference(fpu, s) == nullptr, 1); // the registers stay for the handler
        // Now everything runs again, and old bits in EXC cause nothing (UM 9-25)
        uint32_t data[3] = {0xff00, 0x0000ff00, 0};
        CHECK_EQ(run(fpu, 0x9c00, data), 0);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(run(fpu, 0x0000 | 3 << 10 | 4 << 7), 0); // FMOVE of a NAN
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(fpu.status(), 0x01000000);
    }
    // A word that is no instruction: the CPU takes line F after decode(). execute() reports the same and changes
    // nothing, also not the frame of FSIN (choice)
    cases++;
    Fpu040 fpu;
    State s = model040::resetState();
    s.fp[1] = k3;
    s.fpsr = 0x04554400;
    s.fpiar = 5;
    load(fpu, s);
    const uint32_t none[3] = {0, 0, 0};
    compareStep(fpu, s, 1 << 10 | 0x0e, none, kAddress);
    CHECK_EQ(run(fpu, 0x0029, nullptr, 9), 11);
    CHECK_EQ(run(fpu, 0xd001, nullptr, 9), 0); // nor for FMOVEM of FP registers, which the CPU executes
    CHECK_EQ(run(fpu, 0xf001, nullptr, 9), 0);
    CHECK_EQ(fpu.frameKind(), kFrameUnimplemented);
    CHECK_EQ(difference(fpu, s) == nullptr, 1);
    fpu.reset();
    CHECK_EQ(run(fpu, 0x0029), 11);
    CHECK_EQ(fpu.used(), 0);
}

// --- Registers that are only moved

void testMoves() {
    Fpu040 fpu;
    writeControl(fpu, 0xffffffff, 0xffffffff, 0xffffffff);
    CHECK_EQ(fpu.control(), 0xfff0); // UM Figure 9-2
    CHECK_EQ(fpu.status(), 0x0ffffff8); // UM Figures 9-3 to 9-6
    CHECK_EQ(fpu.instructionAddress(), 0xffffffff);
    for (int list = 0; list < 8; list++) {
        cases++;
        State s = model040::resetState();
        s.fpcr = 0x1230;
        s.fpsr = 0x04567800;
        s.fpiar = 0x89abcdef;
        load(fpu, s);
        for (int i = 0; i < 2; i++) { // in, then out
            uint32_t a[3] = {0x40, 0x80, 0x100}, b[3] = {0x40, 0x80, 0x100};
            for (int k = 0; k < 3 && i; k++) a[k] = b[k] = 0xa5a5a5a5 + (uint32_t)k; // to see what is written
            const uint16_t word = (uint16_t)((i ? 0xa000 : 0x8000) | list << 10);
            CHECK_EQ(run(fpu, word, a), 0);
            model040::moveControl(s, word, b);
            CHECK_EQ(a[0] == b[0] && a[1] == b[1] && a[2] == b[2], 1);
            CHECK_EQ(difference(fpu, s) == nullptr, 1); // FPIAR has no address (UM 9-6)
        }
    }
    // FMOVEM moves any 80 bits without an exception
    fpu.reset();
    writeControl(fpu, 0xff00, 0, 7);
    for (const Extended& x : kOperands) {
        cases++;
        set(fpu, 6, x);
        CHECK_EQ(equal(get(fpu, 6), x), 1);
        CHECK_EQ(fpu.pendingException(), 0);
    }
    uint8_t list[8] = {9, 9, 9, 9, 9, 9, 9, 9};
    fpu.reset();
    CHECK_EQ(fpu.registerList(fpu.decode(0xf081), 0, list), 2);
    CHECK_EQ(list[0] == 0 && list[1] == 7, 1);
    CHECK_EQ(fpu.registerList(fpu.decode(0xe830), 0x81, list), 2); // the list is in D3
    CHECK_EQ(list[0] == 7 && list[1] == 0, 1);
    CHECK_EQ(fpu.used(), 1); // IDLE instead of NULL (UM 9-39)
    CHECK_EQ(fpu.frameKind(), kFrameIdle);
    CHECK_EQ(fpu.instructionAddress(), 0);
}

// --- Conditions

void testConditions() {
    for (int predicate = 0; predicate < 32; predicate++) {
        for (uint32_t codes = 0; codes < 16; codes++) {
            for (uint32_t enable : kEnables) {
                cases++;
                Fpu040 fpu;
                State s = model040::resetState();
                s.fpcr = enable;
                s.fpsr = codes << 24 | 0x00124600; // other bits of EXC stay (PRM 5-23)
                s.fpiar = 5;
                load(fpu, s);
                bool want = false;
                const int wanted = model040::conditional(s, predicate, want);
                bool result = !want;
                const int vector = fpu.condition((uint16_t)predicate, result);
                CHECK_EQ(vector, wanted);
                if (!vector) CHECK_EQ(result, want);
                const char* wrong = difference(fpu, s);
                if (wrong) {
                    printf("  condition %02x with codes %x, FPCR %x\n", predicate, (unsigned)codes, (unsigned)enable);
                    const uint32_t none[3] = {0, 0, 0};
                    report(wrong, 0, none, s, fpu, s);
                }
            }
        }
    }
    // BSUN: FPIAR is not loaded (UM 9-26), UNIMP frame with E1, and FSAVE ends it
    cases++;
    Fpu040 fpu;
    bool result = false;
    writeControl(fpu, 0x8000, 0x01000000, 7);
    CHECK_EQ(fpu.condition(0x12, result), 48);
    CHECK_EQ(fpu.instructionAddress(), 7);
    CHECK_EQ(fpu.status(), 0x01008080);
    CHECK_EQ(fpu.pendingException(), 48);
    CHECK_EQ(fpu.frameKind(), kFrameUnimplemented);
    checkFields("BSUN", fpu.trapState(), Fields{0, 0, 0, 0, 1, 0, 0, kX0, kX0, kX0, 0, 0});
    fpu.frameSaved();
    CHECK_EQ(fpu.pendingException(), 0);
    CHECK_EQ(fpu.condition(0x02, result), 0);
    CHECK_EQ(result, 0);
    // Conditional instructions leave the NULL frame, unlike on the MC68881 (UM 9-39)
    cases++;
    fpu.reset();
    CHECK_EQ(fpu.condition(0, result), 0);
    CHECK_EQ(fpu.used(), 0);
    CHECK_EQ(fpu.frameKind(), kFrameNull);
    run(fpu, 0xb000);
    CHECK_EQ(fpu.frameKind(), kFrameIdle);
}

// --- Generated sequences: every kind of command, with operands near the limits, on one FPU that keeps its state

class Generator {
public:
    explicit Generator(uint64_t seed) : state_(seed) {}
    uint32_t below(uint32_t n) { return (uint32_t)((random() >> 32) % n); }
    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }

    uint64_t mantissa() {
        uint64_t m = random();
        const uint32_t n = below(63);
        switch (below(6)) {
        case 0: m = 0; break;
        case 1: m &= ~(uint64_t)0 << (1 + n); break; // few bits
        case 2: m |= ~(uint64_t)0 >> (1 + n); break; // ones at the end
        case 3: {                                    // near a tie of 24, 53 bits
            const int bits = below(2) ? 24 : 53;
            m = (m >> (64 - bits) << (64 - bits)) + ((uint64_t)1 << (63 - bits));
            m += below(3);
            m -= 1;
            break;
        }
        default: break;
        }
        return m | kOne;
    }

    // Biased, near a limit of a format in most cases
    int exponent() {
        static const int kLimits[] = {0,      0x3fff - 1022, 0x3fff - 126,  0x3fff,
                                      0x3fff, 0x3fff + 127,  0x3fff + 1023, 0x7ffe};
        const uint32_t i = below(9);
        return i == 8 ? (int)below(0x7fff) : kLimits[i] + (int)below(9) - 4;
    }

    Extended operand() {
        const uint32_t how = below(40);
        if (how < (uint32_t)kOperandCount / 2) return kOperands[below((uint32_t)kOperandCount)];
        return number(exponent());
    }
    Extended number(int exp) {
        const int e = exp < 0 ? 0 : exp > 0x7ffe ? 0x7ffe : exp;
        const uint64_t m = mantissa();
        return Extended{(uint16_t)((below(2) ? 0x8000 : 0) | e), m};
    }

    // A source for dst so that the exponent of the result is near a limit
    Extended partner(model040::Operation op, Extended dst) {
        const int target = exponent(), e = dst.signExp & 0x7fff;
        switch (op) {
        case model040::kMul:
        case model040::kSglMul: return number(target - e + 0x3fff);
        case model040::kDiv:
        case model040::kSglDiv: return number(e - target + 0x3fff);
        case model040::kAdd:
        case model040::kSub:
        case model040::kCmp: {
            Extended x = number(e - (int)below(below(2) ? 4 : 140));
            if (below(8) == 0) x = dst;
            if (below(8) == 0) x.mant = dst.mant ^ (uint64_t)1 << below(63);
            return x;
        }
        default: return operand();
        }
    }

    void memory(int format, Extended x, uint32_t d[3]) {
        const uint64_t r = random();
        d[0] = (uint32_t)(r >> 32);
        d[1] = (uint32_t)r;
        d[2] = (uint32_t)(r >> 16);
        const uint32_t special = below(4);
        if (format == 2) {
            d[0] = (uint32_t)x.signExp << 16 | (d[0] & 0xffff);
            d[1] = (uint32_t)(x.mant >> 32);
            d[2] = (uint32_t)x.mant;
        } else if (format == 1 && special == 0) {
            d[0] = (d[0] & 0x80000000) | (d[0] & 1 ? 0x7f800000 : 0) | (d[1] & 1 ? d[0] & 0x7fffff : 0);
        } else if (format == 5 && special == 0) {
            d[0] = (d[0] & 0x80000000) | (d[0] & 1 ? 0x7ff00000 : 0) | (d[0] & 2 ? d[0] & 0xfffff : 0);
            if (d[0] & 4) d[1] = 0;
        } else if (special == 1 && (format == 0 || format == 4 || format == 6)) {
            d[0] = below(2) ? 0 : 0x80000000;
        }
    }

private:
    uint64_t state_;
};

// --- State frames

void fill(uint32_t frame[Fpu040::kLongestFrame]) { // to see what is written
    for (int i = 0; i < Fpu040::kLongestFrame; i++) frame[i] = 0xa5a5a5a5;
}

// saveFrame() against the model. For a packed source, the undefined parts of ETEMP and FPTEMP are not compared. STAG is
// undefined too (UM 9.8), but it is compared with 0 (choice)
bool compareFrame(const Fpu040& fpu, const State& s, uint32_t frame[Fpu040::kLongestFrame]) {
    fill(frame);
    const int length = fpu.saveFrame(frame);
    const model040::Frame want = model040::frameOf(s);
    bool same = length == want.length;
    const int etemp = want.length - 3, fptemp = want.length - 6;
    for (int i = 0; same && i < length; i++) {
        uint32_t defined = 0xffffffff;
        if (s.frame != kFrameNull && s.packed) {
            if (i == etemp || i == fptemp) defined = 0xffff; // the reserved half is 0
            if (i == fptemp + 1) defined = 0;
        }
        if ((frame[i] ^ want.w[i]) & defined) same = false;
    }
    if (same) return true;
    if (++failures > 60) return false;
    printf("  frame of %d long words, want %d\n", length, want.length);
    for (int i = 0; i < length && i < want.length; i++) {
        if (frame[i] != want.w[i]) {
            printf("    $%02x: %08x, want %08x\n", i * 4, (unsigned)frame[i], (unsigned)want.w[i]);
        }
    }
    return false;
}

// What an operating system does to run another program in between: FSAVE, FMOVEM of all registers; later FRESTORE of a
// NULL frame, the registers, and FRESTORE of the frame. The program must not notice it.
void changeTask(Fpu040& fpu, const State& s) {
    uint32_t frame[Fpu040::kLongestFrame], other[Fpu040::kLongestFrame] = {0};
    if (!compareFrame(fpu, s, frame)) return;
    fpu.frameSaved();
    // The other program has a pending exception, and then a BUSY frame with bits set in every long word
    fpu.restoreFrame(other);
    set(fpu, 0, kX0);
    set(fpu, 1, Extended{0x7fff, 0x8000000000000001ULL});
    writeControl(fpu, 0xff00, 0x0f00ff00, 0x77777777);
    run(fpu, 0x0022 | 1 << 10 | 1 << 7);
    CHECK_EQ(fpu.pendingException(), 54);
    uint32_t busy[Fpu040::kLongestFrame];
    fill(busy);
    busy[0] = 0x41600000;
    fpu.restoreFrame(busy);
    fpu.restoreFrame(other);
    for (int i = 0; i < 8; i++) set(fpu, i, s.fp[i]);
    if (s.frameKind() != kFrameNull) {
        writeControl(fpu, s.fpcr, s.fpsr, s.fpiar);
        fpu.restoreFrame(frame);
    }
}

unsigned long restoredCount[64];

// A frame with random contents, and nothing special in the reserved fields
void randomFrame(Generator& g, uint32_t w[Fpu040::kLongestFrame]) {
    for (int i = 0; i < Fpu040::kLongestFrame; i++) w[i] = (uint32_t)(g.random() >> 32);
    const uint32_t kind = g.below(16);
    w[0] = (w[0] & 0xffff) | (kind == 0 ? 0x41000000 : kind < 8 ? 0x41300000 : 0x41600000);
    uint32_t* t = kind < 8 ? w : w + 12;
    if (g.below(2)) { // FMOVE to memory
        t[4] = 0x60000000 | (t[4] & 0x1fffffff);
        t[6] &= ~(uint32_t)0x02000000;
    }
    if (g.below(4)) { // supported types in most cases
        t[3] &= 0x7fffffff;
        t[5] &= 0x7fffffff;
    }
}

struct FrameCase {
    const char* name;
    uint16_t word;
    Extended dst, src; // FP2 and FP1, or the operand in memory
    uint32_t fpcr;
    int vector; // pending after FRESTORE
    int length;
    uint32_t w[25];
};

void testFrames() {
    // All format words
    for (uint32_t format = 0; format < 0x10000; format++) {
        cases++;
        const int length = Fpu040::frameLength((uint16_t)format);
        if (length != model040::lengthOf(format) && ++failures < 60) printf("  format %04x: %d\n", format, length);
    }
    // Written by hand from UM Figure 9-10 and Table 9-16
    static const FrameCase kCases[] = {
        {"FSIN: UNIMP", 1 << 10 | 2 << 7 | 0x0e, kX1, k3, 0, 0, 13,
         {0x41300000, 0, 0, 0, 0x050e0000, 0, 0, 0, 0, 0, 0x40000000, 0xc0000000, 0}},
        {"FMOD of a NAN and an infinity: tags", 1 << 10 | 2 << 7 | 0x21, {0xffff, 0}, {0x7fff, 0xc000000000000005ULL},
         0, 0, 13,
         {0x41300000, 0, 0, 0x60000000, 0x05210000, 0x40000000, 0, 0xffff0000, 0, 0, 0x7fff0000, 0xc0000000, 5}},
        {"FSQRT, OPERR: UNIMP with E1 and $05", 1 << 10 | 2 << 7 | 0x04, kX1, {0xbfff, kOne}, 0x2000, 52, 13,
         {0x41300000, 0, 0, 0, 0x05050000, 0, 0x04000000, 0, 0, 0, 0xbfff0000, 0x80000000, 0}},
        {"FADD of an extended denormalized number: BUSY with E1", 1 << 10 | 2 << 7 | 0x22, kX1, {0x8000, 9}, 0, 55, 25,
         {0x41600000, 0, 0, 0, 0, 0, 0, 0, 0, 0, kAddress, 0, 0, 0, 0, 0x80000000, 0x05220000, 0, 0x04000000,
          0x3fff0000, 0x80000000, 0, 0x80000000, 0, 9}},
        {"FMUL, UNFL: BUSY with E3, WBTE15, guard, round and sticky", 1 << 10 | 2 << 7 | 0x23, {0x8001, ~(uint64_t)0},
         {0x0001, 0x8000000000000005ULL}, 0, 51, 25,
         // ($8000000000000005 * (2^64 - 1)) = $8000000000000004 7FFFFFFFFFFFFFFB; the exponent is 1 + 1 - $3fff + 1
         {0x41600000, 0, 0, 0, 0, 0, 0xc0040000, 0x80000000, 4, 0, kAddress, 0, 0, 0x01130000, 0, 0x01800000, 0,
          0x00100000, 0x02000000, 0x80010000, 0xffffffff, 0xffffffff, 0x00010000, 0x80000000, 5}},
        {"FMOVE.S to memory, OVFL: UNIMP with E1 and T", 0x6400 | 1 << 7, kX1, {0xc7ff, 0xffffffffffffffffULL}, 0, 53,
         13,
         {0x41300000, 0, 0, 0, 0x64800000, 0, 0x04100000, 0xc8000000, 0x80000000, 0, 0xc7ff0000, 0xffffffff,
          0xffffffff}},
        {"FMOVE.P to memory: BUSY with E1 and T", 0x6c00 | 1 << 7 | 0x11, kX1, k3, 0, 55, 25,
         {0x41600000, 0, 0, 0, 0, 0, 0, 0, 0, 0, kAddress, 0, 0, 0, 0, 0, 0x6c910000, 0, 0x04100000, 0, 0, 0,
          0x40000000, 0xc0000000, 0}},
    };
    for (const FrameCase& t : kCases) {
        cases++;
        const int before = failures;
        Fpu040 fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, 0, 0);
        run(fpu, t.word);
        uint32_t w[Fpu040::kLongestFrame];
        fill(w);
        CHECK_EQ(fpu.saveFrame(w), t.length);
        for (int i = 0; i < t.length; i++) {
            if (w[i] != t.w[i]) {
                printf("  $%02x: %08x, want %08x\n", i * 4, (unsigned)w[i], (unsigned)t.w[i]);
                failures++;
            }
        }
        CHECK_EQ(fpu.pendingException(), t.vector); // writing the frame can still fail
        fpu.frameSaved();
        CHECK_EQ(fpu.saveFrame(w), 1);
        CHECK_EQ(w[0], 0x41000000);
        fpu.restoreFrame(t.w);
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(fpu.trapState().t, t.word >> 13 == 3);
        // The handler clears E1 and E3 to end the exception (UM 9-33, 9-36)
        uint32_t cleared[Fpu040::kLongestFrame];
        for (int i = 0; i < t.length; i++) cleared[i] = t.w[i];
        cleared[t.length - 7] &= ~(uint32_t)0x06000000;
        fpu.restoreFrame(cleared);
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(run(fpu, 0x9000), 0);
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
    // NULL with any size is the reset, IDLE only ends the exception
    for (uint32_t size = 0; size < 0x100; size += 0x33) {
        cases++;
        Fpu040 fpu;
        State s = model040::resetState();
        s.fp[3] = kX1;
        s.fpsr = 0x0f00ff00;
        load(fpu, s);
        const uint32_t none[3] = {0, 0, 0};
        compareStep(fpu, s, 3 << 10 | 4 << 7 | 0x02, none, kAddress);
        uint32_t w[Fpu040::kLongestFrame] = {0x4100ffff};
        fpu.restoreFrame(w);
        model040::restore(s, w);
        CHECK_EQ(difference(fpu, s) == nullptr, 1);
        CHECK_EQ(s.frameKind(), kFrameIdle);
        w[0] = size << 16 | 0xffff;
        fpu.restoreFrame(w);
        CHECK_EQ(difference(fpu, model040::resetState()) == nullptr, 1);
        CHECK_EQ(fpu.saveFrame(w), 1);
        CHECK_EQ(w[0], 0);
        // FRESTORE of IDLE after the reset: no longer NULL
        w[0] = 0x41000000;
        fpu.restoreFrame(w);
        CHECK_EQ(fpu.used(), 1);
    }
    // The vector after FRESTORE: E1 or E3, each exception, enabled or not, and the kind of the instruction
    Generator g(162);
    for (long i = 0; i < 400000 && failures < 40; i++) {
        cases++;
        Fpu040 fpu;
        State s = model040::resetState();
        const uint32_t exc = g.below(3) ? 1u << g.below(8) | (g.below(2) ? 1u << g.below(8) : 0) : g.below(256);
        const uint32_t enable = g.below(256);
        s.fpcr = enable << 8;
        s.fpsr = exc << 8;
        load(fpu, s);
        uint32_t w[Fpu040::kLongestFrame];
        randomFrame(g, w);
        const State before = s;
        fpu.restoreFrame(w);
        model040::restore(s, w);
        const char* wrong = difference(fpu, s);
        if (wrong) {
            printf("  frame %08x\n", (unsigned)w[0]);
            const uint32_t none[3] = {0, 0, 0};
            report(wrong, 0, none, before, fpu, s);
            continue;
        }
        // FSAVE gives the same fields, with 0 in the reserved ones
        uint32_t back[Fpu040::kLongestFrame];
        fill(back);
        const int length = model040::lengthOf(w[0] >> 16);
        CHECK_EQ(fpu.saveFrame(back), length);
        const uint32_t* mask = length == 25 ? model040::kBusyMask : model040::kUnimplementedMask;
        bool same = true;
        for (int k = 0; k < length; k++) same = same && back[k] == (w[k] & mask[k]);
        CHECK_EQ(same, 1);
        restoredCount[s.pending]++;
    }
    static const int kVectors[] = {0, 48, 49, 50, 51, 52, 53, 54, 55};
    for (int v : kVectors) CHECK_EQ(restoredCount[v] > 1000, 1);
}

unsigned long vectorCount[64];
unsigned long switchCount[4]; // by FrameKind
unsigned long opCount[128][2]; // without and with an exception

void testSequence() {
    Generator g(159);
    Fpu040 fpu;
    State s = model040::resetState();
    int wrong = 0;
    for (long i = 0; i < 1500000 && wrong < 20; i++) {
        const int stage = failures;
        const uint32_t kind = g.below(32);
        const uint32_t address = (uint32_t)g.random();
        const uint64_t r = g.random();
        const uint32_t system = g.below(64);
        if (system < 8) {
            switchCount[s.frameKind()]++;
            changeTask(fpu, s);
        } else if (system == 8) { // a frame from elsewhere
            uint32_t frame[Fpu040::kLongestFrame];
            randomFrame(g, frame);
            if (g.below(8) == 0) frame[0] &= 0x00ffffff; // NULL
            fpu.restoreFrame(frame);
            model040::restore(s, frame);
        }
        if (failures == stage && difference(fpu, s)) {
            printf("  step %ld, FSAVE and FRESTORE: %s\n", i, difference(fpu, s));
            failures++;
        }
        if (s.pending && g.below(4)) { // FSAVE of the handler. Otherwise the next command reports it again
            fpu.frameSaved();
            s.frameSaved();
        }
        if (kind == 0) { // new modes, and at times other condition codes
            const uint32_t enable = g.below(2) ? g.below(256) : 0;
            const uint32_t precision = g.below(3);
            uint32_t data[3] = {enable << 8 | precision << 6 | g.below(4) << 4, (uint32_t)r & 0x0ffffff8, 0};
            uint32_t copy[3] = {data[0], data[1], data[2]};
            const uint16_t word = r >> 63 ? 0x9800 : 0x9000;
            const int vector = run(fpu, word, data, address);
            CHECK_EQ(vector, s.pending);
            if (!s.pending) model040::moveControl(s, word, copy);
        } else if (kind == 1) { // a register
            const int n = (int)(r & 7);
            const Extended x = g.operand();
            set(fpu, n, x);
            s.fp[n] = x;
        } else if (kind < 4) { // a condition
            bool result = false, want = false;
            if (s.pending) {
                CHECK_EQ(fpu.condition((uint16_t)(r & 31), result), s.pending);
                CHECK_EQ(difference(fpu, s) == nullptr, 1);
                continue;
            }
            const int wanted = model040::conditional(s, (int)(r & 31), want);
            result = !want;
            const int vector = fpu.condition((uint16_t)(r & 31), result);
            CHECK_EQ(vector, wanted);
            if (!vector) CHECK_EQ(result, want);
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
        } else { // an operation, in most cases of the hardware
            const int count = (int)(sizeof model040::kOpmodes / sizeof model040::kOpmodes[0]);
            model040::Opmode o = model040::kOpmodes[g.below((uint32_t)count)];
            while (o.where != model040::kInHardware && g.below(16)) {
                o = model040::kOpmodes[g.below((uint32_t)count)];
            }
            const int n = (int)(r & 7);
            if (g.below(2)) {
                s.fp[n] = g.operand();
                set(fpu, n, s.fp[n]);
            }
            const Extended src = g.below(4) ? g.partner(o.op, s.fp[n]) : g.operand();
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
            const char* difference_ = difference(fpu, s);
            if (difference_) {
                printf("  step %ld, kind %u: %s\n", i, (unsigned)kind, difference_);
                failures++;
            }
        }
        if (failures != stage) { // start again
            wrong++;
            fpu.reset();
            s = model040::resetState();
        }
    }
    if (wrong) return;
    static const int kVectors[] = {0, 48, 49, 50, 51, 52, 53, 54, 55};
    for (int v : kVectors) CHECK_EQ(vectorCount[v] > 200, 1);
    for (unsigned long n : switchCount) CHECK_EQ(n > 0, 1);
    for (const model040::Opmode& o : model040::kOpmodes) {
        if (o.where != model040::kInHardware) continue;
        if (opCount[o.code][0] < 1000 || opCount[o.code][1] < 1000) {
            printf("  %s: only %lu cases without and %lu with an exception\n", o.name, opCount[o.code][0],
                   opCount[o.code][1]);
            failures++;
        }
    }
}

} // namespace

int main() {
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {
        {"reset", testReset},           {"decode", testDecode},
        {"register traps", testRegisterTraps}, {"memory traps", testMemoryTraps},
        {"unimplemented", testUnimplemented},  {"store traps", testStoreTraps},
        {"sticky bits", testStickyBits}, {"for the core", testForCore}, {"pending", testPending},
        {"moves", testMoves},           {"conditions", testConditions},
        {"operand types", testOperandTypes}, {"store types", testStoreTypes},
        {"frames", testFrames},         {"sequence", testSequence},
    };
    int all = 0;
    for (const auto& t : kTests) {
        const unsigned long before = cases;
        failures = 0;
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
