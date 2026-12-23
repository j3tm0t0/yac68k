// Measures the speed of the MC68881 on the host: single instructions in the FPU (Fpu::execute()), and whole dialogs of
// the peripheral (Mc68881). Not a pass/fail test: CI runs it on each compiler and prints the numbers (docs/fpu.md).
//
//   yac68k_fpu_bench [seconds per measurement, default 0.2]
#include <stdio.h>
#include <stdlib.h>

#include <chrono>

#include "yac68k/mc68881.h"

namespace {

using m68k::FpuModel;
using m68k::Mc68881;
using m68k::fpu::Fpu;

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Nanoseconds per call of f(i): the shortest of 10 measurements, because other programs only make it longer
template <typename F> double measure(double seconds, F f) {
    double best = 0;
    for (int slice = 0; slice < 10; slice++) {
        uint32_t i = 0;
        double calls = 0;
        const double start = now();
        double t;
        do {
            for (int j = 0; j < 1024; j++) f(i++);
            calls += 1024;
            t = now();
        } while (t < start + seconds / 10);
        const double each = (t - start) * 1e9 / calls;
        if (!slice || each < best) best = each;
    }
    return best;
}

const int kOperands = 256;
uint32_t operands[kOperands][3]; // extended precision, 1/8 to 8, with either sign
uint32_t positive[kOperands][3], fractions[kOperands][3];

void makeOperands() {
    uint64_t r = 1;
    for (int i = 0; i < kOperands; i++) {
        r = r * 6364136223846793005ULL + 1442695040888963407ULL;
        const uint32_t exponent = 0x3ffc + (uint32_t)(r >> 40) % 6;
        positive[i][0] = exponent << 16;
        positive[i][1] = 0x80000000 | (uint32_t)(r >> 32);
        positive[i][2] = (uint32_t)(r >> 16);
        for (int j = 1; j < 3; j++) operands[i][j] = fractions[i][j] = positive[i][j];
        operands[i][0] = positive[i][0] | (uint32_t)(r >> 63) << 31;
        fractions[i][0] = 0x3ffeu << 16; // 1/2 to 1, for FASIN and FATANH
    }
}

enum Range { kAny, kPositive, kFraction };
const struct {
    const char* name;
    uint16_t word; // FP1 is the source, FP0 the destination
    Range range;
} kInstructions[] = {
    {"FMOVE", 0x0400, kAny},      {"FADD", 0x0422, kAny},      {"FMUL", 0x0423, kAny},
    {"FDIV", 0x0420, kAny},       {"FSQRT", 0x0404, kPositive}, {"FREM", 0x0425, kAny},
    {"FINT", 0x0401, kAny},       {"FETOX", 0x0410, kAny},     {"FSINH", 0x0402, kAny},
    {"FLOGN", 0x0414, kPositive}, {"FATANH", 0x040d, kFraction}, {"FATAN", 0x040a, kAny},
    {"FASIN", 0x040c, kFraction}, {"FSIN", 0x040e, kAny},      {"FTAN", 0x040f, kAny},
};

const uint32_t* operand(Range range, uint32_t i) {
    i %= kOperands;
    return range == kAny ? operands[i] : range == kPositive ? positive[i] : fractions[i];
}

void benchInstructions(double seconds) {
    printf("%-22s %10s\n", "instruction, FP1,FP0", "ns");
    Fpu fpu;
    const double load = measure(seconds, [&fpu](uint32_t i) {
        fpu.writeRegister(1, operand(kAny, i));
        fpu.writeRegister(0, operand(kAny, i + 7));
    });
    for (const auto& t : kInstructions) {
        const double time = measure(seconds, [&fpu, &t](uint32_t i) {
            fpu.writeRegister(1, operand(t.range, i));
            fpu.writeRegister(0, operand(t.range, i + 7));
            uint32_t data[3] = {0, 0, 0};
            fpu.execute(fpu.decode(t.word), 0, 0, data);
        });
        printf("%-22s %10.1f\n", t.name, time > load ? time - load : 0);
    }
    // Packed decimal: 17 digits
    uint32_t packed[3] = {0, 0, 0};
    fpu.writeRegister(1, operands[0]);
    fpu.execute(fpu.decode(0x6c91), 0, 0, packed);
    printf("%-22s %10.1f\n", "FMOVE.P <ea>,FP0", measure(seconds, [&fpu, &packed](uint32_t) {
        uint32_t data[3] = {packed[0], packed[1], packed[2]};
        fpu.execute(fpu.decode(0x4c00), 0, 0, data);
    }));
    printf("%-22s %10.1f\n", "FMOVE.P FP1,<ea>{#17}", measure(seconds, [&fpu](uint32_t i) {
        fpu.writeRegister(1, operand(kAny, i));
        uint32_t data[3] = {0, 0, 0};
        fpu.execute(fpu.decode(0x6c91), 0, 0, data);
    }));
}

void writeLong(Mc68881& d, uint32_t v) {
    d.write16(0x10, (uint16_t)(v >> 16));
    d.write16(0x12, (uint16_t)v);
}

// Reads the response until the MC68881 does not ask to come again. With execution times, 8 clocks pass before each read
void wait(Mc68881& d) {
    do {
        d.addCycles(8);
    } while (d.read16(0x00) == 0x8900);
}

void load(Mc68881& d, const uint32_t x[3]) { // FMOVE.X <ea>,FP0
    d.write16(0x0a, 0x4800);
    wait(d);
    for (int j = 0; j < 3; j++) writeLong(d, x[j]);
    wait(d);
}

// All accesses that a program makes for the instruction, without the CPU that makes them
void benchPeripheral(double seconds, bool timing) {
    Mc68881 d;
    d.setTiming(timing);
    printf("%-22s %10s\n", timing ? "dialog, setTiming(true)" : "dialog", "ns");
    printf("%-22s %10.1f\n", "FMOVE.X <ea>,FP0", measure(seconds, [&d](uint32_t i) {
        load(d, operands[i % kOperands]);
    }));
    load(d, positive[0]);
    printf("%-22s %10.1f\n", "FSQRT.X FP0,FP1", measure(seconds, [&d](uint32_t) {
        d.write16(0x0a, 0x0084);
        wait(d);
    }));
    uint32_t sum = 0;
    printf("%-22s %10.1f\n", "FMOVE.X FP0,<ea>", measure(seconds, [&d, &sum](uint32_t) {
        d.write16(0x0a, 0x6800);
        wait(d);
        for (int j = 0; j < 6; j++) sum += d.read16(j & 1 ? 0x12 : 0x10);
        wait(d);
    }));
    if (!sum) printf("unexpected: FP0 is zero\n");
}

} // namespace

int main(int argc, char** argv) {
    double seconds = argc > 1 ? atof(argv[1]) : 0.2;
    if (!(seconds > 0)) seconds = 0.2;
    makeOperands();
    benchInstructions(seconds);
    benchPeripheral(seconds, false);
    benchPeripheral(seconds, true);
    return 0;
}
