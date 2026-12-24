// An MC68020 with an MC68881: the Bus gives the FPU its place in CPU space, and the program uses FPU instructions.
//
// The program computes the length of the hypotenuse, sqrt(a * a + b * b), with a and b in double precision. It runs
// three times: with the FPU, with the FPU's execution times, and without an FPU, when the first FPU instruction is a
// line F exception, as on a board with an empty socket. A handler for vector 11 could then do the work in software.
//
// The CPU is in the build only with YAC68K_WITH_68020 (README, "MC68020"); link the library of the MC68881 too (README,
// "MC68881").
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    m68k::Mc68881 fpu; // Mc68881 fpu{m68k::FpuModel::MC68882} would be an MC68882
    bool present = true;
    m68k::Cpu cpu{this};

    // RAM is mirrored over the whole address space
    uint8_t read8(uint32_t addr, int) override { return ram[addr & 0xffff]; }
    uint16_t read16(uint32_t addr, int fc) override { return (uint16_t)(read8(addr, fc) << 8 | read8(addr + 1, fc)); }
    void write8(uint32_t addr, uint8_t value, int) override { ram[addr & 0xffff] = value; }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        write8(addr, (uint8_t)(value >> 8), fc);
        write8(addr + 1, (uint8_t)value, fc);
    }

    // The 68020 talks to a coprocessor in CPU space. The FPU answers the addresses of coprocessor 1 and returns false
    // for all others, which the CPU takes as "nobody is there"
    bool cpuSpaceRead(uint32_t addr, int size, uint32_t& value) override {
        passTime();
        return present && fpu.cpuSpaceRead(addr, size, value);
    }
    bool cpuSpaceWrite(uint32_t addr, int size, uint32_t value) override {
        passTime();
        return present && fpu.cpuSpaceWrite(addr, size, value);
    }

private:
    // Only needed with fpu.setTiming(true): the clocks since the last access. Here both chips have the same clock
    void passTime() {
        fpu.addCycles((uint32_t)(cpu.cycles() - last_));
        last_ = cpu.cycles();
    }
    uint64_t last_ = 0;
};

Board board;

const uint16_t kProgram[] = {
    0xf238, 0x5400, 0x2000, // $1000  fmove.d $2000.w,fp0
    0xf200, 0x0023,         // $1006  fmul.x  fp0,fp0
    0xf238, 0x5480, 0x2008, // $100a  fmove.d $2008.w,fp1
    0xf200, 0x04a3,         // $1010  fmul.x  fp1,fp1
    0xf200, 0x0422,         // $1014  fadd.x  fp1,fp0
    0xf200, 0x0004,         // $1018  fsqrt.x fp0,fp0
    0xf238, 0x7400, 0x2010, // $101c  fmove.d fp0,$2010.w
    0x4e72, 0x2700,         // $1022  stop    #$2700
};
const uint16_t kNoFpu[] = {
    0x7001,         // $1100  moveq #1,d0      the handler of vector 11 (line F)
    0x4e72, 0x2700, // $1102  stop  #$2700
};

void put16(uint32_t addr, uint16_t v) { board.write16(addr, v, 5); }

// An IEEE double is 8 bytes in memory, high byte first
void putDouble(uint32_t addr, double v) {
    uint64_t bits;
    memcpy(&bits, &v, sizeof bits);
    for (int i = 0; i < 8; i++) board.ram[addr + (uint32_t)i] = (uint8_t)(bits >> (56 - 8 * i));
}
double getDouble(uint32_t addr) {
    uint64_t bits = 0;
    for (int i = 0; i < 8; i++) bits = bits << 8 | board.ram[addr + (uint32_t)i];
    double v;
    memcpy(&v, &bits, sizeof v);
    return v;
}

void load() {
    memset(board.ram, 0, sizeof board.ram);
    put16(2, 0x8000);      // reset vectors: the initial ISP
    put16(6, 0x1000);      // and the initial PC
    put16(4 * 11 + 2, 0x1100);
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) put16(0x1000 + (uint32_t)i * 2, kProgram[i]);
    for (size_t i = 0; i < sizeof kNoFpu / sizeof kNoFpu[0]; i++) put16(0x1100 + (uint32_t)i * 2, kNoFpu[i]);
    putDouble(0x2000, 5);
    putDouble(0x2008, 12);
}

// Runs the program from reset, and returns D0: 1 if there was no FPU
uint32_t run(const char* title) {
    load();
    board.cpu.reset();
    board.fpu.reset(); // with the machine: the RESET instruction does not reach the FPU
    const uint64_t start = board.cpu.cycles();
    while (!board.cpu.stopped() && !board.cpu.halted() && board.cpu.cycles() - start < 100000) board.cpu.step();
    m68k::Registers r;
    board.cpu.getRegisters(r);
    printf("%s: %g, %llu clocks%s\n", title, getDouble(0x2010), (unsigned long long)(board.cpu.cycles() - start),
           r.d[0] & 1 ? ", line F exception" : "");
    return r.d[0] & 1;
}

} // namespace

int main() {
    if (!board.cpu.setModel(m68k::Model::M68020)) {
        printf("this build has no 68020 (define YAC68K_WITH_68020)\n");
        return 0;
    }
    m68k::Registers r;
    board.cpu.getRegisters(r);
    r.d[0] = 0; // reset() leaves it as it is
    board.cpu.setRegisters(r);

    bool ok = run("MC68881") == 0 && getDouble(0x2010) == 13;
    board.fpu.setTiming(true);
    ok = run("MC68881 with execution times") == 0 && getDouble(0x2010) == 13 && ok;
    board.present = false;
    ok = run("no FPU") == 1 && getDouble(0x2010) == 0 && ok;
    printf(ok ? "as expected\n" : "WRONG\n");
    return ok ? 0 : 1;
}
