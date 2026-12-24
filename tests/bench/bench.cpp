// Measures the run speed of the core (run() through the Bus, run() with fast pages, and step() per instruction) and
// the cost of a bus error, and reports whether the destructor of a local
// object in a Bus callback runs when the callback calls busError() (it leaves the callback with longjmp).
// Not a pass/fail test: CI runs it on each compiler and prints the numbers (docs/platforms.md, Compilers).
//
//   yac68k_bench [seconds per measurement, default 1]
//   yac68k_bench fixed bus|fast|step [million cycles, default 300] [68000|68010|68020, default 68000]
// The second form runs the mixed loop for a fixed number of emulated cycles (run() through the Bus, run() with fast
// pages, or step() with fast pages) on the given model, and prints nothing else, for comparing
// builds with a fixed amount of work (for example with the instructions retired that `/usr/bin/time -l` or
// `perf stat` report), which a shared or noisy machine does not disturb as much as the time.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>

#include "yac68k/m68k.h"

namespace {

const uint32_t RAM_SIZE = 0x10000;
const uint32_t FAULT_ADDR = 0xf00000; // reads here give a bus error when faults are enabled

int destructorCalls = 0;
struct Guard {
    ~Guard() { destructorCalls++; }
};

class Board : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t ram[RAM_SIZE];
    bool faults = true;
    bool guard = false; // put a local object with a destructor in the faulting callback

    uint8_t read8(uint32_t addr, int) override { return ram[addr & (RAM_SIZE - 1)]; }
    uint16_t read16(uint32_t addr, int fc) override {
        if (addr == FAULT_ADDR) {
            if (guard) {
                Guard g;
                if (faults) cpu->busError(addr, false, fc);
                return 0;
            }
            if (faults) cpu->busError(addr, false, fc);
            return 0;
        }
        addr &= RAM_SIZE - 1;
        return (uint16_t)((ram[addr] << 8) | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override { ram[addr & (RAM_SIZE - 1)] = value; }
    void write16(uint32_t addr, uint16_t value, int) override {
        addr &= RAM_SIZE - 1;
        ram[addr] = (uint8_t)(value >> 8);
        ram[addr + 1] = (uint8_t)value;
    }
};

Board board;

void put16(uint32_t addr, uint16_t v) {
    board.ram[addr] = (uint8_t)(v >> 8);
    board.ram[addr + 1] = (uint8_t)v;
}
void put(uint32_t addr, const uint16_t* w, size_t n) {
    for (size_t i = 0; i < n; i++) put16(addr + (uint32_t)i * 2, w[i]);
}

// A mixed loop (fill and checksum 4 KB, as in examples/fastpages_savestate.cpp), repeated forever
const uint16_t kWork[] = {
    0x41f8, 0x2000, // $1000 start: lea     $2000.w,a0
    0x323c, 0x0fff, // $1004        move.w  #4095,d1
    0x7000,         // $1008        moveq   #0,d0
    0x10c0,         // $100a fill:  move.b  d0,(a0)+
    0x5e00,         // $100c        addq.b  #7,d0
    0x51c9, 0xfffa, // $100e        dbra    d1,fill
    0x41f8, 0x2000, // $1012        lea     $2000.w,a0
    0x323c, 0x0fff, // $1016        move.w  #4095,d1
    0x7400,         // $101a        moveq   #0,d2
    0x7600,         // $101c        moveq   #0,d3
    0x1618,         // $101e sum:   move.b  (a0)+,d3
    0xd483,         // $1020        add.l   d3,d2
    0xe39a,         // $1022        rol.l   #1,d2
    0x51c9, 0xfff8, // $1024        dbra    d1,sum
    0x60d6,         // $1028        bra.s   start
};

// A loop that reads FAULT_ADDR; the bus error handler drops the 14-byte frame and jumps back
const uint16_t kFault[] = {
    0x3039, 0x00f0, 0x0000, // $1000 loop: move.w  $f00000,d0
    0x60f8,                 // $1006       bra.s   loop
};
const uint16_t kFaultHandler[] = {
    0x4fef, 0x000e,         // $1100       lea     14(sp),sp
    0x4ef9, 0x0000, 0x1000, // $1104       jmp     $1000
};

void load(const uint16_t* prog, size_t n) {
    memset(board.ram, 0, sizeof board.ram);
    put16(0, 0x0000);
    put16(2, 0x8000); // SSP
    put16(4, 0x0000);
    put16(6, 0x1000); // PC
    put16(8, 0x0000);
    put16(10, 0x1100); // bus error vector
    put(0x1000, prog, n);
    put(0x1100, kFaultHandler, sizeof kFaultHandler / sizeof kFaultHandler[0]);
}

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Runs the loaded program for about `seconds` and returns emulated cycles per second and loop iterations per second
struct Rate {
    double cyclesPerSec;
    double loopsPerSec;
};
Rate measure(m68k::Cpu& cpu, double seconds, uint64_t cyclesPerLoop) {
    cpu.reset();
    double start = now(), end = start + seconds, t = start;
    uint64_t c0 = cpu.cycles();
    while (t < end) {
        cpu.run(1000000);
        t = now();
    }
    double cycles = (double)(cpu.cycles() - c0);
    Rate r = {cycles / (t - start), cycles / (double)cyclesPerLoop / (t - start)};
    return r;
}

// The same with one step() call per instruction, as embedders that interleave other work per instruction do
double measureStep(m68k::Cpu& cpu, double seconds) {
    cpu.reset();
    double start = now(), end = start + seconds, t = start;
    uint64_t c0 = cpu.cycles();
    while (t < end) {
        for (int i = 0; i < 100000; i++) cpu.step();
        t = now();
    }
    return (double)(cpu.cycles() - c0) / (t - start);
}

// Cycles of one iteration of the loop, measured with step()
uint64_t loopCycles(m68k::Cpu& cpu, uint32_t loopPc) {
    cpu.reset();
    m68k::Registers r;
    // run to the start of the second iteration, then measure one
    for (int seen = 0; seen < 2;) {
        cpu.step();
        cpu.getRegisters(r);
        if (r.pc == loopPc) seen++;
    }
    uint64_t c0 = cpu.cycles();
    do {
        cpu.step();
        cpu.getRegisters(r);
    } while (r.pc != loopPc);
    return cpu.cycles() - c0;
}

int fixedWork(const char* mode, double mcycles, const char* model) {
    bool step = strcmp(mode, "step") == 0, fast = step || strcmp(mode, "fast") == 0;
    if (!fast && strcmp(mode, "bus") != 0) {
        fprintf(stderr, "fixed: mode is bus, fast or step\n");
        return 2;
    }
    if (!(mcycles > 0 && mcycles < 1e9)) {
        fprintf(stderr, "fixed: million cycles must be a positive number\n");
        return 2;
    }
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    const m68k::Model m = strcmp(model, "68010") == 0   ? m68k::Model::M68010
                          : strcmp(model, "68020") == 0 ? m68k::Model::M68020
                                                        : m68k::Model::M68000;
    if ((m == m68k::Model::M68000 && strcmp(model, "68000") != 0) || !cpu.setModel(m)) {
        fprintf(stderr, "fixed: model is 68000, 68010 or 68020, and must be in the build\n");
        return 2;
    }
    load(kWork, sizeof kWork / sizeof kWork[0]);
    if (fast) {
        cpu.setFastPage(false, 0, board.ram, board.ram);
        cpu.setFastPage(true, 0, board.ram, board.ram);
    }
    cpu.reset();
    const uint64_t total = (uint64_t)(mcycles * 1e6);
    if (step) {
        while (cpu.cycles() < total) cpu.step();
    } else {
        while (cpu.cycles() < total) cpu.run(100000);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "fixed") == 0)
        return fixedWork(argc > 2 ? argv[2] : "bus", argc > 3 ? atof(argv[3]) : 300, argc > 4 ? argv[4] : "68000");
    double seconds = argc > 1 ? atof(argv[1]) : 1.0;
    if (seconds <= 0) seconds = 1.0;
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;

    load(kWork, sizeof kWork / sizeof kWork[0]);
    Rate work = measure(cpu, seconds, 1);
    printf("mixed loop:              %8.1f M emulated cycles/s (%.0fx an 8 MHz 68000)\n", work.cyclesPerSec / 1e6,
           work.cyclesPerSec / 8e6);
    double stepped = measureStep(cpu, seconds);
    printf("mixed loop, step():      %8.1f M emulated cycles/s\n", stepped / 1e6);
    cpu.setFastPage(false, 0, board.ram, board.ram);
    cpu.setFastPage(true, 0, board.ram, board.ram);
    Rate fast = measure(cpu, seconds, 1);
    double fastStepped = measureStep(cpu, seconds);
    cpu.clearFastPages();
    printf("mixed loop, fast pages:  %8.1f M emulated cycles/s, %.1f M with step()\n", fast.cyclesPerSec / 1e6,
           fastStepped / 1e6);

    load(kFault, sizeof kFault / sizeof kFault[0]);
    board.faults = false;
    uint64_t okLoop = loopCycles(cpu, 0x1000);
    Rate ok = measure(cpu, seconds, okLoop);
    board.faults = true;
    uint64_t faultLoop = loopCycles(cpu, 0x1000);
    Rate fault = measure(cpu, seconds, faultLoop);
    printf("read loop, no bus error: %8.2f M loops/s (%llu cycles per loop)\n", ok.loopsPerSec / 1e6,
           (unsigned long long)okLoop);
    printf("read loop, bus error:    %8.2f M loops/s (%llu cycles per loop), %.0f ns per bus error\n",
           fault.loopsPerSec / 1e6, (unsigned long long)faultLoop, 1e9 / fault.loopsPerSec - 1e9 / ok.loopsPerSec);

    // One bus error with a local object with a destructor in the callback
    board.guard = true;
    cpu.reset();
    destructorCalls = 0;
    for (int i = 0; i < 2; i++) cpu.step(); // MOVE.W (bus error), then the first handler instruction
    m68k::Registers r;
    cpu.getRegisters(r);
    board.guard = false;
    printf("destructor of a local object in the callback, on busError(): %s\n",
           destructorCalls ? "called" : "not called");
    bool handled = r.pc >= 0x1100 && r.pc < 0x1110;
    if (!handled) printf("unexpected: pc=$%06x after the bus error\n", (unsigned)r.pc);
    return handled ? 0 : 1;
}
