// Measures the run speed of the core (run() through the Bus, run() with fast pages, and step() per instruction) and
// the cost of a bus error, and reports whether the destructor of a local
// object in a Bus callback runs when the callback calls busError() (it leaves the callback with longjmp).
// Not a pass/fail test: CI runs it on each compiler and prints the numbers (docs/platforms.md, Compilers).
//
//   yac68k_bench [seconds per measurement, default 1] [model]
//   yac68k_bench fixed bus|fast|step [million cycles, default 300] [model]
// model: 68000 (the default), 68010, 68020 or 68030 (caches off), 68020c or 68030c (caches on), if the build has it.
// All run the same program, the 68030 with its MMU off (yac68k_mmu_bench measures it on); the bus error measurement is
// for the 68000 and 68010 only (the frames $A and $B of the 68020 and 68030 are not written yet). The clocks of the
// 68030 are the 68020's for now.
// The second form runs the mixed loop for a fixed number of emulated cycles (run() through the Bus, run() with fast
// pages, or step() with fast pages) and prints nothing else, for comparing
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
    // 68020 and 68030 only: one call per 32-bit bus cycle (the default would make two 16-bit calls)
    uint32_t read32(uint32_t addr, int) override {
        addr &= RAM_SIZE - 1;
        return (uint32_t)ram[addr] << 24 | (uint32_t)ram[addr + 1] << 16 | (uint32_t)ram[addr + 2] << 8 | ram[addr + 3];
    }
    void write32(uint32_t addr, uint32_t value, int) override {
        addr &= RAM_SIZE - 1;
        ram[addr] = (uint8_t)(value >> 24);
        ram[addr + 1] = (uint8_t)(value >> 16);
        ram[addr + 2] = (uint8_t)(value >> 8);
        ram[addr + 3] = (uint8_t)value;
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

// A loop that reads FAULT_ADDR; the bus error handler drops the frame (14 bytes on the 68000, 58 on the 68010) and
// jumps back
const uint16_t kFault[] = {
    0x3039, 0x00f0, 0x0000, // $1000 loop: move.w  $f00000,d0
    0x60f8,                 // $1006       bra.s   loop
};
uint16_t kFaultHandler[] = {
    0x4fef, 0x000e,         // $1100       lea     14(sp),sp (58 on the 68010)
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

// The model of the last argument, if it names one; sets cache for 68020c and 68030c
bool parseModel(const char* name, m68k::Model& model, bool& cache) {
    cache = false;
    if (strcmp(name, "68000") == 0) {
        model = m68k::Model::M68000;
    } else if (strcmp(name, "68010") == 0) {
        model = m68k::Model::M68010;
    } else if (strcmp(name, "68020") == 0 || strcmp(name, "68020c") == 0) {
        model = m68k::Model::M68020;
        cache = name[5] == 'c';
    } else if (strcmp(name, "68030") == 0 || strcmp(name, "68030c") == 0) {
        model = m68k::Model::M68030;
        cache = name[5] == 'c';
    } else {
        return false;
    }
    return true;
}

// Switches cpu to the model; false if the build does not have it
bool selectModel(m68k::Cpu& cpu, m68k::Model model) {
    if (!cpu.setModel(model)) {
        fprintf(stderr, "this build does not have the model\n");
        return false;
    }
    return true;
}

// After reset(): CACR (reset clears it): the instruction cache, and the data cache of the 68030
void startCache(m68k::Cpu& cpu, bool cache) {
    if (!cache) return;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = cpu.model() == m68k::Model::M68030 ? 0x101 : 1; // EI and ED, or E
    if (!cpu.setControlRegisters(c)) fprintf(stderr, "setControlRegisters() failed\n");
}

bool gCache = false;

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
    startCache(cpu, gCache);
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
    startCache(cpu, gCache);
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
    startCache(cpu, gCache);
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

int fixedWork(const char* mode, double mcycles, m68k::Model model) {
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
    if (model != m68k::Model::M68000 && !selectModel(cpu, model)) return 2;
    load(kWork, sizeof kWork / sizeof kWork[0]);
    if (fast) {
        cpu.setFastPage(false, 0, board.ram, board.ram);
        cpu.setFastPage(true, 0, board.ram, board.ram);
    }
    cpu.reset();
    startCache(cpu, gCache);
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
    m68k::Model model = m68k::Model::M68000;
    if (argc > 1 && parseModel(argv[argc - 1], model, gCache)) argc--;
    for (int i = 1; i < argc; i++) {
        // An argument after the numbers, or a model name that this program does not know: 680d0 or 680d0c, d a digit
        // (680 or 680123 is a number)
        const char* v = argv[i];
        const size_t n = strlen(v);
        const bool modelName = (n == 5 || (n == 6 && v[5] == 'c')) && strncmp(v, "680", 3) == 0 && v[3] >= '0' &&
                               v[3] <= '9' && v[4] == '0';
        if (modelName || i > (strcmp(argv[1], "fixed") == 0 ? 3 : 1)) {
            fprintf(stderr, "unknown model %s: 68000, 68010, 68020, 68020c, 68030 or 68030c\n", argv[i]);
            return 2;
        }
    }
    if (argc > 1 && strcmp(argv[1], "fixed") == 0)
        return fixedWork(argc > 2 ? argv[2] : "bus", argc > 3 ? atof(argv[3]) : 300, model);
    double seconds = argc > 1 ? atof(argv[1]) : 1.0;
    if (seconds <= 0) seconds = 1.0;
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    if (model != m68k::Model::M68000 && !selectModel(cpu, model)) return 2;
    if (model == m68k::Model::M68010) kFaultHandler[1] = 58;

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

    // No bus error measurement yet (see the top)
    if (model == m68k::Model::M68020 || model == m68k::Model::M68030) return 0;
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
