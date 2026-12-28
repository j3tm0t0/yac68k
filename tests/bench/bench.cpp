// Measures the run speed of the core (run() through the Bus, run() with fast pages, and step() per instruction) and
// the cost of a bus error, and reports whether the destructor of a local
// object in a Bus callback runs when the callback calls busError() (it leaves the callback with longjmp).
// Not a pass/fail test: CI runs it on each compiler and prints the numbers (docs/platforms.md, Compilers).
//
//   yac68k_bench [seconds per measurement, default 1] [model]
//   yac68k_bench fixed bus|fast|step|slices|short [million cycles, default 300] [model]
// model: 68000 (the default), 68010, 68020 (instruction cache off), 68020c (cache on), 68030, 68040 or 68060, if the
// build has it. The 68030, 68040 and 68060 can have c (both caches on), m (address translation on, with pages of 4 KB)
// or cm after it, and the 68060 then s: store buffer, branch cache and superscalar dispatch on, as
// operating systems set it
// The pages of the 68040 and 68060 are write-through, as all of the memory is without translation, so that c and cm do
// the same work.
// The 68030 and 68060 have 2 MB for decoded instructions, unless NO_BLOCKS is in the environment.
// All models run the same program. For the 68030, 68040 and 68060 the first form also prints instructions/s, as the
// cycles per instruction differ with the caches and between versions. The bus error measurement is for the
// 68000 and 68010, and for the 68020 and 68030 without cache and translation.
// The second form runs the mixed loop for a fixed number of emulated cycles (run() through the Bus, run() with fast
// pages, or step() with fast pages) and prints nothing else, for comparing
// builds with a fixed amount of work (for example with the instructions retired that `/usr/bin/time -l` or
// `perf stat` report), which a shared or noisy machine does not disturb as much as the time. short: a loop of long
// words in fast pages with run(256), as embedders that run devices between short run() calls do. slices: the mixed
// loop in fast pages with run(2560), 25.6 us at 100 MHz.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

const uint32_t RAM_SIZE = 0x40000;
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

// The loop of "fixed short": copies the running sum of 256 long words, repeated forever
const uint16_t kLongs[] = {
    0x41f9, 0x0000, 0x2000, // $1000 start: lea     $2000,a0
    0x43f9, 0x0000, 0x3000, // $1006        lea     $3000,a1
    0x303c, 0x00ff,         // $100c        move.w  #255,d0
    0x2218,                 // $1010 loop:  move.l  (a0)+,d1
    0xd481,                 // $1012        add.l   d1,d2
    0x22c2,                 // $1014        move.l  d2,(a1)+
    0xe38b,                 // $1016        lsl.l   #1,d3
    0xb682,                 // $1018        cmp.l   d2,d3
    0x51c8, 0xfff4,         // $101a        dbra    d0,loop
    0x60e0,                 // $101e        bra.s   start
};

// A loop that reads FAULT_ADDR; the bus error handler drops the frame (14 bytes on the 68000, 58 on the 68010, 92 on
// the 68020 and 68030: $B) and jumps back
const uint16_t kFault[] = {
    0x3039, 0x00f0, 0x0000, // $1000 loop: move.w  $f00000,d0
    0x60f8,                 // $1006       bra.s   loop
};
uint16_t kFaultHandler[] = {
    0x4fef, 0x000e,         // $1100       lea     14(sp),sp (or 58 or 92)
    0x4ef9, 0x0000, 0x1000, // $1104       jmp     $1000
};

#include "game.inc"

bool gCache = false, gMmu = false, gCopyback = false;

const uint32_t ROOT = 0xe000, POINTERS = 0xe200, PAGES = 0xe400; // the 68040's and 68060's tables; the 68030's: ROOT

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
    if (!gMmu) return;
    // Physical = logical for the RAM
    if (board.cpu->model() == m68k::Model::M68030) { // one table, of all the logical address bits that count
        for (uint32_t i = 0; i < 32; i++) board.write32(ROOT + 4 * i, i << 12 | 0x19, 5); // M, U, a page
        return;
    }
    board.write32(ROOT, POINTERS | 0xa, 5);                                          // U, resident
    board.write32(POINTERS, PAGES | 0xa, 5);                                         // U, resident
    for (uint32_t i = 0; i < 64; i++) // write-through or copyback, M, U, resident
        board.write32(PAGES + 4 * i, i << 12 | (gCopyback ? 0x39 : 0x19), 5);
}

bool gAll = false; // the 68060's s: store buffer, branch cache and superscalar dispatch

// The model of the last argument, if it names one; sets cache, mmu and gAll for the letters after it
bool parseModel(const char* name, m68k::Model& model, bool& cache, bool& mmu) {
    cache = mmu = gAll = false;
    if (strcmp(name, "68000") == 0) {
        model = m68k::Model::M68000;
    } else if (strcmp(name, "68010") == 0) {
        model = m68k::Model::M68010;
    } else if (strcmp(name, "68020") == 0 || strcmp(name, "68020c") == 0) {
        model = m68k::Model::M68020;
        cache = name[5] == 'c';
    } else if (strncmp(name, "68030", 5) == 0 || strncmp(name, "68040", 5) == 0 || strncmp(name, "68060", 5) == 0) {
        const char* after = name + 5;
        if (*after == 'c') cache = true, after++;
        if (*after == 'm') mmu = true, after++;
        if (name[3] == '6' && cache && *after == 's') gAll = true, after++;
        if (*after) return false;
        model = name[3] == '3' ? m68k::Model::M68030 : name[3] == '4' ? m68k::Model::M68040 : m68k::Model::M68060;
    } else {
        return false;
    }
    return true;
}

// Switches cpu to the model; false if the build does not have it
bool selectModel(m68k::Cpu& cpu, m68k::Model model) {
    static m68k::M68040Unit unit;
    static m68k::M68040Fpu fpu;
    static m68k::M68060Unit unit060;
    static m68k::M68060Fpu fpu060;
    static char blockMemory[2 << 20];
    if (!getenv("NO_BLOCKS")) {
        unit060.setBlockMemory(blockMemory, sizeof blockMemory);
        cpu.setBlockMemory(model == m68k::Model::M68030 ? blockMemory : nullptr, sizeof blockMemory);
    }
    if (model == m68k::Model::M68040) (void)cpu.set68040(&unit, &fpu);
    if (model == m68k::Model::M68060) (void)cpu.set68060(&unit060, &fpu060);
    if (!cpu.setModel(model)) {
        fprintf(stderr, "this build does not have the model\n");
        return false;
    }
    return true;
}

// After reset(), which switches them off: the caches, and address translation
void startCacheAndMmu(m68k::Cpu& cpu) {
    const bool m68030 = cpu.model() == m68k::Model::M68030;
    if (gMmu && m68030) {
        m68k::MmuRegisters m;
        m.tc = 0x80cf5000;                               // E, pages of 4 KB, 15 bits ignored, one table of 32 entries
        m.crp = m.srp = (uint64_t)0x7fff0002 << 32 | ROOT; // no limit, short descriptors
        if (!cpu.setMmuRegisters(m)) fprintf(stderr, "setMmuRegisters() failed\n");
    } else if (gMmu && cpu.model() == m68k::Model::M68060) {
        m68k::Mmu060Registers m;
        m.tc = 0x8000; // E, pages of 4 KB
        m.urp = m.srp = ROOT;
        if (!cpu.setMmu060Registers(m)) fprintf(stderr, "setMmu060Registers() failed\n");
    } else if (gMmu) {
        m68k::Mmu040Registers m;
        m.tc = 0x8000; // E, pages of 4 KB
        m.urp = m.srp = ROOT;
        if (!cpu.setMmu040Registers(m)) fprintf(stderr, "setMmu040Registers() failed\n");
    }
    if (!gCache) return;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    // DE and IE (68040), EDC and EIC (68060); ED and EI; the 68020's E
    c.cacr = cpu.model() == m68k::Model::M68040 || cpu.model() == m68k::Model::M68060 ? 0x80008000 : m68030 ? 0x101 : 1;
    if (gAll) c.cacr |= 0x20800000; // ESB and EBC
    if (!cpu.setControlRegisters(c)) fprintf(stderr, "setControlRegisters() failed\n");
    if (gAll) {
        m68k::Control060Registers p;
        cpu.getControl060Registers(p);
        p.pcr |= 1; // ESS
        if (!cpu.setControl060Registers(p)) fprintf(stderr, "setControl060Registers() failed\n");
    }
}

// The program never halts: if it did, the numbers would mean nothing
bool halted(const m68k::Cpu& cpu) {
    if (cpu.halted()) fprintf(stderr, "the CPU has halted: the program does not run\n");
    return cpu.halted();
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
    startCacheAndMmu(cpu);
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
    startCacheAndMmu(cpu);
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
    startCacheAndMmu(cpu);
    m68k::Registers r;
    // run to the start of the second iteration, then measure one
    for (int seen = 0; seen < 2 && !cpu.halted();) {
        cpu.step();
        cpu.getRegisters(r);
        if (r.pc == loopPc) seen++;
    }
    uint64_t c0 = cpu.cycles();
    do {
        cpu.step();
        cpu.getRegisters(r);
    } while (r.pc != loopPc && !cpu.halted());
    return cpu.cycles() - c0;
}

// Cycles per instruction of the mixed loop
double cyclesPerInstruction(m68k::Cpu& cpu) {
    cpu.reset();
    startCacheAndMmu(cpu);
    const uint64_t c0 = cpu.cycles();
    for (int i = 0; i < 1000000; i++) cpu.step();
    return (double)(cpu.cycles() - c0) / 1e6;
}

int fixedWork(const char* mode, double mcycles, m68k::Model model) {
    const bool step = strcmp(mode, "step") == 0, shortRuns = strcmp(mode, "short") == 0;
    const bool slices = strcmp(mode, "slices") == 0;
    const bool through = strcmp(mode, "through") == 0, game = through || strcmp(mode, "game") == 0;
    gCopyback = game && !through;
    const bool fast = step || shortRuns || slices || game || strcmp(mode, "fast") == 0;
    if (!fast && strcmp(mode, "bus") != 0) {
        fprintf(stderr, "fixed: mode is bus, fast, step, slices, short, game or through\n");
        return 2;
    }
    if (!(mcycles > 0 && mcycles < 1e9)) {
        fprintf(stderr, "fixed: million cycles must be a positive number\n");
        return 2;
    }
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    if (model != m68k::Model::M68000 && !selectModel(cpu, model)) return 2;
    if (game)
        load(kGame, sizeof kGame / sizeof kGame[0]);
    else if (shortRuns)
        load(kLongs, sizeof kLongs / sizeof kLongs[0]);
    else
        load(kWork, sizeof kWork / sizeof kWork[0]);
    if (game) {
        put(0x1000, kGame, sizeof kGame / sizeof kGame[0]); // over the handler of the bus error
        put16(6, kGameStart);
        if (through) put16(2, (uint16_t)(board.read16(2, 6) - 2)); // the stack at 4n + 2, as with much software
    }
    if (shortRuns) // the long words that it adds up
        for (uint32_t i = 0; i < 1024; i++) board.ram[0x2000 + i] = (uint8_t)(i * 7);
    if (fast) {
        for (uint32_t i = 0; i < RAM_SIZE >> 16; i++)
            for (int super = 0; super < 2; super++)
                cpu.setFastPage(super != 0, i, board.ram + (i << 16), board.ram + (i << 16));
    }
    cpu.reset();
    startCacheAndMmu(cpu);
    const uint64_t total = (uint64_t)(mcycles * 1e6);
    if (step) {
        while (cpu.cycles() < total && !cpu.halted()) cpu.step();
    } else {
        while (cpu.cycles() < total && !cpu.halted()) cpu.run(shortRuns ? 256 : slices || game ? 2560 : 100000);
    }
    return halted(cpu) ? 1 : 0;
}

} // namespace

int main(int argc, char** argv) {
    m68k::Model model = m68k::Model::M68000;
    if (argc > 1 && parseModel(argv[argc - 1], model, gCache, gMmu)) argc--;
    for (int i = 1; i < argc; i++) {
        // An argument after the numbers, or a model name that this program does not know: 680d0 and perhaps letters,
        // d a digit (680 or 680123 is a number)
        const char* v = argv[i];
        const size_t n = strlen(v);
        const bool modelName = (n == 5 || (n > 5 && v[5] >= 'a' && v[5] <= 'z')) && strncmp(v, "680", 3) == 0 &&
                               v[3] >= '0' && v[3] <= '9' && v[4] == '0';
        if (modelName || i > (strcmp(argv[1], "fixed") == 0 ? 3 : 1)) {
            fprintf(stderr, "unknown model %s: 68000, 68010, 68020, 68020c, 68030, 68040 or 68060 (c, m or cm after "
                            "it; 68060: also cs or cms)\n",
                    argv[i]);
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
    const bool longFrame = model == m68k::Model::M68020 || model == m68k::Model::M68030; // $B
    if (model == m68k::Model::M68010) kFaultHandler[1] = 58;
    if (longFrame) kFaultHandler[1] = 92;

    load(kWork, sizeof kWork / sizeof kWork[0]);
    Rate work = measure(cpu, seconds, 1);
    printf("mixed loop:              %8.1f M emulated cycles/s (%.0fx an 8 MHz 68000)\n", work.cyclesPerSec / 1e6,
           work.cyclesPerSec / 8e6);
    if (halted(cpu)) return 1;
    double stepped = measureStep(cpu, seconds);
    printf("mixed loop, step():      %8.1f M emulated cycles/s\n", stepped / 1e6);
    cpu.setFastPage(false, 0, board.ram, board.ram);
    cpu.setFastPage(true, 0, board.ram, board.ram);
    Rate fast = measure(cpu, seconds, 1);
    double fastStepped = measureStep(cpu, seconds);
    cpu.clearFastPages();
    printf("mixed loop, fast pages:  %8.1f M emulated cycles/s, %.1f M with step()\n", fast.cyclesPerSec / 1e6,
           fastStepped / 1e6);

    if (halted(cpu)) return 1;
    if (model == m68k::Model::M68030 || model == m68k::Model::M68040 || model == m68k::Model::M68060) {
        cpu.setFastPage(false, 0, board.ram, board.ram);
        cpu.setFastPage(true, 0, board.ram, board.ram);
        const double c = cyclesPerInstruction(cpu) * 1e6;
        printf("the same in M instructions/s: %.1f, step() %.1f, fast pages %.1f, with step() %.1f\n",
               work.cyclesPerSec / c, stepped / c, fast.cyclesPerSec / c, fastStepped / c);
        cpu.clearFastPages();
        if (!longFrame) return 0;
    }
    if (longFrame && (gCache || gMmu)) return 0; // no bus error measurement (see the top)
    load(kFault, sizeof kFault / sizeof kFault[0]);
    board.faults = false;
    uint64_t okLoop = loopCycles(cpu, 0x1000);
    Rate ok = measure(cpu, seconds, okLoop);
    board.faults = true;
    uint64_t faultLoop = loopCycles(cpu, 0x1000);
    Rate fault = measure(cpu, seconds, faultLoop);
    if (halted(cpu)) return 1;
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
