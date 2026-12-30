// Bare-metal test: runs a small 68000 program with the core on an ARM Cortex-M3 without a libc and checks the
// result. The program sums 1..10, divides with DIVS (64-bit division in the core, from libgcc), prints "Hi" through
// a port, takes a bus error (longjmp out of a Bus callback) and an address error, and stops. It runs once with step()
// and once with run(), each with a new Cpu. A build with the 68030 runs it on that model too, with its state saved and
// loaded after each step. Then the FPU arithmetic is checked with a checksum. Output goes through semihosting.
#include <stdint.h>

#ifndef WITHOUT_FPU
#include "../fpu_arith_cases.h"
#include "../fpu_sequence.h"
#include "../mc68881_sequence.h"
#endif
#include "semihost.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#endif
#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    m68k::Cpu* cpu = nullptr;

    // $000000-$00FFFF: RAM (mirrored up to $EFFFFF). Byte writes to $FF0000: output port. Everything else from
    // $F00000 up: bus error.
    uint8_t read8(uint32_t addr, int fc) override {
        check(addr, false, fc);
        return ram[addr & 0xffff];
    }
    uint16_t read16(uint32_t addr, int fc) override {
        check(addr, false, fc);
        addr &= 0xffff;
        return (uint16_t)((ram[addr] << 8) | ram[(addr + 1) & 0xffff]);
    }
    void write8(uint32_t addr, uint8_t value, int fc) override {
        if (addr == 0xff0000) {
            semihostPutc((char)value);
            return;
        }
        check(addr, true, fc);
        ram[addr & 0xffff] = value;
    }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        write8(addr, (uint8_t)(value >> 8), fc);
        write8(addr + 1, (uint8_t)value, fc);
    }

private:
    void check(uint32_t addr, bool write, int fc) {
        if (addr >= 0xf00000) cpu->busError(addr, write, fc);
    }
};

Board board;

struct Block {
    uint32_t addr;
    const uint16_t* words;
    unsigned count;
};

const uint16_t kVectors[] = {
    0x0000, 0x8000, // initial SSP = $8000
    0x0000, 0x1000, // initial PC = $1000
    0x0000, 0x3000, // bus error -> $3000
    0x0000, 0x3100, // address error -> $3100
};

const uint16_t kMain[] = {
    0x7000,                         // $1000  moveq   #0,d0
    0x7201,                         // $1002  moveq   #1,d1
    0xd081,                         // $1004  loop: add.l d1,d0
    0x5281,                         // $1006  addq.l  #1,d1
    0x0c81, 0x0000, 0x000b,         // $1008  cmpi.l  #11,d1
    0x66f4,                         // $100e  bne.s   loop
    0x23c0, 0x0000, 0x2000,         // $1010  move.l  d0,$2000
    0x81fc, 0xfff9,                 // $1016  divs.w  #-7,d0       (55 / -7 = -7 remainder 6)
    0x23c0, 0x0000, 0x2004,         // $101a  move.l  d0,$2004
    0x13fc, 0x0048, 0x00ff, 0x0000, // $1020  move.b  #'H',$ff0000
    0x13fc, 0x0069, 0x00ff, 0x0000, // $1028  move.b  #'i',$ff0000
    0x13fc, 0x000a, 0x00ff, 0x0000, // $1030  move.b  #'\n',$ff0000
    0x2439, 0x00f0, 0x0000,         // $1038  move.l  $f00000,d2   (bus error)
    0x4e72, 0x2700,                 // $103e  stop    #$2700       (not reached)
};

const uint16_t kBusErrorHandler[] = {
    0x7e01,                 // $3000  moveq   #1,d7
    0x3639, 0x0000, 0x1001, // $3002  move.w  $1001,d3     (address error)
    0x4e72, 0x2700,         // $3008  stop    #$2700       (not reached)
};

const uint16_t kAddressErrorHandler[] = {
    0x7c02,         // $3100  moveq   #2,d6
    0x4e72, 0x2700, // $3102  stop    #$2700
};

const Block kBlocks[] = {
    {0x0000, kVectors, sizeof kVectors / 2},
    {0x1000, kMain, sizeof kMain / 2},
    {0x3000, kBusErrorHandler, sizeof kBusErrorHandler / 2},
    {0x3100, kAddressErrorHandler, sizeof kAddressErrorHandler / 2},
};

void load() {
    for (unsigned i = 0; i < sizeof board.ram; i++) board.ram[i] = 0;
    for (const Block& b : kBlocks) {
        for (unsigned i = 0; i < b.count; i++) {
            board.ram[b.addr + i * 2] = (uint8_t)(b.words[i] >> 8);
            board.ram[b.addr + i * 2 + 1] = (uint8_t)b.words[i];
        }
    }
}

void putDec(uint64_t v) {
    char buf[24];
    int n = 0;
    do {
        buf[n++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (n) semihostPutc(buf[--n]);
}

uint32_t peek32(uint32_t addr) {
    return ((uint32_t)board.ram[addr] << 24) | ((uint32_t)board.ram[addr + 1] << 16) |
           ((uint32_t)board.ram[addr + 2] << 8) | board.ram[addr + 3];
}

bool check(m68k::Cpu& cpu, const char* name, uint64_t cycles) {
    m68k::Registers r;
    cpu.getRegisters(r);
    uint32_t sum = peek32(0x2000);
    uint32_t div = peek32(0x2004);
    bool ok = cpu.stopped() && !cpu.halted() && sum == 55 && div == 0x0006fff9 && r.d[7] == 1 && r.d[6] == 2 &&
              r.pc == 0x3102 && cpu.cycles() == cycles;
    semihostPuts(name);
    semihostPuts(": sum=");
    putDec(sum);
    semihostPuts(" div=");
    putDec(div);
    semihostPuts(" d7=");
    putDec(r.d[7]);
    semihostPuts(" d6=");
    putDec(r.d[6]);
    semihostPuts(" pc=");
    putDec(r.pc);
    semihostPuts(" cycles=");
    putDec(cpu.cycles());
    semihostPuts(ok ? " ok\n" : " FAILED\n");
    return ok;
}

// Cycle counts from reset, the same as in a host build of this program
const uint64_t kStepCycles = 842;  // until the CPU stops
const int64_t kRunLength = 20000;
const uint64_t kRunCycles = 20042; // after run(kRunLength): the CPU waits in STOP (4 cycles per step) after it stops

// Runs the program from reset on a new Cpu, with step() or with run()
bool runProgram(bool useRun) {
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    // Page 0 ($000000-$00FFFF) is plain RAM: read and write it directly
    cpu.setFastPage(false, 0, board.ram, board.ram);
    cpu.setFastPage(true, 0, board.ram, board.ram);
    load();
    cpu.reset();
    if (useRun) {
        cpu.run(kRunLength);
        return check(cpu, "run", kRunCycles);
    }
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 100000) cpu.step();
    return check(cpu, "step", kStepCycles);
}

#if defined(YAC68K_WITH_68030) || defined(YAC68K_WITH_68060)
// run(), and the stack that it takes, filled with a pattern before. ~0 if it takes all that is filled, or more
const uint32_t kBlockStack = 8 * 1024; // bytes more with memory for decoded instructions than without, as in the README
__attribute__((noinline)) uint32_t runDeep(m68k::Cpu& cpu, int64_t clocks) {
    volatile uint32_t* top;
    __asm__ volatile("mov %0, sp" : "=r"(top));
    volatile uint32_t* p = top - 2 * kBlockStack / 4;
    while (p < top) *p++ = 0x5ac3a53c;
    cpu.run(clocks);
    p = top - 2 * kBlockStack / 4;
    while (p < top && *p == 0x5ac3a53c) p++;
    const uint32_t used = (uint32_t)(top - p) * 4;
    return used < 2 * kBlockStack ? used : ~0u;
}
// The results of checkBlocks030() and checkBlocks060()
bool sameEnd(const m68k::Cpu& with, const m68k::Cpu& without) {
    m68k::Registers a, b;
    with.getRegisters(a);
    without.getRegisters(b);
    bool ok = with.cycles() == without.cycles() && a.pc == b.pc && a.sr == b.sr && a.ssp == b.ssp;
    for (int i = 0; i < 8; i++) ok = ok && a.d[i] == b.d[i];
    for (int i = 0; i < 7; i++) ok = ok && a.a[i] == b.a[i];
    return ok;
}
void putBlocks(const char* model, bool ok, const uint32_t* stack, uint32_t most) {
    semihostPuts(model);
    semihostPuts(ok ? " blocks ok, stack " : " blocks FAILED, stack ");
    putDec(stack[0]);
    semihostPuts(" bytes, without them ");
    putDec(stack[1]);
    semihostPuts(", at most more ");
    putDec(most);
    semihostPuts("\n");
}
#endif

#ifdef YAC68K_WITH_68030
// The program on an MC68030 with the MMU (each page maps to itself) and both caches on: once without interruption, and
// once saved after every step and loaded into another Cpu. The clocks and registers have to be the same at the end
struct State030 {
    m68k::CpuState cpu;
    m68k::MmuState mmu;
    m68k::Cache030State cache;
};
State030 state030;

bool start030(m68k::Cpu& cpu) {
    board.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68030)) return false;
    load();
    cpu.reset();
    m68k::MmuRegisters m;
    m.tc = 0x80c08c00; // 4 KB pages
    m.crp = 0x7fff000100000000ull;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = 0x101;
    return cpu.setMmuRegisters(m) && cpu.setControlRegisters(c);
}

bool check030() {
    static m68k::Cpu whole(&board), first(&board), second(&board);
    bool ok = start030(whole);
    while (ok && !whole.stopped() && !whole.halted() && whole.cycles() < 100000) whole.step();
    ok = start030(first) && ok;
    m68k::Cpu* cpu = &first;
    m68k::Cpu* other = &second;
    while (ok && !cpu->stopped() && !cpu->halted() && cpu->cycles() < 100000) {
        cpu->step();
        cpu->saveState(state030.cpu);
        ok = cpu->saveMmuState(state030.mmu) && cpu->saveCache030State(state030.cache);
        ok = ok && other->loadState(state030.cpu) && other->loadMmuState(state030.mmu) &&
             other->loadCache030State(state030.cache);
        m68k::Cpu* const last = cpu;
        cpu = other;
        other = last;
        board.cpu = cpu;
    }
    m68k::Registers a, b;
    whole.getRegisters(a);
    cpu->getRegisters(b);
    ok = ok && whole.stopped() && cpu->stopped() && whole.cycles() == cpu->cycles() && a.pc == b.pc && a.sr == b.sr &&
         a.ssp == b.ssp;
    for (int i = 0; i < 8; i++) ok = ok && a.d[i] == b.d[i];
    m68k::Translation t;
    ok = ok && cpu->translate(0x12345678, m68k::FC_USER_DATA, true, t) && t.physical == 0x12345678 &&
         t.source == m68k::TranslationSource::Tables;
    semihostPuts(ok ? "68030 states ok\n" : "68030 states FAILED\n");
    return ok;
}

// A long run() with memory for decoded instructions (Cpu::setBlockMemory()) and one without: the same registers and
// clocks. Also the stack that the first takes
bool checkBlocks030() {
    static const uint16_t kLoop[] = {
        0x41f8, 0x4000, 0x43f8, 0x5000, 0x72ff, // lea $4000,a0; lea $5000,a1; moveq #-1,d1
        0x5280, 0x2418, 0xd480, 0x22c2, // addq.l #1,d0; move.l (a0)+,d2; add.l d0,d2; move.l d2,(a1)+
        0x5988, 0x5989,                 // subq.l #4,a0; subq.l #4,a1
        0x23c2, 0x0010, 0x4000,         // move.l d2,$104000: calls the Bus
        0x5341, 0x66ea, 0x60de,         // subq.w #1,d1; bne to the addq.l; bra to the start
    };
    // ABCD goes through the core. The loop has the same length
    static const uint16_t kCore[] = {0x41f8, 0x4000, 0x43f8, 0x5000, 0x72ff, 0x5280, 0xc501, 0xc501, 0xc501,
                                     0xc501, 0xc501, 0xc501, 0xc501, 0xc501, 0xc501, 0xc501, 0x60e8};
    static_assert(sizeof kCore == sizeof kLoop, "the same length");
    static unsigned char memory[m68k::Cpu::MIN_BLOCK_MEMORY];
    static m68k::Cpu with(&board), without(&board);
    bool ok = true;
    uint32_t most = 0;
    // Loops inside one block
    static const uint16_t kShort[3][7] = {
        {0x323c, 0x03ff, 0x5341, 0x66fc, 0x4e71, 0x4e71, 0x60f2}, // move.w #$3ff,d1; subq.w #1,d1; bne to it; bra
        {0x323c, 0x03ff, 0x51c9, 0xfffe, 0x4e71, 0x4e71, 0x60f2}, // the same with dbf d1 to itself
        {0x323c, 0x03ff, 0x5341, 0x6702, 0x60fa, 0x4e71, 0x60f2}, // subq.w #1,d1; beq behind the next; bra to the subq.w
    };
    // From n = 5 on: the first TRAP into pages of which the blocks know nothing yet, each time at another depth of the stack
    static uint16_t trap[] = {
        0x4ff9, 0x0002, 0x8000, 0x7200, 0x4e71, // lea $28000,a7; moveq #n,d1; nop
        0x5381, 0x66fc, 0x4e40, 0x60fe,         // subq.l #1,d1; bne to it; trap #0; bra *
    };
    // From n = 37 on: bytes and words in a page whose bus class has a port width. D7 shows that this loop has run, not one
    // that is still in the instruction cache
    static uint16_t device[] = {
        0x7e00, 0x263c, 0x0000, 0x0000, 0x4e7b, 0x3002, // moveq #n,d7; move.l #...,d3; movec d3,cacr
        0x41f8, 0x4000, 0x43f9, 0x0005, 0x6000,         // lea $4000,a0; lea $56000,a1
        0x45f9, 0x0005, 0x6100, 0x72ff,                 // lea $56100,a2; moveq #-1,d1
        0x5280, 0x1411, 0x1282, 0x1290, 0x1091,         // addq.l #1,d0; move.b (a1),d2; d2,(a1); (a0),(a1); (a1),(a0)
        0x4a51, 0x3280, 0x1498, 0x5388, 0x0c11, 0x0005, // tst.w (a1); move.w d0,(a1); move.b (a0)+,(a2); subq.l #1,a0;
        0x4e71, 0x4e71, 0x1411,                         // cmpi.b #5,(a1); nop; nop, or movec d3,cacr; move.b (a1),d2
        0x5341, 0x66e0, 0x60cc,                         // subq.w #1,d1; bne to the addq.l; bra to the lea
    };
    alignas(16) static unsigned char extension[2][m68k::Cpu::extensionSize(1)];
    for (int n = 0; n < 37 + 12; n++) {
        const int bus = n - 37; // the caches (3), the port (2), and whether the instruction cache is cleared in each pass
        const uint16_t* const code = bus >= 0 ? device : n > 4 ? trap : n > 1 ? kShort[n - 2] : n ? kCore : kLoop;
        const unsigned words =
            (bus >= 0 ? sizeof device : n > 4 ? sizeof trap : n > 1 ? sizeof kShort[0] : sizeof kLoop) / 2;
        trap[3] = (uint16_t)(0x7200 + n - 3);
        if (bus >= 0) {
            device[0] = (uint16_t)(0x7e00 + n);
            device[3] = (uint16_t)((bus % 3 == 0 ? 0 : bus % 3 == 1 ? 1 : 0x101) | (bus >= 6 ? 8 : 0));
            device[26] = bus >= 6 ? 0x4e7b : 0x4e71;
            device[27] = bus >= 6 ? 0x3002 : 0x4e71;
        }
        ok = with.setBlockMemory(memory, sizeof memory) && ok;
        uint32_t stack[2] = {0, 0};
        for (int i = 0; i < 2; i++) {
            m68k::Cpu& cpu = i ? without : with;
            board.cpu = &cpu;
            load();
            for (unsigned k = 0; k < words; k++) {
                board.ram[0x1000 + 2 * k] = (uint8_t)(code[k] >> 8);
                board.ram[0x1001 + 2 * k] = (uint8_t)code[k];
            }
            if (n > 4 && bus < 0) { // the handler: RTE in the last word of page 1
                static const uint8_t kVector[] = {0, 1, 0xff, 0xfe};
                for (int k = 0; k < 4; k++) board.ram[0x80 + k] = kVector[k];
                board.ram[0xfffe] = 0x4e;
                board.ram[0xffff] = 0x73;
            }
            ok = cpu.setModel(m68k::Model::M68030) && ok;
            cpu.setFastPage(false, 0, board.ram, board.ram);
            for (int k = 0; k < 3; k++) cpu.setFastPage(true, k, board.ram, board.ram); // the same memory in each
            if (bus >= 0) {
                m68k::BusClass k;
                k.portWidth = bus / 3 % 2 ? 32 : 16;
                k.cacheInhibit = 2;
                k.waits.read8 = 1, k.waits.write8 = 2;
                ok = cpu.setExtension(extension[i], sizeof extension[i]) && cpu.setBusClass(1, k) &&
                     cpu.setPageClass(5, 1, 1) && ok;
            }
            cpu.reset();
            if (n > 4) cpu.setCycles(1000); // (no blocks in the first 256)
            stack[i] = runDeep(cpu, bus >= 0 ? 200000 : n > 4 ? 1500 : 1000000);
        }
        m68k::Registers a;
        with.getRegisters(a);
        ok = ok && sameEnd(with, without) && (n > 1 || a.d[0] > 1000) && memory[4096] != 0 &&
             (bus < 0 || (a.d[7] == (uint32_t)n && a.d[0] > 200));
        ok = ok && stack[1] != ~0u;
        if (stack[0] > stack[1] && stack[0] - stack[1] > most) most = stack[0] - stack[1];
        if (ok && n > 4 && n < 36) continue;
        putBlocks("68030", ok, stack, most);
    }
    return ok && most <= kBlockStack;
}
#else
bool check030() { return true; }
bool checkBlocks030() { return true; }
#endif

#ifndef WITHOUT_FPU

// Stack use of the FPU arithmetic: the stack below this function is filled with a pattern, and after each operation the
// words that changed are counted.
const uint32_t kStackLimit = 2048; // bytes, as in docs/fpu.md
const uint32_t kPattern = 0x5ac3a53c;

// The largest use in bytes for generated cases of the operations from first to last, with the frame of run()
__attribute__((noinline)) uint32_t stackUse(fpu_cases::Op first, fpu_cases::Op last) {
    static m68k::fpu::Extended result[2];
    fpu_cases::Generator g(fpu_cases::kSeed);
    uint32_t most = 0;
    for (int i = 0; i < 10000; i++) {
        const fpu_cases::Case t = g.next();
        if (t.op < first || t.op > last) continue;
        volatile uint32_t* top;
        __asm__ volatile("mov %0, sp" : "=r"(top));
        volatile uint32_t* p = top - 2 * kStackLimit / 4;
        while (p < top) *p++ = kPattern;
        if (t.op == fpu_cases::kSin) {
            m68k::fpu::Context c = {t.rounding, t.precision, 0};
            m68k::fpu::sincos(c, t.src, result[0], result[1]); // uses more than sin()
        } else {
            result[0] = fpu_cases::run(t).x;
        }
        p = top - 2 * kStackLimit / 4;
        while (p < top && *p == kPattern) p++;
        const uint32_t used = (uint32_t)(top - p) * 4;
        if (used > most) most = used;
    }
    return most;
}

bool checkFpu() {
    const bool ok =
        fpu_cases::checksum(fpu_cases::kChecksumCases) == fpu_cases::kChecksum &&
        fpu_sequence::checksum(fpu_sequence::kSteps) == fpu_sequence::kChecksum &&
        mc68881_sequence::checksum(mc68881_sequence::kSteps, m68k::FpuModel::MC68881) == mc68881_sequence::kChecksum &&
        mc68881_sequence::checksum(mc68881_sequence::kSteps, m68k::FpuModel::MC68882) == mc68881_sequence::kChecksum82;
    semihostPuts(ok ? "fpu ok\n" : "fpu FAILED\n");
    const uint32_t arithmetic = stackUse(fpu_cases::kMove, fpu_cases::kToPacked);
    const uint32_t functions = stackUse(fpu_cases::kEtox, fpu_cases::kTan);
    semihostPuts("fpu stack: arithmetic ");
    putDec(arithmetic);
    semihostPuts(", functions ");
    putDec(functions);
    semihostPuts(" bytes\n");
    return ok && arithmetic <= kStackLimit && functions <= kStackLimit;
}

#else

bool checkFpu() { return true; }

#endif

#ifdef YAC68K_WITH_68040
// An MC68LC040, which needs no FPU: also in the program that must not link one. FNOP takes vector 11 with frame $4
bool runLc040() {
    static m68k::M68040Unit unit;
    static const uint8_t kFnop[] = {0xf2, 0x80, 0x00, 0x00};
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    load();
    for (unsigned i = 0; i < sizeof kFnop; i++) board.ram[0x1000 + i] = kFnop[i];
    board.ram[4 * 11 + 2] = 0x20; // the handler at $2000
    bool ok = cpu.set68040(&unit, nullptr) && cpu.setModel(m68k::Model::M68LC040);
    if (ok) {
        cpu.reset();
        cpu.step();
        ok = cpu.pc() == 0x2000 && peek32(0x7ff4) == 0x1004402c && peek32(0x7ffc) == 0x1000;
    }
    semihostPuts(ok ? "68LC040 ok\n" : "68LC040 FAILED\n");
    return ok;
}
#else
bool runLc040() { return true; }
#endif

#ifdef YAC68K_WITH_68060
// An MC68LC060, which needs no FPU either: FNOP takes vector 11 with frame $4 (UM60 8-9)
bool runLc060() {
    static m68k::M68060Unit unit;
    static const uint8_t kFnop[] = {0xf2, 0x80, 0x00, 0x00};
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    load();
    for (unsigned i = 0; i < sizeof kFnop; i++) board.ram[0x1000 + i] = kFnop[i];
    board.ram[4 * 11 + 2] = 0x20; // the handler at $2000
    bool ok = cpu.set68060(&unit, nullptr) && cpu.setModel(m68k::Model::M68LC060);
    if (ok) {
        cpu.reset();
        cpu.step();
        ok = cpu.pc() == 0x2000 && peek32(0x7ff4) == 0x1004402c && peek32(0x7ffc) == 0x1000;
    }
    semihostPuts(ok ? "68LC060 ok\n" : "68LC060 FAILED\n");
    return ok;
}

// As checkBlocks030(), with the memory of the unit (M68060Unit::setBlockMemory()) and the caches on. Only here all of the
// stack is seen, also in loops that never call the Bus
enum : uint8_t { WRITE_THROUGH = 0, COPYBACK = 0x20, NO_CACHE = 0x60 };
struct Loop060 {
    uint16_t words[15]; // repeated `times` times, then BRA back to the start
    uint8_t count;
    uint8_t times;
    uint8_t mode; // of the data: NO_CACHE: each access is one to memory, in a fast page or at $104000 through the Bus
};
// The code in the instruction cache is that of the memory, not that of the loop before
bool ownCode(const m68k::Cpu& cpu) {
    static m68k::Cache060State s;
    if (!cpu.saveCache060State(s)) return false;
    int lines = 0;
    for (uint32_t i = 0; i < 512; i++) {
        const uint32_t a = (s.inst.tag[i] & ~0x3ffu) | (i / 4 % 128) << 4;
        if (!(s.inst.tag[i] & 1) || a < 0x1000 || a >= 0x3000) continue;
        for (uint32_t k = 0; k < 4; k++)
            if (s.inst.data[i][k] != peek32(a + 4 * k)) return false;
        lines++;
    }
    return lines > 0;
}
bool checkBlocks060() {
    // A0: $4000. A1: $104000, which calls the Bus. A2: $5002
    static const Loop060 kLoops[] = {
        {{0x5280, 0xd480}, 2, 20, COPYBACK},         // addq.l #1,d0; add.l d0,d2
        {{0x2210, 0x2401}, 2, 20, COPYBACK},         // move.l (a0),d1; move.l d1,d2
        {{0x2080, 0x2401}, 2, 20, COPYBACK},         // move.l d0,(a0); move.l d1,d2
        {{0xd190, 0x4a90}, 2, 20, COPYBACK},         // add.l d0,(a0); tst.l (a0)
        {{0xc300}, 1, 40, COPYBACK},                 // abcd d0,d1: through the core
        {{0x5281, 0xc300}, 2, 20, COPYBACK},         // addq.l #1,d1; abcd d0,d1
        {{0x2211, 0x2401}, 2, 20, NO_CACHE},         // move.l (a1),d1; move.l d1,d2
        {{0x4a11}, 1, 40, NO_CACHE},                 // tst.b (a1)
        {{0x4a51, 0x4a50}, 2, 20, NO_CACHE},         // tst.w (a1); tst.w (a0)
        {{0x0811, 0x0003}, 2, 20, NO_CACHE},         // btst #3,(a1)
        {{0xd291, 0xb291}, 2, 20, NO_CACHE},         // add.l (a1),d1; cmp.l (a1),d1
        {{0x2280, 0x2401}, 2, 20, NO_CACHE},         // move.l d0,(a1); move.l d1,d2
        {{0x2290, 0x2091}, 2, 20, NO_CACHE},         // move.l (a0),(a1); move.l (a1),(a0)
        {{0xd191, 0x50d1}, 2, 20, NO_CACHE},         // add.l d0,(a1); st (a1)
        {{0x2612, 0x2483}, 2, 20, COPYBACK},         // move.l (a2),d3; move.l d3,(a2): at 4n + 2
        {{0x6702, 0x4e71}, 2, 20, COPYBACK},         // beq.b over the next; nop
        {{0x6002, 0x4e71}, 2, 20, COPYBACK},         // bra.b over the next; nop
        {{0x6100, 0x0002, 0x588f}, 3, 20, COPYBACK}, // bsr.w to the next; addq.l #4,sp
        {{0x487a, 0x0004, 0x4e75}, 3, 20, COPYBACK}, // pea *+6; rts
        {{0x487a, 0x0004, 0x4e75}, 3, 20, NO_CACHE}, // the same with the stack in no cache
        {{0x5381, 0x66fc}, 2, 1, COPYBACK},          // subq.l #1,d1; bne.b to it: a loop in one block
        {{0x51c9, 0xfffe}, 2, 1, COPYBACK},          // dbf d1 to itself
        {{0x5381, 0x6702, 0x60fa}, 3, 1, COPYBACK},  // subq.l #1,d1; beq.b behind the next; bra.b to the subq.l
        // move.l d0,(a0); lea 4(a4),a3; movea.l d1,a4; move.l d0,(a1): the writes wait for each other, and the LEA has
        // another time then. So another block is found for it, and none is gone through to its end
        {{0x2080, 0x47ec, 0x0004, 0x2841, 0x2280}, 5, 200, WRITE_THROUGH},
        // An instruction with a large frame, move.l (a1),(a1), at the start of a block that a full stack leads to:
        // addq.l #1,d0 and tst.l (a0) behind it; and with addq.l #4,sp before them and jsr (a4) to the start at the end
        {{0x2291, 0x5280, 0x5280, 0x4a90, 0x4a90}, 5, 1, NO_CACHE},
        {{0x2291, 0x4a90, 0x4a90}, 3, 2, NO_CACHE},
        {{0x2291, 0x588f, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x4a90, 0x4a90, 0x4a90, 0x4e94},
         15, 1, NO_CACHE},
    };
    static unsigned char memory[m68k::M68060Unit::MIN_BLOCK_MEMORY];
    static m68k::M68060Unit units[2];
    static m68k::Cpu with(&board), without(&board);
    static m68k::Cache060State empty;
    bool ok = with.set68060(&units[0], nullptr) && without.set68060(&units[1], nullptr);
    ok = with.setModel(m68k::Model::M68LC060) && with.saveCache060State(empty) && ok;
    uint32_t most = 0;
    for (const Loop060& loop : kLoops) {
        ok = units[0].setBlockMemory(memory, sizeof memory) && ok;
        uint32_t stack[2] = {0, 0};
        for (int i = 0; i < 2; i++) {
            m68k::Cpu& cpu = i ? without : with;
            board.cpu = &cpu;
            load();
            uint32_t at = 0x1000;
            const auto w = [&at](uint32_t v) {
                board.ram[at] = (uint8_t)(v >> 8);
                board.ram[at + 1] = (uint8_t)v;
                at += 2;
            };
            for (int n = 0; n < loop.times; n++)
                for (int k = 0; k < loop.count; k++) w(loop.words[k]);
            w(0x6000);
            w(0x1000 - at);
            ok = cpu.setModel(m68k::Model::M68LC060) && ok;
            cpu.setFastPage(false, 0, board.ram, board.ram);
            cpu.setFastPage(true, 0, board.ram, board.ram);
            cpu.reset();
            ok = cpu.loadCache060State(empty) && ok; // a reset leaves the code of the loop before in the caches
            m68k::Mmu060Registers m = m68k::Mmu060Registers();
            m.itt0 = 0x00ffc000;
            m.dtt0 = 0x00ffc000 | loop.mode;
            m68k::ControlRegisters c;
            cpu.getControlRegisters(c);
            c.cacr = 0xa0808000;
            m68k::Control060Registers p;
            cpu.getControl060Registers(p);
            p.pcr |= 1;
            ok = cpu.setMmu060Registers(m) && cpu.setControlRegisters(c) && cpu.setControl060Registers(p) && ok;
            m68k::Registers r;
            cpu.getRegisters(r);
            r.a[0] = 0x4000;
            r.a[1] = 0x104000;
            r.a[2] = 0x5002;
            r.a[4] = 0x1000;
            cpu.setRegisters(r);
            stack[i] = runDeep(cpu, 200000);
        }
        m68k::Registers a;
        with.getRegisters(a);
        ok = ok && !with.halted() && sameEnd(with, without) && a.pc >= 0x1000 && a.pc < 0x3000 && ownCode(with);
        ok = ok && stack[1] != ~0u;
        if (stack[0] > stack[1] && stack[0] - stack[1] > most) most = stack[0] - stack[1];
        putBlocks("68060", ok, stack, most);
    }
    // Less than the README allows, and little more than it takes (4.4 KB with GCC 16 and -O1): so a check of the stack that
    // is missing in the blocks shows
    return ok && most <= 4800;
}
#else
bool runLc060() { return true; }
bool checkBlocks060() { return true; }
#endif

} // namespace

// Called from Reset_Handler (startup.cpp). Not named main: in a freestanding build main is an ordinary function.
int testMain() {
    bool ok = runProgram(false);
    ok = runProgram(true) && ok;
    ok = check030() && ok;
    ok = checkBlocks030() && ok;
    ok = runLc040() && ok;
    ok = runLc060() && ok;
    ok = checkBlocks060() && ok;
    ok = checkFpu() && ok;
    semihostPuts(ok ? "PASS\n" : "FAIL\n");
    return ok ? 0 : 1;
}
