// Bare-metal test: runs a small 68000 program with the core on an ARM Cortex-M3 without a libc and checks the
// result. The program sums 1..10, prints "Hi" through a port, takes a bus error (longjmp out of a Bus callback)
// and an address error, and stops. It runs once with step() and once with run(). Output goes through semihosting.
#include <stdint.h>

#include "semihost.h"
#include "yac68k/m68k.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    m68k::Cpu* cpu = nullptr;

    // $000000-$00FFFF: RAM (mirrored up to $EFFFFF), $F00000-$FEFFFF: bus error, $FF0000: output port
    uint8_t read8(uint32_t addr, int fc) override {
        check(addr, false, fc);
        return ram[addr & 0xffff];
    }
    uint16_t read16(uint32_t addr, int fc) override {
        check(addr, false, fc);
        addr &= 0xffff;
        return (uint16_t)((ram[addr] << 8) | ram[addr + 1]);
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
    0x13fc, 0x0048, 0x00ff, 0x0000, // $1016  move.b  #'H',$ff0000
    0x13fc, 0x0069, 0x00ff, 0x0000, // $101e  move.b  #'i',$ff0000
    0x13fc, 0x000a, 0x00ff, 0x0000, // $1026  move.b  #'\n',$ff0000
    0x2439, 0x00f0, 0x0000,         // $102e  move.l  $f00000,d2   (bus error)
    0x4e72, 0x2700,                 // $1034  stop    #$2700       (not reached)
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

bool check(m68k::Cpu& cpu, const char* name) {
    m68k::Registers r;
    cpu.getRegisters(r);
    uint32_t sum = ((uint32_t)board.ram[0x2000] << 24) | ((uint32_t)board.ram[0x2001] << 16) |
                   ((uint32_t)board.ram[0x2002] << 8) | board.ram[0x2003];
    bool ok = cpu.stopped() && !cpu.halted() && sum == 55 && r.d[7] == 1 && r.d[6] == 2 && r.pc == 0x3106;
    semihostPuts(name);
    semihostPuts(": sum=");
    putDec(sum);
    semihostPuts(" d7=");
    putDec(r.d[7]);
    semihostPuts(" d6=");
    putDec(r.d[6]);
    semihostPuts(" cycles=");
    putDec(cpu.cycles());
    semihostPuts(ok ? " ok\n" : " FAILED\n");
    return ok;
}

} // namespace

// Called from Reset_Handler (startup.cpp). Not named main: in a freestanding build main is an ordinary function.
int testMain() {
    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    // Page 0 ($000000-$00FFFF) is plain RAM: read and write it directly
    cpu.setFastPage(false, 0, board.ram, board.ram);
    cpu.setFastPage(true, 0, board.ram, board.ram);

    load();
    cpu.reset();
    while (!cpu.stopped() && !cpu.halted() && cpu.cycles() < 100000) cpu.step();
    bool ok = check(cpu, "step");

    load();
    cpu.reset();
    cpu.setCycles(0);
    cpu.run(20000);
    ok = check(cpu, "run") && ok;

    semihostPuts(ok ? "PASS\n" : "FAIL\n");
    return ok ? 0 : 1;
}
