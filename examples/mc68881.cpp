// MC68881 example: a 68000 program that computes the square root of 2 with a memory-mapped MC68881.
//
// The 68000 has no coprocessor interface, so the program talks to the registers of the MC68881 itself (section 7 of the
// MC68881/MC68882 User's Manual): it writes a command word, reads the response register until the FPU no longer says
// "come again", and transfers the operand that the response asks for. The result comes back as packed decimal, which
// the program prints digit by digit. A real driver also checks the responses for exceptions.
//
// Memory map (24-bit addresses): RAM at $000000 (64 KB, mirrored), a console port (byte, write) at $F00000, and the
// MC68881 at $F10000-$F1001F (mirrored up to $F1FFFF).
#include <stddef.h>
#include <stdio.h>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

namespace {

class Board : public m68k::Bus {
public:
    uint8_t ram[0x10000] = {};
    m68k::Mc68881 fpu;

    static bool isFpu(uint32_t addr) { return addr >> 16 == 0xf1; }

    // The MC68881 does not see which byte of a word the CPU wants: a byte access is an access to the whole register
    uint8_t read8(uint32_t addr, int fc) override {
        const uint16_t w = read16(addr & ~(uint32_t)1, fc);
        return (uint8_t)(addr & 1 ? w : w >> 8);
    }
    uint16_t read16(uint32_t addr, int) override {
        if (isFpu(addr)) return fpu.read16(addr);
        addr &= 0xffff;
        return (uint16_t)(ram[addr] << 8 | ram[addr + 1]);
    }
    void write8(uint32_t addr, uint8_t value, int) override {
        if (isFpu(addr)) {
            fpu.write16(addr, (uint16_t)(value * 0x0101)); // the 68000 puts the byte on both halves of the bus
        } else if (addr == 0xf00000) {
            putchar(value);
        } else {
            ram[addr & 0xffff] = value;
        }
    }
    void write16(uint32_t addr, uint16_t value, int) override {
        if (isFpu(addr)) {
            fpu.write16(addr, value);
            return;
        }
        addr &= 0xffff;
        ram[addr] = (uint8_t)(value >> 8);
        ram[addr + 1] = (uint8_t)value;
    }
    void resetDevices() override { fpu.reset(); } // the RESET instruction
};

const uint16_t kProgram[] = {
    // $1000
    0x41f9, 0x00f1, 0x0000,         //         lea     $f10000,a0      the MC68881
    0x43f9, 0x0000, 0x2000,         //         lea     $2000,a1
    0x45f9, 0x00f0, 0x0000,         //         lea     $f00000,a2      the console
    0x317c, 0x4000, 0x000a,         //         move.w  #$4000,$a(a0)   command: FMOVE.L <ea>,FP0
    0x6152,                         //         bsr.s   wait
    0x217c, 0x0000, 0x0002, 0x0010, //         move.l  #2,$10(a0)      the operand
    0x6148,                         //         bsr.s   wait
    0x317c, 0x0004, 0x000a,         //         move.w  #$0004,$a(a0)   command: FSQRT.X FP0
    0x6140,                         //         bsr.s   wait
    0x317c, 0x6c11, 0x000a,         //         move.w  #$6c11,$a(a0)   command: FMOVE.P FP0,<ea>{#17}
    0x6138,                         //         bsr.s   wait
    0x22e8, 0x0010,                 //         move.l  $10(a0),(a1)+   the result: three long words
    0x22e8, 0x0010,                 //         move.l  $10(a0),(a1)+
    0x22e8, 0x0010,                 //         move.l  $10(a0),(a1)+
    0x612a,                         //         bsr.s   wait
    // $1042: the first digit is in the lowest bits of the first long word, the others in the two after it
    0x43f9, 0x0000, 0x2000,         //         lea     $2000,a1
    0x2019,                         //         move.l  (a1)+,d0
    0x612a,                         //         bsr.s   digit
    0x14bc, 0x002e,                 //         move.b  #'.',(a2)
    0x7601,                         //         moveq   #1,d3
    0x2019,                         // next:   move.l  (a1)+,d0
    0x7407,                         //         moveq   #7,d2
    0xe998,                         // loop:   rol.l   #4,d0
    0x611c,                         //         bsr.s   digit
    0x51ca, 0xfffa,                 //         dbra    d2,loop
    0x51cb, 0xfff2,                 //         dbra    d3,next
    0x14bc, 0x000a,                 //         move.b  #10,(a2)
    0x4e72, 0x2700,                 //         stop    #$2700
    0x4e71,                         //         nop
    // $106c: reads the response until it is not "come again" any more: $8900, or $C900 if exceptions are
    // enabled in FPCR, which this program does not do
    0x3010,                         // wait:   move.w  (a0),d0
    0x0c40, 0x8900,                 //         cmpi.w  #$8900,d0
    0x67f8,                         //         beq.s   wait
    0x4e75,                         //         rts
    // prints the lowest 4 bits of d0
    0x720f,                         // digit:  moveq   #15,d1
    0xc200,                         //         and.b   d0,d1
    0x0601, 0x0030,                 //         addi.b  #'0',d1
    0x1481,                         //         move.b  d1,(a2)
    0x4e75,                         //         rts
};

} // namespace

int main() {
    static Board board;
    board.write16(2, 0x8000, 0); // initial SSP = $8000
    board.write16(6, 0x1000, 0); // initial PC = $1000
    for (size_t i = 0; i < sizeof kProgram / sizeof kProgram[0]; i++) {
        board.write16((uint32_t)(0x1000 + 2 * i), kProgram[i], 0);
    }
    m68k::Cpu cpu(&board);
    cpu.reset();
    cpu.run(20000);
    return cpu.stopped() ? 0 : 1;
}
