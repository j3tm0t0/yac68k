// Board example: ROM, RAM, a timer interrupt and simple I/O on an invented 68000 board.
//
// The board ("Example Board 1") does not exist; it has just enough to show how an emulator connects devices to the
// core. Memory map (24-bit addresses):
//
//   $000000-$00FFFF  ROM, 64 KB. The reset vectors, the exception vectors and the program. Writes: bus error.
//   $100000-$10FFFF  RAM, 64 KB.
//   $F00000          CONSOLE (byte, write): the character is printed on the host's standard output.
//   $F00010          TIMER_PERIOD (word, read / write): the timer requests an interrupt every TIMER_PERIOD CPU
//                    cycles; 0 stops it.
//   $F00012          TIMER_ACK (word, write): any value clears the timer's interrupt request.
//   $F00020          EXIT (byte, write): ends the emulation with the value as the exit code.
//   $F00030          SWITCHES (word, read): a value set by the host (here: how many timer ticks to count).
//   anything else    bus error.
//
// The readable word registers (TIMER_PERIOD, SWITCHES) can also be read a byte at a time. Byte writes to the word
// registers, and reads of CONSOLE, TIMER_ACK and EXIT, are bus errors.
//
// The timer interrupt is level 6 and autovectored (vector 30, address $78): Bus::interruptAck() is not overridden,
// and its default returns -1 (autovector). A board with vectored interrupts returns the vector number there.
//
// The 68000 program in ROM enables the timer, then waits for interrupts with STOP. It checks the tick counter
// before each STOP, so a tick that comes while it prints is not lost (more than one tick may pass between checks;
// it then prints the latest). The interrupt handler counts
// ticks in RAM and acknowledges the timer. After each tick the program prints "tick N"; after SWITCHES ticks (1 to
// 9, one digit) it stops the timer and writes to ROM on purpose. That write is a bus error; the bus error handler
// prints "bus error" and writes 0 to EXIT.
//
// The host loop shows how to run the CPU between device events: run the CPU up to the next timer event, then
// update the timer and the interrupt line. While the CPU waits in STOP, it skips ahead to the next event.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

const uint32_t ROM_BASE = 0x000000, ROM_SIZE = 0x10000;
const uint32_t RAM_BASE = 0x100000, RAM_SIZE = 0x10000;
const uint32_t IO_CONSOLE = 0xf00000;
const uint32_t IO_TIMER_PERIOD = 0xf00010;
const uint32_t IO_TIMER_ACK = 0xf00012;
const uint32_t IO_EXIT = 0xf00020;
const uint32_t IO_SWITCHES = 0xf00030;
const int TIMER_LEVEL = 6;

class Board : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr; // for busError(), cycles() and setIPL()
    uint8_t rom[ROM_SIZE];
    uint8_t ram[RAM_SIZE];

    // Timer: counts CPU cycles. nextEvent is the cycle count at which it requests the next interrupt.
    uint16_t timerPeriod = 0;
    uint64_t nextEvent = 0;
    bool irq = false; // the timer's interrupt request

    uint16_t switches = 0;
    bool exited = false;
    int exitCode = 0;
    int busErrors = 0;

    // "addr - BASE < SIZE" is an unsigned range check: true for BASE <= addr < BASE + SIZE.
    uint8_t read8(uint32_t addr, int fc) override {
        if (addr - ROM_BASE < ROM_SIZE) return rom[addr - ROM_BASE];
        if (addr - RAM_BASE < RAM_SIZE) return ram[addr - RAM_BASE];
        // A byte read of an I/O register reads one half of the word register
        uint16_t w = readIo(addr, fc);
        return (addr & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
    }
    uint16_t read16(uint32_t addr, int fc) override { // addr is even
        if (addr - ROM_BASE < ROM_SIZE) return (uint16_t)((rom[addr - ROM_BASE] << 8) | rom[addr - ROM_BASE + 1]);
        if (addr - RAM_BASE < RAM_SIZE) return (uint16_t)((ram[addr - RAM_BASE] << 8) | ram[addr - RAM_BASE + 1]);
        return readIo(addr, fc);
    }
    void write8(uint32_t addr, uint8_t value, int fc) override {
        if (addr - RAM_BASE < RAM_SIZE) {
            ram[addr - RAM_BASE] = value;
            return;
        }
        if (addr == IO_CONSOLE) {
            putchar(value);
            return;
        }
        if (addr == IO_EXIT) {
            exited = true;
            exitCode = value;
            return;
        }
        busErrors++;
        cpu->busError(addr, true, fc); // ROM, unmapped or a word-only register: does not return
    }
    void write16(uint32_t addr, uint16_t value, int fc) override { // addr is even
        if (addr - RAM_BASE < RAM_SIZE) {
            ram[addr - RAM_BASE] = (uint8_t)(value >> 8);
            ram[addr - RAM_BASE + 1] = (uint8_t)value;
            return;
        }
        if (addr == IO_TIMER_PERIOD) {
            timerPeriod = value;
            // cpu->cycles() includes this bus access, so the period counts from the end of the write
            nextEvent = cpu->cycles() + value;
            return;
        }
        if (addr == IO_TIMER_ACK) {
            irq = false;
            cpu->setIPL(0);
            return;
        }
        busErrors++;
        cpu->busError(addr, true, fc);
    }

    // Called by the host loop after the CPU has run: request the interrupt if the timer has expired.
    void updateTimer() {
        if (timerPeriod == 0) return;
        while (cpu->cycles() >= nextEvent) {
            irq = true;
            nextEvent += timerPeriod;
        }
        cpu->setIPL(irq ? TIMER_LEVEL : 0);
    }

private:
    // A read of the word register at addr (or of one of its bytes)
    uint16_t readIo(uint32_t addr, int fc) {
        if ((addr & ~1u) == IO_TIMER_PERIOD) return timerPeriod;
        if ((addr & ~1u) == IO_SWITCHES) return switches;
        busErrors++;
        cpu->busError(addr, false, fc); // does not return
        return 0;
    }
};

Board board;

// The program, assembled by hand. Each line: address, words, instruction.
const uint16_t kMain[] = {
    0x41f9, 0x00f0, 0x0000, // $0400        lea     $f00000,a0       ; a0 = I/O base
    0x43f9, 0x0010, 0x0000, // $0406        lea     $100000,a1       ; a1 = tick counter in RAM
    0x4251,                 // $040c        clr.w   (a1)
    0x7400,                 // $040e        moveq   #0,d2            ; d2 = last tick seen
    0x3628, 0x0030,         // $0410        move.w  $30(a0),d3       ; d3 = SWITCHES (ticks to count)
    0x317c, 0x07d0, 0x0010, // $0414        move.w  #2000,$10(a0)    ; TIMER_PERIOD = 2000 cycles
    0x46fc, 0x2000,         // $041a        move.w  #$2000,sr        ; supervisor, interrupt mask 0
    0xb451,                 // $041e loop:  cmp.w   (a1),d2          ; a tick since the last check?
    0x6606,                 // $0420        bne.s   new
    0x4e72, 0x2000,         // $0422        stop    #$2000           ; no: wait for an interrupt
    0x60f6,                 // $0426        bra.s   loop
    0x3411,                 // $0428 new:   move.w  (a1),d2
    0x45fa, 0x0022,         // $042a        lea     text(pc),a2
    0x101a,                 // $042e print: move.b  (a2)+,d0
    0x6704,                 // $0430        beq.s   digit
    0x1080,                 // $0432        move.b  d0,(a0)          ; CONSOLE
    0x60f8,                 // $0434        bra.s   print
    0x7030,                 // $0436 digit: moveq   #'0',d0
    0xd002,                 // $0438        add.b   d2,d0
    0x1080,                 // $043a        move.b  d0,(a0)
    0x10bc, 0x000a,         // $043c        move.b  #10,(a0)         ; newline
    0xb443,                 // $0440        cmp.w   d3,d2
    0x65da,                 // $0442        bcs.s   loop             ; d2 < d3: more ticks to count
    0x4268, 0x0010,         // $0444        clr.w   $10(a0)          ; stop the timer (CLR reads before it writes)
    0x11c0, 0x0100,         // $0448        move.b  d0,$0100.w       ; write to ROM: bus error
    0x60fe,                 // $044c        bra.s   *                ; (not reached)
    0x7469, 0x636b, 0x2000, // $044e text:  dc.b    "tick ",0
};

// The interrupt handler uses a0 and a1 as set by the main program, to stay short.
const uint16_t kTimerHandler[] = {
    0x5251,                 // $0500        addq.w  #1,(a1)          ; count the tick
    0x317c, 0x0001, 0x0012, // $0502        move.w  #1,$12(a0)       ; TIMER_ACK
    0x4e73,                 // $0508        rte
};

// The bus error handler does not return (the 68000 bus error frame is not meant for RTE): it prints a message and
// ends the emulation.
const uint16_t kBusErrorHandler[] = {
    0x41f9, 0x00f0, 0x0000, // $0600        lea     $f00000,a0
    0x45fa, 0x0012,         // $0606        lea     msg(pc),a2
    0x101a,                 // $060a print: move.b  (a2)+,d0
    0x6704,                 // $060c        beq.s   done
    0x1080,                 // $060e        move.b  d0,(a0)          ; CONSOLE
    0x60f8,                 // $0610        bra.s   print
    0x117c, 0x0000, 0x0020, // $0612 done:  move.b  #0,$20(a0)       ; EXIT 0
    0x60fe,                 // $0618        bra.s   *
    0x6275, 0x7320, 0x6572, // $061a msg:   dc.b    "bus error",10,0
    0x726f, 0x720a, 0x0000,
};

void romPut16(uint32_t addr, uint16_t v) {
    board.rom[addr] = (uint8_t)(v >> 8);
    board.rom[addr + 1] = (uint8_t)v;
}
void romPut32(uint32_t addr, uint32_t v) {
    romPut16(addr, (uint16_t)(v >> 16));
    romPut16(addr + 2, (uint16_t)v);
}
void romPut(uint32_t addr, const uint16_t* words, size_t n) {
    for (size_t i = 0; i < n; i++) romPut16(addr + (uint32_t)i * 2, words[i]);
}

} // namespace

int main() {
    // Build the ROM image: vectors, then the code.
    memset(board.rom, 0xff, sizeof board.rom);
    memset(board.ram, 0, sizeof board.ram);
    romPut32(0x00, RAM_BASE + RAM_SIZE); // 0: initial SSP (top of RAM)
    romPut32(0x04, 0x000400);            // 1: initial PC
    romPut32(0x08, 0x000600);            // 2: bus error
    romPut32(0x78, 0x000500);            // 30: level 6 autovector (the timer)
    romPut(0x400, kMain, sizeof kMain / sizeof kMain[0]);
    romPut(0x500, kTimerHandler, sizeof kTimerHandler / sizeof kTimerHandler[0]);
    romPut(0x600, kBusErrorHandler, sizeof kBusErrorHandler / sizeof kBusErrorHandler[0]);
    board.switches = 5;

    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    cpu.reset();

    const uint64_t limit = 1000000; // give up after this many cycles
    // The longest time the CPU runs before the host looks at the devices again. A device event that the CPU itself
    // causes in the middle of run() (here: a write to TIMER_PERIOD) is seen only after that, so this is also the
    // largest delay of such an event. The core has no call to end run() early from a Bus callback.
    const int64_t maxSlice = 1000;
    while (!board.exited && !cpu.halted() && cpu.cycles() < limit) {
        bool timerPending = board.timerPeriod != 0 && board.nextEvent > cpu.cycles();
        if (cpu.waitingInStop() && timerPending) {
            // Nothing can happen before the next event: skip the idle cycles
            cpu.setCycles(board.nextEvent);
        } else {
            // Run up to the next device event. run() finishes the instruction in progress, so it may run a little
            // longer; the interrupt is then taken after that instruction, as on real hardware.
            int64_t budget = maxSlice;
            if (timerPending && board.nextEvent - cpu.cycles() < (uint64_t)budget)
                budget = (int64_t)(board.nextEvent - cpu.cycles());
            cpu.run(budget);
        }
        board.updateTimer();
    }
    // After the write to EXIT, the CPU ran to the end of that run() call, so the cycle count below depends on the
    // slice length.

    uint16_t ticks = (uint16_t)((board.ram[0] << 8) | board.ram[1]);
    printf("exit code %d, %u ticks, %d bus error(s), %llu cycles\n", board.exitCode, (unsigned)ticks, board.busErrors,
           (unsigned long long)cpu.cycles());
    return board.exited && board.exitCode == 0 && ticks == board.switches && board.busErrors == 1 ? 0 : 1;
}
