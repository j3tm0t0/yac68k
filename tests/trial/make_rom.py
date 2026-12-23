#!/usr/bin/env python3
"""Builds rom.bin and rom.lst, the program for the README trial (docs/release.md, README trial).

There is no 68000 assembler in the build, so the few instructions the program needs are encoded here by hand, from
the M68000 Programmer's Reference Manual. The listing shows the address, the words and the source of each line.

Usage: make_rom.py OUTDIR
"""

import sys

ROM_SIZE = 0x10000
RAM = 0x100000
STACK_TOP = 0x140000
SERIAL_DATA = 0xE00001
SERIAL_STATUS = 0xE00003
TIMER_PERIOD = 0xE00010
TIMER_VECTOR = 0xE00013
EXIT = 0xE00020
UNMAPPED = 0x200000

PERIOD = 1000  # timer period in cycles
VECTOR = 64  # timer interrupt vector
TICKS = 5  # interrupts to wait for

# variables in RAM
V_TICKS = RAM + 0  # word
V_BUSERR = RAM + 2  # word
V_RESUME = RAM + 4  # long: where the bus error handler continues


class Asm:
    def __init__(self):
        self.pc = 0
        self.labels = {}
        self.items = []  # (address, function returning words, source)
        self.pass_ = 1

    def org(self, addr):
        self.pc = addr

    def label(self, name):
        self.labels[name] = self.pc

    def addr(self, name):
        return self.labels.get(name, 0) if self.pass_ == 1 else self.labels[name]

    def emit(self, src, size, make):
        self.items.append((self.pc, make, src))
        self.pc += size

    # data
    def long(self, src, value):
        self.emit(src, 4, lambda: [value() >> 16 & 0xFFFF, value() & 0xFFFF])

    def text(self, src, s):
        data = s.encode() + b"\0"
        if len(data) % 2:
            data += b"\0"
        words = [data[i] << 8 | data[i + 1] for i in range(0, len(data), 2)]
        self.emit(src, len(data), lambda: words)


def hi(x):
    return x >> 16 & 0xFFFF


def lo(x):
    return x & 0xFFFF


def program(a):
    # vectors: 0 initial SSP, 1 initial PC, 2 bus error, VECTOR timer, all others fatal
    a.org(0)
    for v in range(256):
        if v == 0:
            a.long("dc.l $%06X ; initial SSP" % STACK_TOP, lambda: STACK_TOP)
        elif v == 1:
            a.long("dc.l start ; initial PC", lambda: a.addr("start"))
        elif v == 2:
            a.long("dc.l buserr ; bus error", lambda: a.addr("buserr"))
        elif v == VECTOR:
            a.long("dc.l timer ; vector %d" % VECTOR, lambda: a.addr("timer"))
        else:
            a.long("dc.l fatal ; vector %d" % v, lambda: a.addr("fatal"))

    def ins(src, words, size=None):
        n = size if size is not None else 2 * len(words() if callable(words) else words)
        a.emit(src, n, words if callable(words) else (lambda w=words: w))

    def rel(target):  # 16-bit displacement from the extension word
        here = a.pc

        def d():
            v = a.addr(target) - (here + 2)
            assert -0x8000 <= v < 0x8000, "displacement out of range: " + target
            return v & 0xFFFF

        return d

    def bra(op, name, target):  # Bcc.W / BSR.W
        d = rel(target)
        ins("%s.w %s" % (name, target), lambda: [op, d()], 4)

    def lea_pc(target, an):  # LEA (d16,PC),An
        d = rel(target)
        ins("lea %s(pc),a%d" % (target, an), lambda: [0x41FA | an << 9, d()], 4)

    a.org(0x400)
    a.label("start")
    ins("clr.l ticks ; ticks and buserrs", [0x42B9, hi(V_TICKS), lo(V_TICKS)])
    lea_pc("hello", 0)
    bra(0x6100, "bsr", "puts")
    ins("move.b #%d,$%06X ; timer vector" % (VECTOR, TIMER_VECTOR),
        [0x13FC, VECTOR, hi(TIMER_VECTOR), lo(TIMER_VECTOR)])
    ins("move.w #%d,$%06X ; timer period, starts the timer" % (PERIOD, TIMER_PERIOD),
        [0x33FC, PERIOD, hi(TIMER_PERIOD), lo(TIMER_PERIOD)])
    a.label("wait")
    ins("stop #$2000 ; wait with interrupts enabled", [0x4E72, 0x2000])
    ins("cmpi.w #%d,ticks" % TICKS, [0x0C79, TICKS, hi(V_TICKS), lo(V_TICKS)])
    bra(0x6500, "bcs", "wait")
    ins("move.w #$2700,sr ; interrupts off", [0x46FC, 0x2700])
    lea_pc("resume", 0)
    ins("move.l a0,resume_at", [0x23C8, hi(V_RESUME), lo(V_RESUME)])
    ins("move.w $%06X,d0 ; unmapped: bus error" % UNMAPPED, [0x3039, hi(UNMAPPED), lo(UNMAPPED)])
    a.label("resume")
    lea_pc("t_ticks", 0)
    bra(0x6100, "bsr", "puts")
    ins("move.w ticks,d0", [0x3039, hi(V_TICKS), lo(V_TICKS)])
    bra(0x6100, "bsr", "putdec")
    lea_pc("t_buserr", 0)
    bra(0x6100, "bsr", "puts")
    ins("move.w buserrs,d0", [0x3039, hi(V_BUSERR), lo(V_BUSERR)])
    bra(0x6100, "bsr", "putdec")
    lea_pc("t_end", 0)
    bra(0x6100, "bsr", "puts")
    a.label("exit")
    ins("move.b #0,$%06X ; end" % EXIT, [0x13FC, 0x0000, hi(EXIT), lo(EXIT)])
    bra(0x6000, "bra", "exit")

    # timer interrupt: count it
    a.label("timer")
    ins("addq.w #1,ticks", [0x5279, hi(V_TICKS), lo(V_TICKS)])
    ins("rte", [0x4E73])

    # bus error: count it, drop the 7-word frame and continue at resume_at
    a.label("buserr")
    ins("addq.w #1,buserrs", [0x5279, hi(V_BUSERR), lo(V_BUSERR)])
    ins("lea 14(a7),a7", [0x4FEF, 14])
    ins("movea.l resume_at,a0", [0x2079, hi(V_RESUME), lo(V_RESUME)])
    ins("jmp (a0)", [0x4ED0])

    # any other exception
    a.label("fatal")
    lea_pc("t_fatal", 0)
    bra(0x6100, "bsr", "puts")
    bra(0x6000, "bra", "exit")

    # puts: print the string at a0
    a.label("puts")
    ins("move.b (a0)+,d2", [0x1418])
    bra(0x6700, "beq", "puts_end")
    bra(0x6100, "bsr", "putc")
    bra(0x6000, "bra", "puts")
    a.label("puts_end")
    ins("rts", [0x4E75])

    # putc: print d2.b when the serial port is ready
    a.label("putc")
    ins("btst #0,$%06X" % SERIAL_STATUS, [0x0839, 0, hi(SERIAL_STATUS), lo(SERIAL_STATUS)])
    bra(0x6700, "beq", "putc")
    ins("move.b d2,$%06X" % SERIAL_DATA, [0x13C2, hi(SERIAL_DATA), lo(SERIAL_DATA)])
    ins("rts", [0x4E75])

    # putdec: print d0.w as an unsigned decimal number
    a.label("putdec")
    ins("moveq #0,d1", [0x7200])
    ins("andi.l #$FFFF,d0", [0x0280, 0x0000, 0xFFFF])
    a.label("putdec_div")
    ins("divu #10,d0", [0x80FC, 10])
    ins("swap d0", [0x4840])
    ins("move.w d0,-(a7) ; remainder", [0x3F00])
    ins("addq.w #1,d1", [0x5241])
    ins("clr.w d0", [0x4240])
    ins("swap d0 ; quotient", [0x4840])
    ins("tst.l d0", [0x4A80])
    bra(0x6600, "bne", "putdec_div")
    a.label("putdec_out")
    ins("move.w (a7)+,d2", [0x341F])
    ins("addi.b #'0',d2", [0x0602, 0x0030])
    bra(0x6100, "bsr", "putc")
    ins("subq.w #1,d1", [0x5341])
    bra(0x6600, "bne", "putdec_out")
    ins("rts", [0x4E75])

    a.label("hello")
    a.text('dc.b "TB-1 test ROM",10,0', "TB-1 test ROM\n")
    a.label("t_ticks")
    a.text('dc.b "ticks=",0', "ticks=")
    a.label("t_buserr")
    a.text('dc.b " bus errors=",0', " bus errors=")
    a.label("t_end")
    a.text('dc.b 10,"done",10,0', "\ndone\n")
    a.label("t_fatal")
    a.text('dc.b "unexpected exception",10,0', "unexpected exception\n")


def main():
    out = sys.argv[1]
    a = Asm()
    program(a)  # pass 1: labels
    a2 = Asm()
    a2.labels = a.labels
    a2.pass_ = 2
    program(a2)
    rom = bytearray(ROM_SIZE)
    names = {v: k for k, v in a2.labels.items()}
    lst = []
    for addr, make, src in a2.items:
        words = make()
        for i, w in enumerate(words):
            rom[addr + 2 * i] = w >> 8
            rom[addr + 2 * i + 1] = w & 0xFF
        if addr >= 0x400:
            label = names.get(addr, "")
            lst.append("%06X  %-24s %-12s %s" % (addr, " ".join("%04X" % w for w in words), label, src))
    lst.insert(0, "000000  vectors: 0 SSP=$%06X, 1 PC=start, 2 buserr, %d timer, others fatal" % (STACK_TOP, VECTOR))
    with open(out + "/rom.bin", "wb") as f:
        f.write(rom)
    with open(out + "/rom.lst", "w") as f:
        f.write("\n".join(lst) + "\n")
        f.write("\nRAM: ticks = $%06X (word), buserrs = $%06X (word), resume_at = $%06X (long)\n"
                % (V_TICKS, V_BUSERR, V_RESUME))


if __name__ == "__main__":
    main()
