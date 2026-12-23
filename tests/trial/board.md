# The TB-1 board

TB-1 is an invented single-board computer with an MC68000. Write an emulator for it in C++ with the yac68k library.

## Memory map

| Address | Size | What |
|---|---|---|
| `$000000`-`$00FFFF` | 64 KB | ROM, from the file `rom.bin`. Reads only: a write gives a bus error. |
| `$100000`-`$13FFFF` | 256 KB | RAM. It is all zeros at power-on. |
| `$E00001` | byte, write | Serial port data: writing a byte prints it on standard output. |
| `$E00003` | byte, read | Serial port status: always `$01` (bit 0 = ready to send). |
| `$E00010` | word, write | Timer period P in CPU cycles. Writing it starts the timer. |
| `$E00013` | byte, write | Timer interrupt vector V. |
| `$E00020` | byte or word, write | End: the emulation stops after the instruction that writes here. |

Every other access gives a bus error: other addresses, and other sizes or directions at the addresses above (for
example a word at `$E00012`, a byte at `$E00010`, or a read of `$E00001`). A long-word access is two word accesses,
and each is handled as above. RAM and ROM have no wait states.

## Timing

All times are values of the CPU's cycle counter (`cycles()`), which starts at 0 and includes the reset.

- The emulator starts the CPU with a reset.
- The timer is looked at between instructions. The first deadline is the cycle count after the instruction that wrote
  P, plus P. At the first instruction boundary where the cycle count has reached a deadline, the timer requests
  interrupt level 4 and the next deadline is P cycles after the one just reached.
- When the CPU acknowledges the level 4 interrupt, the timer gives vector V and drops its request. Before the ROM
  writes V, V is 15 (the uninitialized interrupt vector).
- A period of 0 stops the timer. Writing P while the timer runs starts it again with the new period.
- If several deadlines have passed at one boundary, the timer requests once and the next deadline moves by P once.
- The timer has one request, not a count. Writing P does not change it. While the interrupt mask blocks it, it stays,
  and later deadlines add nothing.
- While the CPU waits in STOP, time passes as the CPU counts it: do not skip ahead to the next deadline.

## The program

`board rom.bin` runs the ROM until it writes to `$E00020`. Then it prints `cycles=` and the cycle count in decimal,
on a line of its own, after what the ROM printed.

`board rom.bin --state-check N`, with N in decimal:

1. Runs the ROM until the cycle count first reaches N at an instruction boundary. If the ROM ends first, the end is
   the save point.
2. Saves the CPU state, the RAM and the timer (with its next deadline and a pending request).
3. Runs to the end, as without `--state-check`.
4. Makes a new CPU and a new board, loads the saved state into them, and runs them to the end.
5. Prints what step 3 printed, the `cycles=` line of step 3, and then `state ok` on a line of its own if the output
   after the save point and the final cycle count are the same in steps 3 and 4. Otherwise it prints `state differs`.

Map RAM and ROM so that the CPU reads them (and writes RAM) without calling your bus functions.

## Files

- `rom.bin`: the 64 KB ROM.
- `rom.lst`: a listing of the program in the ROM, for debugging.
