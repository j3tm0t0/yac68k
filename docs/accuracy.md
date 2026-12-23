# Accuracy

How the core was checked against SingleStepTests/m68000, and the rules it follows where the manuals say nothing. The
short list of differences from the manuals is in the [README](../README.md#differences-from-the-manual).

## Results against SingleStepTests/m68000

[SingleStepTests/m68000](https://github.com/SingleStepTests/m68000) at commit
`64b253116a3de04aaac4346c43680960dc9b67e5` (`v1`, 127 files, 317,500 tests), compared on registers, prefetch words,
memory and the total cycle count of each test. A test also fails if the core writes to an address that is not in the
test's final memory. The bus accesses are counted separately, see [below](#bus-accesses).

The data of a test that starts with the T (trace) bit set stops right after the instruction, without the trace
exception that follows it. The runner runs these tests twice:

1. With T cleared, so that `step()` ends at the instruction boundary. The result is compared with the data's own final
   state and cycle count, and this decides whether the test passes. Only the places that hold T are adjusted: the final
   SR (ORI / EORI to SR from the immediate; unchanged for MOVE to SR, RTE and STOP, which replace the whole SR), the SR
   stacked by an exception that the instruction forces, and the result of MOVE from SR.
2. With T set. This is counted separately, because the expected values are a model of the trace exception, not
   independent data: the data's final state plus a 6-byte frame (the SR after the instruction and the address of the
   next instruction) on the supervisor stack, S set and T cleared, the PC and prefetch words from vector 9 (almost
   always 0, as the tests rarely hold that address in memory), and 34 more cycles (Table 8-14). After an instruction
   that forces an exception (TRAP, TRAPV, CHK, divide by zero) the trace exception follows that exception's processing
   (manual 6.3.8) and stacks its SR and PC (the start of the handler). When the SSP after the instruction is odd (686
   tests), stacking the trace frame takes an address error, whose own frame goes to the same odd SSP: a double fault.
   For these the runner checks that the CPU is halted and that D0-D7, A0-A6, USP and memory are as after the
   instruction, but not the SSP, SR, PC, prefetch words or cycles.

No trace exception follows an address error (the "re" / "we" bus cycles) or an instruction that is not executed: an
illegal instruction, line A / line F or a privilege violation (the last seven bus accesses of the data are the
processing of exception 4, 10, 11 or 8). These tests run once, with T set, and are compared with the data as it is.

| Tests | Count | Pass |
| --- | ---: | ---: |
| Compared (all tests) | 317,500 | 317,500 (100%) |
| - with an address error (the data has "re" / "we" bus cycles) | 55,606 | 55,606 (100%) |
| - without an address error | 261,894 | 261,894 (100%) |
| Run again with the trace exception | 122,838 | 122,838 (100%) |
| - of these, with an odd SSP (double fault) | 686 | 686 (100%) |

Every test passes. Three differences were resolved by following the data: address errors (see
[below](#address-errors)), `LINK A7` and `CHK`. None of them is confirmed by real hardware or by a primary source in
this repository: the only evidence is SingleStepTests/m68000, which was generated with MAME's 68000 core (built from
the microcode).

- `LINK A7` pushes the value of A7 before the decrement, as in the data. The manual's operation
  "SP - 4 -> SP; An -> (SP)" read literally pushes the decremented value (as some emulators do), so the core differs
  from that reading of the manual.
- `CHK`: the condition codes that the manual leaves undefined follow the data: N is set if Dn < 0 and cleared otherwise
  (also when there is no trap), Z is set if Dn = 0, V and C are cleared. The manual gives 40(4/3)+ for the trap
  (Table 8-14). In the data a trap because Dn > bound takes 38 (this is checked first, so it also applies when Dn is
  negative); otherwise a trap because Dn < 0 takes 40, but 38 when the 16-bit subtraction Dn - bound gives a positive
  result (it overflows: Dn is negative and the bound positive). The core follows the data in all of these; the
  38-cycle cases and the N flag without a trap differ from the manual or are not given by it.

## Address errors

The data was generated with MAME's microcoded 68000, and the core follows it for address errors (all 55,606 tests
pass, 27,795 of them with the T bit set at the start: the exception clears T, so no trace exception follows). What the
core does:

- The access to the odd address takes a 4-cycle bus cycle without AS, then 8 internal cycles, the 7 writes of the
  frame, the vector and the 2 prefetches with 2 internal cycles between them: 58 cycles from the faulting access, not
  the manual's 50.
- The stacked PC is the start of the instruction + 2 + 2 per word fetched so far (extension words, and the next
  instruction for a MOVE to -(An), which prefetches before it writes), except: + 0 instead of the first + 2 for an
  access to a (d16, An), (d8, An, Xn), (d16, PC) or (d8, PC, Xn) operand itself (this does not carry over to an access
  to another operand: MOVE.W (d16, An),-(An) stacks + 6 for an odd -(An), extension word and prefetch); + 4 for a word
  -(An) operand, ADDX / SUBX -(An), CMPM, MOVEM (any mode), UNLK and a MOVE write to (An) or (An)+ (a MOVE write to
  another mode, -(An) included, uses + 2 whatever the source mode); DBcc stacks the start + 4, JSR its return address,
  BSR the (odd) branch target; other branches (Bcc, JMP, RTS, RTR, RTE) the start + 2.
- The I/N bit of the status word is 0, also for a branch to an odd address. A MOVE.W to -(An) stacks the next
  instruction (already prefetched) as IR and in the upper bits of the status word.
- An after a faulting (An)+ or -(An) operand: a word access has already changed An. A long (An)+ has not; a long
  -(An) has (An - 4), except that ADDX / SUBX -(An) and MOVE.L to -(An) leave An unchanged. A MOVE write to (An)+
  and MOVEM leave An unchanged. CMPM: a fault on Ay moves Ay by 2 (also for a long), a fault on Ax leaves Ax (Ay has
  moved by the size).
- A taken DBcc does not decrement Dn when the branch target is odd. The core does the same when the counter expires
  and the branch target (read once and discarded) is odd; the data has no such case.
- MOVE.L with a faulting write leaves the flags half set: with a register or immediate source, (An) and (An)+ do not
  change them, (d16, An) and (d8, An, Xn) set N and Z from the upper word and keep V and C, and the other modes set
  the flags as usual; with a memory source, N and Z come from the low word for (An), (An)+ and (xxx).l, from the high
  word for the other modes, and V and C are cleared.

Bus errors use the same exception processing (8 internal cycles and the same stacked PC and IR) after the faulting bus
cycle. A byte -(An) operand or MOVE.B to -(An) is treated like the word one there, and ABCD / SBCD -(An) like ADDX /
SUBX -(An). A bus error on either fetch at a branch target stacks what an odd branch target would (on the fetches of
an exception handler, the handler's address). A bus error on an access that has no address-error case of its own (a
byte access, an even address where only an odd one is in the data, or an instruction fetch) stacks the last value that
the rules above set up during the instruction so far, and the start + 2 + 2 per word fetched if none was set up. A
MOVE memory destination and the push of PEA start afresh (they are not accesses to the earlier operand). For example,
ADD.W D0,(d16,A0) stacks the start + 2 for a bus error on its write and ADD.W (d16,A0),D0 for one on its prefetch (the
value of the (d16, An) operand), and ADD.W D0,(A0) the start + 4 on its write (opcode and prefetch). The address
register and MOVE.L flag rules above are applied only for odd addresses, so after a bus error An and the flags can
differ from an address error at the same point. The data has no bus errors and no odd stack pointer (pushes by BSR,
JSR, PEA, LINK or exception processing), so these cases are not tested against it. An odd vector in exception
processing stacks the vector - 4 with I/N = 1 (with the same cycles as every address error).

What BSR, JSR, PEA and LINK do with an odd stack pointer is inferred, not covered by the data. With an even stack
pointer, the data shows that they push the high word (at SP - 4) first, and which accesses come before the push: for
JSR the first word at the target, for PEA the prefetch, except that it comes after the push with an absolute address.
[YACHT](https://gist.github.com/cbmeeks/e759c7061d61ec4ac354a7df44a4a8f1), a cycle table that names Motorola's manuals
and US patent 4,325,121 as its basis, lists the same order. So the core reports the address error at SP - 4, after
those accesses. The rest is only what the core does: A7 already holds SP - 4 in the handler, and PEA stacks the
start + 2 + 2 per word fetched before the push (the push is not an access to the operand): + 4 for (An) (prefetch)
and (xxx).w (extension word), + 6 for (xxx).l (two extension words) and for the modes with a displacement or an index
(extension word and prefetch).

## Bus accesses

The data lists the bus cycles of each test. The runner records every access of the core and compares them at two
levels, apart from the pass counts above:

- Order: the same accesses in the same order, each with the same direction, address, size, function code and data.
- Timing: also each access starts at the same cycle, and the total cycle count is the same.

The core never puts the access that causes an address error on the bus (on the 68000, AS is not asserted), so the
data's "re" / "we" cycles are left out of the order and count as 4 cycles without an access in the timing.

As above, a test that a trace exception follows runs with T cleared for this comparison (with the T bit cleared in the
SR that the data writes), and again with T set. For the second run the accesses of the trace exception are added in the
order that the other exceptions have in the data (a model); after a double fault there must be no further access, and
the total cycle count is not compared.

| Tests | Compared | Order | Timing |
| --- | ---: | ---: | ---: |
| Without an address error | 261,894 | 261,271 (99.8%) | 261,271 (99.8%) |
| With an address error | 55,606 | 55,606 (100%) | 55,606 (100%) |
| Run again with the trace exception | 122,838 | 122,521 (99.7%) | 122,521 (99.7%) |

Every test of 126 of the 127 files passes at both levels. The exception is `TRAPV`: when the trap is taken from user
mode (623 tests, and 317 of the runs with the trace exception), the data has the supervisor program function code (6)
on the prefetch before the exception, the core the user one (2). The core keeps the user function code, because that
prefetch belongs to the instruction as we read the manual, which sets the S bit during exception processing (6.1.3,
6.2). The README of SingleStepTests/m68000 says that its `TRAPV` tests are not verified and that something about them
seems to depend on the S bit.

SingleStepTests has no interrupts. The core stacks the low word of the PC, runs the interrupt acknowledge cycle, then
stacks the rest of the frame and reads the vector, as in Figure 5-11 of the manual. The order of the rest (SR, then the
high word of the PC) is that of the other exceptions in the data, and the positions of the idle cycles are an
approximation that gives the manual's total (44, Table 8-14).
