#!/usr/bin/env python3
"""List the combinations of instruction, size and addressing mode that no test executed to the end.

    tests/coverage/run.sh SST_DIR [BUILD_DIR]
    tests/coverage/combinations.py [BUILD_DIR]     (default: build-coverage)

A combination is an instruction form of tests/opcode_map.h with its addressing mode ((xxx).W, (xxx).L, the PC relative
modes and #<data> count separately); for MOVE with both modes; for Bcc with the condition and the kind of displacement
(word, even byte, odd byte); for a register shift with the kind of count. Register numbers, conditions of Scc and DBcc,
and immediate data in the opcode do not count.

Run by hand, for example after an update of the test data: tests/bus_order_test.cpp has the combinations that
SingleStepTests do not execute, and the list for "sst" shows whether that is still true. Two opcodes of one combination
run the same code with other registers, so the opcode count of the coverage report is much higher than needed.
"""
import collections
import pathlib
import sys

MODES = ["Dn", "An", "(An)", "(An)+", "-(An)", "(d16,An)", "(d8,An,Xn)"]
MODES7 = ["(xxx).W", "(xxx).L", "(d16,PC)", "(d8,PC,Xn)", "#<data>"]
CONDITIONS = "RA SR HI LS CC CS NE EQ VC VS PL MI GE LT GT LE".split()
# Forms without an effective address, by the start of the name. Every such form must be in one of the lists, and every
# name in the lists must belong to a form: otherwise the script stops
ONE_KIND = ("ORI to", "ANDI to", "EORI to", "MOVEP", "SWAP", "EXT", "TRAP", "LINK", "UNLK", "MOVE to USP",
            "MOVE from USP", "RESET", "NOP", "STOP", "RTE", "RTS", "RTR", "DBcc", "MOVEQ", "CMPM", "EXG")
TWO_MODES = ("ADDX", "SUBX", "ABCD", "SBCD")  # Dn,Dn or -(An),-(An): bit 3
SHIFTS = ("ASR.", "ASL.", "LSR.", "LSL.", "ROXR.", "ROXL.", "ROR.", "ROL.")
BRANCH = "BRA/BSR/Bcc"


def combination(op, ea, name):
    if ea:
        mode, reg = op >> 3 & 7, op & 7
        return name, MODES[mode] if mode < 7 else MODES7[reg]
    if name == BRANCH:
        low = op & 0xFF
        return f"B{CONDITIONS[op >> 8 & 15]}", "word" if low == 0 else "odd byte" if low & 1 else "even byte"
    if name.startswith(TWO_MODES):
        return name, "-(An),-(An)" if op & 8 else "Dn,Dn"
    if name.startswith(SHIFTS):
        return name, "count in Dn" if op & 0x20 else "immediate count"
    if name.startswith(ONE_KIND):
        return name, ""
    sys.exit(f"{name} has no effective address: add it to one of the lists in {__file__}")


def main():
    root = pathlib.Path(__file__).resolve().parents[2]
    data = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else root / "build-coverage") / "data"
    if len(sys.argv) > 2:
        sys.exit(__doc__)
    if not (data / "opcodes.txt").is_file():
        sys.exit(f"{data}/opcodes.txt is missing: run tests/coverage/run.sh first\n\n{__doc__}")
    opcodes = collections.defaultdict(list)
    names = set()  # of the forms without an effective address
    for line in (data / "opcodes.txt").read_text().splitlines():
        op, ea, name = (line.split(" ", 2) + [""])[:3]
        if ea not in ("ea", "-"):
            sys.exit(f"{data}/opcodes.txt is from another version: run tests/coverage/run.sh again")
        opcodes[combination(int(op, 16), ea == "ea", name)].append(int(op, 16))
        if ea == "-":
            names.add(name)
    for start in (*ONE_KIND, *TWO_MODES, *SHIFTS, BRANCH):
        if not any(name.startswith(start) for name in names):
            sys.exit(f"no instruction without an effective address starts with \"{start}\": "
                     f"correct the list in {__file__}")

    executed = {}
    for name in ("sst", "unit"):
        files = sorted((data / name).glob("*.ops"))
        if not files:
            sys.exit(f"{data / name}: no .ops files")
        done = set()
        for path in files:
            text = path.read_text()
            if len(text) != 65536:
                sys.exit(f"{path}: {len(text)} opcodes")
            done.update(op for op, c in enumerate(text) if c == "2")
        executed[name] = done
    executed["unit+sst"] = executed["sst"] | executed["unit"]

    for name, done in executed.items():
        missing = {c: ops for c, ops in opcodes.items() if not done.intersection(ops)}
        print(f"{name}: {len(missing)} of {len(opcodes)} combinations not executed to the end")
        for (form, mode), ops in missing.items():
            print(f"  {form} {mode}".rstrip() + f" ({ops[0]:04x}" + (f" and {len(ops) - 1} more)" if ops[1:] else ")"))


if __name__ == "__main__":
    main()
