#!/bin/sh
# Evaluates a program from the README trial (docs/release.md, README trial) against the reference emulator.
#
#   tests/trial/evaluate.sh <trial program> [<its source files>...]
#
# Builds the ROM and the reference from this checkout, runs both programs with the same arguments and compares the
# output. With source files, it also lists the lines that call setFastPage() and loadState(), which the evaluator
# reads to check that RAM and ROM are fast pages and that the state is loaded into a new Cpu.
set -eu

[ $# -ge 1 ] || { echo "usage: $0 <trial program> [<source files>...]" >&2; exit 2; }
trial=$1
shift
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

python3 "$root/tests/trial/make_rom.py" "$work"
${CXX:-c++} -std=c++11 -O2 -I"$root/include" "$root"/src/*.cpp "$root/tests/trial/reference.cpp" -o "$work/reference"

status=0
# 3000: the CPU waits in STOP; 7000: it does not (the bus error and the printing); 1500: before the timer starts;
# 1000000: after the end (the end is the save point)
for args in "" "--state-check 3000" "--state-check 7000" "--state-check 1500" "--state-check 1000000"; do
    # shellcheck disable=SC2086
    "$work/reference" "$work/rom.bin" $args >"$work/want" 2>/dev/null
    # shellcheck disable=SC2086
    if ! "$trial" "$work/rom.bin" $args >"$work/got" 2>"$work/stderr"; then
        echo "FAIL ($args): exit status $?"
        status=1
    elif cmp -s "$work/want" "$work/got"; then
        echo "ok   board rom.bin $args"
    else
        echo "FAIL board rom.bin $args"
        diff "$work/want" "$work/got" || true
        status=1
    fi
done

if [ $# -gt 0 ]; then
    echo
    echo "Calls to read (fast pages for RAM and ROM; loadState() into a new Cpu):"
    grep -n 'setFastPage\|loadState\|Cpu[ (]' "$@" || echo "  none found"
fi
exit $status
