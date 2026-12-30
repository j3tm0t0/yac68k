#!/bin/sh
# Measure the line and branch coverage of src/ and include/ and the executed opcodes, for the unit tests alone and for
# the unit tests + SingleStepTests/m68000, and compare what is not covered with tests/coverage/gaps.txt.
#
#   tests/coverage/run.sh SST_DIR [BUILD_DIR]     (BUILD_DIR default: build-coverage)
#
# With COVERAGE_ALLOW_GAPS set, gaps that differ from gaps.txt are only a warning.
# SST_DIR is the checkout made by tests/sst/fetch.sh. The report is written to BUILD_DIR/report.
# The numbers depend on the LLVM version, so gaps.txt holds for LLVM 18 (as in CI) only. Other tools can be given
# with CXX, LLVM_COV and LLVM_PROFDATA, but then the comparison with gaps.txt is not meaningful.
set -eu

CXX=${CXX:-clang++-18}
LLVM_COV=${LLVM_COV:-llvm-cov-18}
LLVM_PROFDATA=${LLVM_PROFDATA:-llvm-profdata-18}

case $("$LLVM_COV" --version) in
*"LLVM version 18."*) ;;
*) echo "warning: not LLVM 18, the comparison with gaps.txt is not meaningful" >&2 ;;
esac

sst=
build=
for arg in "$@"; do
    case $arg in
    -*) echo "unknown option $arg" >&2; exit 2 ;;
    *) if [ -z "$sst" ]; then sst=$arg; elif [ -z "$build" ]; then build=$arg; else echo "too many arguments" >&2; exit 2; fi ;;
    esac
done
if [ -z "$sst" ]; then
    echo "usage: $0 SST_DIR [BUILD_DIR]" >&2
    exit 2
fi
root=$(cd "$(dirname "$0")/../.." && pwd)
sst=$(cd "$sst" && pwd)
mkdir -p "${build:=$root/build-coverage}"
build=$(cd "$build" && pwd)
report=$build/report
if [ -n "$(ls -A "$build")" ] && ! grep -qs '^YAC68K_COVERAGE:BOOL=ON' "$build/CMakeCache.txt"; then
    echo "$build is not empty and not a build directory of this script" >&2
    exit 1
fi
rm -rf "$report" "$build/data"
mkdir -p "$report"

# The counters are inserted before optimization, so -O1 changes only the run time
cmake -S "$root" -B "$build" -DCMAKE_CXX_COMPILER="$CXX" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS=-O1 \
    -DYAC68K_COVERAGE:BOOL=ON -DYAC68K_BUILD_EXAMPLES=OFF -DYAC68K_SST_DIR="$sst" \
    -DYAC68K_WITH_68010=ON -DYAC68K_WITH_68020=ON -DYAC68K_WITH_68030=ON -DYAC68K_WITH_68040=ON -DYAC68K_WITH_68060=ON
cmake --build "$build" --parallel 4

# Only table_thread_test has atomic counters (CMakeLists.txt). Another program that can start threads would lose counts
threads=
for program in "$build"/yac68k_*; do
    if [ ! -f "$program" ] || [ ! -x "$program" ]; then continue; fi
    symbols=$(nm -u "$program") # a failure of nm ends the script
    case $symbols in
    *pthread_create* | *thrd_create* | *_M_start_thread*) threads="$threads ${program##*/}" ;;
    esac
done
if [ "$threads" != " yac68k_table_thread_test" ]; then
    echo "programs that can start threads:$threads, expected: yac68k_table_thread_test" >&2
    echo "link a new one with yac68k_atomic_counters instead of yac68k, and add it here (docs/testing.md, Coverage)" >&2
    exit 1
fi

# $1: name of the set, rest: ctest arguments
run() {
    dir=$build/data/$1
    mkdir -p "$dir"
    shift
    (cd "$build" && LLVM_PROFILE_FILE="$dir/%p.profraw" YAC68K_OPCODE_DIR="$dir" ctest --output-on-failure "$@")
}
# In parallel: every process writes files of its own (%p, the process ID)
grep -m 1 '^model name' /proc/cpuinfo 2> /dev/null || true # the time that the tests take depends much on it
run unit -E '^sst$' --no-tests=error --parallel "$(getconf _NPROCESSORS_ONLN)"
run sst -R '^sst$' --no-tests=error

for model in 68000 68010 68020 68030 68040 68060; do
    LLVM_PROFILE_FILE=/dev/null "$build/yac68k_opcode_test" --list $model > "$build/data/opcodes-$model.txt"
done

# The test programs, as arguments of llvm-cov
objects=
for program in "$build"/yac68k_*_test "$build"/yac68k_sst_runner; do
    objects="$objects -object $program"
done
objects=${objects# -object }

# $1: exit status, rest: the LLVM command that failed. The shell adds 128 to the number of a signal
failed() {
    status=$1
    shift
    echo "failed with exit status $status: $*" >&2
    exit "$status"
}

# $1: name of the set, rest: directories with its data
cover() {
    set_name=$1
    shift
    profraw=
    for d in "$@"; do profraw="$profraw $d/*.profraw"; done
    # shellcheck disable=SC2086 # word splitting intended; the paths of the build directory must not contain spaces
    "$LLVM_PROFDATA" merge -o "$build/data/$set_name.profdata" $profraw || failed $? "$LLVM_PROFDATA merge ($set_name)"
    # -dump names the functions with "mismatched data", whose counts llvm-cov drops. That is harmless for functions of
    # the test programs and for hash 0 (an inline function of the header that one of the programs does not use), but
    # it would falsify the result for a function of the core. Use -dump only with one thread: "llvm-cov report -dump"
    # writes the messages from several threads without a lock, which garbles them and crashes or hangs it at times.
    # shellcheck disable=SC2086
    "$LLVM_COV" show $objects -instr-profile="$build/data/$set_name.profdata" -show-branches=count -show-expansions \
        -show-instantiations=false -dump -num-threads=1 "$root/src" "$root/include" \
        > "$report/$set_name.txt" 2> "$build/data/dump.txt" || {
        status=$?
        tail -n 40 "$build/data/dump.txt" >&2
        failed $status "$LLVM_COV show -dump ($set_name)"
    }
    if grep 'hash-mismatch.*4m68k' "$build/data/dump.txt" | grep -v 'hash = 0x0$'; then
        echo "coverage data does not match the programs" >&2
        exit 1
    fi
    # shellcheck disable=SC2086
    "$LLVM_COV" show $objects -instr-profile="$build/data/$set_name.profdata" -show-branches=count -show-expansions \
        -show-instantiations=false -format=html -output-dir="$report/$set_name-html" "$root/src" "$root/include" ||
        failed $? "$LLVM_COV show -format=html ($set_name)"
}
cover unit "$build/data/unit"
cover unit+sst "$build/data/unit" "$build/data/sst"

python3 "$root/tests/coverage/report.py" --root "$root" --data "$build/data" --report "$report" \
    --gaps "$root/tests/coverage/gaps.txt" ${COVERAGE_ALLOW_GAPS:+--allow-gaps}
