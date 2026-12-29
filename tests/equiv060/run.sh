#!/usr/bin/env bash
# Compares the 68060 of a source tree with that of yac68k 1.2.1: see equiv060.cpp.
#
#   tests/equiv060/run.sh TREE [SEEDS] [JOBS]
#
# TREE: the source tree to test (its working files, committed or not). SEEDS: how many random programs (2000).
# JOBS: processes at a time (the number of processors). Exit status 1 if the two differ; then the first
# difference is shown: seed, slice, and what is not the same. 2 if something else failed, such as a build.
#
#   FIRST=N       the first seed (0): other seeds are other programs
#   BASE=REV      compare with this tag or commit of the repository of this script instead of v1.2.1
#   BUILD=DIR     where to build (build-equiv060 in the repository of this script). Not for two runs at a time
#   CXX=...       the compiler of both; CMAKE_ARGS: more options for both, such as -DCMAKE_CXX_FLAGS=-mcpu=cortex-a76
#   PC=1          Cpu::pc() inside the Bus calls too
#   REGS=1        the registers and translate() inside the Bus calls too. The library does not promise when an instruction
#                 changes them, so a difference that only this shows need not be an error
#   LIMIT=600     seconds (to 1000000) for one process of at most 50 seeds. A tree that takes longer is a difference
#   STOP=1        no more seeds after a difference or a failure
#
# tests/equiv060/run.sh stats [SEEDS]: what the programs of so many seeds (200) do.
set -eu -o pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
[ $# -ge 1 ] || { sed -n '2,21s/^# \{0,1\}//p' "$0"; exit 2; }
OUT= compared=
# Where this script ends for another reason than a comparison, it has the status 0 or 2
finish() {
    local status=$?
    [ -z "$OUT" ] || rm -r "${OUT:?}" || status=2
    [ "$status" = 0 ] || [ -n "$compared" ] || status=2
    exit "$status"
}
trap finish EXIT
seeds=${2:-2000}
jobs=${3:-$(getconf _NPROCESSORS_ONLN)}
first=${FIRST:-0}
limit=${LIMIT:-600}
for n in "$seeds" "$jobs" "$first" "$limit"; do
    case $n in
    *[!0-9]* | "" | 0?* | ??????????????*) echo "SEEDS, JOBS, FIRST and LIMIT have to be decimal numbers"; exit 2 ;;
    esac
done
[ "$seeds" -ge 1 ] && [ "$jobs" -ge 1 ] && [ "$limit" -ge 1 ] && [ "$limit" -le 1000000 ] || {
    echo "SEEDS, JOBS and LIMIT (at most 1000000) have to be at least 1"; exit 2; }
base=${BASE:-v1.2.1}
build=${BUILD:-$repo/build-equiv060}
mkdir -p "$build"
build=$(cd "$build" && pwd)

# $1: name, $2: source tree. Always in a new directory: an old one can have objects, archives and settings that do not
# belong to the sources and options of now
make_library() {
    rm -rf "${build:?}/${1:?}"
    # shellcheck disable=SC2086
    { cmake -S "$2" -B "$build/$1" -DCMAKE_BUILD_TYPE=Release -DYAC68K_WITH_68060=ON -DYAC68K_BUILD_TESTS=OFF \
        -DYAC68K_BUILD_EXAMPLES=OFF ${CXX:+-DCMAKE_CXX_COMPILER="$CXX"} ${CMAKE_ARGS:-} &&
      cmake --build "$build/$1" --parallel "$jobs" --target yac68k yac68k_fpu_060
    } > "$build/$1.log" 2>&1 || { cat "$build/$1.log"; echo "the build of $2 failed"; exit 2; }
}
make_program() {
    rm -f "${build:?}/equiv060-${1:?}"
    "${CXX:-c++}" -std=c++11 -O2 -Wall -Wextra -DYAC68K_WITH_68060 -I "$2/include" -I "$here" "$here/equiv060.cpp" \
        "$build/$1/libyac68k.a" "$build/$1/libyac68k_fpu_060.a" -o "$build/equiv060-$1" >> "$build/$1.log" 2>&1 ||
        { cat "$build/$1.log"; echo "the build with $2 failed"; exit 2; }
}

# The library of the base is kept: its sources are those of a commit. Built again with another compiler, version of it or
# options. CMake takes those of CXXFLAGS too
version=$("${CXX:-c++}" --version) || { echo "${CXX:-c++} --version failed"; exit 2; }
commit=$(git -C "$repo" rev-parse "$base^{commit}")
name=base-$(echo "$commit" | cut -c1-12)
source=$build/src-$commit made="$commit ${CXX:-} ${CMAKE_ARGS:-}
CXXFLAGS ${CXXFLAGS:-}
$version"
if [ ! -e "$build/$name.made" ] || [ "$made" != "$(cat "$build/$name.made")" ]; then
    rm -rf "${build:?}/$name.made" "${source:?}"
    mkdir "$source"
    git -C "$repo" archive "$commit" | tar -x -f - -C "$source"
    make_library "$name" "$source"
    echo "$made" > "$build/$name.made"
fi
make_program "$name" "$source"
if [ "$1" = stats ]; then
    [ $# -ge 2 ] || seeds=200
    "$build/equiv060-$name" -s "$first" "$seeds"
    exit 0
fi
tree=$(cd "$1" && pwd)
other=test-$(printf %s "$tree" | cksum | cut -d " " -f 1)
make_library "$other" "$tree"
make_program "$other" "$tree"

A="$build/equiv060-$name" B="$build/equiv060-$other"
STOP=${STOP:-} OPTIONS="${PC:+-p }${REGS:+-g}" END=$(( first + seeds )) CHUNK=$(( seeds / (jobs * 8) + 1 ))
[ "$CHUNK" -le 50 ] || CHUNK=50
OUT=$(mktemp -d "$build/out.XXXXXX")
export A B STOP OPTIONS END CHUNK OUT LIMIT=$limit
# A command that ends after LIMIT seconds (there is no timeout(1) on macOS)
limited() { perl -e 'alarm shift; exec @ARGV or exit 127' "$LIMIT" "$@"; }
export -f limited
command -v perl > /dev/null || { echo "perl is missing"; exit 2; }
start=$(date +%s)
# Both programs for a chunk of seeds from $1 on
one() {
    [ -z "$STOP" ] || { [ ! -e "$OUT/differs" ] && [ ! -e "$OUT/failed" ]; } || return 0
    local s=$1 n=$CHUNK a b
    [ $(( s + n )) -le "$END" ] || n=$(( END - s ))
    a=$OUT/$s.a b=$OUT/$s.b
    limited "$A" $OPTIONS "$s" "$n" > "$a" 2>&1 || failed "the base failed: seeds $s, $n: exit status $?"
    limited "$B" $OPTIONS "$s" "$n" > "$b" 2>&1 || {
        local status=$?
        case $status in
        2 | 126 | 127) # equiv060 has 2 when it cannot begin or write its output
            failed "the program of the tree did not run or could not write its output: seeds $s, $n: exit status $status: $(tail -n 1 "$b")" ;;
        *) differs "seeds $s, $n: exit status $status of the tree" ;;
        esac
    }
    # The base has to give one line for every seed: two programs that both stop early would be the same
    awk -v s="$s" -v n="$n" '
        $1 !~ /^[0-9]+$/ || $1 != s + NR - 1 || $3 !~ /^192$/ || $4 !~ /^[0-9]+$/ || NF != 4 { bad = 1 }
        length($2) != 16 || $2 ~ /[^0-9a-f]/ { bad = 1 }
        { c += $4 } END { print NR, c; exit bad || NR != n }' "$a" > "$OUT/$s.ok" ||
        failed "the base failed: seeds $s, $n: not the lines of these seeds"
    cmp -s "$a" "$b"
    case $? in
    0) rm "${a:?}" "${b:?}" ;;
    1)
        : >> "$OUT/differs" || exit 255
        diff "$a" "$b" | sed -n 's/^< \([0-9]*\) .*/\1/p' > "$OUT/$s.bad"
        [ -s "$OUT/$s.bad" ] || differs "seeds $s, $n: the outputs differ, but not in the line of a seed of the base" ;;
    *) failed "seeds $s, $n: cmp failed" ;;
    esac
}
# A failure says nothing about the 68060 of the tree. If the file cannot be written, xargs stops, and so does this script
failed() { echo "$1" >> "$OUT/failed" || exit 255; }
differs() { echo "$1" >> "$OUT/differs" || exit 255; }
export -f failed differs
export -f one
s=$first
while [ "$s" -lt "$END" ]; do echo "$s"; s=$(( s + CHUNK )); done | xargs -P "$jobs" -n 1 bash -c 'one "$1"' _

total=$(find "$OUT" -name '*.ok' -exec cat {} + | awk '{ n += $1 } END { print n + 0 }')
find "$OUT" -name '*.ok' -exec cat {} + | awk -v t=$(( $(date +%s) - start )) \
    '{ n += $1; c += $2 } END { printf "%d seeds, %.0f million clocks, %d seconds\n", n, c / 1e6, t }'
if [ ! -e "$OUT/differs" ] && [ ! -e "$OUT/failed" ]; then
    [ "$total" = "$seeds" ] || { echo "FAIL: only $total of $seeds seeds ran"; exit 2; }
    echo "PASS"
    exit 0
fi
for f in failed differs; do [ ! -e "$OUT/$f" ] || cat "$OUT/$f"; done
bad=$(find "$OUT" -name '*.bad' -exec cat {} + | sort -n)
if [ -n "$bad" ]; then
    echo "$(echo "$bad" | wc -l | tr -d ' ') seeds differ: $(echo "$bad" | head -20 | tr '\n' ' ')"
    "$here/first.sh" "$A" "$B" "$(echo "$bad" | head -1)" $OPTIONS || true
fi
echo "FAIL"
[ ! -e "$OUT/failed" ] || exit 2
compared=1
exit 1
