#!/bin/sh
# Builds and runs examples/hello.cpp, and in most of them examples/mc68881.cpp, in each supported way of adding yac68k
# to a project. Used by CI.
#
#   tests/consumer/run.sh [WORKDIR]    (default: build-consumer under the repository root)
#
# WORKDIR must not exist or be a directory made by this script (it is emptied first).
#
# 1. add_subdirectory          tests/consumer/CMakeLists.txt
# 2. find_package              cmake --install, then tests/consumer/find_package
# 3. FetchContent              tests/consumer/fetchcontent, from this git repository at HEAD (committed files only)
# 4. yac68k.cmake source list  tests/consumer/sources
# 5. yac68k.mk                 tests/consumer/Makefile
# 6. plain source files        c++ on the command line
#
# It also checks that a program built with RTTI links with a core built without it (tests/consumer/rtti_bus.cpp), and
# that a program does not link with a library that was compiled with another jmp_buf.
set -eu

root=$(cd "$(dirname "$0")/../.." && pwd)
work=${1:-$root/build-consumer}
if [ -e "$work" ] && [ ! -e "$work/.yac68k-consumer" ]; then
    echo "$work exists and was not made by $0; remove it or give another directory" >&2
    exit 1
fi
rm -rf "$work"
mkdir -p "$work"
touch "$work/.yac68k-consumer"
work=$(cd "$work" && pwd)
cxx=${CXX:-c++}

fail() {
    echo "FAILED: $*" >&2
    exit 1
}

# run NAME EXECUTABLE: the example must exit with 0 and print the expected sum
run() {
    echo "== $1"
    out=$("$2") || fail "$1: exit code $? (output: $out)"
    echo "$out"
    case $out in
    *sum=55*) ;;
    *) fail "$1: unexpected output" ;;
    esac
}

# run_fpu NAME EXECUTABLE: examples/mc68881.cpp, linked with the library of the MC68881
run_fpu() {
    echo "== $1, MC68881"
    out=$("$2") || fail "$1: exit code $? (output: $out)"
    [ "$out" = 1.4142135623730950 ] || fail "$1: unexpected output $out"
}

# run_fpu_040 NAME EXECUTABLE: tests/consumer/fpu_040.cpp, linked with the library of the FPU of the MC68040
run_fpu_040() {
    echo "== $1, FPU of the MC68040"
    "$2" || fail "$1: exit code $?"
}

# run_state NAME EXECUTABLE: tests/consumer/fpu_state.cpp, linked with the library of the MC68881 only
run_state() {
    echo "== $1, MC68881 without the CPU"
    out=$("$2") || fail "$1: exit code $? (output: $out)"
    [ "$out" = 12345 ] || fail "$1: unexpected output $out"
}

no_tests() {
    n=$(cd "$1" && ctest -N | sed -n 's/^Total Tests: //p')
    [ "$n" = 0 ] || fail "$1: $n tests were added by yac68k"
}

cmake -S "$root/tests/consumer" -B "$work/subdirectory" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/subdirectory" --parallel 4
no_tests "$work/subdirectory"
run add_subdirectory "$work/subdirectory/consumer"
run_fpu add_subdirectory "$work/subdirectory/consumer_fpu"
run_fpu_040 add_subdirectory "$work/subdirectory/consumer_fpu_040"

cmake -S "$root" -B "$work/lib" -DCMAKE_BUILD_TYPE=Release -DYAC68K_BUILD_TESTS=OFF -DYAC68K_BUILD_EXAMPLES=OFF
cmake --build "$work/lib" --parallel 4
cmake --install "$work/lib" --prefix "$work/prefix"
config=$(find "$work/prefix" -name yac68kConfig.cmake)
[ -n "$config" ] || fail "no yac68kConfig.cmake installed"
cmake -S "$root/tests/consumer/find_package" -B "$work/find_package" -DCMAKE_BUILD_TYPE=Release \
    -Dyac68k_DIR="$(dirname "$config")"
cmake --build "$work/find_package" --parallel 4
run find_package "$work/find_package/consumer"
run_fpu find_package "$work/find_package/consumer_fpu"
run_fpu_040 find_package "$work/find_package/consumer_fpu_040"
run_state find_package "$work/find_package/consumer_state"
# from 1.0 on, another major version is not compatible, newer or older
for other in 2.0 0.1; do
    if cmake -S "$root/tests/consumer/find_package" -B "$work/find_package_$other" -Dyac68k_DIR="$(dirname "$config")" \
        -DYAC68K_REQUIRED_VERSION=$other >"$work/find_package_$other.log" 2>&1; then
        fail "find_package(yac68k $other) accepted the installed version"
    fi
    grep -q "not accepted\|compatible" "$work/find_package_$other.log" ||
        fail "find_package(yac68k $other) failed for another reason: $(cat "$work/find_package_$other.log")"
done

cmake -S "$root/tests/consumer/fetchcontent" -B "$work/fetchcontent" -DCMAKE_BUILD_TYPE=Release \
    -DYAC68K_GIT_REPOSITORY="$root" -DYAC68K_GIT_TAG="$(git -C "$root" rev-parse HEAD)"
cmake --build "$work/fetchcontent" --parallel 4
no_tests "$work/fetchcontent"
[ -z "$(find "$work/fetchcontent" -name "*yac68k_mc68881.a")" ] ||
    fail "FetchContent: built the MC68881, which nothing uses"
run FetchContent "$work/fetchcontent/consumer"

cmake -S "$root/tests/consumer/sources" -B "$work/sources" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/sources" --parallel 4
run yac68k.cmake "$work/sources/consumer"
run_fpu yac68k.cmake "$work/sources/consumer_fpu"
run_fpu_040 yac68k.cmake "$work/sources/consumer_fpu_040"
run_state yac68k.cmake "$work/sources/consumer_state"

make -C "$root/tests/consumer" CONSUMER="$work/make/consumer"
run yac68k.mk "$work/make/consumer"
run_fpu yac68k.mk "$work/make/consumer_fpu"
run_fpu_040 yac68k.mk "$work/make/consumer_fpu_040"

mkdir -p "$work/plain"
"$cxx" -std=c++11 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -I"$root/include" \
    "$root/src/m68k.cpp" "$root/src/m68k_state.cpp" "$root/examples/hello.cpp" -o "$work/plain/consumer"
run "plain source files" "$work/plain/consumer"
# Here with the 68040, so that the program runs FP instructions
"$cxx" -std=c++11 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -DYAC68K_WITH_68040 -I"$root/include" \
    "$root/src/m68k.cpp" "$root/src/m68k_state.cpp" "$root/src/fpu_arith.cpp" "$root/src/fpu_registers.cpp" \
    "$root/src/fpu_040.cpp" "$root/src/fpu_040_frame.cpp" "$root/src/m68040_fpu.cpp" \
    "$root/tests/consumer/fpu_040.cpp" -o "$work/plain/consumer_fpu_040"
run_fpu_040 "plain source files" "$work/plain/consumer_fpu_040"

echo "== a program with RTTI and a core without it"
"$cxx" -std=c++11 -O2 -fno-exceptions -fno-rtti -I"$root/include" -c "$root/src/m68k.cpp" -o "$work/plain/m68k_nortti.o"
"$cxx" -std=c++11 -O2 -fno-exceptions -fno-rtti -I"$root/include" -c "$root/src/m68k_state.cpp" \
    -o "$work/plain/m68k_state_nortti.o"
"$cxx" -std=c++11 -O2 -Wall -Wextra -Werror -I"$root/include" "$root/tests/consumer/rtti_bus.cpp" \
    "$work/plain/m68k_nortti.o" "$work/plain/m68k_state_nortti.o" -o "$work/plain/rtti_bus" ||
    fail "a program with RTTI did not link with a core without it (does Bus have a virtual function defined out of line?)"
"$work/plain/rtti_bus" || fail "rtti_bus"

echo "== a library built with other settings"
echo 'typedef long jmp_buf[1000];' >"$work/plain/other_setjmp.h"
"$cxx" -std=c++11 -I"$root/include" -c "$root/src/m68k.cpp" -o "$work/plain/m68k.o"
"$cxx" -std=c++11 -I"$root/include" -c "$root/src/m68k_state.cpp" -o "$work/plain/m68k_state.o"
"$cxx" -std=c++11 -I"$root/include" -I"$work/plain" -DYAC68K_SETJMP_HEADER='"other_setjmp.h"' \
    -c "$root/examples/hello.cpp" -o "$work/plain/hello.o"
if "$cxx" "$work/plain/m68k.o" "$work/plain/m68k_state.o" "$work/plain/hello.o" -o "$work/plain/mismatch" \
    >"$work/plain/link.log" 2>&1; then
    fail "a program linked with a library that has another jmp_buf"
fi
grep LibraryBuiltWithOtherSettings "$work/plain/link.log" ||
    fail "the linker failed for another reason: $(cat "$work/plain/link.log")"
echo "all consumers OK"
