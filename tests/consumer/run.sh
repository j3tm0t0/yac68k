#!/bin/sh
# Builds and runs examples/hello.cpp in each supported way of adding yac68k to a project. Used by CI.
#
#   tests/consumer/run.sh [WORKDIR]    (default: build-consumer under the repository root)
#
# 1. add_subdirectory          tests/consumer/CMakeLists.txt
# 2. find_package              cmake --install, then tests/consumer/find_package
# 3. FetchContent              tests/consumer/fetchcontent, from this git repository at HEAD (committed files only)
# 4. yac68k.cmake source list  tests/consumer/sources
# 5. yac68k.mk                 tests/consumer/Makefile
# 6. plain source files        c++ on the command line
set -eu

root=$(cd "$(dirname "$0")/../.." && pwd)
work=${1:-$root/build-consumer}
rm -rf "$work"
mkdir -p "$work"
cxx=${CXX:-c++}

run() {
    echo "== $1"
    out=$("$2")
    echo "$out"
    case $out in
    Hi*) ;;
    *) echo "$1: unexpected output" >&2; exit 1 ;;
    esac
}

cmake -S "$root/tests/consumer" -B "$work/subdirectory" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/subdirectory" --parallel
test "$(cd "$work/subdirectory" && ctest -N | sed -n 's/^Total Tests: //p')" = 0
run add_subdirectory "$work/subdirectory/consumer"

cmake -S "$root" -B "$work/lib" -DCMAKE_BUILD_TYPE=Release -DYAC68K_BUILD_TESTS=OFF -DYAC68K_BUILD_EXAMPLES=OFF
cmake --build "$work/lib" --parallel
cmake --install "$work/lib" --prefix "$work/prefix"
cmake -S "$root/tests/consumer/find_package" -B "$work/find_package" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$work/prefix"
cmake --build "$work/find_package" --parallel
run find_package "$work/find_package/consumer"

cmake -S "$root/tests/consumer/fetchcontent" -B "$work/fetchcontent" -DCMAKE_BUILD_TYPE=Release \
    -DYAC68K_GIT_REPOSITORY="$root" -DYAC68K_GIT_TAG="$(git -C "$root" rev-parse HEAD)"
cmake --build "$work/fetchcontent" --parallel
test "$(cd "$work/fetchcontent" && ctest -N | sed -n 's/^Total Tests: //p')" = 0
run FetchContent "$work/fetchcontent/consumer"

cmake -S "$root/tests/consumer/sources" -B "$work/sources" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/sources" --parallel
run yac68k.cmake "$work/sources/consumer"

make -C "$root/tests/consumer" CONSUMER="$work/make/consumer"
run yac68k.mk "$work/make/consumer"

mkdir -p "$work/plain"
"$cxx" -std=c++11 -O2 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -I"$root/include" \
    "$root/src/m68k.cpp" "$root/src/m68k_state.cpp" "$root/examples/hello.cpp" -o "$work/plain/consumer"
run "plain source files" "$work/plain/consumer"
echo "all consumers OK"
