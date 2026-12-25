#!/bin/sh
# Fetch itest.sa and ftest.sa of Motorola's M68060 Software Package from NetBSD's source tree at a pinned commit and
# checksum (they are not part of this repository; tests/itest/itest_runner.cpp and ftest_runner.cpp run them).
#
#   tests/itest/fetch.sh [DIRECTORY]    (default: build-itest under the repository root)
#
# Does nothing for a file that already has the pinned checksum. Needs curl (7.71 or later) and sha256sum or
# shasum.
# The package's notice (in the files) allows use, change and distribution if the notice is kept unaltered and changed
# versions are marked as such. Only the images, their documentation (test.doc) and the source of ftest are used here.
set -eu

COMMIT=ec66300d5cdda1bd868c6964ade3fc0c5f3d567f
URL=https://raw.githubusercontent.com/NetBSD/src/$COMMIT/sys/arch/m68k/060sp/dist
ITEST_SHA256=c9619f5aa938d2406695fef8617a3ab45f9eeb693416b3175a50b2f28c268395
FTEST_SHA256=d9c5adfb87f78b86d98588e7388126f89c8113c2972140a4d3fb1d74884d0166

root=$(cd "$(dirname "$0")/../.." && pwd)
directory=${1:-$root/build-itest}
tmp=
trap 'rm -f "$tmp"' EXIT

sum() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | cut -d' ' -f1
    else
        shasum -a 256 "$1" | cut -d' ' -f1
    fi
}

fetch() { # NAME SHA256
    file=$directory/$1
    if [ -f "$file" ] && [ "$(sum "$file")" = "$2" ]; then
        echo "$file: $2"
        return
    fi
    tmp=$(mktemp "$file.XXXXXX")
    curl -sSfL --retry 5 --retry-delay 5 --retry-all-errors "$URL/$1" -o "$tmp"
    if [ "$(sum "$tmp")" != "$2" ]; then
        echo "$file: the fetched file does not have the checksum $2" >&2
        exit 1
    fi
    mv "$tmp" "$file"
    echo "$file: fetched, $2"
}

mkdir -p "$directory"
fetch itest.sa "$ITEST_SHA256"
fetch ftest.sa "$FTEST_SHA256"
