#!/bin/sh
# Fetch itest.sa of Motorola's M68060 Software Package from NetBSD's source tree at a pinned commit and checksum (it is
# not part of this repository; tests/itest/itest_runner.cpp runs it on the 68020).
#
#   tests/itest/fetch.sh [FILE]    (default: build-itest/itest.sa under the repository root)
#
# Does nothing if FILE already has the pinned checksum. Needs curl and sha256sum or shasum.
# The package's notice (in the file) allows use, change and distribution if the notice is kept unaltered and changed
# versions are marked as such. Only the image and its documentation (test.doc) are used here.
set -eu

ITEST_COMMIT=ec66300d5cdda1bd868c6964ade3fc0c5f3d567f
ITEST_URL=https://raw.githubusercontent.com/NetBSD/src/$ITEST_COMMIT/sys/arch/m68k/060sp/dist/itest.sa
ITEST_SHA256=c9619f5aa938d2406695fef8617a3ab45f9eeb693416b3175a50b2f28c268395

root=$(cd "$(dirname "$0")/../.." && pwd)
file=${1:-$root/build-itest/itest.sa}

sum() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | cut -d' ' -f1
    else
        shasum -a 256 "$1" | cut -d' ' -f1
    fi
}

if [ -f "$file" ] && [ "$(sum "$file")" = "$ITEST_SHA256" ]; then
    echo "$file: itest.sa $ITEST_SHA256"
    exit 0
fi
mkdir -p "$(dirname "$file")"
tmp=$(mktemp "$file.XXXXXX")
trap 'rm -f "$tmp"' EXIT
curl -sSfL "$ITEST_URL" -o "$tmp"
if [ "$(sum "$tmp")" != "$ITEST_SHA256" ]; then
    echo "$file: the fetched file does not have the checksum $ITEST_SHA256" >&2
    exit 1
fi
mv "$tmp" "$file"
echo "$file: fetched itest.sa $ITEST_SHA256"
