#!/bin/sh
# Fetch SingleStepTests/m68000 at the pinned commit (the test data is not part of this repository).
#
#   tests/sst/fetch.sh [DIR]    (default: build-sst/m68000 under the repository root)
#
# The files are then in DIR/v1. Does nothing if DIR already holds the pinned commit with no local changes.
# Needs git. The commit below is the only place where the version is pinned (the CI cache key hashes this file).
set -eu

SST_URL=https://github.com/SingleStepTests/m68000.git
SST_COMMIT=64b253116a3de04aaac4346c43680960dc9b67e5
SST_FILES=127

root=$(cd "$(dirname "$0")/../.." && pwd)
dir=${1:-$root/build-sst/m68000}

check() {
    [ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" = "$SST_COMMIT" ] || return 1
    [ -z "$(git -C "$dir" status --porcelain --untracked-files=no)" ] || return 1
    [ "$(find "$dir/v1" -name '*.json.bin' | wc -l | tr -d ' ')" = "$SST_FILES" ] || return 1
}

if check; then
    echo "$dir: SingleStepTests/m68000 $SST_COMMIT"
    exit 0
fi

if [ -e "$dir" ] && [ ! -d "$dir/.git" ]; then
    echo "$dir exists and is not a git checkout; remove it first" >&2
    exit 1
fi
mkdir -p "$dir"
git -C "$dir" init -q
git -C "$dir" fetch -q --depth 1 "$SST_URL" "$SST_COMMIT"
git -C "$dir" checkout -q --force FETCH_HEAD
if ! check; then
    echo "$dir: fetched data does not match commit $SST_COMMIT / $SST_FILES files" >&2
    exit 1
fi
echo "$dir: fetched SingleStepTests/m68000 $SST_COMMIT"
