#!/bin/sh
# Fetch SingleStepTests/m68000 at the pinned commit (the test data is not part of this repository).
#
#   tests/sst/fetch.sh [DIR]    (default: build-sst/m68000 under the repository root)
#
# The files are then in DIR/v1. Does nothing if DIR already holds the pinned commit with no local changes;
# otherwise DIR must not exist or be empty (the script never overwrites an existing checkout). Needs git.
# The CI cache key hashes this file. When changing the commit, also update docs/accuracy.md, THIRD_PARTY.md and
# the baselines (tests/sst/*baseline.txt).
set -eu

SST_URL=https://github.com/SingleStepTests/m68000.git
SST_COMMIT=64b253116a3de04aaac4346c43680960dc9b67e5
SST_FILES=127 # also SST_FILES in sst_runner.cpp

root=$(cd "$(dirname "$0")/../.." && pwd)
dir=${1:-$root/build-sst/m68000}

check() {
    [ -d "$dir/.git" ] || return 1
    [ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" = "$SST_COMMIT" ] || return 1
    st=$(git -C "$dir" status --porcelain --untracked-files=no) || return 1
    [ -z "$st" ] || return 1
    [ "$(find "$dir/v1" -name '*.json.bin' | wc -l | tr -d ' ')" = "$SST_FILES" ] || return 1
}

if check; then
    echo "$dir: SingleStepTests/m68000 $SST_COMMIT"
    exit 0
fi

if [ -e "$dir" ] && [ -n "$(ls -A "$dir")" ]; then
    echo "$dir exists and is not a clean checkout of SingleStepTests/m68000 $SST_COMMIT" >&2
    echo "remove it first (rm -rf '$dir') or give another directory" >&2
    exit 1
fi
mkdir -p "$dir"
git -C "$dir" init -q
git -C "$dir" fetch -q --depth 1 "$SST_URL" "$SST_COMMIT"
git -C "$dir" checkout -q FETCH_HEAD
if ! check; then
    echo "$dir: fetched data does not match commit $SST_COMMIT / $SST_FILES files" >&2
    exit 1
fi
echo "$dir: fetched SingleStepTests/m68000 $SST_COMMIT"
