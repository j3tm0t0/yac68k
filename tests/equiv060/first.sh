#!/usr/bin/env bash
# The first difference of two builds of equiv060 for one seed (run.sh calls it).
#
#   first.sh PROGRAM_A PROGRAM_B SEED [OPTIONS]
set -u
a=$1 b=$2 seed=$3
shift 3
tmp=$(mktemp -d "${TMPDIR:-/tmp}/equiv060.XXXXXX") || exit 2
trap 'rm -r "${tmp:?}"' EXIT
limited() { perl -e 'alarm shift; exec @ARGV or die' "${LIMIT:-600}" "$@"; }
"$a" "$@" -c "$seed" > "$tmp/a"
limited "$b" "$@" -c "$seed" > "$tmp/b" || echo "exit status $? with the tree under test"
slice=$(diff "$tmp/a" "$tmp/b" | sed -n 's/^[<>] [0-9]* \([0-9]*\) [0-9a-f]*$/\1/p' | sort -n | head -1)
[ -n "$slice" ] || { echo "seed $seed: no difference"; exit 1; }
# All states are compared after every 8th slice and the memory after every 16th, but shown after each one: so the slices
# before too
from=$(( slice > 16 ? slice - 16 : 0 ))
"$a" "$@" -t "$from" "$slice" "$seed" > "$tmp/a"
limited "$b" "$@" -t "$from" "$slice" "$seed" > "$tmp/b"
line=$(cmp "$tmp/a" "$tmp/b" | sed 's/.*line //')
[ -n "$line" ] || { echo "seed $seed, slice $slice: the hash differs, the trace does not"; exit 1; }
echo "seed $seed, $(head -n "$line" "$tmp/a" | grep '^slice' | tail -1), line $line of equiv060 -t $from $slice $seed"
echo "before it, in both:"
head -n $(( line - 1 )) "$tmp/a" | grep -v '^    ' | tail -12
echo "< the base, > the tree under test:"
diff "$tmp/a" "$tmp/b" | head -12
