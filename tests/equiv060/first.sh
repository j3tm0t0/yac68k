#!/usr/bin/env bash
# The first difference of two builds of equiv060 for one seed (run.sh calls it).
#
#   first.sh PROGRAM_A PROGRAM_B SEED [OPTIONS]
#
# Exit status 0: shown; 1: there is none; 2: a program failed, or the difference cannot be shown.
set -u -o pipefail
limit=${LIMIT:-600}
case $limit in
*[!0-9]* | 0* | ????????*) echo "LIMIT has to be a number of seconds, less than 10000000"; exit 2 ;;
esac
failed=0
a=$1 b=$2 seed=$3
shift 3
tmp=$(mktemp -d "${TMPDIR:-/tmp}/equiv060.XXXXXX") || exit 2
trap 'rm -r "${tmp:?}"' EXIT
limited() { perl -e 'alarm shift; exec @ARGV or exit 127' "$limit" "$@"; }
limited "$a" "$@" -c "$seed" > "$tmp/a" || { echo "seed $seed: exit status $? with the base"; exit 2; }
limited "$b" "$@" -c "$seed" > "$tmp/b" || { failed=$?; echo "exit status $failed with the tree under test"; }
cmp -s "$tmp/a" "$tmp/b"
case $? in
0) echo "seed $seed: no difference$([ "$failed" = 0 ] || echo " but the exit status")"; exit $(( failed ? 2 : 1 )) ;;
1) ;;
*) echo "seed $seed: cmp failed"; exit 2 ;;
esac
diff "$tmp/a" "$tmp/b" > "$tmp/diff"
[ $? = 1 ] || { echo "diff failed"; exit 2; }
slice=$(sed -n 's/^[<>] [0-9]* \([0-9]*\) [0-9a-f]*$/\1/p' "$tmp/diff" | sort -n | sed -n 1p) || exit 2
[ -n "$slice" ] || { echo "seed $seed: the outputs differ, but not in the hash of a slice"; exit 2; }
# All states are compared after every 8th slice and the memory after every 16th, but shown after each one: so the slices
# before too
from=$(( slice > 16 ? slice - 16 : 0 ))
limited "$a" "$@" -t "$from" "$slice" "$seed" > "$tmp/a" || { echo "seed $seed: exit status $? with the base"; exit 2; }
limited "$b" "$@" -t "$from" "$slice" "$seed" > "$tmp/b" || { failed=$?; echo "exit status $failed with the tree under test"; }
line=$({ cmp "$tmp/a" "$tmp/b" 2> /dev/null || [ $? = 1 ]; } | sed 's/.*line //') || { echo "cmp failed"; exit 2; }
[ -n "$line" ] || { echo "seed $seed, slice $slice: the hash differs, but the traces are the same, or one ends early"; exit 2; }
at=$(head -n "$line" "$tmp/a" | { grep '^slice' || [ $? = 1 ]; } | tail -1) || exit 2
echo "seed $seed, $at, line $line of equiv060 -t $from $slice $seed"
echo "before it, in both:"
head -n $(( line - 1 )) "$tmp/a" | { grep -v '^    ' || [ $? = 1 ]; } | tail -12 || exit 2
echo "< the base, > the tree under test:"
diff "$tmp/a" "$tmp/b" > "$tmp/diff"
[ $? = 1 ] || { echo "diff failed"; exit 2; }
head -12 "$tmp/diff" || exit 2
exit $(( failed ? 2 : 0 ))
