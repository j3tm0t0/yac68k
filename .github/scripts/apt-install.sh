#!/bin/bash
# Install Ubuntu packages in CI, without hanging on a stuck mirror:
#   .github/scripts/apt-install.sh PACKAGE...
# The network steps (update, download) are limited to APT_TIMEOUT seconds each (default 120), the install from the
# downloaded packages to 300 s, and the whole sequence is tried up to 3 times.
# timeout runs under sudo, so it may signal apt-get (sudo timeout ..., not timeout sudo ...); -k sends SIGKILL if
# SIGTERM is not enough. timeout signals only apt-get itself, not its children (tested on ubuntu-latest), so the
# leftover apt processes are killed before the next try.
set -u
limit=${APT_TIMEOUT:-120}
run() {
    local t=$1
    shift
    sudo timeout -k 10 "$t" "$@"
}
cleanup() {
    sudo pkill -KILL -x apt-get || true
    sudo pkill -KILL -f '^/usr/lib/apt/methods/' || true
    sudo dpkg --configure -a || true
}
for try in 1 2 3; do
    if run "$limit" apt-get update &&
        run "$limit" apt-get install -y --no-install-recommends --download-only "$@" &&
        run 300 apt-get install -y --no-install-recommends "$@"; then
        exit 0
    fi
    echo "apt-get: try $try failed or timed out" >&2
    cleanup
    sleep 5
done
echo "apt-get: giving up after 3 tries" >&2
exit 1
