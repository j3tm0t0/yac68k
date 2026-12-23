#!/bin/bash
# Install Ubuntu packages in CI, without hanging on a stuck mirror:
#   .github/scripts/apt-install.sh PACKAGE...
# The workflows call it through .github/actions/apt-install, which keeps the .deb files in the Actions cache.
#
# DEB_CACHE (optional) is a directory with the .deb files of an earlier run and their SHA256SUMS. If they are there and
# intact, they are installed without the network. If that fails for any reason, everything comes from the mirror, and
# DEB_CACHE then has the files just downloaded; in that case "digest=..." is written to GITHUB_OUTPUT.
#
# The network steps (update, download) are limited to APT_TIMEOUT seconds each (default 120), the install from the
# downloaded packages to 300 s, and the whole sequence is tried up to 3 times. A download goes on where it stopped.
# timeout runs under sudo, so it may signal apt-get (sudo timeout ..., not timeout sudo ...); -k sends SIGKILL if
# SIGTERM is not enough. timeout signals only apt-get itself, not its children (tested on ubuntu-latest), so the
# leftover apt processes are killed before the next try.
set -u
limit=${APT_TIMEOUT:-120}
cache=${DEB_CACHE:-}
archives=/var/cache/apt/archives-ci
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
installed() {
    local package
    for package in "$@"; do
        [ "$(dpkg-query -W -f '${db:Status-Status}' "$package" 2> /dev/null)" = installed ] || return 1
    done
}
# Without package sources, apt-get knows only what is installed and the files it is given. With the names too, it stops
# before it installs anything if the files do not have all of them
install_cached() {
    (cd "$cache" && sha256sum --check --strict --quiet SHA256SUMS) &&
        run 300 apt-get install -y --no-install-recommends -o Dir::Etc::sourcelist=/dev/null \
            -o Dir::Etc::sourceparts=/dev/null -o Dir::State::lists="$(mktemp -d)" "$cache"/*.deb "$@"
}
# An error here only means that the next run downloads again
keep() {
    rm -rf "$cache" && mkdir -p "$cache" && cp "$archives"/*.deb "$cache" &&
        (cd "$cache" && sha256sum -- *.deb > SHA256SUMS) &&
        echo "digest=$(sha256sum < "$cache/SHA256SUMS" | cut -c1-16)" >> "${GITHUB_OUTPUT:-/dev/null}"
}

if installed "$@"; then
    echo "already installed: $*"
    exit 0
fi
if [ -n "$cache" ] && [ -f "$cache/SHA256SUMS" ]; then
    if install_cached "$@"; then
        echo "installed from the cache, without the network"
        exit 0
    fi
    echo "the cached packages cannot be used, downloading" >&2
    cleanup
fi
sudo mkdir -p "$archives/partial"
for try in 1 2 3; do
    if run "$limit" apt-get update &&
        run "$limit" apt-get install -y --no-install-recommends --download-only -o Dir::Cache::archives="$archives" "$@" &&
        { [ -z "$cache" ] || keep || echo "the packages are not cached" >&2; } &&
        run 300 apt-get install -y --no-install-recommends -o Dir::Cache::archives="$archives" "$@"; then
        exit 0
    fi
    echo "apt-get: try $try failed or timed out" >&2
    cleanup
    sleep 5
done
echo "apt-get: giving up after 3 tries" >&2
exit 1
