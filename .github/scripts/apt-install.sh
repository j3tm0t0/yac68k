#!/bin/bash
# Install Ubuntu packages in CI, without hanging on a stuck mirror:
#   .github/scripts/apt-install.sh PACKAGE...
# The workflows call it through .github/actions/apt-install, which keeps the .deb files in the Actions cache.
#
# Packages that are installed already are left as they are. DEB_CACHE (optional) is a directory with the .deb files of
# an earlier run and their SHA256SUMS. If they are there and intact, they are installed without the network. If that
# fails for any reason, everything comes from the mirror, and DEB_CACHE then has the files just downloaded; in that case
# "digest=..." is written to GITHUB_OUTPUT. The sums find damage, not manipulation: whoever can write the cache is
# trusted (for main, that is only a run on main). The directory is for this alone: it is deleted and made again.
#
# The network steps (update, download) are limited to APT_TIMEOUT seconds each (default 120), the install from the
# downloaded packages to 300 s and from the cache to 120 s, and the whole sequence is tried up to 3 times. A download
# goes on where it stopped.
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
    # A dpkg that apt-get has started keeps its lock when apt-get is killed
    sudo pkill -KILL -x dpkg || true
    run 60 dpkg --configure -a || true
}
installed() {
    local package
    for package in "$@"; do
        [ "$(dpkg-query -W -f '${db:Status-Status}' "$package" 2> /dev/null)" = installed ] || return 1
    done
}
# Exactly the files in SHA256SUMS, and intact
intact() {
    (cd "$cache" && [ "$(printf '%s\n' *.deb)" = "$(sed 's/^[0-9a-f]*  //' SHA256SUMS)" ] &&
        sha256sum --check --strict --quiet SHA256SUMS)
}
# Without package sources, apt-get knows only what is installed and the files it is given. With the names too, it stops
# before it installs anything if the files do not have all of them
install_cached() {
    run 120 apt-get install -y --no-install-recommends -o Dir::Etc::sourcelist=/dev/null \
        -o Dir::Etc::sourceparts=/dev/null -o Dir::State::lists="$(mktemp -d)" "$cache"/*.deb "$@"
}
# Packages that an install left unpacked or half installed
broken() {
    dpkg-query -W -f '${db:Status-Status} ${binary:Package}\n' |
        awk '$1 != "installed" && $1 != "config-files" && $1 != "not-installed" { print $2 }'
}
# "apt-get install", also with -f, only configures such packages again, with the same files. A damaged one fails each
# time, and "--reinstall" refuses it, so it is unpacked anew from the mirror. It is not removed, as it could be an
# update of a package that the system needs
repair() {
    local packages dir
    packages=$(broken)
    [ -n "$packages" ] || return 0
    repaired=1
    dir=$(mktemp -d)
    # shellcheck disable=SC2086 # one word for each package
    (cd "$dir" && run "$limit" apt-get download $packages && run 300 dpkg --install ./*.deb)
    run 300 apt-get install -y -f
}
# Runs after the install, so that it cannot disturb it. If it fails, the next run downloads again
keep() {
    if [ -n "$repaired" ]; then
        # What was downloaded is not the whole set. An empty cache takes the place of the damaged one, and makes the
        # next run download everything
        rm -rf "$cache" && mkdir -p "$cache" && : > "$cache/SHA256SUMS" &&
            echo "digest=empty$suffix" >> "${GITHUB_OUTPUT:-/dev/null}"
        return
    fi
    # An interrupted download may have left files of versions that the mirror has replaced since
    run 60 apt-get autoclean -o Dir::Cache::archives="$archives" > /dev/null
    if rm -rf "$cache" && mkdir -p "$cache" && sudo mv "$archives"/*.deb "$cache" &&
        (cd "$cache" && sha256sum -- *.deb > SHA256SUMS); then
        echo "digest=$(sha256sum < "$cache/SHA256SUMS" | cut -c1-16)$suffix" >> "${GITHUB_OUTPUT:-/dev/null}"
    else
        echo "the packages are not cached" >&2
        rm -rf "$cache"
    fi
}

if installed "$@"; then
    echo "already installed: $*"
    exit 0
fi
suffix=
repaired=
if [ -n "$cache" ] && [ -e "$cache" ]; then
    if intact && install_cached "$@"; then
        echo "installed from the cache, without the network"
        exit 0
    fi
    echo "::warning::the cached packages cannot be used, downloading: $*"
    rm -rf "$cache" # the download needs the space
    # The same files may come again, but their key is taken by the cache that failed
    suffix=-${GITHUB_RUN_ID:-0}-${GITHUB_RUN_ATTEMPT:-0}
    cleanup
fi
sudo mkdir -p "$archives/partial"
for try in 1 2 3; do
    if run "$limit" apt-get update && repair &&
        run "$limit" apt-get install -y --no-install-recommends --download-only \
            -o Dir::Cache::archives="$archives" "$@" &&
        run 300 apt-get install -y --no-install-recommends -o APT::Keep-Downloaded-Packages=true \
            -o Dir::Cache::archives="$archives" "$@"; then
        [ -z "$cache" ] || keep
        exit 0
    fi
    echo "apt-get: try $try failed or timed out" >&2
    cleanup
    sleep 5
done
echo "apt-get: giving up after 3 tries" >&2
exit 1
