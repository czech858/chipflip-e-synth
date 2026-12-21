#!/usr/bin/env bash
# Build and install chipflip esynth.
#
# Usage: ./install.sh [--no-install] [--no-tar]
#   --no-install  build the .deb but do not install it
#   --no-tar      skip the source tarball
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

DO_INSTALL=1
MAKE_TAR=1
for arg in "$@"; do
    case "$arg" in
        --no-install) DO_INSTALL=0 ;;
        --no-tar) MAKE_TAR=0 ;;
        -h|--help)
            sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

if ! command -v cc >/dev/null 2>&1 || ! command -v make >/dev/null 2>&1; then
    echo "error: a C compiler and make are required (apt install build-essential)" >&2
    exit 1
fi
if ! command -v dpkg-deb >/dev/null 2>&1; then
    echo "error: dpkg-deb is required (install dpkg-dev)" >&2
    exit 1
fi

./packaging/build-deb.sh

if [ "$MAKE_TAR" = 1 ]; then
    ./packaging/make-tar.sh
fi

DEB="$(ls -1t dist/chipflip-esynth_*.deb | head -1)"
if [ "$DO_INSTALL" = 1 ]; then
    if [ "$(id -u)" = 0 ]; then
        apt-get install -y "$DEB"
    elif sudo -n true 2>/dev/null; then
        sudo apt-get install -y "$DEB"
    else
        echo "==> install it yourself with:"
        echo "    sudo apt-get install -y \"$DEB\""
    fi
else
    echo "==> package ready: $DEB"
fi
