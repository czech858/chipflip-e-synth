#!/usr/bin/env bash
# Build the chipflip-esynth .deb package.
#
# Builds the release binary and stages a Debian package tree.
# Output: dist/chipflip-esynth_<version>_<arch>.deb
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

VERSION="$(sed -n 's/^#define VERSION "\(.*\)"/\1/p' chipflip.c | head -1)"
ARCH="${DEB_ARCH:-$(dpkg --print-architecture)}"
PKG="chipflip-esynth"
DIST="$ROOT/dist"
STAGE="$DIST/stage/$PKG"

echo "==> chipflip esynth $VERSION ($ARCH)"
echo "==> building the binary"
make clean
make

rm -rf "$STAGE"
mkdir -p "$STAGE/DEBIAN" \
         "$STAGE/usr/bin" \
         "$STAGE/usr/share/applications" \
         "$STAGE/usr/share/doc/$PKG" \
         "$STAGE/usr/share/man/man1"

install -m 0755 chipflip-esynth "$STAGE/usr/bin/chipflip-esynth"
install -m 0644 packaging/chipflip-esynth.desktop "$STAGE/usr/share/applications/"
install -m 0644 README.md "$STAGE/usr/share/doc/$PKG/README.md"
install -m 0644 packaging/copyright "$STAGE/usr/share/doc/$PKG/copyright"
gzip -9 -n -c packaging/chipflip-esynth.1 > "$STAGE/usr/share/man/man1/chipflip-esynth.1.gz"
chmod 0644 "$STAGE/usr/share/man/man1/chipflip-esynth.1.gz"

INSTALLED_SIZE="$(du -sk --exclude=DEBIAN "$STAGE" | cut -f1)"
DEB_DEPENDS="${DEB_DEPENDS:-libsdl2-2.0-0, libasound2t64 | libasound2, libc6}"

cat > "$STAGE/DEBIAN/control" <<EOF
Package: $PKG
Version: $VERSION
Architecture: $ARCH
Maintainer: CHIPFLIP <chipflip@localhost>
Installed-Size: $INSTALLED_SIZE
Depends: $DEB_DEPENDS
Section: sound
Priority: optional
Description: chiptune synth, tracker sequencer and sampler for the terminal
 CHIPFLIP ESYNTH is a terminal chiptune workstation with a synth
 (square/sine/saw/triangle/noise/Game Boy wave), a tracker sequencer
 with live editing, a WAV sampler, an oscilloscope and a spectrum
 analyser. Written in C with a termios/ANSI TUI and ALSA audio.
EOF
chmod 0644 "$STAGE/DEBIAN/control"

mkdir -p "$DIST"
DEB="$DIST/${PKG}_${VERSION}_${ARCH}.deb"
dpkg-deb --root-owner-group --build "$STAGE" "$DEB"
rm -rf "$STAGE"
rmdir "$DIST/stage" 2>/dev/null || true

echo "==> built $DEB"
dpkg-deb --info "$DEB" | sed -n '1,12p'
