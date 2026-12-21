#!/usr/bin/env bash
# Archive the source repository as a tarball.
# Output: dist/chipflip-esynth-<version>-repo.tar.gz
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

VERSION="$(sed -n 's/^#define VERSION "\(.*\)"/\1/p' chipflip.c | head -1)"
DIST="$ROOT/dist"
mkdir -p "$DIST"

NAME="chipflip-esynth-${VERSION}-repo"
OUT="$DIST/${NAME}.tar.gz"
rm -f "$OUT"

tar -czf "$OUT" \
    --exclude=./target \
    --exclude=./chipflip-esynth \
    --exclude=./.git \
    --exclude=./dist \
    --exclude=./chipflip-song.json \
    --exclude=./chipflip-export.wav \
    --exclude=./tui_capture.txt \
    --transform "s,^\.,$NAME," \
    .

echo "==> built $OUT"
tar -tzf "$OUT" | head -12
