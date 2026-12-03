#!/usr/bin/env bash
# Builds drippy_core_py for macOS (Apple Silicon, arm64), the sibling of
# build_module.ps1: one module per Python given (3.11 for Blender 4.2 to
# 5.0, 3.13 for 5.1 and later), each into blender/build/mac-<cp3xx> and
# copied to blender/drippy/core/mac-<cp3xx>, where core_loader.py looks on a
# Mac. Each is checked to be arm64 only, to import in its Python and to
# carry this version. Runs on the GitHub macOS runner
# (.github/workflows/blender-mac.yml).
#
# Usage: blender/build_module_mac.sh <python3.11> <python3.13>
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
# The private repo's one version file; the public source (export_public.py)
# carries no c4d/ and has the same version in VERSION.txt instead.
VERSION_H="$HERE/../c4d/source/drippy_version.h"
if [ -f "$VERSION_H" ]; then
    VERSION=$(sed -n 's/^#define DRIPPY_VERSION "\([^"]*\)"/\1/p' "$VERSION_H")
else
    VERSION=$(head -n 1 "$HERE/../VERSION.txt" | tr -d '[:space:]')
fi
[ -n "$VERSION" ] || { echo "no DRIPPY_VERSION"; exit 1; }
[ "$#" -ge 1 ] || { echo "usage: build_module_mac.sh <python>..."; exit 1; }

for PY in "$@"; do
    TAG=$("$PY" -c 'import sys; print("cp%d%d" % sys.version_info[:2])')
    BUILD="$HERE/build/mac-$TAG"
    cmake -S "$HERE/module" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=11.0 \
        -DPython_EXECUTABLE="$PY" -DDRIPPY_VERSION="$VERSION"
    cmake --build "$BUILD" -j 3
    SO=$(find "$BUILD" -maxdepth 1 -name 'drippy_core_py*.so' -print -quit)
    [ -n "$SO" ] || { echo "no drippy_core_py*.so under $BUILD"; exit 1; }
    [ "$(lipo -archs "$SO")" = "arm64" ] || { echo "$SO is not arm64 only: $(lipo -archs "$SO")"; exit 1; }
    DEST="$HERE/drippy/core/mac-$TAG"
    rm -rf "$DEST"; mkdir -p "$DEST"
    cp "$SO" "$DEST/"
    GOT=$("$PY" -c "import sys; sys.path.insert(0, '$DEST'); import drippy_core_py as m; print(m.__version__)")
    [ "$GOT" = "$VERSION" ] || { echo "$TAG core says '$GOT', not $VERSION"; exit 1; }
    echo "built $TAG -> $DEST/$(basename "$SO")"
done
