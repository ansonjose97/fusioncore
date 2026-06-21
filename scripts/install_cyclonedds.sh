#!/bin/bash
# Builds and installs CycloneDDS + CycloneDDS-CXX into a local prefix.
# Run this once before building FusionCore.
#
# Usage: bash scripts/install_cyclonedds.sh [PREFIX]
# Default PREFIX: ./deps/install

set -e

PREFIX="${1:-$(pwd)/deps/install}"
BUILDDIR="$(pwd)/deps/build"

echo "=== Installing CycloneDDS to $PREFIX ==="

mkdir -p "$BUILDDIR" "$PREFIX"

# --- CycloneDDS (C core) ---
if [ ! -d "$BUILDDIR/cyclonedds-src" ]; then
    git clone --depth 1 --branch 0.10.5 \
        https://github.com/eclipse-cyclonedds/cyclonedds.git \
        "$BUILDDIR/cyclonedds-src"
fi

cmake -S "$BUILDDIR/cyclonedds-src" -B "$BUILDDIR/cyclonedds-build" \
    -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_IDLC_TESTING=OFF \
    -DBUILD_DDSPERF=OFF

cmake --build "$BUILDDIR/cyclonedds-build" --config Release --parallel
cmake --install "$BUILDDIR/cyclonedds-build" --config Release

# --- CycloneDDS-CXX (C++ bindings) ---
if [ ! -d "$BUILDDIR/cyclonedds-cxx-src" ]; then
    git clone --depth 1 --branch 0.10.5 \
        https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git \
        "$BUILDDIR/cyclonedds-cxx-src"
fi

cmake -S "$BUILDDIR/cyclonedds-cxx-src" -B "$BUILDDIR/cyclonedds-cxx-build" \
    -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DCMAKE_PREFIX_PATH="$PREFIX" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_TESTING=OFF

cmake --build "$BUILDDIR/cyclonedds-cxx-build" --config Release --parallel
cmake --install "$BUILDDIR/cyclonedds-cxx-build" --config Release

echo ""
echo "=== CycloneDDS installed to $PREFIX ==="
echo "Now build FusionCore with:"
echo "  cmake -B build -DCYCLONEDDS_PREFIX=$PREFIX"
echo "  cmake --build build"
