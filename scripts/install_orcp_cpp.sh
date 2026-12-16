#!/usr/bin/env bash
# Build and install orcp-cpp into the container's /usr/local, where
# find_package(orcp) will see it.
#
# orcp-cpp is a sibling repo, not a package in this workspace: it is plain
# CMake with no ROS dependency, and it is deliberately kept that way so a
# non-ROS host can use the same client. Mount it alongside this repo:
#
#   -v "$PWD/../orcp-cpp":/work/orcp-cpp
set -euo pipefail

SRC="${1:-/work/orcp-cpp}"

if [ ! -f "$SRC/CMakeLists.txt" ]; then
    echo "error: no CMakeLists.txt under $SRC" >&2
    echo "       mount the orcp-cpp repo there, e.g.:" >&2
    echo "       docker run -v \"\$PWD/../orcp-cpp\":/work/orcp-cpp ..." >&2
    exit 1
fi

# Build out of tree. The source is a read-only bind mount as far as this
# script is concerned — writing build output into a mounted repo would litter
# the host checkout with Linux objects.
BUILD="${ORCP_CPP_BUILD:-/tmp/orcp-cpp-build}"

# /usr/local by default, which needs root. Set ORCP_CPP_PREFIX to install
# somewhere you own instead — useful on a robot where you have no passwordless
# sudo, and harmless everywhere else:
#
#   ORCP_CPP_PREFIX=$HOME/.local scripts/install_orcp_cpp.sh ~/orcp-cpp
#
# colcon then needs to be told where to look, since ~/.local is not on CMake's
# default search path:
#
#   colcon build --cmake-args -DCMAKE_PREFIX_PATH=$HOME/.local
PREFIX="${ORCP_CPP_PREFIX:-/usr/local}"

# Tests are off for an install build, but run them when asked — on a new
# architecture that is worth doing once before trusting the library.
TESTS="${ORCP_CPP_TESTS:-OFF}"

rm -rf "$BUILD"
cmake -S "$SRC" -B "$BUILD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DORCP_BUILD_TESTS="$TESTS"
cmake --build "$BUILD" -j"$(nproc)"
[ "$TESTS" = "ON" ] && (cd "$BUILD" && ctest --output-on-failure)
cmake --install "$BUILD"

echo "orcp-cpp installed to $PREFIX"
