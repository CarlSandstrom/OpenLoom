#!/usr/bin/env bash
#
# Configures and builds the worktree it is called from, cheaply enough that
# several worktrees can build at the same time. Configures only when build/ is
# new or has another build type than the wanted one.
#
#   scripts/worktree-build.sh [cmake --build arguments]
#   JOBS=8 scripts/worktree-build.sh
#   BUILD_TYPE=Debug scripts/worktree-build.sh    default: RelWithDebInfo
#
# Every worktree has its own build/. ccache, when installed, is shared between
# them: paths below the main checkout are made relative and the build directory
# is left out of the hash, so a file unchanged between two worktrees is compiled
# once. The price is that a debugger may show the source path of the worktree
# that compiled the file first.

set -euo pipefail

ROOT="$(git rev-parse --show-toplevel)"
MAIN_CHECKOUT="$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")"
JOBS="${JOBS:-5}"
BUILD_TYPE="${BUILD_TYPE:-RelWithDebInfo}"

export CCACHE_BASEDIR="$MAIN_CHECKOUT"
export CCACHE_NOHASHDIR=1

configuredBuildType=""
# The cache file appears even if configuring fails; the makefile does not.
if [[ -f "$ROOT/build/Makefile" ]]; then
    configuredBuildType="$(sed -n 's/^CMAKE_BUILD_TYPE:[A-Z]*=//p' "$ROOT/build/CMakeCache.txt")"
fi

if [[ "$configuredBuildType" != "$BUILD_TYPE" ]]; then
    configureArguments=("-DCMAKE_BUILD_TYPE=$BUILD_TYPE")
    if command -v ccache >/dev/null; then
        configureArguments+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
    fi
    cmake -S "$ROOT" -B "$ROOT/build" "${configureArguments[@]}"
fi

cmake --build "$ROOT/build" -j"$JOBS" "$@"
