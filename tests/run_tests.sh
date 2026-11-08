#!/usr/bin/env bash
# Build and run the numeric tests for the weighted iterated update.
#
#   ./run_tests.sh
#   FAST_LIO_INCLUDE=../FAST_LIO/include ./run_tests.sh
#
# Requires Eigen 3 and Boost headers (esekfom.hpp includes <boost/bind.hpp>).
# Extra compiler flags can be passed through CXXFLAGS, e.g. on macOS:
#   CXXFLAGS="-I/opt/homebrew/include" ./run_tests.sh
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"
inc="${FAST_LIO_INCLUDE:-$root/FAST_LIO/include}"
build="$root/build"
cxx="${CXX:-c++}"

if [[ -z "${EIGEN3_INCLUDE:-}" ]]; then
    for cand in /usr/include/eigen3 /usr/local/include/eigen3 /opt/homebrew/include/eigen3; do
        if [[ -d "$cand" ]]; then
            EIGEN3_INCLUDE="$cand"
            break
        fi
    done
fi

if [[ -z "${EIGEN3_INCLUDE:-}" || ! -d "$EIGEN3_INCLUDE" ]]; then
    echo "error: Eigen 3 not found; set EIGEN3_INCLUDE" >&2
    exit 1
fi

if [[ ! -d "$inc/IKFoM_toolkit/esekfom" ]]; then
    echo "error: FAST-LIO headers not found in $inc" >&2
    echo "       git clone --recursive https://github.com/hku-mars/FAST_LIO" >&2
    echo "       git -C FAST_LIO apply $root/patches/fastlio_weighted_update.patch" >&2
    exit 1
fi

mkdir -p "$build"
# shellcheck disable=SC2086
"$cxx" -std=c++14 -O2 -Wall -Wextra ${CXXFLAGS:-} \
    -I "$inc" -I "$EIGEN3_INCLUDE" \
    "$here/test_weighted_update.cpp" -o "$build/test_weighted_update"

"$build/test_weighted_update"
