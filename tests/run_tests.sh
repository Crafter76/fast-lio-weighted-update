#!/usr/bin/env bash
# Build and run the numeric tests for the weighted iterated update.
#
#   FAST_LIO_INCLUDE=../FAST_LIO/include ./run_tests.sh
#
# Requires Eigen 3 and Boost headers (boost/bind.hpp is included by esekfom.hpp).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"
inc="${FAST_LIO_INCLUDE:-$root/FAST_LIO/include}"
eigen="${EIGEN3_INCLUDE:-/usr/include/eigen3}"
build="$root/build"

if [[ ! -d "$inc/IKFoM_toolkit/esekfom" ]]; then
    echo "error: FAST-LIO headers not found in $inc" >&2
    echo "       run: git clone https://github.com/hku-mars/FAST_LIO && git -C FAST_LIO apply $root/patches/fastlio_weighted_update.patch" >&2
    exit 1
fi

mkdir -p "$build"
c++ -std=c++14 -O2 -Wall -Wextra \
    -I "$inc" -I "$eigen" \
    "$here/test_weighted_update.cpp" -o "$build/test_weighted_update"

"$build/test_weighted_update"
