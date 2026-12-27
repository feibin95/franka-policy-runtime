#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
prefix="$root/.pixi/envs/default"
output="$root/artifacts/phase11c"
mkdir -p "$output"
"${CXX:-c++}" -std=c++17 -O2 -dynamiclib \
  -I"$prefix/include" -I"$prefix/include/eigen3" \
  -I"$prefix/include/kdl_parser" \
  "$here/chain.cpp" -L"$prefix/lib" -Wl,-rpath,"$prefix/lib" \
  -lkdl_parser -lorocos-kdl -lurdfdom_model -o "$output/kin-chain.dylib"
