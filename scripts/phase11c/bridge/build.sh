#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")/../../.."
pixi run --as-is cmake -S scripts/phase11c/bridge -B build/phase11c-jtc -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/install/phase11c_jtc_bridge"
pixi run --as-is cmake --build build/phase11c-jtc
pixi run --as-is cmake --install build/phase11c-jtc
