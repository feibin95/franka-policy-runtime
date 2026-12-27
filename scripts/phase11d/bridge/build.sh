#!/usr/bin/env bash
set -euo pipefail
export PATH="${CONDA_PREFIX:+$CONDA_PREFIX/bin:}$PATH:/usr/bin:/bin:/usr/sbin:/sbin"
cd -- "$(dirname -- "$0")/../../.."
root="$PWD"
if [[ "${1:-}" != --inside ]]; then
  if [[ -n "${CRISP_ROOT:-}" ]]; then
    crisp_workspace="$CRISP_ROOT"
  elif [[ -r "$root/install/phase11d/pixi-prefix.txt" ]]; then
    IFS= read -r pixi_prefix < "$root/install/phase11d/pixi-prefix.txt"
    crisp_workspace="${pixi_prefix%/.pixi/envs/default}"
  else
    echo 'Set CRISP_ROOT to the isolated CRISP Mac workspace for the first build.' >&2
    exit 2
  fi
  exec pixi run --manifest-path "$crisp_workspace/pixi.toml" --locked --clean-env /bin/bash "$root/scripts/phase11d/bridge/build.sh" --inside "${1:-all}"
fi
export CMAKE_PREFIX_PATH="$CONDA_PREFIX"
export AMENT_PREFIX_PATH="$CONDA_PREFIX"
export SDKROOT="$(xcrun --sdk macosx --show-sdk-path)"
export CC="$(xcrun --find clang)"
export CXX="$(xcrun --find clang++)"
build="$root/build/phase11d"
install="$root/install/phase11d"
bridge="$root/scripts/phase11d/bridge"
common=(-G Ninja -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_BUILD_TYPE=Release
  -DCMAKE_INSTALL_PREFIX="$install" -DCMAKE_SHARED_LINKER_FLAGS="-L$CONDA_PREFIX/lib")

if [[ "$2" == all || "$2" == plugin ]]; then
  crisp_source="${CONDA_PREFIX%/.pixi/envs/default}/patched-src/crisp_controllers"
  [[ -f "$crisp_source/CMakeLists.txt" ]]
  mkdir -p "$build/crisp-src"
  # Copy back the instrumented file before reapplying the trace patch.
  rsync -a "$crisp_source/" "$build/crisp-src/"
  cp "$crisp_source/src/cartesian_controller.cpp" "$build/crisp-src/src/"
  patch --directory="$build/crisp-src" -p1 < "$bridge/trace.patch"
  patch --directory="$build/crisp-src" -p1 < "$bridge/gravity-init.patch"
  patch --directory="$build/crisp-src" -p1 < "$bridge/armature.patch"
  cmake -S "$build/crisp-src" -B "$build/crisp" "${common[@]}" -DCMAKE_INSTALL_RPATH="$CONDA_PREFIX/lib" -DBUILD_TESTING=OFF -DUSE_PRECOMPILED_HEADERS=OFF -DENABLE_NATIVE_OPTIMIZATION=OFF
  cmake --build "$build/crisp" --parallel 2
  cmake --install "$build/crisp"
fi

if [[ "$2" == all || "$2" == bridge ]]; then
  cmake -S "$bridge" -B "$build/bridge" "${common[@]}" -DCRISP_PIXI_LIB="$CONDA_PREFIX/lib" -DCMAKE_EXE_LINKER_FLAGS="-L$CONDA_PREFIX/lib -lpython3.12"
  cmake --build "$build/bridge" --parallel 2
  cmake --install "$build/bridge"
  printf '%s\n' "$CONDA_PREFIX" > "$install/pixi-prefix.txt"
fi
