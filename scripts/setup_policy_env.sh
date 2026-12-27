#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
pixi_env="$workspace/.pixi/envs/default"
policy_env="$workspace/.policy-venv"

if [[ ! -x "$pixi_env/bin/python3.14" || ! -f "$pixi_env/lib/libomp.dylib" ]]; then
    printf 'Run pixi install --locked in the workspace first.\n' >&2
    exit 1
fi

if [[ ! -x "$policy_env/bin/python" ]]; then
    uv venv --python "$pixi_env/bin/python3.14" --system-site-packages "$policy_env"
fi

uv pip install --python "$policy_env/bin/python" \
    --requirements "$workspace/scripts/policy-requirements.txt" "$@"

mkdir -p "$policy_env/omp"
# Point both PyTorch and RoboStack at the same OpenMP runtime on macOS.
ln -sfn "$pixi_env/lib/libomp.dylib" "$policy_env/omp/libomp.dylib"
