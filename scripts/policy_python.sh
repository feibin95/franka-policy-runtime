#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
policy_env="$workspace/.policy-venv"

if [[ ! -x "$policy_env/bin/python" || ! -f "$policy_env/omp/libomp.dylib" ]]; then
    printf 'Run scripts/setup_policy_env.sh in the workspace first.\n' >&2
    exit 1
fi

# macOS strips DYLD_LIBRARY_PATH when starting Bash. Restore library paths
# for the sourced ROS overlays using AMENT_PREFIX_PATH, which Bash retains.
library_path="$policy_env/omp"
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
    IFS=: read -r -a ros_prefixes <<< "$AMENT_PREFIX_PATH"
    for prefix in "${ros_prefixes[@]}"; do
        if [[ -n "$prefix" && "$prefix" != "$workspace/.pixi/envs/default" && -d "$prefix/lib" ]]; then
            library_path="$library_path:$prefix/lib"
        fi
    done
fi

export DYLD_LIBRARY_PATH="$library_path${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
exec "$policy_env/bin/python" "$@"
