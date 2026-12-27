#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
reference="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
site_packages="${VLA_SITE_PACKAGES:-$reference/.venv/lib/python3.12/site-packages}"
cmake -S cpp -B build/cpp -DCMAKE_BUILD_TYPE=Release \
    -DVLA_SITE_PACKAGES="$site_packages" -DTorch_DIR="$site_packages/torch/share/cmake/Torch"
cmake --build build/cpp --parallel "${VLA_BUILD_JOBS:-3}"
