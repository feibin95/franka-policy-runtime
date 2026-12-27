#!/bin/bash
# Offline conversion and reference generation. The runtime never calls this script.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
reference="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
python="$reference/.venv/bin/python"
unset PYTHONPATH
export VLA_NATIVE_ASSETS="${VLA_NATIVE_ASSETS:-$root/artifacts/native-assets}"
export PYTORCH_ENABLE_MPS_FALLBACK=0
VLA_DEVICE=cpu "$python" cpp/tools/export_policy.py
VLA_DEVICE=cpu "$python" tests/parity/policy_oracle.py
VLA_DEVICE=mps "$python" tests/parity/capture.py
"$python" cpp/tools/prepare_assets.py "$root/artifacts/native-parity" "$VLA_NATIVE_ASSETS"
