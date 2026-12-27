#!/usr/bin/env bash
# Same task, seed, fresh warm-up and independent closed loops. Keep prior runs.
set -euo pipefail
cd -- "$(dirname -- "$0")/../.."
scripts/phase11c/kin/build.sh
scripts/phase11c/bridge/build.sh
dir=$(mktemp -d artifacts/phase11c/pair-XXXXXXXX)
echo "OUTPUT $dir"
common=(--phase11 --warm --cases S:0)
scripts/phase06/mac.sh "${common[@]}" --arm-backend osc --record-steps --output "$dir/osc" 2>&1 | tee "$dir/osc.log"
scripts/phase06/mac.sh "${common[@]}" --arm-backend kdl-jtc --output "$dir/kdl-jtc" 2>&1 | tee "$dir/kdl-jtc.log"
base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
"${VLA_PYTHON:-$base/.venv/bin/python}" -B -m scripts.phase11c.compare "$dir"
