#!/usr/bin/env bash
# Replay the saved synchronous commands first. Each live profile gets its own warm-up.
set -euo pipefail
cd -- "$(dirname -- "$0")/../.."
base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
python="${VLA_PYTHON:-$base/.venv/bin/python}"
export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
export HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false
dir=$(mktemp -d artifacts/phase11c/osc-lookahead-XXXXXXXX)
echo "OUTPUT $dir"
"$python" -B -u -m scripts.phase11c.replay_osc "$dir" 2>&1 | tee "$dir/replay.log"
for profile in direct hermite-zero hermite; do
  scripts/phase06/mac.sh --phase11 --warm --cases S:0 --arm-backend osc \
    --osc-profile "$profile" --output "$dir/$profile" 2>&1 | tee "$dir/$profile.log"
done
"$python" -B -m scripts.phase11c.compare_osc "$dir"
"$python" -B -m scripts.phase11c.plot_osc "$dir"
echo "RESULT $dir/osc-summary.json"
