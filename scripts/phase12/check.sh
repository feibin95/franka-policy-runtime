#!/usr/bin/env bash
# Offline by default. --live also uses the configured planner, MPS and LIBERO.
set -euo pipefail
cd "$(dirname "$0")/../.."
.rpent-venv/bin/python -B -m unittest -v scripts.phase12.test_planner scripts.phase12.test_session \
  scripts.phase09e.test_tools scripts.phase09d.test_recovery scripts.phase09b.test_metrics
export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo:$PWD/scripts/phase06"
export HF_HUB_OFFLINE=1 MUJOCO_GL=cgl TOKENIZERS_PARALLELISM=false
export LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
py="${WAM_PYTHON:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough/.venv/bin/python}"
"$py" -B -m pytest -v \
  src/robot_policy_demo/test/test_{arm_execution,arm_reliability,libero_runtime,trajectory_scheduler,inference_worker}.py \
  scripts/phase06/test_compare.py scripts/phase11/test_*.py scripts/phase11c/test_*.py \
  scripts/phase11f/test_*.py scripts/phase12/test_{policy,control}.py
if [[ "${1:-}" == --live ]]; then
  unset PYTHONPATH
  mkdir -p artifacts/phase12
  root=$(mktemp -d artifacts/phase12/recheck-XXXXXXXX)
  echo "OUTPUT $root"
  for c in sync cancel-running cancel lost normal pair pair-off pair-on pair-cancel; do
    .rpent-venv/bin/python -B -u -m scripts.phase12.demo "$c" --output "$root/$c"
  done
  .rpent-venv/bin/python -B - "$root" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
cases = ['pair-off', 'pair-on', 'pair-cancel']
states = [json.loads((root/k/'result-2.json').read_text())['after'] for k in cases]
for key in ['state_sha256', 'image_sha256', 'global_step', 'sim_time_s']:
    assert len({s[key] for s in states}) == 1, key
print('Matched handoff', states[0]['global_step'], states[0]['state_sha256'])
PY
  .rpent-venv/bin/python -B -u -m scripts.phase11.regression --normal
fi
