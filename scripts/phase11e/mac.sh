#!/usr/bin/env bash
# Fixed targets, four independent LIBERO processes. No model or downloads.
set -euo pipefail
cd "$(dirname "$0")/../.."
base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
py="${VLA_PYTHON:-$base/.venv/bin/python}"
export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
export HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false

mkdir -p artifacts/phase11e
out=$(mktemp -d artifacts/phase11e/step-XXXXXXXX)
echo "OUTPUT $out"
git rev-parse HEAD > "$out/head.txt"
shasum -a 256 scripts/phase11e/{probe,plot}.py scripts/phase11c/{backend,kinematics,jtc}.py \
  scripts/phase11d/crisp.py install/phase11c_jtc_bridge/bin/jtc_bridge \
  install/phase11d/{bin/crisp_bridge,share/phase11d_crisp_bridge/controller.yaml} \
  artifacts/phase11c/kin-chain.dylib > "$out/versions.sha256"
for k in A1 A2 B C; do
  echo "Running $k"
  "$py" -B -u -m scripts.phase11e.probe "$out" "$k" 2>&1 | tee "$out/$k.log" | grep -E '^RESULT|^CRISP_READY' || {
    tail -20 "$out/$k.log" >&2
    exit 1
  }
done
"$py" -B -m scripts.phase11e.plot "$out"
