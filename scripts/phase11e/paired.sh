#!/usr/bin/env bash
# 11E.2–4. Existing local builds and caches only. All new outputs get a fresh directory.
set -euo pipefail
cd "$(dirname "$0")/../.."
base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
py="${VLA_PYTHON:-$base/.venv/bin/python}"
export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
export HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false

sim_python() {
  PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo" "$py" -B -u -m "scripts.phase11e.$1" "${@:2}"
}

record_trial() {
  local dir="$1" route="$2" index="$3"
  echo "Running $dir $route $index"
  .rpent-venv/bin/python -B -u -m scripts.phase11e.live "$out/$dir" "$route" "$index" "${@:4}" \
    2>&1 | tee "$out/$dir/$route$index.log"
}

mkdir -p artifacts/phase11e
out=$(mktemp -d artifacts/phase11e/paired-XXXXXXXX)
echo "OUTPUT $out"
mkdir "$out/live" "$out/fallback" "$out/isolation"
git rev-parse HEAD > "$out/head.txt"
shasum -a 256 scripts/phase11e/*.{py,sh} scripts/phase11c/{backend,kinematics,jtc,replay_managed}.py \
  scripts/phase11d/crisp.py scripts/phase06/run.py scripts/phase09e/{run,scene}.py \
  install/phase11c_jtc_bridge/bin/jtc_bridge install/phase11d/{bin/crisp_bridge,share/phase11d_crisp_bridge/controller.yaml} \
  artifacts/phase11c/kin-chain.dylib > "$out/versions.sha256"

sim_python replay "$out/replay-final" > "$out/replay-final.log" 2>&1
sim_python replay_plot "$out/replay-final"
for route in A B C; do record_trial live "$route" 0; done
sim_python report "$out" --check-start
for route in B C A; do record_trial live "$route" 1; done
for route in C A B; do record_trial live "$route" 5; done
record_trial fallback A 0 --preview
sim_python isolation "$out/isolation" > "$out/isolation/run.log" 2>&1
sim_python poses "$out/live" > "$out/poses.log" 2>&1
sim_python report "$out"
echo "Report: $out/index.html"
