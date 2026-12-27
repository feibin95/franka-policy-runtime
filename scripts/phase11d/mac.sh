#!/usr/bin/env bash
# Same LIBERO / SmolWAM interpreter as phase 06. Only the C++ plugin uses isolated Pixi.
set -euo pipefail
cd -- "$(dirname -- "$0")/../.."
case "${1:-tool}" in
  tool)
    if [[ $# -gt 0 ]]; then shift; fi
    exec .rpent-venv/bin/python -B -u -m scripts.phase11.tool_smoke --arm-backend crisp "$@" ;;
  probe|geometry)
    op="$1"
    base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
    python="${VLA_PYTHON:-$base/.venv/bin/python}"
    export PYTHONPATH="$PWD:$PWD/artifacts/phase06/sim-deps:$PWD/src/robot_policy_demo"
    export MUJOCO_GL=cgl LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
    export HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false
    if [[ "$op" == probe ]]; then exec "$python" -B -u -m scripts.phase11d.diagnose; fi
    "$python" -B -m scripts.phase11d.test_geometry export
    if [[ -n "${CRISP_ROOT:-}" ]]; then
      prefix="$CRISP_ROOT/.pixi/envs/default"
    else
      IFS= read -r prefix < install/phase11d/pixi-prefix.txt
    fi
    export PYTHONPATH="$PWD"
    exec "$prefix/bin/python" -B -m scripts.phase11d.test_geometry verify ;;
  *) echo 'Expected tool [--preview], probe or geometry' >&2; exit 2 ;;
esac
