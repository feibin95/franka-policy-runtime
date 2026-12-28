#!/usr/bin/env bash
# Keep the existing ROS and v2 environments untouched. Only add pure Python packages locally.
set -euo pipefail
cd "$(dirname "$0")/../.."
base="${VLA_EXPERIMENT_ROOT:-$HOME/Documents/Codex/expert-rl-cpu-walkthrough}"
python="${VLA_PYTHON:-$base/.venv/bin/python}"
dir="$PWD/artifacts/phase06/sim-deps"
lib="$dir/libero/libero"
export LIBERO_CONFIG_PATH="$PWD/artifacts/phase06/libero_config"
export MUJOCO_GL=cgl HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false
if [[ ! -f "$lib/__init__.py" ]]; then
    uv pip install --index-url https://pypi.org/simple --python "$python" --target "$dir" --no-deps hf-libero==0.1.5
fi
if [[ ! -e "$lib/assets" ]]; then ln -s "$base/env/assets" "$lib/assets"; fi
for name in lerobot lerobot-0.7.1.dist-info; do
    if [[ ! -e "$dir/$name" ]]; then
        ln -s "$PWD/.policy-venv/lib/python3.14/site-packages/$name" "$dir/$name"
    fi
done
export PYTHONPATH="$dir:$PWD/src/robot_policy_demo"
mkdir -p "$LIBERO_CONFIG_PATH"
if [[ ! -e "$LIBERO_CONFIG_PATH/config.yaml" ]]; then
    printf 'benchmark_root: %s\nbddl_files: %s/bddl_files\ninit_states: %s/init_files\nassets: %s/assets\ndatasets: %s/datasets\n' "$lib" "$lib" "$lib" "$lib" "$dir" > "$LIBERO_CONFIG_PATH/config.yaml"
fi
if [[ "${1:-}" == "--inference-only" ]]; then
    shift
    exec "$python" -u scripts/phase06/bench_inference.py "$@"
fi
if [[ "${1:-}" == "--goal-pair" ]]; then
    shift
    if [[ "${1:-}" == "--baseline" ]]; then
        shift
        exec "$python" -B -u -m scripts.goal_pair.baseline "$@"
    fi
    exec "$python" -B -u -m scripts.goal_pair.run "$@"
fi
if [[ "${1:-}" == "--tabletop" ]]; then
    shift
    exec "$python" -B -u -m scripts.tabletop.run "$@"
fi
if [[ "${1:-}" == "--phase11" ]]; then
    shift
    exec "$python" -B -u -m scripts.phase11.run "$@"
fi
if [[ "${1:-}" == "--phase09e" ]]; then
    shift
    exec "$python" -B -u -m scripts.phase09e.scene "$@"
fi
if [[ "${1:-}" == "--wam-probe" ]]; then
    exec "$python" -u -m scripts.wam.probe
fi
if [[ "${1:-}" == "--whole" ]]; then
    shift
    exec "$python" -u -m scripts.wam.whole --device mps --group B --steps 520 "$@"
fi
if [[ "${1:-}" == "--continuous" ]]; then
    shift
    exec "$python" -u -m scripts.phase09c.scene --device mps "$@"
fi
if [[ "${1:-}" == "--prepare-scene" ]]; then
    shift
    exec "$python" -u -m scripts.phase09a.scene --device mps "$@"
fi
exec "$python" -u scripts/phase06/run.py --device mps "$@"
