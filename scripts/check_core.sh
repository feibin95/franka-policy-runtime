#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

export PYTHONPATH="$PWD/src/robot_policy_demo"
python -B -m pytest -q \
  src/robot_policy_demo/test/test_{system0,single_axis_dynamics,system0_performance,trajectory_tracking,trajectory_interpolator,trajectory_scheduler,goal_monitor,inference_worker,axis_runner,arm_reliability}.py \
  scripts/phase12/test_control.py scripts/tabletop/test_verify.py scripts/goal_pair/test_goal_pair.py
