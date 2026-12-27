#!/usr/bin/env bash
# Run after build-jtc and setup_policy_env.sh, in a local simulation domain.
set -eo pipefail
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST HF_HUB_OFFLINE=1
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
out=artifacts/system1-feedback
mkdir -p "$out"
(cd src/robot_policy_demo && ../../scripts/policy_python.sh -m pytest -q -rs test) | tee "$out/unit.log"
ctest --test-dir build/single_axis_control --output-on-failure | tee "$out/ctest.log"
scripts/policy_python.sh scripts/verify_axis_policy.py | tee "$out/axis-policy.log"
python -u scripts/verify_goals.py --system0 ros2_control --controller jtc_effort \
    --goals 0.12 0.03 > "$out/act-loop.log" 2>&1
grep 'LeRobot act .*PolicyRunner | System 0 feedback' "$out/act-loop.log"
grep '子任务 2 完成' "$out/act-loop.log"
grep -m 1 '预测 50 步' "$out/act-loop.log"
grep '已确认进入位置保持' "$out/act-loop.log"
python -u scripts/verify_move_action.py --system0 ros2_control > "$out/move-action.log" 2>&1
grep 'PASS UUID=' "$out/move-action.log"
for backend in python ros2_control; do
    for delay in 0 100 200 400 800 1200; do
        file="$out/$backend-$delay"
        python scripts/verify_integrated_robot.py --system0 "$backend" \
            --delay "$delay" --output "$file.json" > "$file.log" 2>&1 || {
                head -15 "$file.log"
                exit 1
            }
        echo "PASS $file.json"
    done
done
