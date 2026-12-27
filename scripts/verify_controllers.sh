#!/usr/bin/env bash
# Run from the workspace root after build-jtc. Each probe owns its ROS domain.
set -e
source install/setup.bash
ctest --test-dir build/single_axis_control --output-on-failure
for controller in forward_position jtc_position jtc_effort; do
    for delay in 100 400; do
        python scripts/verify_integrated_robot.py --system0 ros2_control --controller "$controller" \
            --delay "$delay" --output "artifacts/controllers/$controller-$delay.json"
    done
done
python scripts/compare_jtc_tracking.py --controllers
