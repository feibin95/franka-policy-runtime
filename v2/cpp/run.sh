#!/bin/bash
# Start the three compiled processes. This launcher requires no Python interpreter.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
scenario="${1:-episode}"
report="${2:-$root/artifacts/cpp-run/$scenario.json}"
policy_args=()
episode_args=(--report "$report")
loss=""
case "$scenario" in
    episode) ;;
    timeout) policy_args=(--delay-first 3.0); episode_args+=(--test-timeout) ;;
    policy-loss|guard-loss) loss="${scenario%-loss}"; episode_args+=(--mid-chunk-loss "$loss") ;;
    *) echo "Expected episode, timeout, policy-loss or guard-loss" >&2; exit 2 ;;
esac
export VLA_NATIVE_ASSETS="${VLA_NATIVE_ASSETS:-$root/artifacts/native-assets}"
for asset in policy.pt stats.txt policy-rng.bin black-bowl.mjb integration.bin initial_joint.txt gripper_current_action.txt; do
    if [[ ! -r "$VLA_NATIVE_ASSETS/$asset" ]]; then
        echo "Missing $asset in $VLA_NATIVE_ASSETS. Prepare the local assets with pixi run --locked prepare-cpp." >&2
        exit 1
    fi
done
export ROS_DOMAIN_ID="${VLA_ROS_DOMAIN_ID:-$((20 + RANDOM % 70))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
prefix="$root/.pixi/envs/default"
export AMENT_PREFIX_PATH="$root/install/robot_vla_interfaces:$prefix"
bin="$root/build/cpp/bin"
guard_exe="$root/install/robot_vla_guard/lib/robot_vla_guard/execution_guard"
policy_exe="$bin/vla_native_policy"
episode_exe="$bin/vla_native_episode"
for exe in "$guard_exe" "$policy_exe" "$episode_exe"; do
    if [[ ! -x "$exe" ]]; then echo "Missing executable: $exe" >&2; exit 1; fi
done
mkdir -p "$(dirname "$report")"
base="${report%.json}"
guard_pid="" policy_pid="" episode_pid=""
cleanup() {
    local pid
    for pid in "$episode_pid" "$policy_pid" "$guard_pid"; do
        if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if [[ "${VLA_NATIVE_AUDIT:-0}" = 1 ]]; then export DYLD_PRINT_LIBRARIES=1; fi

"$guard_exe" > "$base.guard.log" 2>&1 & guard_pid=$!
"$policy_exe" "${policy_args[@]}" > "$base.policy.log" 2>&1 & policy_pid=$!
export VLA_TEST_GUARD_PID="$guard_pid" VLA_TEST_POLICY_PID="$policy_pid"
printf 'role\tpid\texecutable\n' > "$base.processes.tsv"
record() { printf '%s\t%s\t%s\n' "$1" "$2" "$3" >> "$base.processes.tsv"; }
record guard "$guard_pid" "$guard_exe"
record policy "$policy_pid" "$policy_exe"
"$episode_exe" "${episode_args[@]}" > "$base.episode.log" 2>&1 & episode_pid=$!
record episode "$episode_pid" "$episode_exe"
restarted=""
while kill -0 "$episode_pid" 2>/dev/null; do
    for role in guard policy; do
        if [[ "$role" = guard ]]; then pid="$guard_pid"; else pid="$policy_pid"; fi
        if kill -0 "$pid" 2>/dev/null; then continue; fi
        status=0; wait "$pid" || status=$?
        if [[ "$role" = guard ]]; then guard_pid=""; else policy_pid=""; fi
        if [[ "$role" != "$loss" || "$status" != 137 || -n "$restarted" ]]; then
            echo "$role exited with status $status; see $base.$role.log" >&2
            exit 1
        fi
        sleep 2
        if [[ "$role" = guard ]]; then
            "$guard_exe" >> "$base.guard.log" 2>&1 & guard_pid=$!
            record guard-restart "$guard_pid" "$guard_exe"
        else
            "$policy_exe" >> "$base.policy.log" 2>&1 & policy_pid=$!
            record policy-restart "$policy_pid" "$policy_exe"
        fi
        restarted="$role"
    done
    if (( SECONDS >= 240 )); then echo "Episode timed out; see $base.episode.log" >&2; exit 1; fi
    sleep 0.1
done
if ! wait "$episode_pid"; then tail -15 "$base.episode.log" >&2; exit 1; fi
episode_pid=""
if [[ "$restarted" != "$loss" ]]; then echo "Missing expected restart for $loss" >&2; exit 1; fi
echo "Completed native $scenario. Report $report"
