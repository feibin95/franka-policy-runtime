#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")/../../.."
install="$PWD/install/phase11d"
if [[ -n "${CRISP_ROOT:-}" ]]; then
  pixi_prefix="$CRISP_ROOT/.pixi/envs/default"
else
  IFS= read -r pixi_prefix < "$install/pixi-prefix.txt"
fi
export AMENT_PREFIX_PATH="$install:$pixi_prefix"
export PATH="$pixi_prefix/bin:/usr/bin:/bin:/usr/sbin:/sbin"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="$((2 + RANDOM % 97))"
unset CMAKE_PREFIX_PATH ROS_LOCALHOST_ONLY ROS_STATIC_PEERS CYCLONEDDS_URI
exec "$install/bin/crisp_bridge" "$install"
