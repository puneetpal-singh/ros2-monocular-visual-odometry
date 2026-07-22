#!/usr/bin/env bash
set -euo pipefail

cd "$HOME/ros2_ws"
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u

set +e
timeout 8s ros2 run monocular_vo vo_node >/tmp/vo_node_smoke.log 2>&1
code=$?
set -e
cat /tmp/vo_node_smoke.log

if [[ "$code" -eq 124 ]]; then
  echo "node smoke ok: timed out while spinning"
  exit 0
fi

exit "$code"
