#!/bin/bash
# Run the headless HuNavSim demo and exit 0 only if it prints "[demo] RESULT: PASS".
# shellcheck disable=SC1091
source /hunav_ws/src/hunav_sim/docker/hunav_env.sh
set -u
log_dir="${HUNAV_RESULTS_DIR:-$(mktemp -d -t hunav_demo_XXXXXX)}"
export HUNAV_RESULTS_DIR="$log_dir"
mkdir -p "$log_dir"
ros2 launch /hunav_ws/src/hunav_sim/docker/demo/demo.launch.py 2>&1 | tee "$log_dir/demo.log"
# Scared agents: the AvoidRobot BT node prints this line when it runs
if grep -q "Reached safe distance for first time" "$log_dir/demo.log"; then
  echo "[demo] scared agent reaction (AvoidRobot BT node executed): yes"
else
  echo "[demo] scared agent reaction (AvoidRobot BT node executed): no"
fi
if grep -q "\[demo\] RESULT: PASS" "$log_dir/demo.log"; then
  exit 0
fi
echo "[demo] RESULT line missing or FAIL (see $log_dir/demo.log)"
exit 1
