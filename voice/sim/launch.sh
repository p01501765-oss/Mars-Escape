#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd ~/Mars-Escape
source /opt/ros/humble/setup.bash
source ~/gz_ros2_control_ws/install/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 GZ_VERSION=harmonic ROS_DOMAIN_ID=${ME332_DOMAIN:-$((31+RANDOM%65))}
export GZ_IP=$(hostname -I | awk '{print $1}')
if ros2 node list --no-daemon | grep -q '^/'; then echo 'Domain occupied'; exit 1; fi
mkdir -p ~/me332_runs
out=$(mktemp -d ~/me332_runs/voice_XXXXXX)
echo "$out"
log=$out/launch.log
setsid env --default-signal=INT ros2 launch mars_robot_description me332.launch.py profile:=bonus localization:=gazebo stair_contact_planner:=true gui:="${1:-true}" >"$log" 2>&1 &
pid=$!
cleanup(){
  # Let ros2 launch signal each child once before falling back to group cleanup.
  kill -INT "$pid" 2>/dev/null || true
  for i in {1..12}; do kill -0 -- "-$pid" 2>/dev/null || break; sleep 1; done
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for i in {1..150}; do
  grep -q 'Startup complete' "$log" && break
  if ((i > 35)) && tail -3 "$log" | grep -q 'Waiting messages on topic'; then
    echo 'ROS discovery timeout before spawn'
    exit 42
  fi
  kill -0 "$pid" || { tail "$log"; exit 1; }
  sleep 1
done
grep -q 'Startup complete' "$log"
export GZ_PARTITION=$(sed -n 's/.*Gazebo Transport partition: //p' "$log" | head -1)
[[ "$GZ_PARTITION" == mars_escape_* ]]
sleep 4
export PYTHONPATH="$PWD/src/mars_robot_description/scripts:$PYTHONPATH"
python3 -u "$here/bridge.py" "$out" "${2:-blue}" | tee "$out/actions.log"
