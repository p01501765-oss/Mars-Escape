#!/usr/bin/env bash
# Run in WSL after building the workspace. Only the simulation launched here is stopped.
set -eo pipefail
cd "$(dirname "$0")/.."
gui=true
case "${1:-}" in
  --headless) gui=false ;;
  --help|-h) echo "Usage: bash tools/run_me332.sh [--headless]"; exit 0 ;;
  "") ;;
  *) echo "Unknown option: $1" >&2; exit 2 ;;
esac
source /opt/ros/humble/setup.bash
source "$HOME/gz_ros2_control_ws/install/setup.bash"
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 GZ_VERSION=harmonic ROS_DOMAIN_ID="${ME332_DOMAIN:-71}"
export GZ_IP="$(hostname -I | awk '{print $1}')"
python3 -c 'import matplotlib, numpy'
if ros2 node list --no-daemon 2>/dev/null | grep -q '^/'; then
    echo "ROS domain $ROS_DOMAIN_ID already in use. Select an idle ME332_DOMAIN." >&2
    exit 2
fi
mkdir -p "$HOME/me332_runs"
out=$(mktemp -d "$HOME/me332_runs/$(date +%Y%m%d_%H%M%S)_XXXX")
echo "Run directory: $out"
log="$out/launch.log"
setsid ros2 launch mars_robot_description me332.launch.py profile:=bonus localization:=gazebo \
  stair_contact_planner:=true gui:="$gui" > "$log" 2>&1 &
pid=$!
cleanup() {
    grep -E 'STAIR (SWING|TOUCHDOWN|DESCENT|FAULT)' "$log" > "$out/footsteps.log" || true
    if kill -0 "$pid" 2>/dev/null; then
        kill -INT -- "-$pid" 2>/dev/null || true
        wait "$pid" || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
for i in {1..150}; do
    if grep -q 'Startup complete' "$log"; then break; fi
    if ! kill -0 "$pid" || (( i == 150 )); then tail -20 "$log"; exit 1; fi
    sleep 1
done
export GZ_PARTITION="$(sed -n 's/.*Gazebo Transport partition: //p' "$log" | head -1)"
[[ "$GZ_PARTITION" == mars_escape_* ]] || { echo 'Missing Gazebo partition'; exit 1; }
sleep 4
result=0
ros2 run mars_robot_description run_me332_chain.py --fast --color blue --out "$out" \
  2>&1 | tee "$out/mission.log" || result=$?
if [[ -s "$out/start_carry.csv" && -s "$out/feet.csv" && -s "$out/stairs.csv" ]]; then
    python3 tools/check_me332_run.py "$out" --full 2>&1 | tee "$out/audit.log" || result=1
else
    echo 'Incomplete mission telemetry' >&2
    result=1
fi
echo "Saved to $out"
if [[ "$gui" == true && -t 0 ]]; then
    read -r -p 'Press Enter to close this simulation.' || true
fi
exit "$result"
