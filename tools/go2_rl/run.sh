#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export GZ_VERSION=harmonic ROS_LOCALHOST_ONLY=1
export GZ_PARTITION="me332_rl_${UID}_$$"
export GZ_IP="$(hostname -I | awk '{print $1}')"
cd tools/go2_rl
mode=${1:-test}
case "$mode" in
  mission-test|mission-demo|carry-test|carry-demo)
    color=${2:-random}
    case "$color" in
      random) color=$(python3 -c 'import secrets; print(secrets.choice(["red","green","blue"]))') ;;
      red|green|blue) ;;
      *) echo 'Expected random, red, green or blue'; exit 2 ;;
    esac
    echo "Selected ball: $color"
    opts=(--course --stairs --ball "$color")
    if [[ $mode == mission-* ]]; then opts+=(--mission); fi
    ;;
  stairs-test|stairs-demo) opts=(--course --stairs) ;;
  course) opts=(--course --manual) ;;
  course-test|course-demo) opts=(--course) ;;
  demo|test) opts=() ;;
  keyboard|ros|bridge-test) opts=(--manual) ;;
  *) echo 'Usage: bash tools/go2_rl/run.sh [mission-test|mission-demo|carry-test|carry-demo|stairs-test|stairs-demo|course|course-test|course-demo|test|demo|keyboard|ros|bridge-test] [random|red|green|blue]'; exit 2 ;;
esac
work="${XDG_CACHE_HOME:-$HOME/.cache}/me332-go2"
mkdir -p "$work"
hash=9f14cb95e74ac9e5e30954da0fc0c33eaa41e337852ebed19fcee869279ade0b
verify() { echo "$hash  $1" | sha256sum -c --status; }
if ! verify "$work/policy.pt" 2>/dev/null; then
    url=https://raw.githubusercontent.com/fan-ziqi/rl_sar/376d42c9b128f963ab08579762d5a216a976ce39/policy/go2/robot_lab/policy.pt
    curl -fLSs --retry 3 --max-time 120 "$url" -o "$work/policy.pt.part"
    verify "$work/policy.pt.part" || { echo "Policy checksum mismatch"; exit 1; }
    mv "$work/policy.pt.part" "$work/policy.pt"
fi
if [[ ! -e "$work/libMe332RL.so" || go2.cc -nt "$work/libMe332RL.so" || carry.hh -nt "$work/libMe332RL.so" ]]; then
    g++ -std=c++17 -fPIC -shared -O2 -I/usr/include/eigen3 go2.cc -o "$work/libMe332RL.so.tmp" $(pkg-config --cflags --libs gz-sim8 gz-plugin2)
    mv "$work/libMe332RL.so.tmp" "$work/libMe332RL.so"
fi
run=$(mktemp -d "$work/run-XXXXXX")
echo "Results: $run"
ln -s "$work/libMe332RL.so" "$run/"
description="$(ros2 pkg prefix --share quadx_description)/xacro/robot.xacro"
if [[ $mode == course* || $mode == stairs-* || $mode == carry-* || $mode == mission-* ]]; then
    description=../../src/mars_robot_description/urdf/mars_robot.urdf.xacro
fi
xacro "$description" robot_name:=go2 enable_arm_control:=false target_camera_y:=0.40 > "$run/base.urdf"
python3 prepare.py "$run" "$work/policy.pt" "${opts[@]}"
gui=()
if [[ -f "$run/course.config" ]]; then gui=(--gui-config "$run/course.config"); fi
# WSLg D3D12 slowed physics markedly on this machine. Keep the override
# local to mission-demo. ME332_RENDER=auto uses the system GL selection.
if [[ $mode == mission-demo && -e /dev/dxg && ${ME332_RENDER:-soft} == soft ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4
    echo "WSLg mission view: software rendering (4 threads)"
fi
if [[ $mode == mission-test ]]; then
    gz sim -s -r --iterations 98000 "$run/flat.sdf"
    python3 audit_mission.py "$run/trajectory.csv" "$color"
elif [[ $mode == carry-test ]]; then
    gz sim -s -r --iterations 44500 "$run/flat.sdf"
    python3 audit_stairs.py "$run/trajectory.csv" "$color"
elif [[ $mode == stairs-test ]]; then
    gz sim -s -r --iterations 23500 "$run/flat.sdf"
    python3 audit_stairs.py "$run/trajectory.csv"
elif [[ $mode == course-test ]]; then
    gz sim -s -r --iterations 17000 "$run/flat.sdf"
    python3 audit_course.py "$run/trajectory.csv"
elif [[ $mode == course-demo || $mode == stairs-demo || $mode == carry-demo || $mode == mission-demo ]]; then
    gz sim -r "${gui[@]}" "$run/flat.sdf"
elif [[ $mode == test ]]; then
    gz sim -s -r --iterations 21500 "$run/flat.sdf"
    python3 audit.py "$run/trajectory.csv"
elif [[ $mode == demo ]]; then
    echo "Automatic demo only. For keyboard input use: bash tools/go2_rl/run.sh keyboard"
    gz sim -r "$run/flat.sdf"
else
    flags=("${gui[@]}")
    if [[ $mode == bridge-test ]]; then flags=(-s --iterations 9000);fi
    setsid gz sim -r "${flags[@]}" "$run/flat.sdf" >"$run/server.log" 2>&1 &
    server=$!
    cleanup() {
        if kill -0 "$server" 2>/dev/null; then kill -INT -- "-$server" || true; fi
        wait "$server" || true
    }
    trap cleanup EXIT
    trap 'exit 130' INT TERM
    for i in {1..200};do
        if [[ -s "$run/trajectory.csv" ]];then break;fi
        kill -0 "$server" || { tail "$run/server.log";exit 1; }
        sleep .1
    done
    [[ -s "$run/trajectory.csv" ]] || { tail "$run/server.log"; exit 1; }
    if [[ $mode == course ]]; then mode=keyboard; fi
    if [[ $mode == keyboard ]]; then
        echo "Click ME332 | Go2 Keyboard, then hold W or a direction button. Gazebo and terminal do not read keys."
    fi
    python3 control.py "$mode" "$server"
    if [[ $mode == bridge-test ]]; then
        python3 - "$run/trajectory.csv" <<'CHECK'
import numpy as np, sys
d = np.genfromtxt(sys.argv[1], names=True, delimiter=',')
if d['x'][-1] < .4 or d['z'][-1] < .2 or d['cmd_x'][-1] != 0 or abs(d['vx'][-20:].mean()) > .1:
    raise SystemExit('FAIL: ROS input or stale-command stop')
print('PASS: ROS command and watchdog stop')
CHECK
    fi
fi
