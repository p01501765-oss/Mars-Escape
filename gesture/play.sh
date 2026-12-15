#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
export MARS_PLAY_CACHE="${MARS_PLAY_CACHE:-$HOME/mars-b-test}"
export PYTHONPATH="$MARS_PLAY_CACHE/social/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export GZ_PARTITION="go2_play_${UID}_$$"
export GZ_IP="$(hostname -I | cut -d' ' -f1)"
if [[ -d "$MARS_PLAY_CACHE/plugins" ]]; then
  export GZ_SIM_PHYSICS_ENGINE_PATH="$MARS_PLAY_CACHE/plugins"
  export GZ_RENDERING_PLUGIN_PATH="$MARS_PLAY_CACHE/plugins"
  export GZ_RENDERING_RESOURCE_PATH="$MARS_PLAY_CACHE/rendering"
fi
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4 QT_QPA_PLATFORM=xcb
exec python3 -u play_sim.py "$@"
