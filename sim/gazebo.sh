#!/usr/bin/env bash
# Start Gazebo with a scenario's 3D world (drone + people + trees). Start PX4 after it: GAZEBO=1 sim/px4.sh
#   sim/gazebo.sh walk            headless (the sim window / :8090 show the drone camera)
#   GZ_GUI=1 sim/gazebo.sh walk   also open Gazebo's own 3D window (orbit around with the mouse)
# Extra options go to the world writer, e.g. --hfov 102 for a Camera Module 3 Wide (sim/run.py passes it to both).
# The first run downloads the tree and people models from Gazebo Fuel (needs internet, cached after).
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
SCEN=${1:-walk}; shift || true
command -v gz >/dev/null || { echo "Gazebo not installed. Run: sim/setup_gazebo.sh"; exit 1; }
export GZ_IP=127.0.0.1                      # macOS: keep Gazebo's messaging on this machine
export GZ_SIM_RESOURCE_PATH="$ROOT/gz/models:$ROOT/px4/Tools/simulation/gz/models"
mkdir -p "$ROOT/gz"
"$ROOT/.venv/bin/python" "$ROOT/gazebo.py" --scenario "$SCEN" --out "$ROOT/gz/world.sdf" "$@"
if [ "${GZ_GUI:-0}" = 1 ]; then
  ( for _ in $(seq 1 120); do gz service -l 2>/dev/null | grep -q /world/kestrel/scene/info && break; sleep 1; done
    exec gz sim -g ) &
fi
exec gz sim -s -r --headless-rendering -v "${GZ_VERBOSE:-2}" "$ROOT/gz/world.sdf"
