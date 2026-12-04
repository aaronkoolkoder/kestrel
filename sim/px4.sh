#!/usr/bin/env bash
# Start PX4 SITL with its built-in physics (SIH): no Gazebo needed, runs headless on a Mac.
#   sim/px4.sh                  interactive pxh> shell (type 'shutdown' or Ctrl+C to stop)
#   GAZEBO=1 sim/px4.sh         fly the drone in Gazebo instead (start sim/gazebo.sh first)
# Ryan's setup (Gazebo, WSL2/Linux) works too: run 'make px4_sitl gz_x500' in PX4-Autopilot
# instead of this script. simulator.py only needs PX4's MAVLink on udp 14540.
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"
if [ "${GAZEBO:-0}" = 1 ]; then
  BUILD="$ROOT/px4/build/px4_sitl_kestrel"
  [ -x "$BUILD/bin/px4" ] || { echo "PX4 for Gazebo not built yet. Run: sim/setup_gazebo.sh"; exit 1; }
else
  BUILD="$ROOT/px4/build/px4_sitl_default"
  [ -x "$BUILD/bin/px4" ] || { echo "PX4 not built yet. Run: sim/setup_mac.sh"; exit 1; }
fi
mkdir -p "$BUILD/rootfs"
cd "$BUILD/rootfs"
rm -f dataman parameters*.bson   # fresh start: default params every run
if [ "${GAZEBO:-0}" = 1 ]; then
  # attach to the drone already in Gazebo's world (sim/gazebo.sh); home position comes from the world.
  export GZ_IP=127.0.0.1 PX4_SIMULATOR=gz PX4_SYS_AUTOSTART=4001 PX4_GZ_STANDALONE=1 \
         PX4_GZ_WORLD=kestrel PX4_GZ_MODEL_NAME=kestrel
  exec "$BUILD/bin/px4" "$@" "$BUILD/etc"
fi
export PX4_SIM_MODEL=sihsim_quadx
export PX4_HOME_LAT=${PX4_HOME_LAT:-43.4723}    # University of Waterloo
export PX4_HOME_LON=${PX4_HOME_LON:--80.5449}
export PX4_HOME_ALT=${PX4_HOME_ALT:-330}
exec "$BUILD/bin/px4" "$@" "$BUILD/etc"
