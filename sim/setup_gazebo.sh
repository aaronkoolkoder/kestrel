#!/usr/bin/env bash
# One-time setup for Gazebo mode on a Mac, after sim/setup_mac.sh. Needs internet, ~10 min.
#  - installs Gazebo Harmonic from OSRF's Homebrew tap (prebuilt for Apple silicon)
#  - installs the protobuf version Gazebo's Python bindings were built with into .venv
#  - builds PX4 with the Gazebo bridge as px4/build/px4_sitl_kestrel (the SIH build is left alone)
set -e
cd "$(dirname "$0")"
[ -x px4/build/px4_sitl_default/bin/px4 ] || { echo "Run sim/setup_mac.sh first"; exit 1; }

if ! command -v gz >/dev/null; then
  echo "Installing Gazebo Harmonic. Homebrew asks you to trust OSRF's tap (the Gazebo developers) first."
  brew tap osrf/simulation
  brew trust osrf/simulation 2>/dev/null || true     # newer Homebrew refuses untrusted taps
  brew install gz-harmonic
fi
gz sim --versions

# Gazebo's Python bindings (used by simulator.py) need this exact protobuf version
PYVER=$(.venv/bin/python -c 'import sys; print(f"python{sys.version_info[0]}.{sys.version_info[1]}")')
MSGS=$(ls "$(brew --prefix)/lib/$PYVER/site-packages/gz/msgs10/image_pb2.py" 2>/dev/null || true)
[ -n "$MSGS" ] || { echo "No Gazebo Python bindings for $PYVER. Recreate .venv with Homebrew's python3."; exit 1; }
PB=$(sed -n 's/^# Protobuf Python Version: //p' "$MSGS")
.venv/bin/python -m pip install -q "protobuf==$PB"

# PX4 v1.16 + Homebrew's protobuf/abseil: they need C++17, and their headers trip PX4's -Werror
sed -i '' 's/^set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' px4/CMakeLists.txt
sed -i '' $'s/^\t\t-Werror$/\t\t-Wno-error/' px4/cmake/px4_add_common_flags.cmake
# skip PX4's optional Gazebo plugins (optical flow, video streaming): they need OpenCV's C++ library
printf 'CONFIG_MODULES_SIMULATION_GZ_PLUGINS=n\n' > px4/boards/px4/sitl/kestrel.px4board

echo "Building PX4 for Gazebo..."
export PATH="$PWD/.venv/bin:$PATH"
make -C px4 px4_sitl_kestrel

echo
echo "Gazebo setup done. Try:  python3 flight/turret.py --sim walk --gazebo   (from the repo root)"
