#!/usr/bin/env bash
# One-time setup on Ubuntu 22.04 / 24.04, including Windows through WSL2 (Windows 11 shows the
# windows). Needs internet, sudo, ~5 GB disk, ~20 min. Installs Gazebo Harmonic too.
#   Windows: install WSL2 once in PowerShell (admin):  wsl --install -d Ubuntu-24.04
#            then in the Ubuntu terminal:  git clone https://github.com/aaronkoolkoder/kestrel.git ~/kestrel
#                                          ~/kestrel/sim/setup_linux.sh
#   Clone inside WSL (~/kestrel), not under /mnt/c: builds there are ~10x slower.
set -e
cd "$(dirname "$0")"
PX4_TAG=${PX4_TAG:-v1.16.2}
. /etc/os-release
[ "$ID" = ubuntu ] || echo "Warning: only tested on Ubuntu; you have $PRETTY_NAME"

sudo apt-get update
sudo apt-get install -y git cmake ninja-build build-essential curl lsb-release gnupg \
     python3-venv python3-dev python3-pip libgl1 libglib2.0-0 libxkbcommon-x11-0 libxcb-xinerama0 libegl1

# Gazebo Harmonic from the Gazebo developers' apt repository (plus its Python bindings)
if ! command -v gz >/dev/null; then
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y gz-harmonic
fi
sudo apt-get install -y python3-gz-transport13 python3-gz-msgs10 libgz-transport13-dev libgz-msgs10-dev
gz sim --versions

# Python env for the sim + turret.py, on the system python3 (Gazebo's bindings are built for it)
[ -d .venv ] || /usr/bin/python3 -m venv .venv
export PATH="$PWD/.venv/bin:$PATH"
python -m pip install -q --upgrade pip
python -m pip install -q -r requirements.txt
python -m pip install -q "empy==3.3.4" kconfiglib jinja2 pyyaml toml jsonschema pyros-genmsg packaging \
               future lxml psutil six setuptools wheel pyulog
# the protobuf version Gazebo's Python bindings were generated with
MSGS=$(python3 -c 'import glob; print((glob.glob("/usr/lib/python3/dist-packages/gz/msgs10/image_pb2.py") + [""])[0])')
PB=$(sed -n 's/^# Protobuf Python Version: //p' "$MSGS" 2>/dev/null || true)
[ -n "$PB" ] || PB=$(dpkg-query -W -f='${Version}' python3-protobuf 2>/dev/null | sed 's/^[0-9]*://; s/[-+].*//')
[ -n "$PB" ] && python -m pip install -q "protobuf==$PB" || echo "Note: couldn't tell Gazebo's protobuf version"

if [ ! -d px4 ]; then
  echo "Downloading PX4 $PX4_TAG (~1.7 GB)..."
  git clone --depth 1 --branch "$PX4_TAG" --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git px4
  git -C px4/platforms/nuttx/NuttX/nuttx tag nuttx-11.0.0 2>/dev/null || true
fi

echo "Building PX4 (flat-world build)..."
make -C px4 px4_sitl CMAKE_ARGS="-DCMAKE_DISABLE_FIND_PACKAGE_Protobuf=ON"
echo "Building PX4 for Gazebo..."
sed -i 's/^set(CMAKE_CXX_STANDARD 14)/set(CMAKE_CXX_STANDARD 17)/' px4/CMakeLists.txt
sed -i $'s/^\t\t-Werror$/\t\t-Wno-error/' px4/cmake/px4_add_common_flags.cmake
printf 'CONFIG_MODULES_SIMULATION_GZ_PLUGINS=n\n' > px4/boards/px4/sitl/kestrel.px4board
make -C px4 px4_sitl_kestrel

echo
echo "Setup done. From the repo root:  python3 flight/turret.py --sim walk"
