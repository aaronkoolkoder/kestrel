#!/usr/bin/env bash
# One-time setup on a Mac (Apple silicon or Intel). Needs internet, ~2 GB disk, ~10 min.
# Installs into sim/ only (sim/px4/ and sim/.venv/, both ignored by git); Homebrew is used
# for cmake, ninja and python3 (Gazebo mode needs Homebrew's Python).
set -e
cd "$(dirname "$0")"
PX4_TAG=${PX4_TAG:-v1.16.2}

command -v brew >/dev/null || { echo "Install Homebrew first: https://brew.sh"; exit 1; }
xcode-select -p >/dev/null 2>&1 || { echo "Install the Xcode command line tools: xcode-select --install"; exit 1; }
brew list cmake >/dev/null 2>&1 || brew install cmake
brew list ninja >/dev/null 2>&1 || brew install ninja
brew list python3 >/dev/null 2>&1 || brew install python3

[ -d .venv ] || "$(brew --prefix)/bin/python3" -m venv .venv
export PATH="$PWD/.venv/bin:$PATH"               # PX4's build needs these Python tools too
python -m pip install -q --upgrade pip
python -m pip install -q -r requirements.txt     # sim + turret.py (OpenCV, YOLO, pymavlink)
python -m pip install -q "empy==3.3.4" kconfiglib jinja2 pyyaml toml jsonschema pyros-genmsg packaging \
               future lxml psutil six setuptools wheel pyulog   # PX4 build tools

if [ ! -d px4 ]; then
  echo "Downloading PX4 $PX4_TAG (~1.7 GB)..."
  git clone --depth 1 --branch "$PX4_TAG" --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git px4
  # shallow clone has no NuttX tags; PX4's version script needs one (only affects the version string)
  git -C px4/platforms/nuttx/NuttX/nuttx tag nuttx-11.0.0 2>/dev/null || true
fi

echo "Building PX4 SITL..."
# - no protobuf: skips Gazebo message code (Homebrew's protobuf needs C++17; we use SIH, not Gazebo)
# - newer Apple clang errors on a VLA in PX4's dataman; keep it a warning
make -C px4 px4_sitl \
  CMAKE_ARGS="-DCMAKE_DISABLE_FIND_PACKAGE_Protobuf=ON -DCMAKE_CXX_FLAGS=-Wno-error=vla-cxx-extension"

echo
echo "Setup done. Try:  python3 flight/turret.py --sim walk   (from the repo root)"
