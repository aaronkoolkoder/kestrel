#!/usr/bin/env bash
# Run once on the Raspberry Pi (needs internet):  bash scripts/setup.sh
set -e
cd "$(dirname "$0")/.."

sudo apt update
sudo apt install -y python3-opencv python3-picamera2 python3-serial python3-numpy

# Serial access to the Arduino without sudo (takes effect after re-login/reboot)
sudo usermod -aG dialout "$USER"

echo
python3 -c "import cv2; print('OpenCV', cv2.__version__)"
echo "Setup done. If this was the first run, reboot once:  sudo reboot"
