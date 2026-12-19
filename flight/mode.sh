#!/bin/sh
# Switch the Pi between turret mode (the boot default) and follow mode.
#   ~/kestrel/flight/mode.sh follow     stop turret, start face_follow.py (slow test settings)
#   ~/kestrel/flight/mode.sh turret     stop follow, start turret.py again
#   ~/kestrel/flight/mode.sh status     which one is running
# Only switch with the drone landed. A reboot always comes back in turret mode.
set -e
case "$1" in
  follow) sudo systemctl stop turret; sudo systemctl start follow ;;
  turret) sudo systemctl stop follow; sudo systemctl start turret ;;
  status) ;;
  *) echo "usage: $0 follow|turret|status"; exit 1 ;;
esac
sleep 1
for s in turret follow; do echo "$s: $(systemctl is-active $s || true)"; done
