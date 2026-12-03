-- Kestrel drone: turret.py reads the camera itself. Stop WirePlumber (the desktop
-- audio/video service) probing cameras at login, so it can't grab or disturb the
-- camera turret.py is using (it tried, and failed with IPA errors, at every boot).
-- WirePlumber 0.4 (Pi OS Bookworm): sudo cp to /etc/wireplumber/main.lua.d/
libcamera_monitor.enabled = false
v4l2_monitor.enabled = false
