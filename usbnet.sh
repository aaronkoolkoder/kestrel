#!/bin/bash
# Runs once at boot (via systemd.run in cmdline.txt), then removes itself.
# Brings the USB-C gadget link (usb0) up without NetworkManager (which ignores
# gadget devices by default) and without any DHCP/internet:
#   Pi = 169.254.7.2 (and IPv6 link-local), reachable as raspberrypi.local
set +e
LOG=/boot/firmware/usbnet.log
{
echo "usbnet.sh ran at $(date)"

rm -f /etc/NetworkManager/system-connections/usb0.nmconnection

cat > /etc/systemd/system/usb0-up.service <<'EOF'
[Unit]
Description=Bring up USB gadget network link (usb0)
BindsTo=sys-subsystem-net-devices-usb0.device
After=sys-subsystem-net-devices-usb0.device

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/ip link set usb0 up
ExecStart=-/sbin/ip addr add 169.254.7.2/16 dev usb0

[Install]
WantedBy=sys-subsystem-net-devices-usb0.device
EOF

mkdir -p /etc/systemd/system/sys-subsystem-net-devices-usb0.device.wants
ln -sf /etc/systemd/system/usb0-up.service \
  /etc/systemd/system/sys-subsystem-net-devices-usb0.device.wants/usb0-up.service

# make sure SSH is on
ln -sf /lib/systemd/system/ssh.service /etc/systemd/system/multi-user.target.wants/ssh.service
ls -la /etc/systemd/system/sys-subsystem-net-devices-usb0.device.wants/ /etc/systemd/system/multi-user.target.wants/ssh.service

sed -i 's| systemd.run=[^ ]*||; s| systemd.run_success_action=[^ ]*||; s| systemd.unit=kernel-command-line.target||' /boot/firmware/cmdline.txt
echo "cmdline now: $(cat /boot/firmware/cmdline.txt)"
rm -f /boot/firmware/usbnet.sh
sync
} >> "$LOG" 2>&1
exit 0
