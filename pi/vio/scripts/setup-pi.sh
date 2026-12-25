#!/bin/sh
# One-time set-up of a Pi Zero 2 W for the aircraft, on Raspberry Pi OS Lite
# (64-bit, Bookworm). Turns off everything that draws power and is not used
# in flight, enables the UART to the flight computer and installs the VIO service.
#
#   sudo sh setup-pi.sh            # keep Wi-Fi (SSH at the field)
#   sudo sh setup-pi.sh --no-wifi  # Wi-Fi off at boot (lowest power)
#
# Undo any line by editing /boot/firmware/config.txt and re-enabling the service.
set -e
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
CFG=/boot/firmware/config.txt
[ -f "$CFG" ] || CFG=/boot/config.txt
NOWIFI=0
[ "$1" = "--no-wifi" ] && NOWIFI=1

add() { grep -qxF "$1" "$CFG" || echo "$1" >> "$CFG"; }

echo "== config.txt =="
add "# --- aircraft-vio (setup-pi.sh) ---"
add "enable_uart=1"            # GPIO14/15 to the flight computer
add "dtoverlay=disable-bt"     # Bluetooth off; also gives the UART the good PL011
add "camera_auto_detect=1"
add "dtparam=audio=off"
add "hdmi_blanking=2"          # HDMI off (no screen in the plane)
add "max_framebuffers=0"
add "gpu_mem=64"              # enough for the ISP and the H.264 encoder at 720p
add "dtparam=act_led_trigger=none"
add "dtparam=act_led_activelow=on"  # activity LED off
add "arm_boost=0"
[ $NOWIFI = 1 ] && add "dtoverlay=disable-wifi"

echo "== serial console off (the UART belongs to the flight computer) =="
sed -i 's/console=serial0,[0-9]* //' /boot/firmware/cmdline.txt 2>/dev/null || true
systemctl disable --now serial-getty@ttyAMA0.service serial-getty@serial0.service 2>/dev/null || true

echo "== services not needed in flight =="
for s in bluetooth hciuart triggerhappy avahi-daemon ModemManager cups apt-daily.timer apt-daily-upgrade.timer man-db.timer e2scrub_all.timer; do
  systemctl disable --now "$s" 2>/dev/null || true
done

echo "== less writing to the SD card (log in RAM) =="
mkdir -p /etc/systemd/journald.conf.d
printf '[Journal]\nStorage=volatile\nRuntimeMaxUse=16M\n' > /etc/systemd/journald.conf.d/aircraft.conf

echo "== packages =="
apt-get install -y --no-install-recommends 'libcamera0.*' v4l-utils cpufrequtils \
  libtbb12 libfmt9 libopencv-core406 libopencv-imgproc406 libopencv-features2d406 libopencv-calib3d406 >/dev/null || true

echo "== aircraft-vio =="
[ -f /etc/aircraft-vio.conf ] || install -m 644 "$(dirname "$0")/../config/aircraft-vio.conf" /etc/aircraft-vio.conf
for b in . build-arm64/pi build; do
  d="$(dirname "$0")/../$b"
  if [ -f "$d/aircraft-vio" ]; then
    install -m 755 "$d/aircraft-vio" /usr/local/bin/aircraft-vio
    [ -f "$d/calibrate" ] && install -m 755 "$d/calibrate" /usr/local/bin/aircraft-calibrate
    [ -f "$d/replay" ] && install -m 755 "$d/replay" /usr/local/bin/aircraft-replay
    break
  fi
done
if [ ! -x /usr/local/bin/aircraft-vio ]; then
  echo "warning: no aircraft-vio here (take the artifact pi-vio of the CI run, or scripts/build-pi.sh)"
elif ldd /usr/local/bin/aircraft-vio | grep "not found"; then
  echo "warning: the libraries above are missing: aircraft-vio will not start."
  echo "  libcamera: this Pi has another version than the one it was built with; update"
  echo "  (sudo apt full-upgrade) or build again."
fi
install -m 644 "$(dirname "$0")/../systemd/aircraft-vio.service" /etc/systemd/system/
mkdir -p /home/pi/flights /home/pi/aircraft-vio /home/pi/calibration
chown -R pi:pi /home/pi/flights /home/pi/aircraft-vio /home/pi/calibration 2>/dev/null || true
systemctl daemon-reload
systemctl enable aircraft-vio.service
echo "done: reboot to apply config.txt"
