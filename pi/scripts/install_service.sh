#!/bin/sh
# Install the robot program as a systemd user service (pi/systemd/robot.service).
# Run on the Pi as the pi user, from anywhere:   sh ~/404RobotNotFound-robotics/pi/scripts/install_service.sh
# No sudo here. For it to start at boot without anyone logged in, run ONCE yourself:
#   sudo loginctl enable-linger pi
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$HOME/.config/systemd/user"
cp "$HERE/systemd/robot.service" "$HOME/.config/systemd/user/robot.service"
systemctl --user daemon-reload
systemctl --user enable robot
systemctl --user restart robot
sleep 3
systemctl --user --no-pager status robot | head -5
if [ "$(loginctl show-user "$USER" -p Linger --value)" != "yes" ]; then
    echo
    echo "Not started at boot yet: run once:  sudo loginctl enable-linger $USER"
fi
