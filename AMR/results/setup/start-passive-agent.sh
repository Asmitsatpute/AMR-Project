#!/usr/bin/env bash
set -eo pipefail
source "$HOME/AMR/env.bash"
# MCU participant uses domain 0; Agent ROS_DOMAIN_ID does not override it.
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
port=/dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01
test -r "$port" && test -w "$port"
if pgrep -x micro_ros_agent >/dev/null; then echo 'Agent already running; refusing second serial owner' >&2; exit 1; fi
if fuser "$port" >/dev/null 2>&1; then echo 'Serial port already owned' >&2; exit 1; fi
exec "$HOME/AMR/micro_ros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent" serial --dev "$port" -b 115200 -v4
