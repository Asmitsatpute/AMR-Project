#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=192.168.1.224 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
for port in /dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01 /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0; do
  if [[ ! -e "$port" ]] || fuser -s "$port"; then
    echo "Missing or busy: $port. Stop the other stack before switching." >&2
    exit 1
  fi
done
case "${1:-preview}" in
  preview) topic=/disconnected_motor_input; enabled=false ;;
  drive) topic=/cmd_vel; enabled=true ;;
  *) echo 'Usage: ./start.sh [preview|drive]' >&2; exit 2 ;;
esac
exec ros2 launch ./robot.launch.py hardware:=true drive_enabled:="$enabled" motor_topic:="$topic"
