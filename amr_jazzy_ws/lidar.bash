#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
prefix="$PWD/vendor/driver/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$prefix/lib:$LD_LIBRARY_PATH"
exec "$prefix/lib/rplidar_ros/rplidar_composition" --ros-args \
  -p serial_port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 \
  -p serial_baudrate:=115200 -p frame_id:=laser_link \
  -p inverted:=false -p angle_compensate:=true
