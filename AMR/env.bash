# Source this file explicitly; it never starts nodes or opens serial devices.
export PATH="$HOME/.local/bin:$PATH"
export ARDUINO_DIRECTORIES_USER="$HOME/AMR/arduino"
export ARDUINO_DIRECTORIES_DATA="$HOME/.arduino15"
export ARDUINO_DIRECTORIES_DOWNLOADS="$HOME/.arduino15/staging"
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/AMR/micro_ros_ws/install/local_setup.bash" ]; then
    source "$HOME/AMR/micro_ros_ws/install/local_setup.bash"
fi
if [ -f "$HOME/AMR/ros2_ws/install/local_setup.bash" ]; then
    source "$HOME/AMR/ros2_ws/install/local_setup.bash"
fi
