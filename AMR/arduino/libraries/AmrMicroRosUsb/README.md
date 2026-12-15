# Local UNO R4 USB-only micro-ROS dependency

Derived locally from micro_ros_arduino 2.0.8-jazzy. Upstream LICENSE/NOTICE/third-party notices retained. Headers and cortex-m4/libmicroros.a are copied unchanged. Only default_transport.cpp is compiled; wifi_transport.cpp/native_ethernet_transport.cpp and the Wi-Fi umbrella header are omitted. amr_microros_usb.h is the new minimal entry point.

Reason: unused WiFiUDP, WiFiS3 and associated UART objects consume several KB of the UNO R4's 32KB RAM when the general transport objects are linked. The full controller needs this RAM. This variant does NOT alter the original installed micro_ros_arduino library, ROS 2 message wire formats or middleware configuration.

AmrMicroRos defines its own runtime USB callbacks with explicit single-byte UART writes to avoid the experimentally observed mutable bulk-write boundary loss. That workaround is in the sketch, not a modification of the precompiled middleware.

Install remains local at ~/Arduino/libraries/AmrMicroRosUsb. The controller build should list this dependency and should not list WiFiS3. Keep this folder with the project setup when moving to another computer. It targets UNO R4 only; do not assume binaries are appropriate for another architecture.
