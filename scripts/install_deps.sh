#!/usr/bin/env bash
# Project 4 dependencies: PlatformIO (firmware), micro-ROS agent (host), serial permissions.
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"

echo "== PlatformIO CLI (or install the PlatformIO extension in VS Code)"
pip install --user -U platformio

echo "== serial port access for the ESP32 (log out/in afterwards)"
sudo usermod -aG dialout "$USER"

echo "== micro-ROS agent, built with micro_ros_setup into this workspace"
cd "$HERE/rover_ws"
source /opt/ros/jazzy/setup.bash
[ -d src/micro_ros_setup ] || git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
echo "Alternative with no build: docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0"
echo "Next: flash firmware (cd firmware/esp32_microros_rover && pio run -t upload), then bash scripts/start_workstation.sh"
