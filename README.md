# microros-obstacle-rover

Firmware and a ROS 2 controller for a two-wheel rover with one forward ultrasonic sensor. An ESP32 running micro-ROS handles sensors, motor PWM and local command limits. A ROS 2 Jazzy node on a host decides speed and turn rate.

Status: the controller logic is unit-tested and runs in a closed-loop room simulation. No hardware measurements are recorded in this repository: stopping distance, message rates and reconnect behaviour have not been verified on a rover.

## Division of responsibility

| | ESP32 (`firmware/`) | Host (`rover_ws/src/rover_avoidance`) |
|---|---|---|
| Role | Sensor I/O, inverse kinematics, command limits | Avoidance state machine |
| Runs | Super-loop with an echo interrupt | 20 Hz timer |
| On host or link loss | Commands zero wheel speed once the last command is older than 500 ms | |

Two limits in `update_motors()` apply on every pass of the loop, in every connection state:

1. If the last `/cmd_vel` is more than 500 ms old, both velocities become zero.
2. If the last range update is less than 200 ms old and reads below 0.15 m, forward velocity becomes zero. Reversing and turning remain possible.

These are software checks. They take effect only while the loop runs, and agent calls can delay it. A stale or infinite range does not trigger the second limit. Neither is a substitute for a hardware stop.

The firmware pings the micro-ROS agent and rebuilds its ROS entities after a disconnect without rebooting.

## Interfaces

| Name | Type | Direction | Configured rate and QoS |
|---|---|---|---|
| `/imu/data_raw` | `sensor_msgs/Imu` | ESP32 to host | 50 Hz, best effort |
| `/range` | `sensor_msgs/Range` | ESP32 to host | Every third tick, about 16 Hz, best effort |
| `/cmd_vel` | `geometry_msgs/Twist` | Host to ESP32 | 20 Hz, reliable |
| `/avoider/state` | `std_msgs/String` | Host | 20 Hz |
| `/avoider/enable` | `std_srvs/SetBool` | Host | Autonomy is off by default. Also clears STUCK |

The transport is serial at 115200 baud, or UDP over Wi-Fi.

## Controller

`avoidance_logic.py` has no ROS dependency. It takes the median of the last five ranges, so a single false echo does not cause a manoeuvre.

    WAIT     no range for 0.5 s: stop
    CRUISE   0.15 m/s
    SLOW     range < 0.50 m: 0.07 m/s
    BACKUP   range < 0.30 m: reverse for 0.8 s
    TURN     rotate until 110 degrees by integrated gyro rate and range >= 0.80 m
    STUCK    a full turn without progress: stop until re-enabled

Turn direction alternates. The turn exceeds 90 degrees because a rover parallel to a wall cannot see it with a forward sensor.

Wheel speeds are open loop. The firmware maps commanded speed to duty with a fixed scale and a stiction offset, so actual speed depends on battery voltage and load.

## Test without hardware

    cd rover_ws/src/rover_avoidance && python3 -m pytest -q test/

This runs 13 tests, including five two-minute closed-loop runs with range noise, false echoes and gyro noise. The closest approach over the five seeds is 5.05 cm.

![Simulated trajectories](docs/room-traces.svg)

    pip install numpy opencv-python pillow
    python3 demo/room_demo.py

This regenerates the 90-second animation in `docs/demo`. The simulation calls the controller every 20 ms, not at the node's 20 Hz, and does not include the firmware or the link.

## Build for hardware

Requires Ubuntu with ROS 2 Jazzy.

    bash scripts/install_deps.sh              # PlatformIO, micro-ROS agent, workspace build
    cd firmware/esp32_microros_rover
    pio run -e esp32dev -t upload             # serial transport
    pio run -e esp32dev_wifi -t upload        # UDP transport, set credentials in include/config.h

Pins, geometry and limits are in [`include/config.h`](firmware/esp32_microros_rover/include/config.h). Wiring is in [WIRING_AND_FLASHING.md](firmware/esp32_microros_rover/WIRING_AND_FLASHING.md). The HC-SR04 echo output is 5 V and needs a divider.

With the wheels off the ground, check the limits before driving:

    bash scripts/bench_test.sh

Then start the agent and controller, and enable motion:

    bash scripts/start_workstation.sh
    ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"

The firmware uses the Jazzy `rclc` timer API. Humble needs the change noted in `main.cpp`. Keep the serial port free of debug output, because it carries the micro-ROS link.

## Limitations

- A single forward sensor does not see obstacles to the side, and soft or angled surfaces may return no echo. No echo is treated as clear.
- No wheel encoders, odometry, map or planner.
- The IMU low-pass filter is 44 Hz and the publish rate 50 Hz, so content above 25 Hz can alias.
- Gyro drift and wheel slip affect turn angle.

The ROS package manifest declares Apache-2.0. No license file is included.
