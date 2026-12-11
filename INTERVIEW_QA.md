# Project 4: micro-ROS Obstacle-Avoiding Rover

> **Deeper interview Q&A.** The workstation walkthrough (setup, screen, step-by-step workflow, commands) is in [README.md](README.md). Paths in the tables below are relative to the workspace `src/` folder.


**Stack:** ESP32 · micro-ROS (rclc, PlatformIO) · ROS 2 Jazzy · HC-SR04 ultrasonic · MPU-6050 IMU · TB6612FNG motor driver

Firmware: [`firmware/esp32_microros_rover`](firmware/esp32_microros_rover). Host side: [`rover_ws/src/rover_avoidance`](rover_ws/src/rover_avoidance).

## 30-second pitch

> "A two-wheel rover where an ESP32 runs micro-ROS, so the microcontroller is a normal ROS 2 node. It publishes
> ultrasonic range and IMU data and subscribes to `/cmd_vel`. The avoidance decisions run on the ROS 2 host as a
> small state machine: cruise, slow, back up, then turn by a gyro-measured angle. The firmware keeps two safety rules
> that work even if the host crashes: a 500 ms command watchdog and a reflex stop at 15 cm. It also reconnects
> to the agent on its own after a link drop, with no reboot."

## Architecture

```mermaid
flowchart LR
  subgraph ESP32 firmware
    US[HC-SR04<br/>echo via interrupt] --> TMR[rclc timer 50 Hz]
    IMU[MPU-6050 I2C] --> TMR
    TMR -- /imu/data_raw best-effort --> XRCE
    TMR -- /range best-effort --> XRCE
    XRCE[XRCE-DDS client] -- /cmd_vel --> CB[cmd_vel callback]
    CB --> SAFE[watchdog 500 ms<br/>reflex stop 0.15 m] --> PWM[LEDC PWM 20 kHz<br/>TB6612]
  end
  XRCE <-- serial 115200 / UDP 8888 --> AG[micro_ros_agent]
  AG <-- DDS --> AV[obstacle_avoider<br/>host FSM 20 Hz]
  AV -- /cmd_vel --> AG
```

## Files and what to say about each

| File | What it does | Talking point |
|---|---|---|
| `firmware/.../src/main.cpp` | micro-ROS node on the ESP32 | Reconnect state machine. Best-effort sensors and a reliable command. Static message memory, no malloc in the loop. |
| `firmware/.../include/config.h` | Pins, kinematics, safety constants | Avoids strapping pins (GPIO 0/2/5/12/15). The 5 V echo pin needs a divider. Deadband compensation via `MIN_PWM`. |
| `firmware/.../platformio.ini` | Build with micro_ros_platformio | The micro-ROS library is cross-compiled per distro and transport. Run `clean_microros` after changing either. |
| `rover_avoidance/avoidance_logic.py` | FSM (ROS-free) | Median filter on range. Turn angle measured with the gyro, not with time. Latched STUCK state. |
| `rover_avoidance/obstacle_avoider_node.py` | ROS 2 node | Publishes `/cmd_vel` continuously, even zeros, to keep the watchdog fed. `sensor_data` QoS. |
| `launch/rover.launch.py` | agent + avoider + static TFs | Serial or UDP agent picked by a launch argument. |
| `test/test_avoidance_logic.py` | 13 tests incl. closed-loop room sim | The suite runs 5 seeds × 2 min in a 3×3 m room with a ±15° sensor cone, noise and bogus echoes. A longer 20 × 10 min sweep also had no wall contact. |

## How to run

The quickest path is `bash scripts/install_deps.sh` followed by `bash scripts/start_workstation.sh`. The manual steps are:

```bash
# firmware (once): PlatformIO CLI or the VS Code extension
cd firmware/esp32_microros_rover
pio run -e esp32dev -t upload              # USB serial transport

# host
# micro_ros_agent: build micro-ROS-Agent from source, or use Docker:
#   docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0
ros2 launch rover_avoidance rover.launch.py device:=/dev/ttyUSB0
ros2 topic hz /imu/data_raw                # ~50 Hz
ros2 topic echo /range
ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /avoider/state
```

## Design decisions (the "why" questions)

**1. What is micro-ROS and why use it instead of rosserial or a custom serial protocol?**
micro-ROS runs the ROS 2 client library (rcl + rclc) on the MCU. It talks XRCE-DDS, a lightweight DDS protocol, to an agent on the host, and the agent joins the normal DDS graph.
The ESP32 then shows up as a real ROS 2 node, with typed messages, QoS, and `ros2 topic`/`ros2 node` tooling, and no hand-written parser.
rosserial was ROS 1 only. A custom protocol means writing framing, versioning and message definitions yourself.

**2. Why is avoidance on the host and not the MCU?**
Decisions change often and are easier to test in Python. The FSM is unit-tested with a simulated room.
The MCU keeps only what must work even when everything else fails: the watchdog and the reflex stop. That is defence in depth: the host acts at 0.30 m, the firmware at 0.15 m.

**3. Explain the reconnection state machine.**
`WAITING_AGENT` pings the agent every 500 ms. `AGENT_AVAILABLE` creates the node, publishers, subscription, timer and executor.
`AGENT_CONNECTED` spins the executor and pings every 1 s. When a ping fails, `AGENT_DISCONNECTED` destroys the entities (with a zero session timeout, because the agent is gone) and goes back to waiting.
`update_motors()` runs in every state, so safety never pauses.

**4. QoS choices?**
Sensors are **best-effort**: a late IMU sample is worthless, and retries over a 115200-baud link would stall the stream.
`/cmd_vel` is **reliable**. The host subscriber must use `qos_profile_sensor_data`, because a RELIABLE subscriber does not match a BEST_EFFORT publisher and silently gets nothing.

**5. Why read the ultrasonic with an interrupt?**
`pulseIn()` blocks for up to about 25 ms waiting for the echo, which would starve the executor and the motor loop.
The ISR timestamps both edges of the echo pin, and the timer reads the previous ping's result before firing the next one. Pings are 60 ms apart, which is the HC-SR04's minimum cycle to avoid hearing the last ping's echoes.

**6. Why turn by gyro angle and not by time?**
Battery voltage, floor friction and motor differences all change the turn rate, so a timed turn is different every time. Integrating gyro z gives the actual angle.

**7. Why turn 110° and not 90°?**
With a single forward sensor the robot is blind to the sides. After a 90° turn it often drives parallel to the wall it just faced, and small heading errors bring it into a glancing contact.
In a 20 × 10 min closed-loop room sweep, turning 110° and requiring 0.8 m of clear space before driving raised the minimum wall clearance from about 2 cm to 5 cm.
The same test showed that a zero-width beam model collides every run, so the sensor's real cone width matters too.

**8. Why the median filter?**
HC-SR04 readings spike from soft surfaces, angled walls (the echo reflects away) and cross-talk. One bogus 5 cm reading must not trigger a backup.
A median of 5 rejects single outliers and adds only about two samples (120 ms) of lag.

**9. Why deadband compensation (`MIN_PWM`)?**
Gearmotors don't turn below a certain duty because of static friction. Mapping (0, 1] onto [MIN_PWM, 255] makes small velocity commands actually move the robot, which matters for slow approach speeds.

**10. Why can't the firmware `Serial.print()`?**
With serial transport, the UART is the micro-ROS link, and any stray byte corrupts XRCE frames. Debugging uses the LED, a second UART, or the Wi-Fi build.

## Likely follow-up questions

- *Odometry?* There are no encoders yet, so it's open-loop PWM. Next step: quadrature encoders on the ESP32's PCNT peripheral, publish `/odom`, and run the EKF from Project 2.
- *Real-time guarantees?* The rclc executor is single-threaded and deterministic in handle order. For hard timing, move motor control into a FreeRTOS task with higher priority than the micro-ROS task.
- *Memory?* Messages are static, and `frame_id` points into fixed char arrays. Sizing is set in micro-ROS's `colcon.meta` (max publishers, subscriptions, history). Large messages need a bigger MTU or fragmentation.
- *Time sync?* `rmw_uros_sync_session` aligns the ESP32 clock with the agent, so header stamps are comparable with host data (for TF and message_filters).
- *Wi-Fi vs serial?* Wi-Fi gives freedom but adds latency spikes and drops. Serial is deterministic but tethered. The best-effort sensor QoS tolerates Wi-Fi loss, and the watchdog covers command loss.

## Your hardware results (fill in)

| Measurement | Value |
|---|---|
| IMU publish rate (`ros2 topic hz /imu/data_raw`) | ___ Hz |
| Range rate | ___ Hz |
| Agent reconnect time after unplug/replug | ___ s |
| Stop distance at cruise speed (host stop / firmware reflex) | ___ cm / ___ cm |
| Gyro turn accuracy (commanded 110°, measured) | ___ ° |
