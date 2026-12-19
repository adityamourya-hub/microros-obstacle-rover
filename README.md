# micro-ROS Obstacle-Avoiding Rover

<!-- portfolio-context -->
**Research track — Control.** Embedded sensor-to-actuator integration and closed-loop control experiments. [Research index](https://github.com/adityamourya-hub).
<!-- /portfolio-context -->

A two-wheel rover in which an **ESP32 runs as an ordinary ROS 2 node** through micro-ROS. The microcontroller reads an ultrasonic range sensor and an IMU, publishes them as standard ROS 2 topics, and turns `/cmd_vel` into motor PWM. A reactive state machine on the laptop decides where to drive. Two safety rules live on the microcontroller, so a crashed laptop or a dropped link cannot drive the rover into a wall.

**Stack:** ESP32 DevKit v1 · micro-ROS (rclc, XRCE-DDS) · ROS 2 Jazzy · PlatformIO · TB6612FNG H-bridge · HC-SR04 ultrasonic · MPU-6050 IMU · Python 3

| | |
|---|---|
| **Robot type** | Differential-drive ground rover |
| **Robotics layers covered** | Embedded I/O · actuation · sensing · reactive control · middleware · safety |
| **Runs on** | ESP32 (firmware, C++) + Ubuntu laptop (ROS 2 node, Python) |
| **Status** | Host logic tested in closed-loop simulation (13/13 tests). Firmware and wiring documented; see [Status](#status-limits-and-roadmap) |

**Contents:** [Demo](#demo) · [Concepts](#robotics-concepts-in-this-project) · [Architecture](#architecture) · [How it works](#how-it-works-step-by-step) · [How it's done in industry](#how-professionals-build-this) · [Getting started](#getting-started) · [Testing](#testing-and-verification) · [Roadmap](#status-limits-and-roadmap)

---

## Demo

![Rover in a simulated room](docs/demo/room_run.gif)

A 90 s run of `demo/room_demo.py`, captured 2026-12-12. It is the same closed-loop room simulation the unit tests use: a 3 × 3 m room, an HC-SR04-like ±15° cone with 1 cm noise and 3 % bogus echoes, a noisy gyro, and the repo's own `Avoider` state machine with the defaults from `config/avoider.yaml`. The rover cruises, slows inside 0.5 m, backs up inside 0.3 m, turns 110° on the gyro until 0.8 m ahead is clear, and repeats. It drove 10.2 m without touching a wall (minimum clearance 11.8 cm) and went through CRUISE → SLOW → BACKUP → TURN five times.

> This is **host-side logic in simulation**. The ESP32 firmware and the micro-ROS link were not running for this capture.

<details><summary>Unit tests (13 passed, including 5 closed-loop room seeds) and run output</summary>

![Run log](docs/demo/run_log.png)

</details>

```bash
pip install numpy opencv-python pillow pytest && python3 demo/room_demo.py
```

<!-- Hardware slot: add a photo of the assembled rover and a short floor-test clip
     (docs/demo/rover_photo.jpg, docs/demo/floor_test.gif) here. -->

The picture below is a drawn **illustration** of the workstation and bench, not a photo:

![Workstation and bench (illustration)](docs/workstation_bench.png)

---

## Robotics concepts in this project

New to robotics? Each concept below is used somewhere in this repo; the last column points to the code.

| Concept | What it means | Where it lives here |
|---|---|---|
| **Sense → decide → act loop** | Every robot repeats: read sensors, choose an action, drive actuators. | ESP32 senses and acts; the host decides |
| **Actuator / H-bridge** | A motor needs more current than a GPIO pin can give. An H-bridge (TB6612FNG) switches battery current through the motor in either direction. | `drive_motor()` in `main.cpp` |
| **PWM** | Pulse-width modulation: switching fully on/off very fast. The duty cycle (fraction of time on) sets average voltage, so motor speed. Run at 20 kHz so it is inaudible. | `PWM_FREQ_HZ`, `pwm_write()` |
| **Deadband compensation** | Below a minimum duty, gearmotors don't turn (static friction). Small commands are mapped onto `[MIN_PWM, 255]` so they still move the robot. | `speed_to_duty()` |
| **Differential-drive kinematics** | Two driven wheels, one caster. A body speed `v` and turn rate `ω` become wheel speeds `v_L = v − ω·b/2`, `v_R = v + ω·b/2` (b = track width). | `update_motors()` |
| **Time-of-flight ranging** | The HC-SR04 sends an ultrasonic ping and times the echo: `d = c·Δt / 2`, with c ≈ 343 m/s. | `ultrasonic_read()` |
| **Interrupt (ISR)** | Hardware calls a function on a pin edge, so the main loop never blocks waiting for the echo. | `echo_isr()` |
| **IMU / gyroscope** | Measures angular velocity. Integrating it over time gives the angle turned: `θ = Σ ω·Δt`. | `Avoider.step()`, TURN state |
| **Median filter** | Takes the middle of the last N readings. One bogus echo cannot trigger a backup. | `filtered_range` (window 5) |
| **Finite-state machine (FSM)** | Behaviour split into named states with explicit transitions. Easy to test and to explain. | `avoidance_logic.py` |
| **Watchdog** | If commands stop arriving, assume the brain is dead and stop. | `CMD_TIMEOUT_MS = 500` |
| **Reflex / safety layer** | A rule close to the hardware that overrides the planner. | `REFLEX_STOP_M = 0.15` |
| **micro-ROS / XRCE-DDS** | A cut-down ROS 2 client for microcontrollers. It talks to an *agent* on the PC, which relays its topics onto the normal DDS network. | `create_entities()`, `micro_ros_agent` |
| **QoS (best-effort vs reliable)** | Sensor streams use best-effort (a late IMU sample is useless, so never retry). Commands use reliable. Mismatched QoS means no data at all. | publishers in `main.cpp`, `qos_profile_sensor_data` in the node |
| **Clock synchronisation** | The ESP32 has no real clock. `rmw_uros_sync_session()` aligns it with the agent so message timestamps make sense. | `stamp()` |
| **REP-103 / REP-117 / REP-145** | ROS conventions: x-forward/y-left/z-up axes; `+inf` range means "nothing in range"; covariance `-1` means "no orientation estimate". | `sensor_timer_cb()`, `init_messages()` |

---

## Architecture

### System view

```mermaid
flowchart LR
  subgraph ESP32["ESP32 firmware (hard real-time, always on)"]
    US["HC-SR04<br/>echo timed by ISR"] --> TMR["rclc timer<br/>50 Hz"]
    IMU["MPU-6050<br/>I2C, 44 Hz LPF"] --> TMR
    TMR -->|"/imu/data_raw<br/>best-effort, 50 Hz"| XRCE["XRCE-DDS client"]
    TMR -->|"/range<br/>best-effort, ~16 Hz"| XRCE
    XRCE -->|"/cmd_vel (reliable)"| CB["cmd_vel callback"]
    CB --> SAFE["Safety gate<br/>500 ms watchdog<br/>0.15 m reflex stop"]
    SAFE --> KIN["Diff-drive IK<br/>+ deadband"]
    KIN --> PWM["LEDC PWM 20 kHz<br/>TB6612FNG"] --> M["Wheels"]
  end
  XRCE <-->|"serial 115200<br/>or UDP 8888"| AG["micro_ros_agent"]
  subgraph HOST["Laptop: ROS 2 Jazzy (soft real-time, may crash)"]
    AG <-->|DDS| AV["obstacle_avoider<br/>FSM @ 20 Hz"]
    AV -->|"/avoider/state"| MON["ros2 topic echo / RViz"]
    SRV["/avoider/enable<br/>SetBool"] --> AV
  end
```

### Who is responsible for what

| Layer | Runs on | Responsibility | If it fails |
|---|---|---|---|
| Firmware | ESP32 | Read sensors, publish, drive motors, enforce safety rules | Rover stops (board resets with motors off) |
| Transport | USB serial / Wi-Fi + agent | Carry topics between XRCE and DDS | Watchdog stops motors within 500 ms; firmware reconnects on its own |
| Decision | Laptop node | Choose `v`, `ω` from range and gyro | `/cmd_vel` stops, watchdog stops motors |

This split is the main design idea. Safety must not depend on the most complex, least reliable part of the system.

### ROS 2 interface

| Name | Type | Direction | Rate / QoS | Purpose |
|---|---|---|---|---|
| `/imu/data_raw` | `sensor_msgs/Imu` | ESP32 → host | 50 Hz, best-effort | Gyro z for measured turns (+ accel) |
| `/range` | `sensor_msgs/Range` | ESP32 → host | ~16 Hz, best-effort | Distance ahead |
| `/cmd_vel` | `geometry_msgs/Twist` | host → ESP32 | 20 Hz, reliable | Velocity command; also feeds the watchdog |
| `/avoider/state` | `std_msgs/String` | host | 20 Hz | `DISABLED`/`WAIT`/`CRUISE`/`SLOW`/`BACKUP`/`TURN`/`STUCK` |
| `/avoider/enable` | `std_srvs/SetBool` | service | on demand | Start/stop autonomy; also clears `STUCK` |

### Firmware connection state machine

The firmware follows the standard micro-ROS reconnection pattern: it keeps the motors safe while the agent is missing and rebuilds every entity when the agent comes back, with no reboot.

```mermaid
stateDiagram-v2
  [*] --> WAITING_AGENT
  WAITING_AGENT --> AGENT_AVAILABLE: ping ok (every 500 ms)
  AGENT_AVAILABLE --> AGENT_CONNECTED: create_entities() ok
  AGENT_AVAILABLE --> WAITING_AGENT: create failed
  AGENT_CONNECTED --> AGENT_DISCONNECTED: ping fails (checked every 1 s)
  AGENT_DISCONNECTED --> WAITING_AGENT: destroy_entities(), zero command
  note right of AGENT_CONNECTED: update_motors() runs in EVERY state
```

### Avoidance state machine

```mermaid
stateDiagram-v2
  [*] --> WAIT
  WAIT --> CRUISE: fresh range
  CRUISE --> SLOW: r < 0.50 m
  SLOW --> CRUISE: r ≥ 0.50 m
  CRUISE --> BACKUP: r < 0.30 m
  SLOW --> BACKUP: r < 0.30 m
  BACKUP --> TURN: after 0.8 s reversing
  TURN --> CRUISE: turned ≥ 110° AND r ≥ 0.80 m
  TURN --> STUCK: turned ≥ 360° without progress
  STUCK --> WAIT: /avoider/enable (human reset)
  note right of WAIT: any state except STUCK → WAIT if no range for 0.5 s
```

---

## How it works, step by step

**1. Ranging without blocking (firmware).** Every third 20 ms timer tick (60 ms, the HC-SR04's minimum ping interval) the firmware reads the result of the *previous* ping, publishes it, then fires the next ping. `echo_isr()` timestamps the echo's rising and falling edges, so the loop never waits inside `pulseIn()`. Distance is `width_us × 0.0001715` m. Out-of-range returns `+inf` (REP-117).

**2. IMU publishing (firmware).** The MPU-6050 runs at ±4 g / ±500 °/s with a 44 Hz on-chip low-pass filter, which is below the 50 Hz publish rate, so it acts as an anti-aliasing filter. Covariances come from datasheet noise density; orientation covariance is `-1` because no orientation is estimated.

**3. Deciding (host).** `obstacle_avoider` feeds every range into `Avoider.on_range()` and every gyro z into `on_gyro()`, then calls `step()` at 20 Hz. Staleness uses *receive time*, not the header stamp, because the question is "when did *I* last hear from the sensor?" The node publishes `/cmd_vel` on every tick, including zeros, so the watchdog stays fed and "stopped on purpose" looks different from "link lost".

**4. Turning by measurement, not by time.** TURN integrates `|ω_z|·Δt` until 110°. A timed turn varies with battery voltage and floor friction; a gyro-measured one doesn't. The turn is deliberately more than 90°: after a head-on stop, a 90° turn leaves the rover running parallel to the wall, where a forward sensor sees nothing. In the closed-loop test (20 × 10 min) that raised minimum wall clearance from about 2 cm (80°) to 5 cm.

**5. Acting with a safety gate (firmware).** `update_motors()` runs in every loop iteration, in every connection state:

```text
if no /cmd_vel for 500 ms           -> v = ω = 0          (watchdog)
if fresh range < 0.15 m and v > 0   -> v = 0              (reflex: turning and reversing still allowed)
v_L = v − ω·b/2,  v_R = v + ω·b/2   (b = 0.13 m)
duty = MIN_PWM + |v_wheel|/v_max · (255 − MIN_PWM)   (deadband compensation)
```

The host's stop distance (0.30 m) is larger than the firmware reflex (0.15 m), so the host normally acts first and the reflex is only the backstop.

---

## Key design decisions

| Decision | Alternative | Why this one |
|---|---|---|
| micro-ROS on the MCU | rosserial-style custom serial protocol | Real ROS 2 topics, QoS and introspection (`ros2 topic hz`) with no custom bridge code |
| Decisions on the host, safety on the MCU | All logic on the MCU | Host logic is easy to change and test; safety stays where it can't crash with the laptop |
| Best-effort sensors, reliable commands | Everything reliable | Retrying old sensor samples wastes a slow serial link; a lost command matters more |
| Median-of-5 range | Moving average | A mean is dragged by one bogus 4 m echo; a median ignores it |
| Pure-Python FSM with no ROS imports | Logic inside the node | Testable with plain `pytest` and a closed-loop simulator |
| PlatformIO + `micro_ros_platformio` | ESP-IDF + micro-ROS component | Builds the micro-ROS library per distro and transport automatically. ESP-IDF is the more common route in production firmware |

---

## How professionals build this

This project uses the same pattern as commercial mobile robots, at hobby scale. The table shows where it already matches industry practice and what a production version would change.

| Area | This repo | Production practice |
|---|---|---|
| **MCU ↔ computer split** | ESP32 does I/O and safety; laptop decides | Same pattern. A real-time MCU or motor controller owns motor loops and safety, and a Linux computer runs autonomy (common in AMRs, drones and cobots) |
| **Middleware on the MCU** | micro-ROS over serial/UDP | micro-ROS, or a custom binary protocol over CAN / EtherCAT for deterministic timing |
| **Motor control** | Open-loop PWM with deadband compensation | Closed-loop velocity PID per wheel using encoders, often in a dedicated high-priority RTOS task or a motor-driver IC |
| **Obstacle sensing** | One forward ultrasonic sensor | 2D/3D LiDAR or depth cameras for navigation, plus a **safety-rated** laser scanner wired to a safety PLC for protective stops |
| **Safety** | Software watchdog + reflex stop | Hardware E-stop circuit, safe torque off (STO), and safety functions designed to standards such as ISO 13849 / IEC 61508; software stops are an extra layer, never the only one |
| **Behaviour logic** | Hand-written FSM | FSMs or behaviour trees (e.g. BehaviorTree.CPP in Nav2); reactive avoidance sits under a planner, not instead of one |
| **Navigation** | Reactive: bounce off obstacles | Map + localisation + global planner + local controller (see [exploration_amr](https://github.com/adityamourya-hub/exploration_amr)) |
| **Firmware updates & fleet** | USB flashing | OTA updates with signed images, A/B partitions and rollback; telemetry to a fleet dashboard |
| **Testing** | Unit tests + closed-loop sim; bench script | Same idea scaled up: SIL in simulation, HIL with real boards on a rig, then floor tests with logged metrics |

---

## Hardware bench

| Item | Role |
|---|---|
| ESP32 DevKit v1 | Firmware: sensors, motor PWM, micro-ROS client, safety rules |
| Two-wheel chassis + 2 gearmotors + caster | The robot |
| TB6612FNG motor driver | PWM → motor current (H-bridge) |
| HC-SR04 ultrasonic | Distance ahead, 2 cm – 4 m (**5 V echo needs a voltage divider**) |
| MPU-6050 IMU (I2C) | Gyro z for measured turns, plus accelerometer |
| 2S Li-ion pack + 5 V buck | Motor and logic power |
| USB cable | Flashing, serial micro-ROS link, bench power |
| Multimeter, jumper wires | Wiring checks — a common ground is not optional |

Pin assignments are in [`include/config.h`](firmware/esp32_microros_rover/include/config.h). Strapping pins (GPIO 0, 2, 5, 12, 15) are avoided for motor and sensor I/O; GPIO 2 is used only for the status LED. Wiring diagram: [`docs/wiring.png`](docs/wiring.png) · pin table and flashing notes: [`WIRING_AND_FLASHING.md`](firmware/esp32_microros_rover/WIRING_AND_FLASHING.md)

---

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md                     micro-ROS vs rosserial, reconnect FSM, QoS choices
├── demo/room_demo.py                   closed-loop room simulation used for the GIF
├── docs/                               architecture, wiring, bench illustration, demo images
├── scripts/
│   ├── install_deps.sh                 PlatformIO, dialout group, micro-ROS agent
│   ├── start_workstation.sh            tmux: agent + avoider | sensor rates | state
│   └── bench_test.sh                   guided test with wheels off the ground
├── firmware/esp32_microros_rover/      runs ON the ESP32
│   ├── platformio.ini                  board, micro-ROS distro + transport (serial / wifi)
│   ├── include/config.h                pins, kinematics, timing, safety constants
│   ├── src/main.cpp                    sensors, PWM, watchdog, reflex stop, reconnect FSM
│   └── WIRING_AND_FLASHING.md
└── rover_ws/src/rover_avoidance/       runs on the LAPTOP
    ├── rover_avoidance/avoidance_logic.py        FSM (ROS-free)
    ├── rover_avoidance/obstacle_avoider_node.py  ROS 2 node
    ├── launch/rover.launch.py                    agent + avoider + static TFs
    ├── config/avoider.yaml
    └── test/test_avoidance_logic.py              13 tests incl. closed-loop room sim
```

---

## Getting started

### Install

```bash
bash scripts/install_deps.sh     # PlatformIO + dialout group + micro-ROS agent (log out/in once)
```

Requires Ubuntu + ROS 2 Jazzy (shared base setup: [workstation](https://github.com/adityamourya-hub/workstation)). The agent can also run in Docker:

```bash
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0
```

### Flash the firmware (USB only, no battery yet)

```bash
cd firmware/esp32_microros_rover
pio run -e esp32dev                 # first build compiles micro-ROS: several minutes
pio run -e esp32dev -t upload
```

Fast-blinking LED = waiting for the agent. Solid = connected.

### Bring it up

```bash
# 1. Agent: the ESP32 becomes a ROS 2 node
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 node list                      # /rover_base
ros2 topic list                     # /imu/data_raw  /range  /cmd_vel

# 2. Check the sensors
ros2 topic hz /imu/data_raw         # ~50 Hz
ros2 topic hz /range                # ~16 Hz
ros2 topic echo /range --field range    # move your hand: the number follows it

# 3. Bench test, wheels off the ground
bash scripts/bench_test.sh          # forward, watchdog stop, turn, reflex stop, unplug/replug recovery

# 4. Autonomy on the floor
bash scripts/start_workstation.sh
ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /avoider/state --field data
```

For Wi-Fi instead of USB: set the credentials and agent IP in `config.h` (don't commit real ones), build `pio run -e esp32dev_wifi -t upload`, and run `micro_ros_agent udp4 --port 8888`.

### Commands worth knowing

```bash
pio device monitor -b 115200        # serial monitor — ONLY when the agent is NOT running
pio run -t clean_microros           # rebuild micro-ROS after changing distro/transport
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic info /range -v           # QoS: BEST_EFFORT
dmesg | tail                        # which /dev/ttyUSB* the board got
```

---

## Testing and verification

```bash
cd rover_ws/src/rover_avoidance && python3 -m pytest -q test/   # 13 passed (re-checked 2026-12-19)
```

| Level | What is checked | How |
|---|---|---|
| Unit | Each FSM transition, median filter, staleness, STUCK latch | `test_avoidance_logic.py` |
| Closed-loop simulation | No wall contact in a 3 × 3 m room with sensor cone, noise and bogus echoes (5 seeds × 2 min in CI; a 20 × 10 min sweep was also run) | same file + `demo/room_demo.py` |
| Bench (hardware) | Wheel direction, 500 ms watchdog, turn direction, reflex stop, unplug/replug recovery | `scripts/bench_test.sh` |
| Floor (hardware) | Stop distance at cruise speed; commanded vs measured turn angle | manual, with `/avoider/state` and a tape measure |

---

## Things that bit me

| Symptom | Cause | Fix |
|---|---|---|
| Board won't boot after wiring | Strapping pin (e.g. GPIO12) pulled high at boot | Use non-strapping GPIOs (see `config.h`) |
| `/range` reads garbage or ESP32 resets | 5 V echo into a 3.3 V pin; no common ground | 1k/2k divider; tie all grounds |
| Agent shows nothing; LED keeps blinking | Wrong port/baud, or serial monitor holding the port | Close `pio device monitor`; check `dmesg` |
| Garbled micro-ROS session | `Serial.print()` debug on the transport UART | Never print on the transport UART |
| Topics listed but no data | RELIABLE subscriber vs BEST_EFFORT publisher | `qos_profile_sensor_data` on the host |
| One wheel spins backward | Motor wires swapped | Swap IN1/IN2 for that motor in `config.h` |
| Rover doesn't move at low speed | Gearmotor deadband | `MIN_PWM` deadband compensation |
| Turns inconsistent | Timed turns vary with battery voltage | Turn by integrated gyro angle |

---

## Status, limits and roadmap

**Works:** host FSM verified in closed-loop simulation; firmware implements sensing, PWM, watchdog, reflex stop and reconnection.

**Honest gaps**

- One forward ultrasonic sensor leaves the sides blind (thin chair legs and walls at a glancing angle are missed).
- No wheel encoders, so no `/odom` and no closed-loop wheel speed; speed depends on battery voltage.
- Motor control shares the Arduino `loop()` instead of a dedicated high-priority FreeRTOS task.
- Gyro bias is not calibrated at start-up, so long turns over-/under-shoot slightly.
- No hardware E-stop in the documented bill of materials.

**Roadmap (in order)**

1. Hardware E-stop switch in series with motor power (cheap, highest safety value).
2. Wheel encoders → per-wheel PID → publish `/odom` and `/joint_states`.
3. Gyro bias calibration at rest during boot.
4. Move `update_motors()` into its own pinned FreeRTOS task at fixed rate; measure jitter.
5. Servo-swept ultrasonic or 2–3 fixed sensors (or a low-cost 2D LiDAR).
6. Feed `/odom` + IMU into the EKF from [lidar_imu_sensor](https://github.com/adityamourya-hub/lidar_imu_sensor), then run Nav2 as in [exploration_amr](https://github.com/adityamourya-hub/exploration_amr).
7. Replace the bounce FSM with Nav2's [Collision Monitor](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html), which already accepts `sensor_msgs/Range` input.

---

## Where to study each concept

| Topic | Study |
|---|---|
| Electronics, PWM, H-bridges, interrupts, I2C | Handbook ch. 5 (electronics & embedded); ESP32 and TB6612FNG datasheets |
| Ultrasonic and IMU sensing, filtering | Handbook ch. 6 (sensors & signal processing) |
| Differential-drive kinematics | Handbook ch. 12.1; *Modern Robotics* ch. 13 |
| State machines, safety layers | Handbook ch. 14 and 18 |
| micro-ROS, QoS, ROS 2 basics | Handbook ch. 13; [micro.ros.org](https://micro.ros.org/docs/) |

## Related projects

Part of a set of robotics projects that share one [workstation](https://github.com/adityamourya-hub/workstation): [exploration_amr](https://github.com/adityamourya-hub/exploration_amr) (SLAM + Nav2) · [lidar_imu_sensor](https://github.com/adityamourya-hub/lidar_imu_sensor) (EKF fusion) · [gps_spoofing_detection](https://github.com/adityamourya-hub/gps_spoofing_detection) (drone integrity monitoring) · [fpga_dvs_event_processing](https://github.com/adityamourya-hub/fpga_dvs_event_processing) (event-camera filtering on FPGA).

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — micro-ROS vs rosserial, the reconnect FSM, QoS choices, likely follow-up questions
- [`firmware/esp32_microros_rover/WIRING_AND_FLASHING.md`](firmware/esp32_microros_rover/WIRING_AND_FLASHING.md) — pin table and flashing steps
