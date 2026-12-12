# micro-ROS Obstacle-Avoiding Rover

A physical robot that treats an ESP32 as a first-class ROS 2 citizen: the microcontroller reads an ultrasonic sensor and IMU, publishes them as normal ROS 2 topics over micro-ROS, and turns `/cmd_vel` into motor PWM — while an obstacle-avoidance state machine on the laptop decides where to go.

This is the hands-on-hardware project: real wiring, real voltage levels, real QoS problems on a constrained serial link.

**Stack:** ESP32 DevKit · micro-ROS (XRCE-DDS) · ROS 2 Jazzy · PlatformIO · TB6612FNG motor driver · HC-SR04 ultrasonic · MPU-6050 IMU.

## Demo: the avoidance state machine in a closed loop

![Rover in a simulated room](docs/demo/room_run.gif)

This animation is a real 90 s run of `demo/room_demo.py` (2026-12-12). It draws the same
closed-loop room simulation the unit tests use: a 3 × 3 m room, an HC-SR04-like ±15° cone with
1 cm noise and 3 % bogus echoes, a noisy gyro, and the repo's `Avoider` state machine with the
defaults from `config/avoider.yaml`. The rover cruises, slows inside 0.5 m, backs up inside
0.3 m, turns 110° on the gyro until 0.8 m is clear, and repeats. It drove 10.2 m without
touching a wall (minimum clearance 11.8 cm) and passed through CRUISE → SLOW → BACKUP → TURN
five times.

This is **host-side logic in simulation**. The ESP32 firmware and micro-ROS link were not run
for this capture.

<details><summary>Unit tests (13 passed, incl. 5 closed-loop room seeds) + run output</summary>

![Run log](docs/demo/run_log.png)

</details>

Reproduce with `pip install numpy opencv-python pillow pytest && python3 demo/room_demo.py`.

<!-- Hardware slot: add a photo of the assembled rover and a short floor-test clip
     (docs/demo/rover_photo.jpg, docs/demo/floor_test.gif) here. -->

The picture below is a drawn **illustration** of the workstation and bench layout, not a photo:

![Workstation and bench (illustration)](docs/workstation_bench.png)

## Hardware bench

| Item | Role |
|---|---|
| ESP32 DevKit v1 | Firmware: sensors, motor PWM, micro-ROS client, safety rules |
| Two-wheel chassis + 2 gearmotors + caster | The robot |
| TB6612FNG motor driver | PWM → motor current (H-bridge) |
| HC-SR04 ultrasonic | Distance ahead, 2 cm – 4 m (5 V echo needs a voltage divider!) |
| MPU-6050 IMU (I2C) | Gyro z for measured turns, plus accel |
| 2S Li-ion pack + 5 V buck | Motor + logic power |
| USB cable | Flashing, serial micro-ROS link, bench power |
| Multimeter, jumper wires | Wiring checks — common ground is not optional |

Wiring diagram: [`docs/wiring.png`](docs/wiring.png) · pin table and flashing notes: [`firmware/esp32_microros_rover/WIRING_AND_FLASHING.md`](firmware/esp32_microros_rover/WIRING_AND_FLASHING.md)

## Architecture

![Architecture](docs/architecture.png)

```
Ultrasonic (ISR-timed echo) ──┐
IMU (I2C, 50 Hz) ─────────────┤
                              v
                       ESP32 firmware ──/imu/data_raw, /range (best-effort)──> micro-ROS agent ──> ROS 2 laptop
                              ^                                                                       │
                              └──────────────/cmd_vel (reliable)<── obstacle_avoider (state machine) <┘
                              │
                     watchdog 500 ms + reflex stop 0.15 m
                              v
                    TB6612 motor driver ──> wheels
```

The split matters: the ESP32 owns sensing, motor control, and two *safety* rules that live on the microcontroller — it stops if `/cmd_vel` stops arriving (500 ms watchdog) and it refuses forward motion under 15 cm regardless of what the laptop says. The avoidance decisions (slow down, back up, turn) run on the ROS 2 side. If the laptop crashes or the link drops, the rover can't be driven into a wall.

## Repository layout

```
├── README.md
├── INTERVIEW_QA.md               ← micro-ROS vs rosserial, reconnect FSM, QoS choices
├── docs/                         ← bench diagram, wiring, architecture, room simulation
├── scripts/
│   ├── install_deps.sh           ← PlatformIO, dialout group, micro-ROS agent
│   ├── start_workstation.sh      ← tmux: agent + avoider | sensor rates | state
│   └── bench_test.sh             ← guided test with wheels off the ground
├── firmware/esp32_microros_rover/      ← runs ON the ESP32
│   ├── platformio.ini                   (board, micro-ROS distro + transport)
│   ├── include/config.h                 (pins, kinematics, safety constants)
│   ├── src/main.cpp                     (sensors, PWM, watchdog, reflex stop, reconnect FSM)
│   └── WIRING_AND_FLASHING.md
└── rover_ws/src/rover_avoidance/       ← runs on the LAPTOP
    ├── rover_avoidance/avoidance_logic.py       (state machine, ROS-free)
    ├── rover_avoidance/obstacle_avoider_node.py (ROS 2 node)
    ├── launch/rover.launch.py · config/avoider.yaml
    └── test/test_avoidance_logic.py             (13 tests incl. room simulation)
```

## Getting started

### Install

```bash
bash scripts/install_deps.sh     # PlatformIO + dialout group + micro-ROS agent (log out/in once)
```

Requires Ubuntu + ROS 2 Jazzy. The micro-ROS agent can also run via Docker if you'd rather not build it:

```bash
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0
```

PlatformIO was chosen over ESP-IDF/Arduino IDE because `micro_ros_platformio` builds the micro-ROS library for your distro and transport automatically, inside VS Code next to the ROS code. ESP-IDF with the micro-ROS component is the other common route — and the more common one in production firmware.

### Flash the firmware

USB only, no battery yet:

```bash
cd firmware/esp32_microros_rover
pio run -e esp32dev                 # first build compiles micro-ROS: several minutes
pio run -e esp32dev -t upload
```

The on-board LED blinking fast = waiting for the agent.

### Bring it up

```bash
# 1. Agent: the ESP32 becomes a ROS 2 node
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 node list                      # /rover_base
ros2 topic list                     # /imu/data_raw  /range  /cmd_vel
# → "session established" in the agent log; LED goes solid

# 2. Check the sensors
ros2 topic hz /imu/data_raw         # ~50 Hz
ros2 topic hz /range                # ~16 Hz
ros2 topic echo /range --field range    # move your hand: the number follows it

# 3. Bench test, wheels off the ground
bash scripts/bench_test.sh          # forward, watchdog stop, turn, reflex stop, unplug/replug recovery

# 4. Autonomy on the floor
bash scripts/start_workstation.sh
ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /avoider/state --field data      # CRUISE / SLOW / BACKUP / TURN
```

For Wi-Fi instead of USB: build the Wi-Fi firmware flavour and run `micro_ros_agent udp4 --port 8888`.

## Commands worth knowing

```bash
pio run -e esp32dev -t upload
pio device monitor -b 115200        # serial monitor — ONLY when the agent is NOT running
pio run -t clean_microros           # rebuild micro-ROS after changing distro/transport
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic info /range -v           # QoS: BEST_EFFORT
dmesg | tail                        # which /dev/ttyUSB* the board got
```

## Testing

```bash
cd rover_ws/src/rover_avoidance && python3 -m pytest -q test/   # 13 tests
```

The suite includes a closed-loop 3 × 3 m room simulation — ±15° sensor cone, noise, bogus echoes — showing no wall contact ([`docs/room_simulation.png`](docs/room_simulation.png)). On hardware: `bench_test.sh` covers wheel direction, the 500 ms watchdog, turn direction, reflex stop and unplug recovery; on the floor, measure stop distance at cruise speed and turn accuracy (commanded vs measured — turns are gyro-integrated, currently ~110°).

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

## Status & next steps

Working on hardware: sensors publishing, avoidance FSM driving, safety rules verified. Honest gaps: one forward-facing ultrasonic leaves blind sides (a servo sweep or more sensors would fix it), there are no wheel encoders yet so there's no `/odom`, and motor control shares the main loop rather than a dedicated high-priority task. The natural next step is encoders → `/odom` → the EKF stack from the LiDAR–IMU fusion project.

## Docs

- [`INTERVIEW_QA.md`](INTERVIEW_QA.md) — micro-ROS vs rosserial, the reconnect state machine, QoS choices, ISR echo timing, why turns are 110°
- [`docs/`](docs/) — bench diagram, wiring, architecture, room simulation
