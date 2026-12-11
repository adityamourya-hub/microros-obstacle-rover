# 4. micro-ROS Obstacle-Avoiding Rover

**ESP32 · micro-ROS · ROS 2** (résumé: Dec 2026 – Present)

> **This is a technical reconstruction of the workstation.** It shows what the setup, desk and workflow look like when
> this project is built with the code in this folder. Only describe what you have actually built. Because the project is
> marked *Present*, be ready to say what works today and what is next (see the end of this page).

![Project 4 workstation and bench](docs/workstation_bench.png)

## Your workstation

**This is the project with physical electronics on the desk.** The laptop runs ROS 2 and the micro-ROS agent. The ESP32
on the rover runs micro-ROS firmware, which makes the microcontroller a normal ROS 2 node. A USB cable carries both
power (on the bench) and the serial link.

### Hardware bench

| Item | Role |
|---|---|
| ESP32 DevKit v1 | Runs the firmware: sensors, motor PWM, micro-ROS client |
| Two-wheel chassis + 2 gearmotors + caster | The robot |
| TB6612FNG motor driver | Turns ESP32 PWM into motor current (H-bridge) |
| HC-SR04 ultrasonic sensor | Distance ahead, 2 cm – 4 m (5 V echo needs a voltage divider) |
| MPU-6050 IMU (I2C) | Gyro z for measured turns, plus accel |
| 2S Li-ion pack + 5 V buck | Motor power and logic power |
| USB cable | Flashing, serial micro-ROS link, bench power |
| Multimeter, jumper wires | Wiring checks (common ground!) |

Wiring: [`docs/wiring.png`](docs/wiring.png) · pin table: [`firmware/.../WIRING_AND_FLASHING.md`](firmware/esp32_microros_rover/WIRING_AND_FLASHING.md)

### Software side

| Software | Purpose | Installed by |
|---|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy | Host side | [`install_ros2_jazzy.sh`](../00_common_workstation/setup/install_ros2_jazzy.sh) |
| micro-ROS agent | Bridges the ESP32's XRCE-DDS client to the ROS 2 graph | [`scripts/install_deps.sh`](scripts/install_deps.sh) (micro_ros_setup), or Docker |
| PlatformIO (VS Code extension or CLI) | Builds and flashes the firmware (Arduino framework + micro_ros_platformio) | same |
| VS Code | Firmware C++ and host Python | – |
| Serial monitor (`pio device monitor`) | Early bring-up only: the serial port is the micro-ROS link once the agent runs | – |

**Why PlatformIO and not ESP-IDF or the Arduino IDE?** `micro_ros_platformio` builds the micro-ROS library for the chosen
ROS distro and transport automatically, and it lives inside VS Code next to the ROS code. ESP-IDF with the micro-ROS
component is the other common route, and more common in production firmware.

## What did your workspace look like?

```
04_microros_obstacle_rover/
├── README.md · INTERVIEW_QA.md
├── docs/                       ← bench photo-style diagram, wiring, architecture, room simulation
├── scripts/
│   ├── install_deps.sh         ← PlatformIO, dialout group, micro-ROS agent
│   ├── start_workstation.sh    ← tmux: agent + avoider | sensor rates | state
│   └── bench_test.sh           ← guided test with wheels off the ground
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

## How it works

![Project 4 architecture](docs/architecture.png)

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

**Architecture in this build (say it precisely):** the ESP32 does sensing, motor control, and two *safety* rules on its own:
it stops if `/cmd_vel` stops arriving, and it refuses forward motion closer than 15 cm. The **avoidance decisions** (slow
down, back up, turn) run on the ROS 2 laptop. If you built it differently, for example with all avoidance on the ESP32,
describe your version, not this one.

## What did you actually do at the workstation?

**1. Install tools and the agent**
```bash
cd 04_microros_obstacle_rover && bash scripts/install_deps.sh      # log out/in once for the dialout group
```

**2. Wire the bench** following [`docs/wiring.png`](docs/wiring.png). Check common ground and the ECHO divider with a
multimeter *before* power.

**3. Build and flash the firmware (USB only, no battery yet)**
```bash
cd firmware/esp32_microros_rover
pio run -e esp32dev                 # first build compiles the micro-ROS library: several minutes
pio run -e esp32dev -t upload
ls /dev/ttyUSB*                     # the board's serial port
```
*You should see:* the on-board LED blinking fast. That means it is waiting for the agent.

**4. Start the agent: the ESP32 becomes a ROS 2 node**
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 node list                      # /rover_base
ros2 topic list                     # /imu/data_raw  /range  /cmd_vel
```
*You should see:* `session established` in the agent log, and the LED goes solid.

**5. Check the sensors**
```bash
ros2 topic hz /imu/data_raw         # ~50 Hz
ros2 topic hz /range                # ~16 Hz
ros2 topic echo /range --field range    # move your hand: the number follows it
```

**6. Bench test with the wheels off the ground**
```bash
bash scripts/bench_test.sh          # forward, stop on timeout, turn, reflex stop, unplug/replug recovery
```

**7. Run autonomy on the floor**
```bash
bash scripts/start_workstation.sh
ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /avoider/state --field data      # CRUISE / SLOW / BACKUP / TURN
```

## Commands you should recognize

```bash
pio run -e esp32dev -t upload                  # build + flash
pio device monitor -b 115200                   # serial monitor (only when the agent is NOT running)
pio run -t clean_microros                      # rebuild micro-ROS after changing distro/transport
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888        # Wi-Fi firmware build
docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
ros2 topic info /range -v                      # QoS: BEST_EFFORT
dmesg | tail                                   # which /dev/ttyUSB* the board got
```

## How you tested it

- **Unit tests + room simulation** (no hardware): `python3 -m pytest -q test/` gives 13 tests. The closed-loop 3 × 3 m room
  simulation with a ±15° sensor cone, noise and bogus echoes shows no wall contact. Plot: [`docs/room_simulation.png`](docs/room_simulation.png).
- **Bench test** (`bench_test.sh`): wheel direction, the 500 ms watchdog, turn direction, reflex stop, and recovery after unplug.
- **Floor test:** measure stop distance at cruise speed and turn accuracy (commanded 110° vs measured).
- Record the numbers in the *Your hardware results* table in [`INTERVIEW_QA.md`](INTERVIEW_QA.md).

## Problems you would have hit

| Symptom | Cause | Fix |
|---|---|---|
| Board won't boot after wiring | A strapping pin (e.g. GPIO12) pulled high at boot | Use non-strapping GPIOs (see `config.h`) |
| `/range` reads garbage or the ESP32 resets | 5 V echo straight into a 3.3 V pin; no common ground | 1k/2k divider; tie all grounds |
| Agent shows nothing; LED keeps fast-blinking | Wrong port or baud, or a serial monitor is holding the port | Close `pio device monitor`; check `dmesg` |
| Garbled micro-ROS session | `Serial.print()` debug output on the same UART | Never print on the transport UART |
| Topics visible on host but no data | RELIABLE subscriber vs BEST_EFFORT publisher | `qos_profile_sensor_data` on the host |
| One wheel spins backward | Motor wires swapped | Swap IN1/IN2 for that motor in `config.h` |
| Rover doesn't move at low speed | Gearmotor deadband | `MIN_PWM` deadband compensation |
| Turns are inconsistent | Timed turns vary with battery voltage | Turn by integrated gyro angle |

## Interview explanation

> "This project connects a microcontroller-based rover to ROS 2 using micro-ROS. The ESP32 reads an ultrasonic sensor
> and an IMU, publishes them as normal ROS 2 topics, and turns velocity commands into motor PWM. A micro-ROS agent on
> my laptop bridges it into the ROS 2 graph. In my build the obstacle-avoidance state machine runs on the ROS 2 side,
> and the ESP32 keeps two safety rules locally: a command timeout and a close-range stop. That means a crashed laptop
> or a dropped link can't drive it into a wall. It gave me real experience at the hardware-software boundary: wiring
> and voltage levels, QoS on a constrained link, and reconnect logic."

## Implemented vs in progress (say this honestly: the résumé says *Present*)

| Status | Item |
|---|---|
| ✅ in this repo | Firmware (sensors, PWM, watchdog, reflex stop, reconnect FSM; syntax-checked); host avoidance FSM with 13 tests and room simulation; launch, tmux and bench-test workflow |
| 🔄 to verify on your hardware | Sensor rates, stop distances, turn accuracy, reconnect time (fill in `INTERVIEW_QA.md`) |
| ⏭ next steps | Wheel encoders (ESP32 PCNT) → `/odom` → EKF from Project 2; more ultrasonic sensors or a servo sweep for the blind sides; motor control in a higher-priority FreeRTOS task |

**If they push deeper:** [`INTERVIEW_QA.md`](INTERVIEW_QA.md) covers micro-ROS vs rosserial, the reconnect state machine,
QoS choices, ISR-based echo timing, and why turns are 110°.
