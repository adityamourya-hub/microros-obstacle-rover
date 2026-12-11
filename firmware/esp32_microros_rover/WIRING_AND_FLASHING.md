# ESP32 micro-ROS rover firmware

Workstation guide: [`../../README.md`](../../README.md) · Interview Q&A: [`../../INTERVIEW_QA.md`](../../INTERVIEW_QA.md) · Wiring diagram: [`../../docs/wiring.png`](../../docs/wiring.png)

## Wiring (ESP32 DevKit v1)

| Part | Signal | ESP32 GPIO | Note |
|---|---|---|---|
| TB6612FNG | STBY | 13 | HIGH = driver enabled |
| | AIN1 / AIN2 / PWMA | 27 / 26 / 25 | left motor |
| | BIN1 / BIN2 / PWMB | 14 / 32 / 33 | right motor |
| | VM / VCC | battery / 3.3 V | common GND with the ESP32 |
| HC-SR04 | TRIG | 19 | |
| | ECHO | 18 | **5 V output: use a 1 kΩ / 2 kΩ divider** |
| | VCC | 5 V | |
| MPU-6050 | SDA / SCL | 21 / 22 | 3.3 V, mount x-forward, z-up |
| LED | | 2 | on-board. Fast blink = waiting for agent, solid = connected |

Strapping pins (0, 2, 5, 12, 15) are not used for motor or sensor I/O.

## Build and flash

```bash
pip install platformio
pio run -e esp32dev -t upload           # serial transport
# Wi-Fi: set WIFI_SSID / WIFI_PASS / AGENT_IP in include/config.h, then
pio run -e esp32dev_wifi -t upload
# after changing distro or transport:
pio run -t clean_microros
```

## Topics

| Topic | Type | QoS | Rate |
|---|---|---|---|
| `/imu/data_raw` | sensor_msgs/Imu | best-effort | 50 Hz |
| `/range` | sensor_msgs/Range | best-effort | ~16 Hz |
| `/cmd_vel` (sub) | geometry_msgs/Twist | reliable | host sends 20 Hz |

## Before first drive

1. Wheels off the ground. Send `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"` and check that both wheels spin forward. If not, swap that motor's IN1/IN2 pins in `config.h`.
2. Stop the publisher and check that the wheels stop within 0.5 s (watchdog).
3. Hold a hand 10 cm in front of the sensor with a forward command running: the wheels must stop (reflex), but turning commands must still work.
4. Measure `MAX_WHEEL_SPEED_MS` (full PWM on the floor) and `MIN_PWM` (lowest duty that moves the robot) and put them in `config.h`.
