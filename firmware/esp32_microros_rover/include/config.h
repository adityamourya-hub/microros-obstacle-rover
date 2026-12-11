// Hardware + tuning constants for the ESP32 micro-ROS rover.
// Wiring assumes: ESP32 DevKit v1, TB6612FNG dual motor driver, HC-SR04 ultrasonic,
// MPU-6050 IMU on I2C. Change pins here only.
// Strapping pins (0, 2, 5, 12, 15) are avoided for motor/sensor I/O: e.g. GPIO12 pulled
// high at boot selects 1.8 V flash and the board will not start.
#pragma once

// ---------------- micro-ROS Wi-Fi transport (only used by env:esp32dev_wifi) ----------------
// Do not commit real credentials. Copy to config_local.h or pass with build_flags.
#define WIFI_SSID   "your-ssid"
#define WIFI_PASS   "your-password"
#define AGENT_IP    "192.168.1.100"   // machine running micro_ros_agent udp4
#define AGENT_PORT  8888

// ---------------- Motor driver (TB6612FNG) ----------------
#define PIN_STBY    13
#define PIN_AIN1    27   // left motor
#define PIN_AIN2    26
#define PIN_PWMA    25
#define PIN_BIN1    14   // right motor
#define PIN_BIN2    32
#define PIN_PWMB    33
#define PWM_CH_A    0    // LEDC channels (Arduino-ESP32 2.x API)
#define PWM_CH_B    1
#define PWM_FREQ_HZ 20000   // above hearing range: no motor whine
#define PWM_BITS    8
#define PWM_MAX     255

// ---------------- HC-SR04 ultrasonic ----------------
// ECHO is a 5 V signal: use a divider (e.g. 1k / 2k) to bring it to 3.3 V for the ESP32.
#define PIN_TRIG    19
#define PIN_ECHO    18
#define RANGE_MIN_M 0.02f
#define RANGE_MAX_M 4.00f
#define RANGE_FOV_RAD 0.26f   // ~15 degree cone

// ---------------- MPU-6050 ----------------
#define PIN_SDA     21
#define PIN_SCL     22

// ---------------- Status LED ----------------
#define PIN_LED     2

// ---------------- Kinematics (measure your own robot) ----------------
#define TRACK_WIDTH_M      0.13f   // distance between wheel contact points
#define MAX_WHEEL_SPEED_MS 0.45f   // wheel speed at PWM_MAX, measured on the floor
#define MIN_PWM            70      // below this the gearmotors stall (deadband compensation)

// ---------------- Timing + safety ----------------
#define SENSOR_PERIOD_MS     20    // 50 Hz IMU publish
#define RANGE_EVERY_N_TICKS  3     // ultrasonic every 60 ms (HC-SR04 needs >= 60 ms between pings)
#define CMD_TIMEOUT_MS       500   // no /cmd_vel for this long -> stop (host crashed, link lost)
#define REFLEX_STOP_M        0.15f // firmware refuses forward motion closer than this
#define RANGE_STALE_MS       200   // a reading older than this is not trusted by the reflex
