// ESP32 micro-ROS rover base.
//
//   publishes   /imu/data_raw  sensor_msgs/Imu    50 Hz  best-effort
//               /range         sensor_msgs/Range  ~16 Hz best-effort
//   subscribes  /cmd_vel       geometry_msgs/Twist
//
// The ESP32 is a "dumb but safe" base: it reads sensors, turns velocity commands into PWM, and
// enforces two safety rules on its own, even if the host misbehaves:
//   1. cmd_vel watchdog: no command for CMD_TIMEOUT_MS -> motors stop
//   2. reflex stop: forward motion refused when a fresh range reading is < REFLEX_STOP_M
// Obstacle-avoidance *decisions* live on the ROS 2 host (rover_avoidance package).
//
// Connection handling follows the micro-ROS reconnection pattern: the board keeps working
// (and keeps the motors safe) while the agent is missing, and rebuilds all entities when the
// agent comes back. No reboot needed.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>

#include <math.h>
#include <string.h>

#include "config.h"

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL) && !defined(MICRO_ROS_TRANSPORT_ARDUINO_WIFI)
#error "Set board_microros_transport = serial or wifi in platformio.ini"
#endif

// Return false from the enclosing bool function on any rcl error.
#define RCCHECK(fn) { rcl_ret_t rc_ = (fn); if (rc_ != RCL_RET_OK) { return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t rc_ = (fn); (void)rc_; }

// Run X at most once every MS milliseconds (per call site).
#define EVERY_N_MS(MS, X) do { static uint32_t t_ = 0; uint32_t n_ = millis(); \
  if (n_ - t_ >= (MS)) { t_ = n_; X; } } while (0)

// ============================================================ globals
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_publisher_t imu_pub;
static rcl_publisher_t range_pub;
static rcl_subscription_t cmd_sub;
static rcl_timer_t sensor_timer;
static rclc_executor_t executor;

static geometry_msgs__msg__Twist cmd_msg;
static sensor_msgs__msg__Imu imu_msg;
static sensor_msgs__msg__Range range_msg;
static char imu_frame[] = "imu_link";
static char range_frame[] = "range_link";

static Adafruit_MPU6050 mpu;
static bool imu_ok = false;

enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState agent_state = WAITING_AGENT;

// latest command (written in subscription callback, read in loop: same task, no lock needed)
static float target_v = 0.0f, target_w = 0.0f;
static uint32_t last_cmd_ms = 0;

// ultrasonic: echo pulse timed by interrupt so the loop never blocks in pulseIn()
static volatile uint32_t echo_rise_us = 0;
static volatile uint32_t echo_width_us = 0;
static volatile bool echo_ready = false;
static float last_range_m = INFINITY;
static uint32_t last_range_ms = 0;
static uint32_t tick = 0;

// ============================================================ PWM (Arduino-ESP32 2.x and 3.x)
static void pwm_setup(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, PWM_FREQ_HZ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

static void pwm_write(uint8_t pin, uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// ============================================================ motors
// duty in [-PWM_MAX, PWM_MAX]; 0 = short brake (both inputs HIGH on the TB6612)
static void drive_motor(uint8_t in1, uint8_t in2, uint8_t pwm_pin, uint8_t ch, int duty) {
  if (duty > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
  } else if (duty < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
  }
  pwm_write(pwm_pin, ch, (uint32_t)abs(duty));
}

// wheel speed (m/s) -> signed duty with deadband compensation
static int speed_to_duty(float wheel_ms) {
  float frac = wheel_ms / MAX_WHEEL_SPEED_MS;
  if (fabsf(frac) < 0.02f) return 0;
  if (frac > 1.0f) frac = 1.0f;
  if (frac < -1.0f) frac = -1.0f;
  // map (0, 1] onto [MIN_PWM, PWM_MAX] so small commands still overcome stiction
  int mag = MIN_PWM + (int)(fabsf(frac) * (PWM_MAX - MIN_PWM));
  return frac > 0 ? mag : -mag;
}

static void update_motors() {
  float v = target_v, w = target_w;

  // safety rule 1: command watchdog (also covers agent disconnect)
  if (millis() - last_cmd_ms > CMD_TIMEOUT_MS) { v = 0.0f; w = 0.0f; }

  // safety rule 2: reflex stop, forward only, fresh readings only. Turning and reversing
  // stay allowed so the host can still steer away.
  bool range_fresh = (millis() - last_range_ms) < RANGE_STALE_MS;
  if (range_fresh && last_range_m < REFLEX_STOP_M && v > 0.0f) v = 0.0f;

  // differential-drive inverse kinematics
  float v_left = v - w * TRACK_WIDTH_M * 0.5f;
  float v_right = v + w * TRACK_WIDTH_M * 0.5f;
  drive_motor(PIN_AIN1, PIN_AIN2, PIN_PWMA, PWM_CH_A, speed_to_duty(v_left));
  drive_motor(PIN_BIN1, PIN_BIN2, PIN_PWMB, PWM_CH_B, speed_to_duty(v_right));
}

// ============================================================ ultrasonic
static void IRAM_ATTR echo_isr() {
  if (digitalRead(PIN_ECHO)) {
    echo_rise_us = micros();
  } else {
    echo_width_us = micros() - echo_rise_us;
    echo_ready = true;
  }
}

static void ultrasonic_trigger() {
  echo_ready = false;
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
}

// read the result of the previous ping (60 ms ago); +inf if nothing came back
static float ultrasonic_read() {
  if (!echo_ready) return INFINITY;
  float d = echo_width_us * 0.0001715f;          // us * 343 m/s / 2 / 1e6
  if (d < RANGE_MIN_M) return RANGE_MIN_M;
  if (d > RANGE_MAX_M) return INFINITY;          // REP-117: +inf = no object within range
  return d;
}

// ============================================================ time
static void stamp(builtin_interfaces__msg__Time *t) {
  int64_t ns = rmw_uros_epoch_nanos();           // agent-synchronised epoch time
  t->sec = (int32_t)(ns / 1000000000LL);
  t->nanosec = (uint32_t)(ns % 1000000000LL);
}

// ============================================================ callbacks
static void cmd_vel_cb(const void *msgin) {
  const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
  target_v = (float)m->linear.x;
  target_w = (float)m->angular.z;
  last_cmd_ms = millis();
}

static void sensor_timer_cb(rcl_timer_t *timer, int64_t /*last_call_time*/) {
  if (timer == NULL) return;
  tick++;

  if (imu_ok) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    stamp(&imu_msg.header.stamp);
    // Axes assume the MPU-6050 is mounted x-forward, y-left, z-up (REP-103). Flip signs here
    // if your board is mounted differently. Verify: tilt nose down -> +x accel goes negative.
    imu_msg.linear_acceleration.x = a.acceleration.x;
    imu_msg.linear_acceleration.y = a.acceleration.y;
    imu_msg.linear_acceleration.z = a.acceleration.z;
    imu_msg.angular_velocity.x = g.gyro.x;
    imu_msg.angular_velocity.y = g.gyro.y;
    imu_msg.angular_velocity.z = g.gyro.z;
    RCSOFTCHECK(rcl_publish(&imu_pub, &imu_msg, NULL));
  }

  if (tick % RANGE_EVERY_N_TICKS == 0) {
    float r = ultrasonic_read();                 // result of the ping sent last time
    last_range_m = r;
    last_range_ms = millis();
    stamp(&range_msg.header.stamp);
    range_msg.range = r;
    RCSOFTCHECK(rcl_publish(&range_pub, &range_msg, NULL));
    ultrasonic_trigger();                        // next ping; echo arrives via interrupt
  }
}

// ============================================================ micro-ROS entities
static bool create_entities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "rover_base", "", &support));

  // sensor streams: best-effort (a late IMU sample is useless; never block on retries)
  RCCHECK(rclc_publisher_init_best_effort(&imu_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw"));
  RCCHECK(rclc_publisher_init_best_effort(&range_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "range"));
  // commands: reliable (default)
  RCCHECK(rclc_subscription_init_default(&cmd_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

  // Jazzy rclc API. On Humble use: rclc_timer_init_default(&sensor_timer, &support, period, cb)
  RCCHECK(rclc_timer_init_default2(&sensor_timer, &support,
          RCL_MS_TO_NS(SENSOR_PERIOD_MS), sensor_timer_cb, true));

  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));   // 1 sub + 1 timer
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_sub, &cmd_msg, &cmd_vel_cb, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &sensor_timer));

  rmw_uros_sync_session(1000);                   // sync clock with the agent for header stamps
  return true;
}

static void destroy_entities() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);  // agent is gone: don't wait

  RCSOFTCHECK(rcl_publisher_fini(&imu_pub, &node));
  RCSOFTCHECK(rcl_publisher_fini(&range_pub, &node));
  RCSOFTCHECK(rcl_subscription_fini(&cmd_sub, &node));
  RCSOFTCHECK(rcl_timer_fini(&sensor_timer));
  RCSOFTCHECK(rclc_executor_fini(&executor));
  RCSOFTCHECK(rcl_node_fini(&node));
  RCSOFTCHECK(rclc_support_fini(&support));
}

// ============================================================ static message setup
static void init_messages() {
  memset(&imu_msg, 0, sizeof(imu_msg));
  imu_msg.header.frame_id.data = imu_frame;
  imu_msg.header.frame_id.size = strlen(imu_frame);
  imu_msg.header.frame_id.capacity = sizeof(imu_frame);
  imu_msg.orientation_covariance[0] = -1.0;      // REP-145: no orientation estimate
  // MPU-6050 datasheet noise density, ~50 Hz bandwidth -> rough per-sample variances
  imu_msg.angular_velocity_covariance[0] = imu_msg.angular_velocity_covariance[4] =
      imu_msg.angular_velocity_covariance[8] = 2.5e-5;
  imu_msg.linear_acceleration_covariance[0] = imu_msg.linear_acceleration_covariance[4] =
      imu_msg.linear_acceleration_covariance[8] = 2.5e-3;

  memset(&range_msg, 0, sizeof(range_msg));
  range_msg.header.frame_id.data = range_frame;
  range_msg.header.frame_id.size = strlen(range_frame);
  range_msg.header.frame_id.capacity = sizeof(range_frame);
  range_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  range_msg.field_of_view = RANGE_FOV_RAD;
  range_msg.min_range = RANGE_MIN_M;
  range_msg.max_range = RANGE_MAX_M;
}

// ============================================================ setup / loop
void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pwm_setup(PIN_PWMA, PWM_CH_A);
  pwm_setup(PIN_PWMB, PWM_CH_B);
  digitalWrite(PIN_STBY, HIGH);
  update_motors();                               // starts stopped: watchdog has no command yet

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echo_isr, CHANGE);

  Wire.begin(PIN_SDA, PIN_SCL);
  imu_ok = mpu.begin();
  if (imu_ok) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);   // anti-alias below the 50 Hz publish rate
  }

  init_messages();

#if defined(MICRO_ROS_TRANSPORT_ARDUINO_WIFI)
  IPAddress agent_ip;
  agent_ip.fromString(AGENT_IP);
  set_microros_wifi_transports((char *)WIFI_SSID, (char *)WIFI_PASS, agent_ip, AGENT_PORT);
#else
  // Serial IS the micro-ROS link: never Serial.print() debug text in this build.
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
#endif
  agent_state = WAITING_AGENT;
}

void loop() {
  switch (agent_state) {
    case WAITING_AGENT:
      EVERY_N_MS(500, agent_state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
                                      ? AGENT_AVAILABLE : WAITING_AGENT;);
      // fast blink: no agent. Keep our own LED state: digitalRead() on an OUTPUT-only pin
      // is not reliable on the ESP32.
      EVERY_N_MS(150, { static bool led_on = false; led_on = !led_on; digitalWrite(PIN_LED, led_on); });
      break;

    case AGENT_AVAILABLE:
      agent_state = create_entities() ? AGENT_CONNECTED : WAITING_AGENT;
      if (agent_state == WAITING_AGENT) destroy_entities();
      break;

    case AGENT_CONNECTED:
      EVERY_N_MS(1000, agent_state = (rmw_uros_ping_agent(100, 3) == RMW_RET_OK)
                                       ? AGENT_CONNECTED : AGENT_DISCONNECTED;);
      if (agent_state == AGENT_CONNECTED) {
        digitalWrite(PIN_LED, HIGH);              // solid: connected
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      }
      break;

    case AGENT_DISCONNECTED:
      destroy_entities();
      target_v = target_w = 0.0f;                 // forget the last command
      agent_state = WAITING_AGENT;
      break;
  }

  update_motors();                                // runs in every state: safety never pauses
}
