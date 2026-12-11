"""obstacle_avoider: ROS 2 host-side brain for the ESP32 micro-ROS rover.

    sub  /range           sensor_msgs/Range  (ESP32, best-effort)
    sub  /imu/data_raw    sensor_msgs/Imu    (ESP32, best-effort) -> gyro z for turn angle
    pub  /cmd_vel         geometry_msgs/Twist  @ 20 Hz (must beat the 500 ms firmware watchdog)
    pub  /avoider/state   std_msgs/String
    srv  /avoider/enable  std_srvs/SetBool   (start/stop autonomy; also clears STUCK)

Split of responsibilities:
    ESP32  : sensors, PWM, cmd_vel watchdog, 0.15 m reflex stop   (hard real-time, always on)
    host   : decisions (this node)                                 (soft real-time, can crash)
If this node dies, /cmd_vel stops arriving and the firmware stops the motors within 500 ms.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import String
from std_srvs.srv import SetBool

from rover_avoidance.avoidance_logic import AvoidConfig, Avoider, State


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')
        d = AvoidConfig()
        for name in ('cruise_speed', 'slow_speed', 'slow_distance', 'stop_distance', 'clear_distance',
                     'backup_speed', 'backup_time', 'turn_rate', 'turn_angle', 'max_range',
                     'sensor_timeout'):
            self.declare_parameter(name, float(getattr(d, name)))
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('autostart', False)       # safer default: drive only when asked

        cfg = AvoidConfig(**{k: self.get_parameter(k).value for k in (
            'cruise_speed', 'slow_speed', 'slow_distance', 'stop_distance', 'clear_distance',
            'backup_speed', 'backup_time', 'turn_rate', 'turn_angle', 'max_range', 'sensor_timeout')})
        self.av = Avoider(cfg)
        self.enabled = self.get_parameter('autostart').value
        self._last_state = None

        # micro-ROS publishes best-effort; a RELIABLE subscriber would be QoS-incompatible
        self.create_subscription(Range, '/range', self._on_range, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self._on_imu, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/avoider/state', 10)
        self.create_service(SetBool, '/avoider/enable', self._on_enable)
        self.create_timer(1.0 / self.get_parameter('control_rate_hz').value, self._tick)
        self.get_logger().info(f'avoider ready, enabled={self.enabled} '
                               '(ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}")')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_range(self, msg: Range):
        # receive time, not header stamp: staleness is about when WE got it
        self.av.on_range(self._now(), msg.range)

    def _on_imu(self, msg: Imu):
        self.av.on_gyro(msg.angular_velocity.z)

    def _on_enable(self, req, resp):
        self.enabled = req.data
        if req.data:
            self.av.reset()
        resp.success = True
        resp.message = 'autonomy ' + ('enabled' if req.data else 'disabled')
        self.get_logger().info(resp.message)
        return resp

    def _tick(self):
        cmd = Twist()
        if self.enabled:
            v, w = self.av.step(self._now())
            cmd.linear.x, cmd.angular.z = v, w
        # Always publish, even zeros: a steady stream keeps the firmware watchdog fed and
        # makes "stopped on purpose" distinguishable from "link lost".
        self.cmd_pub.publish(cmd)

        state = self.av.state.value if self.enabled else 'DISABLED'
        if state != self._last_state:
            log = self.get_logger().warn if self.av.state == State.STUCK else self.get_logger().info
            log(f'state -> {state} (range {self.av.filtered_range})')
            self._last_state = state
        self.state_pub.publish(String(data=state))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
