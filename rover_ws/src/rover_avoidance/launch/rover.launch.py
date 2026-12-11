"""Project 4 host side: micro-ROS agent + obstacle avoider + static TFs.

    ros2 launch rover_avoidance rover.launch.py                          # USB serial
    ros2 launch rover_avoidance rover.launch.py transport:=udp4          # Wi-Fi firmware build
    ros2 launch rover_avoidance rover.launch.py start_agent:=false       # agent runs elsewhere (e.g. Docker)
    ros2 service call /avoider/enable std_srvs/srv/SetBool "{data: true}"

The agent is the bridge between the ESP32's XRCE-DDS client and the ROS 2 DDS graph:
ESP32 <-serial/UDP-> micro_ros_agent <-DDS-> every other ROS 2 node.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover_avoidance'), 'config', 'avoider.yaml')

    agents = GroupAction(condition=IfCondition(LaunchConfiguration('start_agent')), actions=[
        Node(package='micro_ros_agent', executable='micro_ros_agent', output='screen',
             arguments=['serial', '--dev', LaunchConfiguration('device'), '-b', '115200'],
             condition=LaunchConfigurationEquals('transport', 'serial')),
        Node(package='micro_ros_agent', executable='micro_ros_agent', output='screen',
             arguments=['udp4', '--port', '8888'],
             condition=LaunchConfigurationEquals('transport', 'udp4')),
    ])

    avoider = Node(package='rover_avoidance', executable='obstacle_avoider', output='screen',
                   parameters=[cfg])

    # Sensor frames, so RViz and any other consumer can place the Range and Imu data
    tf_range = Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=['--x', '0.09', '--y', '0', '--z', '0.05',
                               '--frame-id', 'base_link', '--child-frame-id', 'range_link'])
    tf_imu = Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--x', '0', '--y', '0', '--z', '0.04',
                             '--frame-id', 'base_link', '--child-frame-id', 'imu_link'])

    return LaunchDescription([
        DeclareLaunchArgument('transport', default_value='serial', description='serial | udp4'),
        DeclareLaunchArgument('device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('start_agent', default_value='true'),
        agents, avoider, tf_range, tf_imu,
    ])
