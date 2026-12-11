#!/usr/bin/env bash
# Guided bench test with the WHEELS OFF THE GROUND. Agent must be running (start_workstation.sh).
source /opt/ros/jazzy/setup.bash
step() { echo; echo "== $1"; read -rp "   press Enter to run..." _; }

step "1. Sensors: IMU ~50 Hz and range ~16 Hz"
timeout 4 ros2 topic hz /imu/data_raw; timeout 4 ros2 topic hz /range

step "2. Forward 0.1 m/s for 2 s: both wheels must spin FORWARD"
timeout 2 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}" > /dev/null
echo "   wheels should now STOP within 0.5 s (firmware watchdog) -> did they?"

step "3. Turn left 1.0 rad/s for 2 s: left wheel backward, right wheel forward"
timeout 2 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.0}}" > /dev/null

step "4. Reflex: hold a hand ~10 cm in front of the sensor, then run forward for 4 s"
timeout 4 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}" > /dev/null
echo "   wheels must NOT spin forward while the hand is there; remove the hand -> they spin"

step "5. Link loss: unplug USB for 3 s, plug back in; LED fast-blinks, then goes solid"
timeout 15 ros2 topic hz /imu/data_raw
echo; echo "Bench test complete. Jot the numbers down (see INTERVIEW_QA.md -> 'Your hardware results')."
