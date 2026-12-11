#!/usr/bin/env bash
# Project 4 layout (tmux). DEVICE=/dev/ttyUSB0 by default.
#   rover   : micro-ROS agent + obstacle avoider + static TFs
#   watch   : sensor rates | range values | avoider state
#   serial  : free shell (pio device monitor only works when the agent is NOT using the port)
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
WS="$HERE/rover_ws"
DEV=${DEVICE:-/dev/ttyUSB0}
S=rover
SRC="source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash"
tmux has-session -t $S 2>/dev/null && exec tmux attach -t $S

tmux new-session -d -s $S -n rover
tmux send-keys -t $S:rover "$SRC && ros2 launch rover_avoidance rover.launch.py device:=$DEV" C-m

tmux new-window -t $S -n watch
tmux send-keys -t $S:watch "$SRC && sleep 8 && ros2 topic hz /imu/data_raw" C-m
tmux split-window -h -t $S:watch
tmux send-keys -t $S:watch.1 "$SRC && sleep 8 && ros2 topic echo /range --field range" C-m
tmux split-window -v -t $S:watch.1
tmux send-keys -t $S:watch.2 "$SRC && sleep 8 && ros2 topic echo /avoider/state --field data" C-m

tmux new-window -t $S -n shell
tmux send-keys -t $S:shell "$SRC && clear && echo 'start driving:  ros2 service call /avoider/enable std_srvs/srv/SetBool \"{data: true}\"'" C-m
tmux select-window -t $S:rover
exec tmux attach -t $S
