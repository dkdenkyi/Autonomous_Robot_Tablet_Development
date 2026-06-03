#!/bin/bash
export ROS_LOG_DIR=/tmp/snower-ros-log
export MPLCONFIGDIR=/tmp/snower-mpl
source /opt/ros/humble/setup.bash
source /home/iotlabra/snowerApp/AI.R-Autonomous_Robot/Software/ros2_ws/install/setup.bash
exec /home/iotlabra/snowerApp/dist/app
