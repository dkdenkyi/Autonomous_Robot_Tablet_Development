#!/bin/bash
set -e  # stop on any error

echo "==> Sourcing ROS2 environment..."
export ROS_LOG_DIR=/tmp/snower-ros-log
export MPLCONFIGDIR=/tmp/snower-mpl
source /opt/ros/humble/setup.bash
source /home/iotlabra/snowerApp/AI.R-Autonomous_Robot/Software/ros2_ws/install/setup.bash

echo "==> Cleaning old build..."
cd /home/iotlabra/snowerApp
rm -rf build/ dist/

echo "==> Building..."
pyinstaller app.spec

echo ""
if [ -f dist/app ]; then
    echo "✅ Build successful! dist/app is ready."
    echo "   Launch via desktop shortcut or: ./dist/app"
else
    echo "❌ Build failed — dist/app not found."
    exit 1
fi
