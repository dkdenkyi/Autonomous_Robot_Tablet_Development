# Robot Sensor Dashboard (Python Desktop App)

A Python-based desktop application for Ubuntu that provides a real-time robotics dashboard with:

- Point cloud visualization panel
- Thermal camera display
- RGB camera feed
- Robot remote control interface

Built using **PySide6 (Qt)**, **OpenCV**, and optional **Open3D** for 3D data.

---

# Features

- Multi-panel GUI layout
- Live camera streaming (USB / RTSP-ready)
- Simulated thermal imaging
- Robot control interface (buttons + speed control)
- Ready for integration with:
  - Serial robots
  - TCP/IP robots
  - ROS2 systems
  - MQTT systems
- Packaged as a standalone Linux desktop application

---

# Tech Stack

- Python 3.10+
- PySide6 (Qt GUI)
- OpenCV (camera handling)
- NumPy
- Open3D (optional for point clouds)
- PyInstaller (packaging)

---

# 1. Setup Environment (Ubuntu)

```bash
sudo apt update
sudo apt install python3 python3-venv python3-pip -y

    cp ~/.local/share/applications/robot-dashboard.desktop ~/Desktop/
    chmod +x ~/Desktop/robot-dashboard.desktop

Create Project Folder
    mkdir myapp
    cd myapp

Create Virtual Environment
    python3 -m venv venv
    source venv/bin/activate


Install Dependencies
    pip install --upgrade pip
    pip install pyside6 opencv-python numpy pillow
    pip install open3d
    pip install pyserial
    pip install websocket-client

Build Desktop Executable
    pip install pyinstaller

    --build app
    pyinstaller --onefile --windowed app.py

    --clean rebuild(recommended)
    rm -rf build dist *.spec
    pyinstaller --onefile --windowed app.py

    OR
    pyinstaller --onefile \
            --add-data "/opt/ros/humble/local/lib/python3.10/dist-packages/rosidl_parser/grammar.lark:rosidl_parser" \
            --add-binary "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/_rclpy_pybind11.cpython-310-aarch64-linux-gnu.so:rclpy" \
            app.py


    Run Executable
    ./dist/app

Create Desktop Launcher
    nano ~/.local/share/applications/robot-dashboard.desktop

    --paste:
    [Desktop Entry]
    Version=1.0
    Type=Application
    Name=Robot Dashboard
    Comment=Sensor & Robot Control Interface
    Exec=/home/YOUR_USERNAME/myapp/dist/app
    Icon=/home/YOUR_USERNAME/myapp/assets/icon.png
    Terminal=false
    Categories=Utility;Engineering;

    --Make executable:
    chmod +x ~/.local/share/applications/robot-dashboard.desktop

    --Update system:
    update-desktop-database ~/.local/share/applications


Optional: Add Desktop Shortcut
    cp ~/.local/share/applications/robot-dashboard.desktop ~/Desktop/
    chmod +x ~/Desktop/robot-dashboard.desktop




usefull topics
/power_pcb/state - power usage of the snower
/robot_description - robot model (coming from the stl file)
/tf - robot tfs location 
/odom - robot location
/cmd_vel_nav - control robot up down left right
https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html
linear - X
angular - z# Autonomous_Robot_Tablet_Development


Issues to resolve:
--original voltage supply from battery
-- total point cloud points
--SLAM
--stl model should be on the ground

Always run this after changes to app.py
cd /home/iotlabra/snowerApp
./rebuild.sh

![alt text](image.png)

Edit app.py logic✅ Yes
Add a new Python import in app.py✅ Yes — and add to hidden_imports in spec if it's a C extension
Edit launch_app.sh❌ No
Edit .desktop file❌ No
Update ROS2 workspace (colcon build)✅ Yes
Change environment variables❌ No — edit launch_app.sh only