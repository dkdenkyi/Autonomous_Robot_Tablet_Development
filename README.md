# Autonomous Robot Tablet Development

Information and control dashboard for the **Snower** autonomous ground robot, built at Lapland University of Applied Sciences (IoT Lab). The dashboard runs as a desktop application on a touchscreen tablet (NVIDIA Jetson Orin Nano) and shows live robot data while allowing basic remote control.

The tablet only displays live data. It does not store any of the streamed data.

---

## Features

- Multi-panel GUI layout built with PySide6 (Qt)
- Live RGB camera panel
- Live thermal camera panel
- Point cloud panel with the robot model (STL)
- Battery and power readouts from the robot
- Arrow-button drive controls (Twist messages)
- Remote restart of the robot's ROS2 Docker service over SSH, with confirmation and success/failure feedback
- Packaged as a standalone Linux desktop application (PyInstaller) with a desktop launcher

## Tech Stack

- Python 3.10+
- PySide6 (Qt GUI)
- ROS2 Humble (`rclpy`) for communication with the robot
- OpenCV (camera handling), NumPy, Pillow
- Open3D (optional, point clouds)
- PyInstaller (packaging)
- Git for version control

## Hardware

| Item | Model |
|---|---|
| Computer | NVIDIA Jetson Orin Nano Developer Kit (P3766) |
| Display | Waveshare 15.6" touch LCD |
| Power | Einhell CE-JS 12/1 jump-start power bank |
| Enclosure | 3D-printed, modelled in FreeCAD 1.1 |

---

## 1. Setup (Ubuntu)

### System packages

```bash
sudo apt update
sudo apt install python3 python3-venv python3-pip -y
```

ROS2 Humble must also be installed and sourced (`source /opt/ros/humble/setup.bash`) so that `rclpy` is available.

### Project folder and virtual environment

```bash
mkdir myapp
cd myapp
python3 -m venv venv
source venv/bin/activate
```

### Python dependencies

```bash
pip install --upgrade pip
pip install pyside6 opencv-python numpy pillow
pip install open3d
pip install pyserial
pip install websocket-client
```

### Run from source

```bash
python app.py
```

---

## 2. Build the Desktop Executable

```bash
pip install pyinstaller
```

Build:

```bash
pyinstaller --onefile --windowed app.py
```

Clean rebuild (recommended):

```bash
rm -rf build dist *.spec
pyinstaller --onefile --windowed app.py
```

Build with ROS2 (`rclpy`) bundled:

```bash
pyinstaller --onefile \
  --add-data "/opt/ros/humble/local/lib/python3.10/dist-packages/rosidl_parser/grammar.lark:rosidl_parser" \
  --add-binary "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/_rclpy_pybind11.cpython-310-aarch64-linux-gnu.so:rclpy" \
  app.py
```

Run the executable:

```bash
./dist/app
```

### Always rebuild after changes to `app.py`

```bash
cd /home/iotlabra/snowerApp
./rebuild.sh
```

---

## 3. Desktop Launcher

Create the launcher file:

```bash
nano ~/.local/share/applications/robot-dashboard.desktop
```

Paste:

```ini
[Desktop Entry]
Version=1.0
Type=Application
Name=Robot Dashboard
Comment=Sensor & Robot Control Interface
Exec=/home/YOUR_USERNAME/myapp/dist/app
Icon=/home/YOUR_USERNAME/myapp/assets/icon.png
Terminal=false
Categories=Utility;Engineering;
```

Make it executable and update the system:

```bash
chmod +x ~/.local/share/applications/robot-dashboard.desktop
update-desktop-database ~/.local/share/applications
```

Optional: add a desktop shortcut:

```bash
cp ~/.local/share/applications/robot-dashboard.desktop ~/Desktop/
chmod +x ~/Desktop/robot-dashboard.desktop
```

---

## 4. Development Workflow

| Change | Rebuild needed? |
|---|---|
| Edit `app.py` logic | Yes |
| Add a new Python import in `app.py` | Yes. If it is a C extension, also add it to `hidden_imports` in the spec file |
| Edit `launch_app.sh` | No |
| Edit the `.desktop` file | No |
| Update the ROS2 workspace (`colcon build`) | Yes |
| Change environment variables | No. Edit `launch_app.sh` only |

---

## 5. ROS2 Topics

| Topic | Purpose |
|---|---|
| `/power_pcb/state` | Power usage of Snower |
| `/robot_description` | Robot model (from the STL file) |
| `/tf` | Robot transform (TF) locations |
| `/odom` | Robot location |
| `/cmd_vel_nav` | Drive control: up, down, left, right |

Drive commands use [`geometry_msgs/Twist`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html): `linear.x` is forward/backward speed and `angular.z` is turning speed.

---

## 6. Remote Service Restart via SSH

The dashboard has a restart button in the status bar. When clicked, it asks for confirmation, then opens an SSH connection to the robot in a background thread and restarts the ROS2 Docker service. The button shows whether the restart succeeded, failed or could not connect, then returns to its default state.

The command it runs:

```bash
ssh <robot-user>@snower.local -t "sudo systemctl restart snower-ros2-docker.service"
```

### Setup on the dashboard machine

Passwordless SSH access to the robot with a key pair:

```bash
ssh-keygen -t rsa
ssh-copy-id <robot-user>@snower.local
```

### Setup on the robot

Allow the robot user to restart this one service without a password prompt. This is needed because `systemctl` requires elevated privileges and the SSH session must run non-interactively.

```bash
sudo visudo
```

Add:

```
<robot-user> ALL=(ALL) NOPASSWD: /usr/bin/systemctl restart snower-ros2-docker.service
```

### Debugging a failed restart

If any service in the startup chain fails, the full start fails (for example, when the remote controller is not connected). To find out why from the robot side, check the service state and logs:

```bash
systemctl status snower-ros2-docker.service
journalctl -u snower-ros2-docker.service -n 100 --no-pager
```

---

## 7. Known Issues and To-Do

- Original voltage supply from the battery
- Total point cloud points
- SLAM
- The STL model should sit on the ground
- Drive control: confirm the topic the robot listens on and that commands reach the robot's ESP32

---

## Project Deliverables

- Operational tablet with custom software
- This repository with code and documentation
- A concise user and maintenance guide

Ownership of the research data will be transferred to the commissioner, Lapland UAS / IoT Lab.