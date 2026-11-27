# Snower Autonomous Robot Tablet Dashboard

A touchscreen information and control dashboard for the **Snower autonomous ground robot**, developed at Lapland University of Applied Sciences (Lapland UAS), IoT Lab.

The application provides a graphical interface for monitoring robot status, viewing live sensor data, and sending basic movement commands. It runs on a Linux-based touchscreen tablet and communicates with the robot using ROS 2.

The project was developed as part of the thesis:

**Development of Information and Control Tablet for Snower Autonomous Robot Platform**

---

## Overview

The Snower tablet dashboard provides a human-machine interface for remote monitoring and basic control of the autonomous ground robot.

The application combines sensor visualization, robot status monitoring, and control functionality into a single desktop interface.

The dashboard is designed to:

- Display live RGB and thermal camera images.
- Visualize LiDAR point cloud data and the robot model.
- Monitor battery and electrical power information.
- Send movement commands to the robot.
- Display robot navigation and status information.
- Support remote restarting of the robot's ROS 2 service.
- Provide a practical interface for operating and monitoring Snower.

The tablet is intended for monitoring and control. **Live sensor data is displayed but is not stored by the dashboard.**

---

## System Architecture

The dashboard runs on the tablet computer and communicates with the robot over a network using ROS 2.

```text
              Snower Robot
        ┌──────────────────────┐
        │ RGB Camera           │
        │ Thermal Camera       │
        │ LiDAR                │
        │ Power Monitoring     │
        │ Navigation System    │
        └──────────┬───────────┘
                   │
              ROS 2 Topics
                   │
          Network Communication
                   │
        ┌──────────▼───────────┐
        │  Tablet Dashboard    │
        │                      │
        │  RGB Visualization   │
        │  Thermal View        │
        │  Point Cloud View    │
        │  Robot Status        │
        │  Battery Monitoring  │
        │  Drive Controls      │
        └──────────────────────┘
```

The tablet receives robot information through ROS 2 topics and publishes movement commands through a velocity command topic.

Remote service management is handled separately through SSH.

---

## Features

### Sensor visualization

- Live RGB camera stream.
- Live thermal camera stream.
- LiDAR point cloud visualization.
- Robot STL model displayed within the point cloud view.
- Multi-panel layout for simultaneous sensor monitoring.

### Robot monitoring

- Battery and electrical power information.
- Robot navigation and position information.
- Transform information from the robot's TF system.
- Status information received from the robot.

### Robot control

- Directional drive controls.
- Forward and backward movement.
- Left and right turning.
- Velocity commands published using ROS 2 `geometry_msgs/Twist`.

### Remote maintenance

- Remote restart of the robot's ROS 2 Docker service.
- SSH-based communication.
- Restart confirmation before execution.
- Success, failure, and connection feedback.

### Application deployment

- Linux desktop application.
- PyInstaller-based executable packaging.
- Desktop launcher integration.
- Touchscreen-compatible graphical interface.

---

## Hardware

| Component | Hardware |
|---|---|
| Robot | Snower autonomous ground robot |
| Tablet computer | NVIDIA Jetson Orin Nano Developer Kit (P3766) |
| Display | Waveshare 15.6-inch touchscreen LCD |
| Power source | Einhell CE-JS 12/1 jump-start power bank |
| Enclosure | 3D-printed enclosure |
| Enclosure design | FreeCAD 1.1 |

The dashboard is designed to operate on the Jetson-based tablet while receiving data from the robot over the network.

---

## Software and Technologies

| Technology | Purpose |
|---|---|
| Python | Application development |
| PySide6 | Graphical user interface |
| Qt | Desktop application framework |
| ROS 2 Humble | Robot communication |
| `rclpy` | Python ROS 2 interface |
| OpenCV | Image processing and camera handling |
| NumPy | Numerical operations |
| Pillow | Image handling |
| VisPy | Point cloud visualization |
| Open3D | Point cloud processing and visualization support |
| PyInstaller | Application packaging |
| Paramiko / SSH | Remote robot service management |
| Git | Version control |

The application uses a Python-based graphical interface with ROS 2 communication components.

---

## ROS 2 Communication

The dashboard communicates with the robot through ROS 2 topics.

### Robot data

| Topic | Purpose |
|---|---|
| `/power_pcb/state` | Battery and electrical power information |
| `/robot_description` | Robot model description |
| `/tf` | Robot coordinate transforms |
| `/odom` | Robot odometry and position information |
| `/zed/zed_node/rgb/image_rect_color` | RGB camera stream |
| `/seek/seek_node/image_thermal` | Thermal camera stream |
| `/ouster/points` | LiDAR point cloud data |

Topic availability depends on the robot's active ROS 2 configuration and running sensor nodes.

### Drive control

The dashboard publishes velocity commands using:

```text
geometry_msgs/Twist
```

The main velocity fields are:

| Field | Function |
|---|---|
| `linear.x` | Forward and backward movement |
| `angular.z` | Left and right turning |

Movement commands are sent through the configured velocity command topic.

The robot's navigation and control configuration must be compatible with the topic used by the dashboard.

---

## Installation and Development

### Requirements

- Ubuntu/Linux
- Python 3.10+
- ROS 2 Humble
- Git
- Python virtual environment support

ROS 2 must be installed and configured on the development machine before running the application.

### 1. Clone the repository

```bash
git clone <repository-url>
cd <repository-directory>
```

### 2. Source ROS 2

```bash
source /opt/ros/humble/setup.bash
```

### 3. Create a virtual environment

```bash
python3 -m venv venv
source venv/bin/activate
```

For environments where ROS 2 Python packages are installed system-wide, create the virtual environment with access to system packages:

```bash
python3 -m venv --system-site-packages venv
```

This may be necessary for access to ROS 2 Python modules such as `rclpy`.

### 4. Install Python dependencies

```bash
pip install --upgrade pip

pip install pyside6
pip install opencv-python
pip install numpy
pip install pillow
pip install open3d
pip install pyserial
pip install websocket-client
pip install paramiko
```

Some dependencies may already be available through the ROS 2 installation or the system environment.

### 5. Run the application

```bash
source /opt/ros/humble/setup.bash
source venv/bin/activate

python app.py
```

The application should start and initialize its graphical interface and ROS 2 communication components.

---

## Building the Desktop Application

The dashboard can be packaged as a standalone Linux executable using PyInstaller.

### Install PyInstaller

```bash
pip install pyinstaller
```

### Build

```bash
pyinstaller --onefile --windowed app.py
```

The executable will be generated in:

```text
dist/
└── app
```

### Clean rebuild

When rebuilding after significant changes:

```bash
rm -rf build dist *.spec

pyinstaller --onefile --windowed app.py
```

### ROS 2 packaging

ROS 2 Python packages include native extensions and generated message dependencies. These may require additional PyInstaller configuration.

A working build configuration may need to include:

- ROS 2 Python modules.
- Native extension libraries.
- Generated ROS 2 message packages.
- Resource files.
- Qt plugins.
- Application assets.

The packaged application should be tested on the target Jetson computer because a successful build on another Linux machine does not guarantee compatibility with the Jetson environment.


---

## Remote Robot Service Management

The dashboard provides a remote restart function for the robot's ROS 2 Docker service.

The restart workflow is:

1. The user selects the restart function.
2. A confirmation dialog is displayed.
3. The application establishes an SSH connection to the robot.
4. The ROS 2 Docker service is restarted.
5. The dashboard reports the result.


## Performance Evaluation

The dashboard was evaluated using sensor-stream performance measurements.

The evaluation focuses on the ability of the tablet interface to receive and display sensor information from the robot.

### Sensor performance

The following sensor streams were considered:

- RGB camera
- Thermal camera
- LiDAR point cloud

The measurements include:

- ROS 2 message rate.
- Average message interval.
- Minimum and maximum message intervals.
- Callback processing time.
- UI refresh rate.
- Displayed frame rate.

### Example measured ROS 2 source rates

The following values were observed during a combined sensor measurement:

| Sensor | Measured source rate |
|---|---:|
| RGB camera | 6.13 Hz |
| Thermal camera | 5.21 Hz |
| LiDAR point cloud | 7.79 Hz |

These values represent observed ROS 2 message rates during the measurement session. They are not equivalent to the dashboard's measured UI refresh rates.

Actual performance depends on the robot's sensor configuration, network conditions, and tablet processing load.

### Evaluation criteria

The dashboard's sensor visualization can be evaluated by comparing the UI refresh rate with the source message rate.

The target used for the sensor performance evaluation is:

```text
UI refresh rate ≥ 90% of source rate
```

This criterion helps determine whether the dashboard displays incoming sensor data at a rate close to the rate at which it is published.

---

## Reliability and Error Handling

The dashboard separates graphical interface operations from background communication and maintenance tasks to prevent blocking the user interface during longer operations.

Remote service restart operations are performed in a background thread, allowing the interface to remain responsive while the SSH operation is in progress.

The application provides feedback when a remote restart succeeds, fails, or cannot establish a connection.

The dashboard is intended to display live data without maintaining a local historical database. If the network connection is interrupted, incoming sensor information may become unavailable until communication is restored.

---

## Known Limitations and Future Development

The following areas remain relevant for continued development:

- Improve the alignment of the robot STL model with the point cloud and ground plane.
- Confirm the final robot velocity command topic and ESP32 command handling.
- Improve the reliability of ROS 2 communication across the robot and tablet network.
- Complete battery voltage and power monitoring integration.
- Improve battery percentage and power-consumption calculations.
- Complete SLAM-related visualization and integration.
- Evaluate dashboard behavior during network interruptions.
- Continue performance testing of sensor visualization and drive controls.

These items may depend on the robot's hardware, ROS 2 configuration, and network environment.

---

## Repository Structure

A typical project structure is:

```text
snowerApp/
├── app.py
├── rebuild.sh
├── assets/
│   └── icon.png
├── README.md
├── requirements.txt
├── .gitignore
└── dist/
    └── app
```

Additional source files, configuration files, and assets may be included as the project develops.

---

## Security and Data Privacy

The dashboard communicates with the robot over a network and uses SSH for remote service management.

Security considerations:

- Use SSH key-based authentication.
- Do not commit private SSH keys.
- Do not include passwords, tokens, or credentials in source code.
- Do not expose SSH or ROS 2 communication ports directly to the public internet.
- Use a trusted network or VPN for remote access.
- Avoid publishing private network configuration or sensitive robot infrastructure details.

The dashboard displays live robot data and does not store the streamed sensor data locally.

---

## Project Deliverables

The project includes:

- An operational touchscreen tablet interface.
- Robot monitoring and control software.
- Sensor visualization functionality.
- Remote robot service management.
- A packaged Linux desktop application.
- Source code and technical documentation.
- User and maintenance documentation.

The project is developed at **Lapland University of Applied Sciences, IoT Lab**, for the Snower autonomous robot platform.

Ownership of the research data is transferred to the commissioner, Lapland UAS / IoT Lab.