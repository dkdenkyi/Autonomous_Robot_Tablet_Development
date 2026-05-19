import matplotlib
matplotlib.use("Agg")

import sys
import cv2
import threading


import numpy as np
from sensor_msgs_py import point_cloud2
from power_pcb_msgs.msg import Ina219 

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from PySide6.QtWidgets import (
    QApplication, QLabel, QFrame, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QSlider, QTextEdit, QGridLayout, QGroupBox)

from PySide6.QtGui import QImage, QPixmap
from PySide6.QtCore import Qt, QTimer, Signal, QObject


# -----------------------------
# ROS INTERFACE
# -----------------------------

class RosInterface(Node, QObject):
    rgb_signal = Signal(object)
    thermal_signal = Signal(object)
    pointcloud_signal = Signal(object)
    power_signal = Signal(object)

    def __init__(self, qt_parent=None):
        Node.__init__(self, "qt_dashboard_node")
        QObject.__init__(self, parent=qt_parent) #only QObject gets the parent
        self.power_data = {}
        self.bridge = CvBridge()

        # Subscribers
        self.create_subscription(Ina219, "power_pcb_msgs/msg/Ina219", self.power_callback, 10)
        self.create_subscription(Image, "/zed/zed_node/rgb/image_rect_color", self.rgb_callback, 10)
        self.create_subscription(Image, "/seek/seek_node/image_thermal", self.thermal_callback, 10)
        self.create_subscription(PointCloud2, "ouster/points", self.pc_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)


    def power_callback(self, msg):

        label = msg.label.strip() if msg.label else "unknown"

        self.power_data[label] = {
            "bus_v": float(msg.bus_v),
            "current_ma": float(msg.current_ma),
            "power_mw": float(msg.power_mw),
            "load_v": float(msg.load_v),
        }

        # compute totals
        total_power = sum(v["power_mw"] for v in self.power_data.values())
        total_current = sum(v["current_ma"] for v in self.power_data.values())

        payload = {
            "devices": self.power_data,
            "total_power_w": total_power / 1000.0,
            "total_current_a": total_current / 1000.0,
        }

        self.power_signal.emit(payload)


    def rgb_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.rgb_signal.emit(frame)

    def thermal_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "mono8")
        thermal = cv2.applyColorMap(frame, cv2.COLORMAP_INFERNO)
        self.thermal_signal.emit(thermal)


    def pc_callback(self, msg):
        points_iter = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        points_list = list(points_iter)
        if not points_list:
            return
        points = np.array([[p[0], p[1], p[2]] for p in points_list], dtype=np.float32)
        self.pointcloud_signal.emit(points)  # emit raw points, not image

        

    def send_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.cmd_pub.publish(msg)


# -----------------------------
# IMAGE PANEL
# -----------------------------
class ImagePanel(QLabel):
    def __init__(self, title):
        super().__init__()
        self.setText(title)
        self.setAlignment(Qt.AlignCenter)

        # Remove fixed size – let layout manage it
        self.setStyleSheet("""
            QLabel {
                border: 2px solid gray;
                background-color: black;
                color: white;
                font-size: 18px;
            }
        """)

    def update_image(self, frame):
        # Convert BGR to RGB
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        bytes_per_line = ch * w
        qt_image = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
        pixmap = QPixmap.fromImage(qt_image)

        # Scale pixmap to current label size while keeping aspect ratio
        self.setPixmap(pixmap.scaled(
            self.width(),
            self.height(),
            Qt.KeepAspectRatio
        ))
        
# -----------------------------
# POINT CLOUD PANEL
# -----------------------------
class PointCloudPanel(QWidget):
    def __init__(self, stl_paths=None, parent=None):
        super().__init__(parent)

        # Deferred imports — must happen after QApplication exists
        import pyvista as pv
        from pyvistaqt import QtInteractor

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self._pv = pv
        self.interactor = QtInteractor(self)
        layout.addWidget(self.interactor)

        self.interactor.set_background("#2b2b2b")

        # Load STL meshes
        if stl_paths:
            for path in stl_paths:
                try:
                    mesh = pv.read(path)
                    self.interactor.add_mesh(mesh, color="lightgrey", opacity=1.0)
                except Exception as e:
                    print(f"[WARN] Could not load STL {path}: {e}")

        # Placeholder pointcloud actor
        dummy = pv.PolyData(np.zeros((1, 3), dtype=np.float32))
        dummy["z_height"] = np.zeros(1)
        self._pc_actor = self.interactor.add_points(
            dummy,
            scalars="z_height",
            cmap="turbo",
            point_size=3,
            render_points_as_spheres=False,
            show_scalar_bar=False,
        )
        self.interactor.reset_camera()

    def update_image(self, points: np.ndarray):
        print(f"[PC] received {len(points)} points, z range: {points[:,2].min():.2f} to {points[:,2].max():.2f}")
        pv = self._pv
        
        # Remove old pointcloud and re-add fresh
        self.interactor.remove_actor(self._pc_actor)
        
        cloud = pv.PolyData(points)
        z = points[:, 2]
        cloud["z_height"] = z
        
        self._pc_actor = self.interactor.add_points(
            cloud,
            scalars="z_height",
            cmap="turbo",
            point_size=3,
            render_points_as_spheres=False,
            show_scalar_bar=False,
            clim=[float(np.percentile(z, 5)), float(np.percentile(z, 95))],
        )
        
        # Reset camera only on first real frame
        if not hasattr(self, '_camera_set'):
            self.interactor.reset_camera()
            self._camera_set = True
        
        self.interactor.render()
        

# -----------------------------
# ROBOT CONTROL PANEL
# -----------------------------
class RobotControlPanel(QGroupBox):
    def __init__(self, ros_interface: RosInterface):
        super().__init__("Robot Controls")
        self.ros = ros_interface

        self.setMaximumWidth(400)
        layout = QVBoxLayout()

        # Direction buttons
        grid = QGridLayout()
        self.forward_btn = QPushButton("Forward")
        self.backward_btn = QPushButton("Backward")
        self.left_btn = QPushButton("Left")
        self.right_btn = QPushButton("Right")
        self.stop_btn = QPushButton("STOP")

        grid.addWidget(self.forward_btn, 0, 1)
        grid.addWidget(self.left_btn, 1, 0)
        grid.addWidget(self.stop_btn, 1, 1)
        grid.addWidget(self.right_btn, 1, 2)
        grid.addWidget(self.backward_btn, 2, 1)
        layout.addLayout(grid)

        # Speed slider
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setMinimum(0)
        self.speed_slider.setMaximum(100)
        self.speed_slider.setValue(50)
        layout.addWidget(QLabel("Speed"))
        layout.addWidget(self.speed_slider)

        # Command log
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        layout.addWidget(QLabel("Robot Log"))
        layout.addWidget(self.log)
        self.setLayout(layout)

        # Connect buttons
        self.forward_btn.clicked.connect(lambda: self.send_command("FORWARD"))
        self.backward_btn.clicked.connect(lambda: self.send_command("BACKWARD"))
        self.left_btn.clicked.connect(lambda: self.send_command("LEFT"))
        self.right_btn.clicked.connect(lambda: self.send_command("RIGHT"))
        self.stop_btn.clicked.connect(lambda: self.send_command("STOP"))

    def send_command(self, command):
        speed = self.speed_slider.value()
        linear = 0.0
        angular = 0.0

        if command == "FORWARD":
            linear = speed / 100
        elif command == "BACKWARD":
            linear = -speed / 100
        elif command == "LEFT":
            angular = speed / 100
        elif command == "RIGHT":
            angular = -speed / 100
        elif command == "STOP":
            linear = 0.0
            angular = 0.0

        self.ros.send_velocity(linear, angular)
        msg = f"{command} | speed={speed}"
        print(msg)
        self.log.append(msg)

        # PLACE YOUR ROBOT COMMUNICATION HERE
        #
        # Examples:
        # serial.write(...)
        # socket.send(...)
        # mqtt.publish(...)
        # ros2 publisher
        # etc.


# -----------------------------
# MAIN WINDOW
# -----------------------------
class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Snower Dashboard")
        self.resize(1200, 800)

        # -----------------------------
        # ROS Node
        # -----------------------------
        self.ros = RosInterface(qt_parent=self) #Qt ensures proper deletion
        self.ros_thread = threading.Thread(target=self.spin_ros, daemon=True)
        self.ros_thread.start()
                
        # -----------------------------
        # UI Setup
        # -----------------------------
        main_layout = QVBoxLayout()

        
        # TOP STATUS BAR
        status_frame = QFrame()
        status_frame.setFrameShape(QFrame.Box)
        status_layout = QGridLayout(status_frame)
        status_layout.addWidget(QLabel("Battery Percentage:"), 0, 0)
        status_layout.addWidget(QLabel("Power Consumption:"), 0, 1)
        status_layout.addWidget(QLabel("Current Draw:"), 0, 2)
        status_layout.addWidget(QLabel("State of Health:"), 0, 3)
        main_layout.addWidget(status_frame)


        # MAIN CONTENT 
        content_layout = QHBoxLayout()

        # LEFT: Point Cloud
        stl_paths = []  # e.g. ["/path/to/robot.stl"] or load from URDF
        self.pointcloud_panel = PointCloudPanel(stl_paths=stl_paths)
        self.pointcloud_panel.setMinimumWidth(500)
        content_layout.addWidget(self.pointcloud_panel)

        # RIGHT: Camera + Controls
        right_layout = QVBoxLayout()
        self.thermal_panel = ImagePanel("Thermal Camera View")
        self.rgb_panel = ImagePanel("RGB Camera View")
        self.robot_controls = RobotControlPanel(self.ros)

        #Optional: set minimum heights or stretch factors
        self.thermal_panel.setMinimumHeight(200)
        self.rgb_panel.setMinimumHeight(200)
        self.robot_controls.setMinimumHeight(200)

        right_layout.addWidget(self.thermal_panel)
        right_layout.addWidget(self.rgb_panel)
        right_layout.addWidget(self.robot_controls)
        content_layout.addLayout(right_layout)

        # Add content layout to main layout
        main_layout.addLayout(content_layout)
        self.setLayout(main_layout)


        # -----------------------------
        # Connect ROS Signals to Panels
        # -----------------------------
        self.ros.rgb_signal.connect(self.rgb_panel.update_image)
        self.ros.thermal_signal.connect(self.thermal_panel.update_image)
        self.ros.pointcloud_signal.connect(self.pointcloud_panel.update_image)
        self.ros.power_signal.connect(self.update_power)


    def update_power(self, msg):

        # msg is Ina219
        power_w = msg.power_mw / 1000.0
        current_a = msg.current_ma / 1000.0

        self.power_label.setText(f"Power: {power_w:.2f} W")
        self.current_label.setText(f"Current: {current_a:.2f} A")

    def spin_ros(self):
        while rclpy.ok():
            rclpy.spin_once(self.ros, timeout_sec=0.001)

    def closeEvent(self, event):
        # stop ROS spinning first
        rclpy.shutdown()
        self.ros_thread.join(timeout=1.0) # wait for thread to finish
        self.ros.destroy_node()        
        event.accept()

# -----------------------------
# MAIN ENTRY
# -----------------------------
if __name__ == "__main__":
    
    app = QApplication(sys.argv)
    # import vtk
    # vtk.vtkObject.GlobalWarningDisplayOff()  # suppress VTK warnings
    rclpy.init()
    window = MainWindow()
    window.show()
    sys.exit(app.exec())