import matplotlib
matplotlib.use("Agg")  # must be before any other import

from stl import mesh as stl_mesh
from tf2_msgs.msg import TFMessage

import sys
import cv2
import threading

import numpy as np
from sensor_msgs_py import point_cloud2
#from power_pcb_msgs.msg import Ina219
from std_msgs.msg import String
from power_pcb_msgs.msg import PowerDatas
from std_msgs.msg import Float32
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import HistoryPolicy
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from vispy import scene
from vispy.app import use_app
use_app("pyside6")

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
    tf_signal = Signal(object) 

    def __init__(self, qt_parent=None):
        Node.__init__(self, "qt_dashboard_node")
        QObject.__init__(self, parent=qt_parent)

        self.power_data = {}
        self.battery_soc = None 
        self.battery_capacity_ah = 20.0
        self.last_time = None
        
        self.bridge = CvBridge()
        qos_profile = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1,)

        # Subscribers
        self.create_subscription(PowerDatas, "/power_pcb/state", self.power_callback, qos_profile)
        self.create_subscription(Image, "/zed/zed_node/rgb/image_rect_color", self.rgb_callback, 10)
        self.create_subscription(Image, "/seek/seek_node/image_thermal", self.thermal_callback, 10)
        self.create_subscription(PointCloud2, "ouster/points", self.pc_callback, 10)
        self.create_subscription(TFMessage, "/tf", self.tf_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def voltage_to_soc(self, voltage):

        table = [(43.8, 100), (42.5, 98), (42.0, 95), (41.2, 85), (40.4, 75),
            (39.8, 60), (39.4, 50), (39.0, 40), (38.6, 30), (38.2, 20),
            (37.6, 10), (36.0, 0),
        ]

        if voltage >= table[0][0]:
            return 100.0

        if voltage <= table[-1][0]:
            return 0.0

        for i in range(len(table)-1):

            v1, soc1 = table[i]
            v2, soc2 = table[i+1]

            if v1 >= voltage >= v2:

                ratio = (voltage - v2) / (v1 - v2)

                return soc2 + ratio * (soc1 - soc2)

        return 0.0

    # =========================================================
    # Main Callback
    # =========================================================
    def power_callback(self, msg):

        self.power_data = {}

        battery_voltage = None

        # -------------------------------------------------
        # Time delta
        # -------------------------------------------------
        now = time.time()

        if self.last_time is None:
            self.last_time = now
            return

        dt = now - self.last_time
        self.last_time = now

        # Safety clamp
        if dt <= 0.0 or dt > 5.0:
            return

        # -------------------------------------------------
        # Parse INA sensors
        # -------------------------------------------------
        for i, sensor in enumerate(msg.ina_sensors):

            label = (
                sensor.label.strip()
                if sensor.label
                else f"unknown_{i}"
            )

            self.power_data[label] = {
                "bus_v": float(sensor.bus_v),
                "current_ma": float(sensor.current_ma),
                "power_mw": float(sensor.power_mw),
                "load_v": float(sensor.load_v),
            }

            # IMPORTANT:
            # Replace "Battery" with your actual battery INA label
            if label == "unknown_0":  # <-- change this to match your battery sensor's label

                battery_voltage = float(sensor.bus_v)

        # -------------------------------------------------
        # If no battery voltage available
        # -------------------------------------------------
        if battery_voltage is None:

            print("WARNING: Battery voltage not detected")
            return

        # -------------------------------------------------
        # Initialize SOC from voltage on startup
        # -------------------------------------------------
        if self.battery_soc is None:

            self.battery_soc = self.voltage_to_soc(
                battery_voltage
            )

        # -------------------------------------------------
        # Total power only
        # -------------------------------------------------
        total_power_w = (
            sum(
                v["power_mw"]
                for v in self.power_data.values()
            )
            / 1000.0
        )

        # -------------------------------------------------
        # Battery current
        # -------------------------------------------------
        current_a = float(msg.tot_current_a)

        # Convention:
        # negative = discharge
        # positive = charging

        # -------------------------------------------------
        # Coulomb counting
        # -------------------------------------------------
        delta_ah = current_a * dt / 3600.0

        delta_soc = (
            delta_ah
            / self.battery_capacity_ah
        ) * 100.0

        self.battery_soc += delta_soc

        # Clamp
        self.battery_soc = max(
            0.0,
            min(100.0, self.battery_soc)
        )

        # -------------------------------------------------
        # Voltage correction ONLY when idle
        # -------------------------------------------------
        if abs(current_a) < 1.0:

            voltage_soc = self.voltage_to_soc(
                battery_voltage
            )

            # gentle drift correction
            self.battery_soc = (
                0.98 * self.battery_soc
                + 0.02 * voltage_soc
            )

        # -------------------------------------------------
        # Full-charge recalibration
        # -------------------------------------------------
        if (
            battery_voltage > 43.5
            and abs(current_a) < 0.5
        ):

            self.battery_soc = 100.0

        # -------------------------------------------------
        # Empty recalibration
        # -------------------------------------------------
        if battery_voltage < 36.0:

            self.battery_soc = 75.0 # battery is temporarily set to 75% when voltage is critically low,
            
        # -------------------------------------------------
        # Remaining energy estimate
        # -------------------------------------------------
        battery_energy_wh = 38.4 * 20.0

        remaining_energy_wh = (
            self.battery_soc / 100.0
        ) * battery_energy_wh

        # -------------------------------------------------
        # Runtime estimate
        # -------------------------------------------------
        runtime_hours = None

        if total_power_w > 5.0:

            runtime_hours = (
                remaining_energy_wh
                / total_power_w
            )

        # -------------------------------------------------
        # GUI payload
        # -------------------------------------------------
        payload = {

            "devices": self.power_data,

            "battery": {

                "voltage": round(
                    battery_voltage,
                    2
                ),

                "current_a": round(
                    current_a,
                    2
                ),

                "soc_percent": round(
                    self.battery_soc,
                    1
                ),

                "remaining_energy_wh": round(
                    remaining_energy_wh,
                    1
                ),
            },

            "system": {

                "total_power_w": round(
                    total_power_w,
                    2
                ),

                "runtime_hours": (
                    round(runtime_hours, 2)
                    if runtime_hours is not None
                    else None
                ),
            }
        }

        # -------------------------------------------------
        # Emit signal
        # -------------------------------------------------
        self.power_signal.emit(payload)

    def rgb_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.rgb_signal.emit(frame)

    def thermal_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "mono8")
        thermal = cv2.applyColorMap(frame, cv2.COLORMAP_INFERNO)
        self.thermal_signal.emit(thermal)

    # def pc_callback(self, msg):
    #     points_iter = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
    #     points_list = list(points_iter)
    #     if not points_list:
    #         return
    #     points = np.array([[p[0], p[1], p[2]] for p in points_list], dtype=np.float32)
    #     self.pointcloud_signal.emit(points)  # emit raw XYZ points

    def pc_callback(self, msg):
        points_iter = point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=False
        )
        points = np.array([[p[0], p[1], p[2]] for p in points_iter], dtype=np.float32)

        # Filter out NaN/Inf manually
        valid = np.isfinite(points).all(axis=1)
        points = points[valid]

        # Filter out zero-range returns (Ouster returns [0,0,0] for invalid)
        nonzero = np.linalg.norm(points, axis=1) > 0.1
        points = points[nonzero]

        if len(points) == 0:
            return

        # print(f"[PC] {len(points)} valid points")  # should be ~50k-130k for Ouster
        self.pointcloud_signal.emit(points)

    def send_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.cmd_pub.publish(msg)

    def tf_callback(self, msg):
        for transform in msg.transforms:
            # Filter for the transform you care about
            if (transform.header.frame_id == "odom" and
                    transform.child_frame_id == "base_footprint"):

                t = transform.transform.translation
                r = transform.transform.rotation

                translation = np.array([t.x, t.y, t.z], dtype=np.float32)
                quaternion  = np.array([r.x, r.y, r.z, r.w], dtype=np.float32)

                self.tf_signal.emit((translation, quaternion))
                break


# -----------------------------
# IMAGE PANEL
# -----------------------------
class ImagePanel(QLabel):
    def __init__(self, title):
        super().__init__()
        self.setText(title)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("""
            QLabel {
                border: 2px solid gray;
                background-color: black;
                color: white;
                font-size: 18px;
            }
        """)

    def update_image(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        bytes_per_line = ch * w
        qt_image = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
        pixmap = QPixmap.fromImage(qt_image)
        self.setPixmap(pixmap.scaled(
            self.width(), self.height(), Qt.KeepAspectRatio
        ))


# -----------------------------
# POINT CLOUD PANEL (VisPy)
# -----------------------------
class PointCloudPanel(QWidget):
    def __init__(self, stl_path=None, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # VisPy canvas — .native is the QWidget that embeds in Qt
        self.canvas = scene.SceneCanvas(
            keys="interactive",
            bgcolor="#1a1a1a",
            show=False
        )
        layout.addWidget(self.canvas.native)

        # 3D view with turntable camera (free orbit/pan/zoom via mouse)
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = scene.TurntableCamera(
            fov=60,
            distance=20,
            elevation=45,
            azimuth=0,
        )

        # --- Load STL mesh ---
        if stl_path:
            self._load_stl(stl_path)


        # Scatter visual for point cloud
        self._scatter = scene.visuals.Markers(parent=self.view.scene)
        self._scatter.set_data(
            np.zeros((1, 3), dtype=np.float32),
            face_color=(1, 1, 1, 0),  # invisible dummy
            size=1,
        )

        # Axes for orientation reference
        scene.visuals.XYZAxis(parent=self.view.scene)
        self._first_frame = True

    

    def _load_stl(self, stl_path: str):
        try:
            robot = stl_mesh.Mesh.from_file(stl_path)
            vertices = np.ascontiguousarray(
                robot.vectors.reshape(-1, 3), dtype=np.float32
            )
            faces = np.arange(len(vertices), dtype=np.uint32).reshape(-1, 3)

            self._robot_mesh = scene.visuals.Mesh(
                vertices=vertices,
                faces=faces,
                color=(0.75, 0.75, 0.75, 1.0),
                shading="flat",
                parent=self.view.scene,
            )
            print(f"[STL] Loaded: {len(faces)} triangles")
        except Exception as e:
            print(f"[STL] Failed to load {stl_path}: {e}")
            self._robot_mesh = None

    def update_image(self, points: np.ndarray):
        """Receives raw XYZ np.ndarray from ROS2 signal."""
        if len(points) == 0:
            return

        # Compute TURBO colors from Z height
        z = points[:, 2]
        z_min, z_max = np.percentile(z, [5, 95])
        t = np.clip((z - z_min) / (z_max - z_min + 1e-6), 0, 1)
        colors = self._turbo_colormap(t)

        self._scatter.set_data(
            points,
            face_color=colors,
            size=2,
            edge_width=0,
        )

        # Reset camera to fit data on first real frame
        if self._first_frame:
            # Use robust bounds so a single stray return does not zoom the whole
            # scene out into a postage stamp. Include Z as well; the old fit only
            # considered X/Y, which could crop tall geometry.
            lower = np.percentile(points, 1, axis=0)
            upper = np.percentile(points, 99, axis=0)
            center = (lower + upper) / 2.0
            span = float(np.max(upper - lower))

            self.view.camera.center = tuple(center)
            self.view.camera.distance = max(span * 1.35, 2.0)
            self._first_frame = False

        self.canvas.update()

    @staticmethod
    def _turbo_colormap(t: np.ndarray) -> np.ndarray:
        """Approximate TURBO colormap → RGBA float32."""
        r = np.clip(0.1357 + t * (4.5974 - t * 6.8573), 0, 1)
        g = np.clip(0.0914 + t * (2.4566 + t * (-0.8626 - t * 1.8510)), 0, 1)
        b = np.clip(0.1067 + t * (3.1137 + t * (-7.2695 + t * 4.6155)), 0, 1)
        a = np.ones_like(r)
        return np.stack([r, g, b, a], axis=1).astype(np.float32)
    

    def update_transform(self, payload):
        """Move the STL mesh when the whole scene is rendered in the same frame."""
        if not hasattr(self, '_robot_mesh') or self._robot_mesh is None:
            return

        translation, quaternion = payload
        mat = self._quaternion_to_matrix(quaternion, translation)
        self._robot_mesh.transform = scene.transforms.MatrixTransform(mat)
        self.canvas.update()

    @staticmethod
    def _quaternion_to_matrix(q: np.ndarray, t: np.ndarray) -> np.ndarray:
        """Convert quaternion + translation to a 4x4 transform matrix."""
        x, y, z, w = q
        mat = np.array([
            [1-2*(y*y+z*z),   2*(x*y-w*z),   2*(x*z+w*y),  t[0]],
            [  2*(x*y+w*z), 1-2*(x*x+z*z),   2*(y*z-w*x),  t[1]],
            [  2*(x*z-w*y),   2*(y*z+w*x), 1-2*(x*x+y*y),  t[2]],
            [            0,             0,              0,      1],
        ], dtype=np.float32)
        return mat


# -----------------------------
# ROBOT CONTROL PANEL
# -----------------------------
class RobotControlPanel(QGroupBox):
    def __init__(self, ros_interface: RosInterface):
        super().__init__("Robot Controls")
        self.ros = ros_interface
        self.setMaximumWidth(400)
        layout = QVBoxLayout()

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

        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setMinimum(0)
        self.speed_slider.setMaximum(100)
        self.speed_slider.setValue(50)
        layout.addWidget(QLabel("Speed"))
        layout.addWidget(self.speed_slider)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        layout.addWidget(QLabel("Robot Log"))
        layout.addWidget(self.log)
        self.setLayout(layout)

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

        self.ros.send_velocity(linear, angular)
        msg = f"{command} | speed={speed}"
        print(msg)
        self.log.append(msg)


# -----------------------------
# MAIN WINDOW
# -----------------------------
class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SNOWER DASHBOARD")
        self.resize(1200, 800)

        # ROS Node
        self.ros = RosInterface(qt_parent=self)
        self.ros_thread = threading.Thread(target=self.spin_ros, daemon=True)
        self.ros_thread.start()

        # UI Setup
        main_layout = QVBoxLayout()

        # TOP STATUS BAR
        status_frame = QFrame()
        status_frame.setFrameShape(QFrame.Box)
        status_layout = QGridLayout(status_frame)

        self.battery_percent_label = QLabel("-- %")
        self.power_consumption_label = QLabel("-- W")
        self.current_draw_label = QLabel("-- A")
        self.state_health_label = QLabel("Good")


        status_layout.addWidget(QLabel("Battery Percentage:"), 0, 0)
        status_layout.addWidget(self.battery_percent_label, 1, 0)

        status_layout.addWidget(QLabel("Power Consumption:"), 0, 1)
        status_layout.addWidget(self.power_consumption_label, 1, 1)

        status_layout.addWidget(QLabel("Current Draw:"), 0, 2)
        status_layout.addWidget(self.current_draw_label, 1, 2)

        status_layout.addWidget(QLabel("State of Health:"), 0, 3)
        status_layout.addWidget(self.state_health_label, 1, 3)
        main_layout.addWidget(status_frame)

        # MAIN CONTENT
        content_layout = QHBoxLayout()

        # LEFT: Point Cloud (VisPy interactive 3D)
        self.pointcloud_panel = PointCloudPanel(stl_path="/home/iotlabra/snowerApp/Snower_whole_3d.stl")
        self.pointcloud_panel.setMinimumWidth(500)
        content_layout.addWidget(self.pointcloud_panel)

        # RIGHT: Camera + Controls
        right_layout = QVBoxLayout()
        self.thermal_panel = ImagePanel("Thermal Camera View")
        self.rgb_panel = ImagePanel("RGB Camera View")
        self.robot_controls = RobotControlPanel(self.ros)

        self.thermal_panel.setMinimumHeight(200)
        self.rgb_panel.setMinimumHeight(200)
        self.robot_controls.setMinimumHeight(200)

        right_layout.addWidget(self.thermal_panel)
        right_layout.addWidget(self.rgb_panel)
        right_layout.addWidget(self.robot_controls)
        content_layout.addLayout(right_layout)

        main_layout.addLayout(content_layout)
        self.setLayout(main_layout)

        # Connect ROS Signals
        self.ros.rgb_signal.connect(self.rgb_panel.update_image)
        self.ros.thermal_signal.connect(self.thermal_panel.update_image)
        self.ros.pointcloud_signal.connect(self.pointcloud_panel.update_image)
        self.ros.power_signal.connect(self.update_power)
       

    def update_power(self, payload):

        battery = payload["battery"]
        system = payload["system"]

        self.battery_percent_label.setText(
            f"{battery['soc_percent']:.1f}%"
        )

        self.power_consumption_label.setText(
            f"{system['total_power_w']:.1f} W"
        )

        self.current_draw_label.setText(
            f"{battery['current_a']:.2f} A"
        )

        # simple SOH estimate from voltage
        voltage = battery["voltage"]

        if voltage >= 40.0:
            soh = "Excellent"
        elif voltage >= 38.5:
            soh = "Good"
        elif voltage >= 37.0:
            soh = "Fair"
        else:
            soh = "Low"

        self.state_health_label.setText(soh)

    def spin_ros(self):
        while rclpy.ok():
            rclpy.spin_once(self.ros, timeout_sec=0.001)

    def closeEvent(self, event):
        rclpy.shutdown()
        self.ros_thread.join(timeout=1.0)
        self.ros.destroy_node()
        event.accept()


# -----------------------------
# MAIN ENTRY
# -----------------------------
if __name__ == "__main__":
    app = QApplication(sys.argv)  # Qt first
    rclpy.init()                  # ROS second
    window = MainWindow()
    window.show()
    sys.exit(app.exec())
