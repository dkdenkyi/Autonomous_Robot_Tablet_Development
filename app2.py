# =========================================================
# SNOWER ROBOT DASHBOARD (LIGHT + STABLE + D-PAD CONTROL)
# =========================================================

import sys
import cv2
import threading
import numpy as np
import open3d as o3d

from sensor_msgs_py import point_cloud2
from power_pcb_msgs.msg import Ina219  
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from PySide6.QtWidgets import (
    QApplication, QLabel, QFrame, QWidget,
    QVBoxLayout, QHBoxLayout, QTextEdit,
    QGridLayout, QPushButton, QSlider
)

from PySide6.QtGui import QImage, QPixmap
from PySide6.QtCore import Qt, QTimer, Signal, QObject


# =========================================================
# ROS INTERFACE
# =========================================================

class RosInterface(Node, QObject):

    rgb_signal = Signal(object)
    thermal_signal = Signal(object)
    pointcloud_signal = Signal(object)
    power_signal = Signal(object)

    def __init__(self, qt_parent=None):
        Node.__init__(self, "qt_dashboard_node")
        QObject.__init__(self, parent=qt_parent)
        self.power_data = {}

        self.bridge = CvBridge()
        self.create_subscription(Ina219, "power_pcb_msgs/msg/Ina219",   
                                self.power_callback,
                                10)

        self.create_subscription(Image, "/zed/zed_node/rgb/image_rect_color",
                                 self.rgb_callback, 10)

        self.create_subscription(Image, "/seek/seek_node/image_thermal",
                                 self.thermal_callback, 10)

        self.create_subscription(PointCloud2, "ouster/points",
                                 self.pc_callback, 10)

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
        self.thermal_signal.emit(
            cv2.applyColorMap(frame, cv2.COLORMAP_INFERNO)
        )

    def pc_callback(self, msg):

        pts = np.array(
            list(point_cloud2.read_points(msg, ("x", "y", "z"), skip_nans=True)),
            dtype=np.float32
        )

        if len(pts) == 0:
            return

        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(pts)

        self.pointcloud_signal.emit(self.pointcloud_to_image(pc))

    def pointcloud_to_image(self, pc, width=500, height=500):

        pts = np.asarray(pc.points)
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]

        x_n = ((x - x.min()) / (x.ptp() + 1e-6) * (width - 1)).astype(int)
        y_n = ((y - y.min()) / (y.ptp() + 1e-6) * (height - 1)).astype(int)

        z_min, z_max = np.percentile(z, [5, 95])
        z_n = np.clip(
            (z - z_min) / (z_max - z_min + 1e-6) * 255,
            0, 255
        ).astype(np.uint8)

        img = np.zeros((height, width, 3), dtype=np.uint8)

        for xi, yi, zi in zip(x_n, y_n, z_n):
            img[height - 1 - yi, xi] = [zi, zi, zi]

        return cv2.applyColorMap(img, cv2.COLORMAP_TURBO)

    def send_velocity(self, linear, angular):

        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)


# =========================================================
# IMAGE PANEL
# =========================================================

class ImagePanel(QWidget):

    def __init__(self, title):
        super().__init__()

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        self.title = QLabel(title)
        self.title.setFixedHeight(28)

        self.title.setStyleSheet("""
            QLabel {
                background: #ffffff;
                border-bottom: 1px solid #e5e7eb;
                padding-left: 10px;
                font-size: 11px;
                color: #374151;
                letter-spacing: 2px;
            }
        """)

        self.image = QLabel()
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setStyleSheet("background:#f3f4f6;")

        layout.addWidget(self.title)
        layout.addWidget(self.image)

        self.setStyleSheet("""
            QWidget {
                background: white;
                border: 1px solid #e5e7eb;
                border-radius: 10px;
            }
        """)

    def update_image(self, frame):

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape

        img = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
        pix = QPixmap.fromImage(img)

        self.image.setPixmap(
            pix.scaled(
                self.image.width(),
                self.image.height(),
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation
            )
        )


# =========================================================
# MOTION CONTROL (YOUR TEMPLATE - FIXED)
# =========================================================

class MotionControlWidget(QWidget):

    velocity_signal = Signal(float, float, str)

    def __init__(self):
        super().__init__()
        self.setMaximumWidth(400)

        self._setup_ui()
        self._apply_styles()

    def _setup_ui(self):

        root = QVBoxLayout(self)
        root.setContentsMargins(20, 20, 20, 20)

        # Header
        header = QHBoxLayout()

        self.dot = QLabel("●")
        self.title = QLabel("MOTION CONTROL")

        self.dot.setObjectName("dot")
        self.title.setObjectName("title")

        header.addWidget(self.dot)
        header.addWidget(self.title)
        header.addStretch()

        root.addLayout(header)

        # Divider
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        root.addWidget(line)

        root.addSpacing(20)

        # D-PAD
        grid = QGridLayout()

        self.fwd = QPushButton("↑")
        self.back = QPushButton("↓")
        self.left = QPushButton("←")
        self.right = QPushButton("→")
        self.stop = QPushButton("STOP")

        self.stop.setObjectName("stop")

        grid.addWidget(self.fwd, 0, 1)
        grid.addWidget(self.left, 1, 0)
        grid.addWidget(self.stop, 1, 1)
        grid.addWidget(self.right, 1, 2)
        grid.addWidget(self.back, 2, 1)

        root.addLayout(grid)

        # SPEED
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(0, 100)
        self.speed.setValue(50)

        self.speed_label = QLabel("50%")

        self.speed.valueChanged.connect(
            lambda v: self.speed_label.setText(f"{v}%")
        )

        root.addWidget(QLabel("SPEED"))
        root.addWidget(self.speed)
        root.addWidget(self.speed_label)

        # Signals
        self.fwd.clicked.connect(lambda: self.emit_cmd(1, 0, "FORWARD"))
        self.back.clicked.connect(lambda: self.emit_cmd(-1, 0, "BACKWARD"))
        self.left.clicked.connect(lambda: self.emit_cmd(0, 1, "LEFT"))
        self.right.clicked.connect(lambda: self.emit_cmd(0, -1, "RIGHT"))
        self.stop.clicked.connect(lambda: self.emit_cmd(0, 0, "STOP"))

    def emit_cmd(self, lin, ang, label):

        scale = self.speed.value() / 100.0

        self.velocity_signal.emit(
            float(lin * scale),
            float(ang * scale),
            label
        )

    def _apply_styles(self):

        self.setStyleSheet("""
            QWidget {
                background: #ffffff;
                font-family: Arial;
            }

            QLabel#title {
                font-size: 12px;
                color: #374151;
                letter-spacing: 2px;
            }

            QLabel#dot {
                color: #16a34a;
            }

            QPushButton {
                width: 55px;
                height: 50px;
                border: 1px solid #d1d5db;
                border-radius: 8px;
                background: #f9fafb;
                font-size: 16px;
            }

            QPushButton:hover {
                background: #e5e7eb;
            }

            QPushButton#stop {
                background: #fee2e2;
                color: #b91c1c;
                font-weight: bold;
            }
        """)


# =========================================================
# CONTROL WRAPPER
# =========================================================

class RobotControlPanel(QWidget):

    def __init__(self, ros):

        super().__init__()
        self.ros = ros

        self.lin = 0.0
        self.ang = 0.0

        layout = QVBoxLayout(self)

        self.ctrl = MotionControlWidget()
        self.ctrl.velocity_signal.connect(self.update_cmd)

        layout.addWidget(self.ctrl)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setFixedHeight(50)   # already requested minimal log

        layout.addWidget(self.log)

        self.timer = QTimer()
        self.timer.timeout.connect(self.publish)
        self.timer.start(50)

    def update_cmd(self, l, a, label):

        self.lin = l
        self.ang = a

        # ✅ LOG UPDATE FIX
        self.log.append(f"{label} | lin={l:.2f} ang={a:.2f}")

    def publish(self):
        self.ros.send_velocity(self.lin, self.ang)


# =========================================================
# MAIN WINDOW (WITH TOP STATUS BAR RESTORED)
# =========================================================

class MainWindow(QWidget):

    def __init__(self):

        super().__init__()
        self.setWindowTitle("Snower Dashboard")
        self.resize(1300, 800)

        self.ros = RosInterface(qt_parent=self)
        threading.Thread(target=self.spin_ros, daemon=True).start()

        main = QVBoxLayout(self)

        # =========================
        # STATUS BAR (UNCHANGED)
        # =========================
        status = QFrame()
        status.setStyleSheet("""
            QFrame {
                background: #ffffff;
                border: 1px solid #e5e7eb;
                border-radius: 10px;
                padding: 6px;
            }
        """)

        grid = QGridLayout(status)

        self.battery_label = QLabel("Battery: --")
        self.power_label = QLabel("Power: --")
        self.current_label = QLabel("Current: --")
        self.health_label = QLabel("Health: OK")

        grid.addWidget(self.battery_label, 0, 0)
        grid.addWidget(self.power_label, 0, 1)
        grid.addWidget(self.current_label, 0, 2)
        grid.addWidget(self.health_label, 0, 3)

        # grid.addWidget(QLabel("Battery: 92%"), 0, 0)
        # grid.addWidget(QLabel("Power: 148W"), 0, 1)
        # grid.addWidget(QLabel("Current: 12A"), 0, 2)
        # grid.addWidget(QLabel("Health: OK"), 0, 3)

        main.addWidget(status)

        # =========================
        # CONTENT LAYOUT FIXED
        # =========================
        content = QHBoxLayout()
        content.setSpacing(12)

        # LEFT: Point cloud (KEEP BIG)
        self.pc = ImagePanel("POINT CLOUD")
        self.pc.setMinimumWidth(600)
        content.addWidget(self.pc, stretch=4)

        # RIGHT SIDE
        right = QVBoxLayout()
        right.setSpacing(10)

        # RGB + THERMAL (RESTORE ORIGINAL SIZE BALANCE)
        self.thermal = ImagePanel("THERMAL")
        self.rgb = ImagePanel("RGB")

        self.thermal.setMinimumHeight(260)
        self.rgb.setMinimumHeight(260)

        right.addWidget(self.thermal, stretch=3)
        right.addWidget(self.rgb, stretch=3)

        # CONTROL (FIX HEIGHT SO IT DOES NOT CRUSH IMAGES)
        self.ctrl = RobotControlPanel(self.ros)
        self.ctrl.setMaximumHeight(320)
        right.addWidget(self.ctrl, stretch=2)

        # MINIMIZED LOG (IMPORTANT FIX)
        self.ctrl.log.setFixedHeight(50)

        container = QWidget()
        container.setLayout(right)

        content.addWidget(container, stretch=2)

        main.addLayout(content)

        # =========================
        # ROS CONNECTIONS
        # =========================
        self.ros.rgb_signal.connect(self.rgb.update_image)
        self.ros.thermal_signal.connect(self.thermal.update_image)
        self.ros.pointcloud_signal.connect(self.pc.update_image)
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

    def closeEvent(self, e):
        rclpy.shutdown()
        e.accept()


# =========================================================
# ENTRY
# =========================================================

if __name__ == "__main__":
    rclpy.init()
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())