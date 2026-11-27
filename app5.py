import sys
sys.path.insert(0, "/home/iotlabra/.local/lib/python3.10/site-packages")

from stl import mesh as stl_mesh
from tf2_msgs.msg import TFMessage

import sys
import cv2
import threading
import subprocess
import re

import paramiko

import numpy as np
from sensor_msgs_py import point_cloud2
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
    QApplication, QLabel, QFrame, QWidget, QVBoxLayout, QHBoxLayout, QMessageBox,
    QPushButton, QSlider, QTextEdit, QGridLayout, QGroupBox, QSizePolicy)

from PySide6.QtGui import QImage, QPixmap
from PySide6.QtCore import Qt, QSize, QTimer, Signal, QObject, QCoreApplication, QEvent, QRect

from fps import FpsCounter


#-----------------------------
# GLOBAL STYLE
#-----------------------------

# Seconds without any message from the robot before the link counts as lost.
# Keep it above the slowest message interval you measured.
LINK_TIMEOUT = 2.0

GLOBAL_STYLE = """
/* ── Palette ──────────────────────────────────────────────── */
/* bg-deep  : #0d0f12   bg-panel : #151820   bg-card  : #1c2030 */
/* accent   : #f5a623   accent2  : #e05c1a   text     : #d4dbe8 */
/* dim-text : #5a6480   border   : #2a3050   success  : #3ecf8e */

QWidget {
    background-color: #0d0f12;
    color: #d4dbe8;
    font-family: "JetBrains Mono", "Fira Code", "Consolas", monospace;
    font-size: 12px;
}

/* ── Frames / Panels ──────────────────────────────────────── */
QFrame {
    background-color: #151820;
    border: 1px solid #2a3050;
    border-radius: 6px;
}

/* ── Group Boxes ──────────────────────────────────────────── */
QGroupBox {
    background-color: #151820;
    border: 1px solid #2a3050;
    border-radius: 6px;
    margin-top: 18px;
    padding: 12px 8px 8px 8px;
    font-size: 11px;
    font-weight: bold;
    color: #f5a623;
    letter-spacing: 2px;
    text-transform: uppercase;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 0 6px;
    left: 12px;
    color: #f5a623;
}

/* ── Labels ───────────────────────────────────────────────── */
QLabel {
    background: transparent;
    color: #5a6480;
    font-size: 11px;
    letter-spacing: 1px;
}

/* ── Control Buttons (directional) ───────────────────────── */
QPushButton {
    background-color: #1c2030;
    color: #d4dbe8;
    border: 1px solid #2a3050;
    border-radius: 4px;
    padding: 8px 16px;
    font-family: "JetBrains Mono", monospace;
    font-size: 18px;
    letter-spacing: 1px;
    min-height: 36px;
}
QPushButton:hover {
    background-color: #232840;
    border: 1px solid #f5a623;
    color: #f5a623;
}
QPushButton:pressed {
    background-color: #f5a623;
    color: #0d0f12;
    border: 1px solid #f5a623;
}

/* ── STOP Button ──────────────────────────────────────────── */
QPushButton#stop_btn {
    background-color: #2a1010;
    border: 2px solid #e05c1a;
    color: #e05c1a;
    font-weight: bold;
    letter-spacing: 3px;
    font-size: 13px;
}
QPushButton#stop_btn:hover {
    background-color: #e05c1a;
    color: #0d0f12;
}
QPushButton#stop_btn:pressed {
    background-color: #ff2200;
    border-color: #ff2200;
    color: #0d0f12;
}

/* ── Slider ───────────────────────────────────────────────── */
QSlider::groove:horizontal {
    height: 4px;
    background: #2a3050;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    width: 14px;
    height: 14px;
    margin: -5px 0;
    border-radius: 7px;
    background: #f5a623;
    border: none;
}
QSlider::sub-page:horizontal {
    background: #f5a623;
    border-radius: 2px;
}

/* ── Text Edit (Log) ──────────────────────────────────────── */
QTextEdit {
    background-color: #0d0f12;
    border: 1px solid #2a3050;
    border-radius: 4px;
    color: #3ecf8e;
    font-family: "JetBrains Mono", monospace;
    font-size: 10px;
    padding: 6px;
}

/* ── Scrollbar ────────────────────────────────────────────── */
QScrollBar:vertical {
    background: #0d0f12;
    width: 8px;
    border-radius: 4px;
}
QScrollBar::handle:vertical {
    background: #2a3050;
    border-radius: 4px;
    min-height: 20px;
}
QScrollBar::handle:vertical:hover {
    background: #f5a623;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""


#-----------------------------
# WIFI Connectivity Checker
#-----------------------------
class WifiConnector:
    """Ensures Wi-Fi is enabled and connected to the target SSID using nmcli."""

    TARGET_SSID = "Snower-5GHz"
    TARGET_PASSWORD = None  # set if the network requires a password
    CHECK_INTERVAL = 10.0   # seconds between connection checks

    def __init__(self):
        self._running = False
        self._thread = None

    # ── Public API ──────────────────────────────────────────
    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)

    # ── Core logic ──────────────────────────────────────────
    def _monitor_loop(self):
        while self._running:
            try:
                self.turn_on_wifi()
                self._ensure_connected()
            except Exception as e:
                print(f"[WIFI] Error: {e}")
            time.sleep(self.CHECK_INTERVAL)

    def status(self):
        # Read only the Wi-Fi device. "nmcli device show" lists every device
        # (docker0, ethernet, ...) and the first match may not be the Wi-Fi adapter.
        cmd = ['nmcli', '-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'device', 'status']
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        if result.returncode != 0:
            return None, None

        wifi_device = None
        current_network = None
        for line in result.stdout.splitlines():
            parts = line.split(':')
            if len(parts) >= 4 and parts[1] == 'wifi' and parts[2] == 'connected':
                wifi_device = parts[0]
                current_network = ':'.join(parts[3:]).strip()
                break

        ip_address = None
        if wifi_device:
            r = subprocess.run(['nmcli', '-g', 'IP4.ADDRESS', 'device', 'show', wifi_device],
                               capture_output=True, text=True, timeout=10)
            if r.returncode == 0 and r.stdout.strip():
                ip_address = r.stdout.strip().splitlines()[0].split('/')[0]
        return current_network, ip_address

    def turn_on_wifi(self):
        cmd_check_wifi = ['nmcli', 'radio', 'wifi']
        result = subprocess.run(cmd_check_wifi, capture_output=True, text=True, timeout=10)

        if result.returncode == 0:
            if 'enabled' not in result.stdout.lower():
                cmd_turn_on_wifi = ['nmcli', 'radio', 'wifi', 'on']
                subprocess.run(cmd_turn_on_wifi, timeout=15)
                time.sleep(20)
                print("WiFi turned on successfully.")
            else:
                pass  # already on (no console message every check)
        else:
            print("Failed to check WiFi status.")

    def wifi_scan(self):
        cmd = ['nmcli', 'device', 'wifi', 'list']
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if result.returncode == 0:
            output = result.stdout
            networks = re.findall(r'\s+(.*?)\s+\d+\s+(.*?)\s+(.*?)\s+[\n\r]', output)
            available_networks = [{'SSID': net[0], 'BSSID': net[1], 'MODE': net[2]} for net in networks]
            return available_networks
        else:
            print(f"Failed to scan WiFi networks: {result.stderr}")
            return []

    def connect_wifi(self, ssid, password=None):
        self.wifi_scan()
        time.sleep(2)

        cmd = ['nmcli', 'device', 'wifi', 'connect', ssid]
        if password:
            cmd += ['password', password]

        result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if result.returncode == 0:
            print(f"Connected to {ssid}")
            return True
        else:
            print(f"Failed to connect to {ssid}") #: {result.stderr}")
            return False

    # ── Ensure connection to target SSID ─────────────────────
    def _ensure_connected(self):
        current_network, ip_address = self.status()
        if current_network == self.TARGET_SSID:
            return

        print(f"[WIFI] Not connected to {self.TARGET_SSID} (current: {current_network}) — connecting")
        self.connect_wifi(self.TARGET_SSID, self.TARGET_PASSWORD)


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

        self._pc_processing = False
        self.power_data = {}
        self.battery_soc = None
        self.battery_capacity_ah = 20.0
        self.last_time = None
        self.last_rx = 0.0          # time of the last message from the robot

        self.bridge = CvBridge()
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscribers
        self.create_subscription(PowerDatas, "/power_pcb/state", self.power_callback, qos_profile)
        self.create_subscription(Image, "/zed/zed_node/rgb/image_rect_color", self.rgb_callback, 10)
        self.create_subscription(Image, "/seek/seek_node/image_thermal", self.thermal_callback, 10)
        self.create_subscription(PointCloud2, "ouster/points", self.pc_callback, qos_profile)
        self.create_subscription(TFMessage, "/tf", self.tf_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def voltage_to_soc(self, voltage):
        table = [
            (43.8, 100), (42.5, 98), (42.0, 95), (41.2, 85), (40.4, 75),
            (39.8, 60),  (39.4, 50), (39.0, 40), (38.6, 30), (38.2, 20),
            (37.6, 10),  (36.0, 0),
        ]
        if voltage >= table[0][0]:
            return 100.0
        if voltage <= table[-1][0]:
            return 0.0
        for i in range(len(table) - 1):
            v1, soc1 = table[i]
            v2, soc2 = table[i + 1]
            if v1 >= voltage >= v2:
                ratio = (voltage - v2) / (v1 - v2)
                return soc2 + ratio * (soc1 - soc2)
        return 0.0

    # =========================================================
    # Callbacks
    # =========================================================
    def power_callback(self, msg):
        self.last_rx = time.monotonic()
        self.power_data = {}
        battery_voltage = None

        now = time.time()
        if self.last_time is None:
            self.last_time = now
            return
        dt = now - self.last_time
        self.last_time = now

        if dt <= 0.0 or dt > 5.0:
            return

        for i, sensor in enumerate(msg.ina_sensors):
            label = sensor.label.strip() if sensor.label else f"unknown_{i}"
            self.power_data[label] = {
                "bus_v":      float(sensor.bus_v),
                "current_ma": float(sensor.current_ma),
                "power_mw":   float(sensor.power_mw),
                "load_v":     float(sensor.load_v),
            }
            if label == "unknown_0":
                battery_voltage = float(sensor.bus_v)

        if battery_voltage is None:
            print("WARNING: Battery voltage not detected")
            return

        if self.battery_soc is None:
            self.battery_soc = self.voltage_to_soc(battery_voltage)

        total_power_w = sum(v["power_mw"] for v in self.power_data.values()) / 1000.0
        current_a     = float(msg.tot_current_a)
        delta_ah      = current_a * dt / 3600.0
        delta_soc     = (delta_ah / self.battery_capacity_ah) * 100.0

        self.battery_soc += delta_soc
        self.battery_soc  = max(0.0, min(100.0, self.battery_soc))

        if abs(current_a) < 1.0:
            voltage_soc      = self.voltage_to_soc(battery_voltage)
            self.battery_soc = 0.98 * self.battery_soc + 0.02 * voltage_soc

        if battery_voltage > 43.5 and abs(current_a) < 0.5:
            self.battery_soc = 100.0

        if battery_voltage < 36.0:
            self.battery_soc = 75.0

        battery_energy_wh   = 38.4 * 20.0
        remaining_energy_wh = (self.battery_soc / 100.0) * battery_energy_wh
        runtime_hours       = (remaining_energy_wh / total_power_w) if total_power_w > 5.0 else None

        payload = {
            "devices": self.power_data,
            "battery": {
                "voltage":              round(battery_voltage, 2),
                "current_a":            abs(round(current_a, 2)),
                "soc_percent":          round(self.battery_soc, 1),
                "remaining_energy_wh":  round(remaining_energy_wh, 1),
            },
            "system": {
                "total_power_w":  round(total_power_w, 2),
                "runtime_hours":  round(runtime_hours, 2) if runtime_hours is not None else None,
            },
        }
        self.power_signal.emit(payload)

    def rgb_callback(self, msg):
        self.last_rx = time.monotonic()
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.rgb_signal.emit(frame)

    def thermal_callback(self, msg):
        self.last_rx = time.monotonic()
        frame   = self.bridge.imgmsg_to_cv2(msg, "mono8")
        thermal = cv2.applyColorMap(frame, cv2.COLORMAP_INFERNO)
        self.thermal_signal.emit(thermal)

    def pc_callback(self, msg):
        self.last_rx = time.monotonic()
        if self._pc_processing:
            return
        self._pc_processing = True
        try:
            structured = point_cloud2.read_points(
                msg, field_names=("x", "y", "z"), skip_nans=True
            )
            points = np.column_stack([
                structured["x"],
                structured["y"],
                structured["z"],
            ]).astype(np.float32)

            if len(points) == 0:
                return

            valid  = np.isfinite(points).all(axis=1)
            points = points[valid]

            nonzero = np.linalg.norm(points, axis=1) > 0.1
            points  = points[nonzero]

            if len(points) == 0:
                return

            self.pointcloud_signal.emit(points)
        finally:
            self._pc_processing = False

    def send_velocity(self, linear, angular):
        msg             = Twist()
        msg.linear.x    = linear
        msg.angular.z   = angular
        self.cmd_pub.publish(msg)

    def tf_callback(self, msg):
        self.last_rx = time.monotonic()
        for transform in msg.transforms:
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
        self.fps = FpsCounter(title)
        self.setText(f"[ {title.upper()} ]")
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("""
            QLabel {
                border: 1px solid #2a3050;
                background-color: #0d0f12;
                color: #5a6480;
                font-family: 'JetBrains Mono', monospace;
                font-size: 11px;
                letter-spacing: 2px;
                border-radius: 4px;
            }
        """)
        

    def update_image(self, frame):
        rgb            = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch       = rgb.shape
        bytes_per_line  = ch * w
        qt_image       = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
        pixmap         = QPixmap.fromImage(qt_image)
        self.setPixmap(pixmap.scaled(
            self.width(), self.height(), Qt.KeepAspectRatio
        ))
        self.fps.tick()
        


# -----------------------------
# POINT CLOUD PANEL (VisPy)
# -----------------------------
class PointCloudPanel(QWidget):
    def __init__(self, stl_path=None, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self.canvas = scene.SceneCanvas(
            keys="interactive",
            bgcolor="#1a1a1a",
            show=False,
        )
        layout.addWidget(self.canvas.native)

        self.view = self.canvas.central_widget.add_view()
        self.view.camera = scene.TurntableCamera(
            fov=60,
            distance=20,
            elevation=45,
            azimuth=0,
        )

        if stl_path:
            self._load_stl(stl_path)

        self._scatter = scene.visuals.Markers(parent=self.view.scene)
        self._scatter.set_data(
            np.zeros((1, 3), dtype=np.float32),
            face_color=(1, 1, 1, 0),
            size=1,
        )

        scene.visuals.XYZAxis(parent=self.view.scene)
        self._first_frame = True
        self._last_pinch_dist = 0.0
        self.fps = FpsCounter("Point Cloud")

        # Install on the QWindow — this is where 2-point TouchUpdate lives
        self._window_filter_installed = False
        self.canvas.native.setAttribute(Qt.WidgetAttribute.WA_AcceptTouchEvents, True)

              

    def _load_stl(self, stl_path: str):
        try:
            robot    = stl_mesh.Mesh.from_file(stl_path)
            vertices = np.ascontiguousarray(
                robot.vectors.reshape(-1, 3), dtype=np.float32
            )

            # ── Center X, Y, and Z all around the origin.
            # update_transform is solely responsible for grounding the mesh;
            # vertices must be centered so rotation math is correct.
            vertices[:, 0] -= (vertices[:, 0].max() + vertices[:, 0].min()) / 2.0
            vertices[:, 1] -= (vertices[:, 1].max() + vertices[:, 1].min()) / 2.0
            vertices[:, 2] -= (vertices[:, 2].max() + vertices[:, 2].min()) / 2.0

            self._mesh_vertices_original = vertices.copy()

            faces = np.arange(len(vertices), dtype=np.uint32).reshape(-1, 3)

            self._robot_mesh = scene.visuals.Mesh(
                vertices=vertices,
                faces=faces,
                color=(0.75, 0.75, 0.75, 1.0),
                shading="flat",
                parent=self.view.scene,
            )

            # Initial transform: identity rotation, mesh bottom at scene Z=0.
            # This is a sane default before the first TF message arrives.
            half_height      = (self._mesh_vertices_original[:, 2].max() -
                                 self._mesh_vertices_original[:, 2].min()) / 2.0
            init_mat         = np.eye(4, dtype=np.float32)
            init_mat[2, 3]   = half_height
            self._robot_mesh.transform = scene.transforms.MatrixTransform(init_mat)

            print(f"[STL] Loaded: {len(faces)} triangles")
        except Exception as e:
            print(f"[STL] Failed to load {stl_path}: {e}")
            self._robot_mesh = None

    def update_image(self, points: np.ndarray):
        if len(points) == 0:
            return

        z              = points[:, 2]
        z_min, z_max   = np.percentile(z, [5, 95])
        t              = np.clip((z - z_min) / (z_max - z_min + 1e-6), 0, 1)
        colors         = self._turbo_colormap(t)

        self._scatter.set_data(
            points,
            face_color=colors,
            size=2,
            edge_width=0,
        )

        if self._first_frame:
            lower  = np.percentile(points, 1,  axis=0)
            upper  = np.percentile(points, 99, axis=0)
            center = (lower + upper) / 2.0
            span   = float(np.max(upper - lower))

            self.view.camera.center   = tuple(center)
            self.view.camera.distance = max(span * 1.35, 2.0)
            self._first_frame         = False

        self.canvas.update()
        self.fps.tick()
    

    @staticmethod
    def _turbo_colormap(t: np.ndarray) -> np.ndarray:
        r = np.clip(0.1357 + t * (4.5974 - t * 6.8573), 0, 1)
        g = np.clip(0.0914 + t * (2.4566 + t * (-0.8626 - t * 1.8510)), 0, 1)
        b = np.clip(0.1067 + t * (3.1137 + t * (-7.2695 + t * 4.6155)), 0, 1)
        a = np.ones_like(r)
        return np.stack([r, g, b, a], axis=1).astype(np.float32)

    def update_transform(self, payload):
        if not hasattr(self, '_robot_mesh') or self._robot_mesh is None:
            return

        translation, quaternion = payload

        # Use all three TF axes.
        # odom → base_footprint is expressed in the same coordinate frame
        # as the Ouster point cloud, so Z here IS the ground height.
        x = float(translation[0])
        y = float(translation[1])
        z = float(translation[2])  # ground level in point cloud frame

        qx, qy, qz, qw = quaternion
        rot = np.array([
            [1-2*(qy*qy+qz*qz),   2*(qx*qy-qw*qz),   2*(qx*qz+qw*qy),  0.0],
            [  2*(qx*qy+qw*qz), 1-2*(qx*qx+qz*qz),   2*(qy*qz-qw*qx),  0.0],
            [  2*(qx*qz-qw*qy),   2*(qy*qz+qw*qx), 1-2*(qx*qx+qy*qy),  0.0],
            [                0,                  0,                  0,  1.0],
        ], dtype=np.float32)

        # Rotate the centered mesh vertices and find the lowest point.
        verts_h          = np.ones((len(self._mesh_vertices_original), 4), dtype=np.float32)
        verts_h[:, :3]   = self._mesh_vertices_original
        rotated          = (rot @ verts_h.T).T
        mesh_bottom      = rotated[:, 2].min()  # negative value (mesh is centered)

        # Place the mesh so its bottom edge lands exactly on the TF ground plane.
        mat        = rot.copy()
        mat[0, 3]  = x
        mat[1, 3]  = y
        mat[2, 3]  = z - mesh_bottom  # TF Z + half-height of mesh

        self._robot_mesh.transform = scene.transforms.MatrixTransform(mat)
        self.canvas.update()

    def showEvent(self, event):
        super().showEvent(event)
        if not self._window_filter_installed:
            win = self.canvas.native.window().windowHandle()
            if win is not None:
                win.installEventFilter(self)
                self._window_filter_installed = True

    def eventFilter(self, obj, event):
        t = event.type()

        if t in (QEvent.Type.TouchBegin, QEvent.Type.TouchUpdate, QEvent.Type.TouchEnd):
            pts = event.points()
            if not pts:
                return False

            # Only act if touch is inside the VisPy canvas
            canvas_rect   = self.canvas.native.rect()
            canvas_global = QRect(
                self.canvas.native.mapToGlobal(canvas_rect.topLeft()),
                self.canvas.native.mapToGlobal(canvas_rect.bottomRight()),
            )
            first_global = pts[0].globalPosition().toPoint()

            if not canvas_global.contains(first_global):
                return False  # outside canvas → Qt handles normally (buttons, sliders work)

            # ── 2-finger pinch → zoom ────────────────────────────────
            if len(pts) == 2 and t == QEvent.Type.TouchUpdate:
                p0   = pts[0].position()
                p1   = pts[1].position()
                dist = ((p0.x()-p1.x())**2 + (p0.y()-p1.y())**2) ** 0.5

                if self._last_pinch_dist > 0:
                    scale = dist / self._last_pinch_dist
                    self.view.camera.distance /= scale
                    self.canvas.update()

                self._last_pinch_dist = dist
                return True  # consume — canvas handles this itself

            # ── 1-finger → rotate/pan via synthetic mouse event ─────
            else:
                self._last_pinch_dist = 0.0

                if len(pts) == 1:
                    pos = self.canvas.native.mapFromGlobal(first_global)

                    from PySide6.QtGui import QMouseEvent
                    from PySide6.QtCore import QPointF

                    if t == QEvent.Type.TouchBegin:
                        mouse_type = QEvent.Type.MouseButtonPress
                    elif t == QEvent.Type.TouchUpdate:
                        mouse_type = QEvent.Type.MouseMove
                    elif t == QEvent.Type.TouchEnd:
                        mouse_type = QEvent.Type.MouseButtonRelease
                    else:
                        return False

                    mouse_evt = QMouseEvent(
                        mouse_type,
                        QPointF(pos),
                        QPointF(first_global),
                        Qt.MouseButton.LeftButton,
                        Qt.MouseButton.LeftButton if t != QEvent.Type.TouchEnd
                            else Qt.MouseButton.NoButton,
                        Qt.KeyboardModifier.NoModifier,
                    )
                    QApplication.sendEvent(self.canvas.native, mouse_evt)
                    return True  # consume — we forwarded it manually

        return False

    @staticmethod
    def _quaternion_to_matrix(q: np.ndarray, t: np.ndarray) -> np.ndarray:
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
    def __init__(self, ros_interface):
        super().__init__("Robot Controls")
        self.ros = ros_interface
        self.setMaximumWidth(16777215)
        self.setMinimumWidth(260)
        self.setMinimumHeight(200)

        layout = QVBoxLayout()
        layout.setContentsMargins(6, 18, 6, 6)
        layout.setSpacing(4)

        # ── Button grid ─────────────────────────────────────────────
        grid_container = QWidget()
        grid_container.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        grid_layout = QVBoxLayout(grid_container)
        grid_layout.setContentsMargins(0, 0, 0, 0)

        grid = QGridLayout()
        grid.setSpacing(4)

        for col in range(3):
            grid.setColumnStretch(col, 1)
        for row in range(3):
            grid.setRowStretch(row, 1)

        self.forward_btn  = QPushButton("▲")
        self.backward_btn = QPushButton("▼")
        self.left_btn     = QPushButton("◀")
        self.right_btn    = QPushButton("▶")
        self.stop_btn     = QPushButton("STOP")
        self.stop_btn.setObjectName("stop_btn")

        for btn in [self.forward_btn, self.backward_btn,
                    self.left_btn, self.right_btn, self.stop_btn]:
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        grid.addWidget(self.forward_btn,  0, 1)
        grid.addWidget(self.left_btn,     1, 0)
        grid.addWidget(self.stop_btn,     1, 1)
        grid.addWidget(self.right_btn,    1, 2)
        grid.addWidget(self.backward_btn, 2, 1)

        grid_layout.addLayout(grid)
        layout.addWidget(grid_container, stretch=3)

        # ── Speed slider ─────────────────────────────────────────────
        speed_label = QLabel("SPEED")
        speed_label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setMinimum(0)
        self.speed_slider.setMaximum(100)
        self.speed_slider.setValue(70)
        self.speed_slider.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        layout.addWidget(speed_label,       stretch=0)
        layout.addWidget(self.speed_slider, stretch=0)

        # ── Log ──────────────────────────────────────────────────────
        log_label = QLabel("ROBOT LOG")
        log_label.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.log.setMinimumHeight(32)

        layout.addWidget(log_label, stretch=0)
        layout.addWidget(self.log,  stretch=1)

        # ── Velocity state ───────────────────────────────────────────
        self.target_linear   = 0.0
        self.target_angular  = 0.0
        self.current_linear  = 0.0
        self.current_angular = 0.0
        self.max_linear_speed  = 0.8
        self.max_angular_speed = 2.0

        self.alpha_linear  = 0.18
        self.alpha_angular = 0.18
        self.deadzone      = 0.01

        self._lock    = threading.Lock()
        self._running = True

        # ── Button connections ───────────────────────────────────────
        self.forward_btn.pressed.connect(lambda: self.start_command("FORWARD"))
        self.forward_btn.released.connect(self.stop_motion)

        self.backward_btn.pressed.connect(lambda: self.start_command("BACKWARD"))
        self.backward_btn.released.connect(self.stop_motion)

        self.left_btn.pressed.connect(lambda: self.start_command("LEFT"))
        self.left_btn.released.connect(self.stop_motion)

        self.right_btn.pressed.connect(lambda: self.start_command("RIGHT"))
        self.right_btn.released.connect(self.stop_motion)

        self.stop_btn.clicked.connect(self.emergency_stop)

        self.setLayout(layout)

        self._control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._control_thread.start()

    def _control_loop(self):
        import time
        target_period = 0.050
        next_tick     = time.monotonic()

        while self._running:
            with self._lock:
                self.current_linear  += self.alpha_linear  * (self.target_linear  - self.current_linear)
                self.current_angular += self.alpha_angular * (self.target_angular - self.current_angular)

                if abs(self.target_linear)  < 1e-6 and abs(self.current_linear)  < self.deadzone:
                    self.current_linear = 0.0
                if abs(self.target_angular) < 1e-6 and abs(self.current_angular) < self.deadzone:
                    self.current_angular = 0.0

                lin = self.current_linear
                ang = self.current_angular

            self.ros.send_velocity(lin, ang)

            next_tick  += target_period
            sleep_time  = next_tick - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_tick = time.monotonic()

    def shutdown(self):
        self._running = False
        self._control_thread.join(timeout=1.0)

    def start_command(self, command):
        speed = self.speed_slider.value() / 100.0
        with self._lock:
            if command == "FORWARD":
                self.target_linear  =  self.max_linear_speed  * speed
                self.target_angular = 0.0
            elif command == "BACKWARD":
                self.target_linear  = -self.max_linear_speed  * speed
                self.target_angular = 0.0
            elif command == "LEFT":
                self.target_linear  = 0.0
                self.target_angular =  self.max_angular_speed * speed
            elif command == "RIGHT":
                self.target_linear  = 0.0
                self.target_angular = -self.max_angular_speed * speed
        self.log.append(f"TARGET -> {command} | speed={speed:.2f}")

    def stop_motion(self):
        with self._lock:
            self.target_linear  = 0.0
            self.target_angular = 0.0

    def emergency_stop(self):
        with self._lock:
            self.target_linear   = 0.0
            self.target_angular  = 0.0
            self.current_linear  = 0.0
            self.current_angular = 0.0
        self.ros.send_velocity(0.0, 0.0)

    def update_velocity(self):
        self.current_linear  += self.alpha_linear  * (self.target_linear  - self.current_linear)
        self.current_angular += self.alpha_angular * (self.target_angular - self.current_angular)

        if abs(self.target_linear)  < 1e-6 and abs(self.current_linear)  < self.deadzone:
            self.current_linear = 0.0
        if abs(self.target_angular) < 1e-6 and abs(self.current_angular) < self.deadzone:
            self.current_angular = 0.0

        self.ros.send_velocity(self.current_linear, self.current_angular)

# ── Add this class (before MainWindow) ──────────────────────
class RestartServiceButton(QPushButton):
    # ── Configure these ──────────────────────────────────
    SSH_HOST     = "snower.local"   # robot CPU IP or hostname
    SSH_USER     = "robotics"
    SSH_KEY_PATH = "/home/iotlabra/.ssh/id_rsa"   # set to None to use password
    SSH_PASSWORD = None                             # only used if SSH_KEY_PATH is None
    SSH_COMMAND  = "sudo systemctl restart snower-ros2-docker.service"
    SSH_TIMEOUT  = 10
    SSH_CMD_TIMEOUT = 60   # s allowed for the restart and health check
    # ─────────────────────────────────────────────────────

    _status_signal = Signal(str, str)   # (text, color)

    def __init__(self, parent=None):
        super().__init__("⟳  RESTART", parent)
        self.setObjectName("restart_btn")
        self.setFixedSize(130, 56)
        self.setStyleSheet("""
            QPushButton#restart_btn {
                background-color: #1c2030;
                border: 1px solid #f5a623;
                color: #f5a623;
                font-size: 12px;
                font-weight: bold;
                letter-spacing: 2px;
                border-radius: 4px;
            }
            QPushButton#restart_btn:hover {
                background-color: #f5a623;
                color: #0d0f12;
            }
            QPushButton#restart_btn:pressed {
                background-color: #e05c1a;
                border-color: #e05c1a;
                color: #0d0f12;
            }
            QPushButton#restart_btn:disabled {
                background-color: #151820;
                border: 1px solid #2a3050;
                color: #5a6480;
            }
        """)
        self._status_signal.connect(self._apply_status)
        self.clicked.connect(self._on_clicked)

    def _on_clicked(self):
        dlg = QMessageBox(self)
        dlg.setWindowTitle("Confirm Restart")
        dlg.setText("Restart <b>snower-ros2-docker.service</b> on the robot?")
        dlg.setInformativeText("This will interrupt all ROS2 nodes until the service comes back up.")
        dlg.setStandardButtons(QMessageBox.Yes | QMessageBox.Cancel)
        dlg.setDefaultButton(QMessageBox.Cancel)
        dlg.setStyleSheet(GLOBAL_STYLE)
        if dlg.exec() != QMessageBox.Yes:
            return

        self.setEnabled(False)
        self._status_signal.emit("CONNECTING…", "#5a6480")
        thread = threading.Thread(target=self._ssh_restart, daemon=True)
        thread.start()

    def _ssh_restart(self):
        print("THREAD STARTED: ROBOT-GRADE RESTART")

        client = None

        try:
            client = paramiko.SSHClient()
            client.set_missing_host_key_policy(paramiko.AutoAddPolicy())

            client.connect(
                hostname=self.SSH_HOST,
                username=self.SSH_USER,
                key_filename=self.SSH_KEY_PATH,
                timeout=self.SSH_TIMEOUT,
            )

            print("CONNECTED")
            client.get_transport().set_keepalive(5)

            # --- robot-grade command ---
            cmd = (
                "sudo -n systemctl restart snower-ros2-docker.service && "
                "sleep 2 && "
                "systemctl is-active snower-ros2-docker.service && "
                "systemctl show -p SubState snower-ros2-docker.service"
            )

            stdin, stdout, stderr = client.exec_command(cmd, timeout=self.SSH_CMD_TIMEOUT)

            # Wait for the command with a deadline (recv_exit_status alone can hang
            # for a long time if the Wi-Fi link drops during the restart)
            channel  = stdout.channel
            deadline = time.monotonic() + self.SSH_CMD_TIMEOUT
            while not channel.exit_status_ready():
                if time.monotonic() > deadline:
                    raise TimeoutError("restart command timed out")
                time.sleep(0.2)

            exit_code = stdout.channel.recv_exit_status()

            output = stdout.read().decode(errors="ignore").strip()
            error = stderr.read().decode(errors="ignore").strip()

            print("EXIT CODE:", exit_code)
            print("OUTPUT:\n", output)
            print("ERROR:\n", error)

            # --- parse health ---
            lines = output.splitlines()

            is_active = "active" in lines
            is_running = any("SubState=running" in l for l in lines)

            if exit_code == 0 and is_active and is_running:
                self._status_signal.emit("✓ ROBOT OK", "#3ecf8e")
                print("SERVICE HEALTHY")

            else:
                self._status_signal.emit("✗ SERVICE UNHEALTHY", "#ff2200")
                print("SERVICE FAILED OR NOT STABLE")

        except Exception as e:
            import traceback
            traceback.print_exc()
            self._status_signal.emit(f"✗ {str(e)[:40]}", "#ff2200")

        finally:
            if client:
                client.close()

            # Reset label back to normal after 4 s
            time.sleep(4)
            self._status_signal.emit("⟳  RESTART", "#f5a623")

        
        

    def _apply_status(self, text: str, color: str):
        self.setText(text)
        self.setEnabled(text == "⟳  RESTART")
        self.setStyleSheet(f"""
            QPushButton#restart_btn {{
                background-color: #1c2030;
                border: 1px solid {color};
                color: {color};
                font-size: 14px;
                font-weight: bold;
                letter-spacing: 2px;
                border-radius: 4px;
            }}
            QPushButton#restart_btn:hover {{
                background-color: {color};
                color: #0d0f12;
            }}
            QPushButton#restart_btn:disabled {{
                background-color: #151820;
                border: 1px solid {color};
                color: {color};
            }}
        """)

# -----------------------------
# MAIN WINDOW
# -----------------------------
class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SNOWER DASHBOARD")
        self.resize(1200, 800)

        self.ros        = RosInterface(qt_parent=self)
        self.ros_thread = threading.Thread(target=self.spin_ros, daemon=True)
        self.ros_thread.start()
        self.wifi = WifiConnector()
        self.wifi.start()

        main_layout = QVBoxLayout()

        # ── Link-loss banner (first widget, hidden while the link is OK) ──
        self.link_banner = QLabel("NO LINK TO ROBOT - STOP WITH THE REMOTE CONTROLLER")
        self.link_banner.setAlignment(Qt.AlignCenter)
        self.link_banner.setStyleSheet(
            "background: #ff2200; color: #0d0f12; font-size: 18px; "
            "font-weight: bold; letter-spacing: 2px; border: none;"
        )
        self.link_banner.hide()
        main_layout.addWidget(self.link_banner)

        # ── Top status bar ───────────────────────────────────────────
        status_frame = QFrame()
        status_frame.setFixedHeight(80)
        status_layout = QHBoxLayout(status_frame)
        status_layout.setContentsMargins(16, 8, 16, 8)
        status_layout.setSpacing(0)

        def make_divider():
            div = QFrame()
            div.setFrameShape(QFrame.VLine)
            div.setStyleSheet("background: #2a3050; border: none; max-width: 1px; margin: 8px 0;")
            return div

        def make_stat_widget(top_label, value_label_attr):
            container = QWidget()
            container.setStyleSheet("background: transparent;")
            vbox = QVBoxLayout(container)
            vbox.setContentsMargins(0, 0, 0, 0)
            vbox.setSpacing(2)
            vbox.setAlignment(Qt.AlignCenter)

            lbl = QLabel(top_label)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet(
                "color: #5a6480; font-size: 18px; font-weight: bold; "
                "letter-spacing: 2px; background: transparent;"
            )

            val = QLabel("--")
            val.setAlignment(Qt.AlignCenter)
            val.setStyleSheet(
                "color: #f5a623; font-size: 24px; font-weight: bold; "
                "font-family: 'JetBrains Mono', monospace; "
                "letter-spacing: 1px; background: transparent;"
            )

            vbox.addWidget(lbl)
            vbox.addWidget(val)
            setattr(self, value_label_attr, val)
            return container

        stats = [
            ("BATTERY",  "battery_percent_label"),
            ("POWER",    "power_consumption_label"),
            ("CURRENT",  "current_draw_label"),
            ("VOLTAGE",  "voltage_label"),
        ]

        for i, (label, attr) in enumerate(stats):
            status_layout.addWidget(make_stat_widget(label, attr), stretch=1)
            if i < len(stats) - 1:
                status_layout.addWidget(make_divider())
                # ── Restart button — far right of status bar ─────────────────
                #status_layout.addWidget(make_divider())
        self.restart_btn = RestartServiceButton()
        status_layout.addWidget(self.restart_btn)

        

        main_layout.addWidget(status_frame)

        # ── Main content ─────────────────────────────────────────────
        content_layout = QHBoxLayout()

        self.pointcloud_panel = PointCloudPanel(
            stl_path="/home/iotlabra/snowerApp/Snower_whole_3d.stl"
        )
        self.pointcloud_panel.setMinimumWidth(500)
        content_layout.addWidget(self.pointcloud_panel)

        right_layout = QVBoxLayout()
        right_widget  = QWidget()
        right_widget.setLayout(right_layout)
        right_widget.setMinimumWidth(300)
        right_widget.setMaximumWidth(500)
        right_widget.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        content_layout.addWidget(right_widget)

        self.thermal_panel  = ImagePanel("Thermal Camera View")
        self.rgb_panel      = ImagePanel("RGB Camera View")
        self.robot_controls = RobotControlPanel(self.ros)

        self.thermal_panel.setMinimumHeight(200)
        self.rgb_panel.setMinimumHeight(200)
        self.robot_controls.setMinimumHeight(400)

        right_layout.addWidget(self.thermal_panel,  stretch=2)
        right_layout.addWidget(self.rgb_panel,      stretch=2)
        right_layout.addWidget(self.robot_controls, stretch=3)

        main_layout.addLayout(content_layout)
        self.setLayout(main_layout)

        # ── Connect ROS signals ──────────────────────────────────────
        self.ros.rgb_signal.connect(self.rgb_panel.update_image)
        self.ros.thermal_signal.connect(self.thermal_panel.update_image)
        self.ros.pointcloud_signal.connect(self.pointcloud_panel.update_image)
        self.ros.power_signal.connect(self.update_power)

        # ── Link monitor ─────────────────────────────────────────────
        self._link_lost  = False
        self._link_timer = QTimer(self)
        self._link_timer.timeout.connect(self._check_link)
        self._link_timer.start(500)


    def update_power(self, payload):
        battery = payload["battery"]
        system  = payload["system"]

        self.battery_percent_label.setText(f"{battery['soc_percent']:.1f}%")
        self.power_consumption_label.setText(f"{system['total_power_w']:.1f} W")
        self.current_draw_label.setText(f"{battery['current_a']:.2f} A")

        voltage = battery["voltage"]

        if voltage >= 41.0:
            color = "#3ecf8e"   # green  — healthy
        elif voltage >= 39.0:
            color = "#f5a623"   # amber  — mid
        elif voltage >= 37.5:
            color = "#e05c1a"   # orange — low
        else:
            color = "#ff2200"   # red    — critical

        self.voltage_label.setText(f"{voltage:.1f}V")
        self.voltage_label.setStyleSheet(
            f"color: {color}; font-size: 22px; font-weight: bold; "
            f"background: transparent;"
        )

    def _check_link(self):
        """Warn and block drive input if no message arrived from the robot recently."""
        lost   = (time.monotonic() - self.ros.last_rx) > LINK_TIMEOUT
        c      = self.robot_controls
        arrows = (c.forward_btn, c.backward_btn, c.left_btn, c.right_btn)

        if lost and not self._link_lost:
            self._link_lost = True
            c.emergency_stop()          # zero targets, so a stop is sent first when the link returns
            for b in arrows:
                b.setEnabled(False)     # the STOP button stays enabled
            for lbl in (self.battery_percent_label, self.power_consumption_label,
                        self.current_draw_label, self.voltage_label):
                lbl.setText("--")
            self.link_banner.show()
        elif not lost and self._link_lost:
            self._link_lost = False
            for b in arrows:
                b.setEnabled(True)
            self.link_banner.hide()

    def spin_ros(self):
        self._ros_running = True
        while rclpy.ok() and self._ros_running:
            rclpy.spin_once(self.ros, timeout_sec=0.05)

    def closeEvent(self, event):
        self._link_timer.stop()
        self.robot_controls.emergency_stop()   # send a stop before closing
        time.sleep(0.1)
        self.robot_controls.shutdown()
        self.wifi.stop()

        # Stop spin loop first, then wait for thread
        self._ros_running = False
        self.ros_thread.join(timeout=2.0)

        # Now safe to shut down ROS
        self.ros.destroy_node()
        rclpy.shutdown()
        event.accept()


# -----------------------------
# MAIN ENTRY
# -----------------------------
if __name__ == "__main__":
    #QCoreApplication.setAttribute(Qt.ApplicationAttribute.AA_SynthesizeMouseForUnhandledTouchEvents, False)
    
    app = QApplication(sys.argv)
    app.setStyleSheet(GLOBAL_STYLE)

    # ── Global touch debug filter ────────────────────────────
    class AppTouchDebugFilter(QObject):
        def eventFilter(self, obj, event):
            t = event.type()
            if t in (QEvent.Type.TouchBegin, QEvent.Type.TouchUpdate,
                     QEvent.Type.TouchEnd, QEvent.Type.TouchCancel):
                '''print(f"[APP FILTER] touch {t} on {obj.__class__.__name__} | "
                      f"points: {len(event.points())}")'''
            return False  # don't consume, just observe

    _dbg = AppTouchDebugFilter()
    app.installEventFilter(_dbg)
    # ────────────────────────────────────────────────────────

    rclpy.init()
    window = MainWindow()
    window.show()
    sys.exit(app.exec())