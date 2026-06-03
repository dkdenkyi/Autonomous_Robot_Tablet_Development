# app.spec
import sys
import os
os.environ["QT_API"] = "pyside6"
from PyInstaller.utils.hooks import collect_data_files, collect_submodules

# ── Correct ROS2 paths (confirmed on your system) ──
ROS_INSTALL  = "/opt/ros/humble"
ROS_PY_PKGS  = "/opt/ros/humble/local/lib/python3.10/dist-packages"
WS_INSTALL   = "/home/iotlabra/snowerApp/AI.R-Autonomous_Robot/Software/ros2_ws/install"

# ── Collect all .so files from a directory recursively ──
def collect_so_files(base_path):
    binaries = []
    if not os.path.exists(base_path):
        print(f"WARNING: Path does not exist: {base_path}")
        return binaries
    for root, dirs, files in os.walk(base_path):
        for f in files:
            if f.endswith(".so"):
                full = os.path.join(root, f)
                rel  = os.path.relpath(root, base_path)
                dest = rel if rel != "." else "."
                binaries.append((full, dest))
    return binaries

# ── Collect .so files from all required packages ──

ros_binaries = (
    collect_so_files(ROS_PY_PKGS) +    # catches ALL packages including builtin_interfaces
    collect_so_files(WS_INSTALL)        # catches power_pcb_msgs
)


# ── Also collect typesupport .so from ROS lib (non-Python) ──
ros_lib_binaries = collect_so_files(os.path.join(ROS_INSTALL, "lib"))

# ── Hidden imports ──
hidden_imports = [
    "PySide6.QtTest",
    "PySide6.QtCore",
    "PySide6.QtGui",
    "PySide6.QtWidgets",
    "PySide6.QtOpenGL",
    
    "builtin_interfaces",
    "builtin_interfaces.msg",
    *collect_submodules("builtin_interfaces"),
    
    "rosidl_parser",
    "rosidl_parser.parser",
    *collect_submodules("rosidl_parser"),

    # vispy
    "vispy",
    "vispy.app",
    "vispy.app.backends._pyside6",
    *collect_submodules("vispy"),
   
    # rclpy core
    "rclpy",
    "rclpy.node",
    "rclpy.executors",
    "rclpy.callback_groups",
    "rclpy.impl.implementation_singleton",
    "rclpy._rclpy_pybind11",
    "rpyutils",

    # rosidl type support
    "rosidl_runtime_py",
    "rosidl_generator_py",
    "rosidl_typesupport_c",
    "rosidl_typesupport_introspection_c",
    "rosidl_parser",
    "rosidl_adapter",

    # standard message packages
    "rcl_interfaces",
    "rcl_interfaces.msg",
    "rcl_interfaces.srv",
    "geometry_msgs",
    "geometry_msgs.msg",
    "sensor_msgs",
    "sensor_msgs.msg",
    "std_msgs",
    "std_msgs.msg",
    "tf2_msgs",
    "tf2_msgs.msg",
    "tf2_py",

    # custom workspace package
    "power_pcb_msgs",
    "power_pcb_msgs.msg",
    "power_pcb_msgs.srv",

    # auto-collect all submodules
    *collect_submodules("rclpy"),
    *collect_submodules("rcl_interfaces"),
    *collect_submodules("geometry_msgs"),
    *collect_submodules("sensor_msgs"),
    *collect_submodules("std_msgs"),
    *collect_submodules("tf2_msgs"),
    *collect_submodules("power_pcb_msgs"),
    *collect_submodules("rosidl_generator_py"),
    *collect_submodules("rosidl_runtime_py"),
]

# ── Data files ──
datas = []
for pkg in [
    "rclpy",
    "builtin_interfaces",
    "rcl_interfaces",
    "geometry_msgs",
    "sensor_msgs",
    "std_msgs",
    "tf2_msgs",
    "power_pcb_msgs",
    "rosidl_generator_py",
    "rosidl_runtime_py",
    "rosidl_parser",
    "rosidl_cmake",
    "lark",
    "vispy",
]:
    try:
        datas += collect_data_files(pkg)
    except Exception as e:
        print(f"WARNING: Could not collect data files for {pkg}: {e}")

# Add manual entries
datas += [
    ("/opt/ros/humble/share/launch/frontend/grammar.lark", "share/launch/frontend"),
]

a = Analysis(
    ["app.py"],
    pathex=[
        "/home/iotlabra/snowerApp",
        ROS_PY_PKGS,
    ],
    binaries=ros_binaries + ros_lib_binaries,
    datas=datas,
    hiddenimports=hidden_imports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["PyQt5", "PySide2"],
    noarchive=False,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="app",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
    disable_windowed_traceback=False,
)
