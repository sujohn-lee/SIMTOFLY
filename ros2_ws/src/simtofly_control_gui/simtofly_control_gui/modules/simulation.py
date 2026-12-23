
import shlex

import subprocess

from PyQt5.QtCore import QTimer

from PyQt5.QtWidgets import (
    QWidget, QLabel, QPushButton, QVBoxLayout,
    QHBoxLayout, QGroupBox, QMessageBox
)

from ..core.config import CAMERA_TOPIC


class SimulationModule(QWidget):
    """SITL/Gazebo lifecycle, gimbal bridge and camera streaming."""

    def __init__(self, manager, communication, parent=None):
        super().__init__(parent)
        
        self.camera_stream_enabled = False
        self.manager = manager
        self.communication = communication

        v = QVBoxLayout(self)

        self._row(
            v,
            "1. SITL + GAZEBO + MISSION",
            "START SIMULATION",
            "sitl",
            self.start_sitl,
            "Launches SITL, Gazebo and the selected PC2/QGC UDP destination."
        )

        self._row(
            v,
            "2. GIMBAL + CAMERA ROS-GAZEBO BRIDGE",
            "START GIMBAL BRIDGE",
            "gimbal_bridge",
            self.start_bridge,
            "Bridges gimbal commands and camera images."
        )

        self._row(
            v,
            "3. CAMERA STREAMING",
            "ENABLE STREAMING",
            "camera_stream",
            lambda: self.stream(True),
            "Enables Gazebo camera image streaming."
        )
        
        # Automatically monitor Gazebo and service status
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.refresh)
        self.status_timer.start(1000)

    def _row(self, layout, title, text, key, callback, description):
        box = QGroupBox(title)
        row = QHBoxLayout(box)

        label = QLabel(description)
        label.setWordWrap(True)
        row.addWidget(label, 1)

        button = QPushButton(text)
        button.setMinimumWidth(190)
        button.clicked.connect(callback)
        row.addWidget(button)

        if key == "camera_stream":
            off = QPushButton("DISABLE STREAMING")
            off.setMinimumWidth(190)
            off.clicked.connect(lambda: self.stream(False))
            row.addWidget(off)

        status = QLabel("STOPPED")
        status.setMinimumWidth(85)
        row.addWidget(status)

        setattr(self, f"{key}_status", status)
        layout.addWidget(box)


    def refresh(self):

        for key in ("sitl", "gimbal_bridge", "camera_stream"):

            label = getattr(self, f"{key}_status")

            if key == "sitl":
                running = self.is_gazebo_running()

            elif key == "camera_stream":
                running = self.camera_stream_enabled

            else:
                running = self.manager.running(key)

            label.setText("RUNNING" if running else "STOPPED")

            label.setStyleSheet(
                "color:#176b32;font-weight:bold;"
                if running else "color:#777;font-weight:bold;"
            )

    def start_sitl(self):
        output = self.communication.output()

        if not output:
            return

        try:
            self.manager.start(
                "sitl",
                "ros2 launch simtofly_mavros_sitl "
                #"sitl_mission.launch.py mission:=mission_simple",
                "sitl_mission.launch.py mission:=guided_base",
                True,
                {"SIMTOFLY_PC2_OUT": output}
            )
            

            self.manager.log(f"[sitl] QGC output: {output}")
            # Automatically start Gimbal + Camera bridges
            # self.start_bridge()
            

        except Exception as e:
            QMessageBox.critical(self, "SITL start failed", str(e))
            return

        self.refresh()
    

    

    def start_bridge(self):

        camera_topic = (
            "/world/iris_runway/model/iris_with_gimbal/model/gimbal/"
            "link/pitch_link/sensor/camera/image"
        )

        camera_info_topic = (
            "/world/iris_runway/model/iris_with_gimbal/model/gimbal/"
            "link/pitch_link/sensor/camera/camera_info"
        )

        # Joint-state topics
        outer_joint_topic = (
            "/world/iris_runway/model/iris_with_gimbal/joint_state"
        )

        gimbal_joint_topic = (
            "/world/iris_runway/model/iris_with_gimbal/model/gimbal/"
            "joint_state"
        )


        cmd = (
            "ros2 run ros_gz_bridge parameter_bridge "

            # Simulation clock: Gazebo -> ROS 2
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock "

            # Gimbal command bridges: ROS 2 -> Gazebo
            "/gimbal/cmd_roll@std_msgs/msg/Float64]gz.msgs.Double "
            "/gimbal/cmd_pitch@std_msgs/msg/Float64]gz.msgs.Double "
            "/gimbal/cmd_yaw@std_msgs/msg/Float64]gz.msgs.Double "

            # Camera image: Gazebo -> ROS 2
            f"{shlex.quote(camera_topic)}@sensor_msgs/msg/Image[gz.msgs.Image "

            # Camera calibration: Gazebo -> ROS 2
            f"{shlex.quote(camera_info_topic)}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo "

            # Outer model joint states: Gazebo -> ROS 2
            f"{shlex.quote(outer_joint_topic)}@sensor_msgs/msg/JointState[gz.msgs.Model "

            # Nested gimbal joint states: Gazebo -> ROS 2
            f"{shlex.quote(gimbal_joint_topic)}@sensor_msgs/msg/JointState[gz.msgs.Model "

            # Dynamic Gazebo ground truth: Gazebo -> ROS 2
            f"{shlex.quote('/world/iris_runway/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')} "

            # Remap ground-truth topic
            "--ros-args "
            "-r /world/iris_runway/dynamic_pose/info:=/gazebo_ground_truth/tf"
        )


        try:
            self.manager.log("[gimbal_bridge] Starting bridges...")
            self.manager.log(f"[gimbal_bridge] Command: {cmd}")

            started = self.manager.start("gimbal_bridge", cmd)

            if started:
                self.manager.log(
                    "[gimbal_bridge] Gimbal commands, camera, camera info, "
                    "and joint-state bridges started."
                )
            else:
                self.manager.log(
                    "[gimbal_bridge] Bridge process failed to start."
                )

        except Exception as e:
            QMessageBox.critical(
                self,
                "Bridge start failed",
                str(e)
            )

        self.refresh()





    def stream(self, enabled):
        cmd = (
            f"gz topic -t {shlex.quote(CAMERA_TOPIC)} "
            f"-m gz.msgs.Boolean -p 'data: {1 if enabled else 0}'"
        )

        try:
            result = self.manager.run_once(cmd, timeout=15)

            out = (result.stdout + result.stderr).strip()

            self.manager.log(
                f"[camera_stream] exit={result.returncode} {out}"
            )

            if result.returncode == 0:
                self.camera_stream_enabled = enabled
                self.refresh()

            else:
                QMessageBox.warning(
                    self,
                    "Camera stream",
                    out or "Command failed; see System Monitor."
                )   

        except Exception as e:
            QMessageBox.critical(self, "Camera stream", str(e))

    def is_gazebo_running(self):
        result = subprocess.run(
            ["pgrep", "-f", "[g]z sim"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

        return result.returncode == 0