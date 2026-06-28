import os
import subprocess
import rospy
from qt_gui.plugin import Plugin
from python_qt_binding.QtCore import QObject, Signal
from python_qt_binding.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QVBoxLayout,
    QWidget,
)
from sensor_msgs.msg import JointState

from .effort_bar import EffortBar


class _SignalBridge(QObject):
    data_received = Signal(object)


class JointMonitorPlugin(Plugin):
    TOPIC_NAME = "joint_states_raw"
    TARGET_JOINTS = [
        "arm_1_waist_joint",
        "arm_2_shoulder_joint",
        "arm_3_elbow_joint",
        "arm_4_wrist_joint",
        "arm_5_yawpitch_joint",
        "arm_6_roll_joint",
        "arm_7_gripper_joint_1_joint",
        "arm_7_gripper_joint_2_joint",
    ]

    EFFORT_THRESHOLD = 1.8

    def __init__(self, context):
        super(JointMonitorPlugin, self).__init__(context)
        self.setObjectName("JointMonitorPlugin")

        self._bridge = _SignalBridge()
        self._bridge.data_received.connect(self._update_rows)

        # Pfad zur Sounddatei relativ berechnen
        self._sound_path = None
        try:
            current_dir = os.path.dirname(os.path.abspath(__file__))
            package_root = os.path.abspath(os.path.join(current_dir, "..", ".."))
            potential_path = os.path.join(package_root, "res", "sound.wav")
            
            if os.path.exists(potential_path):
                self._sound_path = potential_path
                rospy.loginfo("[JointMonitorPlugin] Sounddatei erfolgreich lokalisiert: %s", self._sound_path)
            else:
                rospy.logerr("[JointMonitorPlugin] Sounddatei existiert nicht unter: %s", potential_path)
        except Exception as e:
            rospy.logerr("[JointMonitorPlugin] Fehler bei Pfadberechnung: %s", str(e))
        
        # Verhindert, dass der Sound bei jedem Callback neu triggert
        self._alarm_active = False 

        self._configured_max_effort = max(
            1e-3, abs(float(rospy.get_param("~max_effort", 2.1)))
        )
        self._auto_scale_max_effort = bool(
            rospy.get_param("~auto_scale_max_effort", False)
        )

        self._widget = QWidget()
        self._widget.setObjectName("joint_monitor_widget")
        self._main_layout = QVBoxLayout(self._widget)
        self._main_layout.setContentsMargins(8, 8, 8, 8)
        self._main_layout.setSpacing(6)

        title = QLabel("6-Axis Joint Effort / Velocity")
        title.setStyleSheet("font-weight: bold; font-size: 13px;")
        self._main_layout.addWidget(title)

        header = QGridLayout()
        header.addWidget(QLabel("Joint"), 0, 0)
        header.addWidget(QLabel("Effort (negative < 0 > positive)"), 0, 1)
        header.addWidget(QLabel("Velocity"), 0, 2)
        self._main_layout.addLayout(header)

        self._rows = {}
        for joint_name in self.TARGET_JOINTS:
            row = self._create_joint_row(joint_name)
            self._rows[joint_name] = row
            self._main_layout.addWidget(row["container"])

        self._status_label = QLabel(
            "Waiting for data on {} (max effort: {:.3f})".format(
                self.TOPIC_NAME, self._configured_max_effort
            )
        )
        self._main_layout.addWidget(self._status_label)
        self._main_layout.addStretch(1)

        if context.serial_number() > 1:
            self._widget.setWindowTitle(
                "Joint Monitor ({})".format(context.serial_number())
            )

        context.add_widget(self._widget)

        self._subscriber = rospy.Subscriber(
            self.TOPIC_NAME,
            JointState,
            self._joint_state_cb,
            queue_size=1,
        )

    def shutdown_plugin(self):
        if self._subscriber is not None:
            self._subscriber.unregister()
            self._subscriber = None

    def save_settings(self, _plugin_settings, _instance_settings):
        pass

    def restore_settings(self, _plugin_settings, _instance_settings):
        pass

    def _create_joint_row(self, joint_name):
        frame = QFrame()
        layout = QHBoxLayout(frame)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        joint_label = QLabel(joint_name)
        joint_label.setMinimumWidth(170)

        effort_bar = EffortBar(max_effort=1.0)
        effort_text = QLabel("0.000")
        effort_text.setMinimumWidth(55)

        velocity_label = QLabel("0.000")
        velocity_label.setMinimumWidth(75)

        layout.addWidget(joint_label)
        layout.addWidget(effort_bar, 1)
        layout.addWidget(effort_text)
        layout.addWidget(velocity_label)

        return {
            "container": frame,
            "effort_bar": effort_bar,
            "effort_text": effort_text,
            "velocity_label": velocity_label,
        }

    def _joint_state_cb(self, msg):
        if not msg.name:
            return

        effort_lookup = {
            name: msg.effort[idx]
            for idx, name in enumerate(msg.name)
            if idx < len(msg.effort)
        }
        velocity_lookup = {
            name: msg.velocity[idx]
            for idx, name in enumerate(msg.name)
            if idx < len(msg.velocity)
        }

        payload = {}
        for joint in self.TARGET_JOINTS:
            if joint in effort_lookup:
                payload[joint] = {
                    "effort": effort_lookup[joint],
                    "velocity": velocity_lookup.get(joint, 0.0),
                }

        # Fallback to first six joints if expected names are unavailable.
        if not payload:
            for idx, name in enumerate(msg.name[:6]):
                effort_val = msg.effort[idx] if idx < len(msg.effort) else 0.0
                velocity_val = msg.velocity[idx] if idx < len(msg.velocity) else 0.0
                payload[name] = {"effort": effort_val, "velocity": velocity_val}

        if payload:
            self._bridge.data_received.emit(payload)

    def _update_rows(self, payload):
        max_effort = self._configured_max_effort
        if self._auto_scale_max_effort:
            for item in payload.values():
                max_effort = max(max_effort, abs(item["effort"]))

        threshold_exceeded = False

        for joint_name, values in payload.items():
            if joint_name not in self._rows:
                row = self._create_joint_row(joint_name)
                self._rows[joint_name] = row
                self._main_layout.insertWidget(self._main_layout.count() - 2, row["container"])

            row = self._rows[joint_name]
            row["effort_bar"].set_max_effort(max_effort)
            row["effort_bar"].set_effort(values["effort"])
            row["effort_text"].setText("{:+.4f}".format(values["effort"]))
            row["velocity_label"].setText("{:+.4f}".format(values["velocity"]))

            if abs(values["effort"]) >= self.EFFORT_THRESHOLD:
                threshold_exceeded = True

        # Flankengesteuerter Audio-Trigger via Systembefehl (paplay)
        if threshold_exceeded:
            if not self._alarm_active:
                if self._sound_path:
                    # paplay läuft nativ unter Ubuntu (PulseAudio) und blockiert die GUI nicht
                    subprocess.Popen(["paplay", self._sound_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._alarm_active = True
        else:
            self._alarm_active = False

        self._status_label.setText(
            "Receiving on {} (max effort: {:.3f})".format(
                self.TOPIC_NAME, max_effort
            )
        )