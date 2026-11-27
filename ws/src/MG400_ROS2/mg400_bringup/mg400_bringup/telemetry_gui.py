"""Read-only MG400 telemetry: joint states, frame XYZR and RViz view params.

Nothing in this node computes robot kinematics.  The joint angles are the
``sensor_msgs/JointState`` messages on ``/joint_states`` (the very topic
``robot_state_publisher`` uses to build the TF tree), and every pose is a
``tf2`` lookup of the frames that ``robot_state_publisher`` publishes from the
URDF.  These are the same numbers RViz draws.

The RViz viewport section is read from ``mg400_msgs/RvizView`` messages on
``/rviz_view``, published by the ``mg400_rviz_view/ViewPublisherPanel``
plugin.  The window only reads: it has no publishers, no services and no
buttons.
"""

import math
import re
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from mg400_msgs.msg import RvizView
from tf2_ros import Buffer, TransformException, TransformListener

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QPlainTextEdit,
    QVBoxLayout,
    QWidget,
)

# the eight joints the GUI publishes, in the same order as the URDF chain
JOINTS = [
    'mg400_j1',
    'mg400_j2_1',
    'mg400_j2_2',
    'mg400_j3_1',
    'mg400_j3_2',
    'mg400_j4_1',
    'mg400_j4_2',
    'mg400_j5',
]

# frames read from TF: flange, tool tip, camera mount, camera image frame
POSE_FRAMES = [
    ('mg400_end_effector_flange', 'end effector flange'),
    ('mg400_tcp', 'tool tip'),
    ('mg400_camera_link', 'camera mount'),
    ('mg400_camera_optical_frame', 'camera optical'),
]

FIXED_FRAME = 'arm_frame_link_offset'


def quat_to_rpy(x: float, y: float, z: float, w: float):
    """Quaternion -> roll, pitch, yaw (radians).

    At pitch = +-90 deg only (yaw - roll) is defined; we use roll = 0 there
    instead of letting atan2(0, 0) return an arbitrary angle.
    """
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    if abs(sinp) > 0.999999:
        # degenerate: R02 = cos(yaw), R12 = sin(yaw) for pitch = +90
        r02 = 2.0 * (x * z + w * y)
        r12 = 2.0 * (y * z - w * x)
        if sinp > 0.0:
            yaw = math.atan2(r12, r02)
        else:
            yaw = math.atan2(-r12, -r02)
        return 0.0, pitch, yaw

    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class Telemetry(Node):
    """Collects joint states and TF; no computation of its own."""

    def __init__(self):
        super().__init__('mg400_telemetry')
        self.joint_state = None
        self.commands = None
        self.rviz_view = None
        self.joint_state_count = 0
        self.rviz_view_count = 0
        self.command_count = 0
        self.last_count_time = self.get_clock().now()

        self.create_subscription(
            JointState, '/joint_states', self.on_joint_state, 10)
        self.create_subscription(
            JointState, '/joint_commands', self.on_commands, 10)
        self.create_subscription(
            RvizView, '/rviz_view', self.on_rviz_view, 10)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_joint_state(self, msg: JointState):
        self.joint_state = msg
        self.joint_state_count += 1

    def on_commands(self, msg: JointState):
        self.commands = msg
        self.command_count += 1

    def on_rviz_view(self, msg: RvizView):
        self.rviz_view = msg
        self.rviz_view_count += 1

    def lookup(self, frame: str, reference: str = FIXED_FRAME):
        """Return (translation, rpy, age) for frame relative to reference."""
        transform = self.buffer.lookup_transform(
            reference, frame, Time())
        t = transform.transform.translation
        q = transform.transform.rotation
        rpy = quat_to_rpy(q.x, q.y, q.z, q.w)
        age = self.get_clock().now() - Time.from_msg(transform.header.stamp)
        return (t.x, t.y, t.z), rpy, age.nanoseconds * 1e-9


class TelemetryWindow(QWidget):
    def __init__(self, node: Telemetry):
        super().__init__()
        self.node = node
        self.setWindowTitle('MG400 telemetry  -  joints + frame poses (read-only)')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setFont(QFont('DejaVu Sans Mono', 10))
        self.text.setLineWrapMode(QPlainTextEdit.NoWrap)
        self.text.setFrameShape(QFrame.NoFrame)
        layout.addWidget(self.text)

        # Spin ROS in its own thread: the Qt timer only redraws, so a slow
        # redraw can never starve the subscriptions.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)  # 10 Hz
        self.resize(760, 430)

    def _pose(self, frame, reference=FIXED_FRAME):
        try:
            xyz, rpy, age = self.node.lookup(frame, reference)
        except TransformException:
            return None
        return (f'{xyz[0]:+9.4f}{xyz[1]:+9.4f}{xyz[2]:+9.4f}'
                f'{math.degrees(rpy[0]):+9.2f}{math.degrees(rpy[1]):+9.2f}'
                f'{math.degrees(rpy[2]):+9.2f}', age)

    def refresh(self):
        if not rclpy.ok():
            return
        self.refresh_text()

    def refresh_text(self):
        actual = {}
        if self.node.joint_state is not None:
            actual = dict(zip(self.node.joint_state.name,
                              self.node.joint_state.position))
        commanded = {}
        if self.node.commands is not None:
            commanded = dict(zip(self.node.commands.name,
                                 self.node.commands.position))

        if commanded:
            lines = [
                'MG400 TELEMETRY - read only',
                'joint angles: /joint_states (actual)  vs  /joint_commands (cmd)',
                '',
                f'{"joint":<14s}{"cmd [rad]":>11s}{"act [rad]":>11s}'
                f'{"err [mrad]":>12s}',
            ]
            for joint in JOINTS:
                cmd = commanded.get(joint)
                pos = actual.get(joint)
                lines.append(
                    f'{joint:<14s}'
                    f'{("--" if cmd is None else f"{cmd:+.4f}"):>11s}'
                    f'{("--" if pos is None else f"{pos:+.4f}"):>11s}'
                    f'{("--" if cmd is None or pos is None else f"{(pos - cmd) * 1000.0:+.1f}"):>12s}')
        else:
            lines = [
                'MG400 TELEMETRY - read only',
                'joint angles: /joint_states  (display mode: no /joint_commands)',
                '',
                f'{"joint":<14s}{"act [rad]":>12s}',
            ]
            for joint in JOINTS:
                pos = actual.get(joint)
                lines.append(
                    f'{joint:<14s}'
                    f'{("--" if pos is None else f"{pos:+.4f}"):>12s}')

        view = self.node.rviz_view
        if view is None:
            view_lines = ['RViz view: waiting for /rviz_view']
        else:
            view_lines = [
                f'RViz view: {view.projection} {view.viewport_width}x'
                f'{view.viewport_height}  fov {math.degrees(view.fov_y):.2f} deg  '
                f'controller {view.view_controller}',
                f'  eye ({view.eye.x:+.4f},{view.eye.y:+.4f},{view.eye.z:+.4f})  '
                f'fwd ({view.forward.x:+.4f},{view.forward.y:+.4f},'
                f'{view.forward.z:+.4f})  '
                f'up ({view.up.x:+.4f},{view.up.y:+.4f},{view.up.z:+.4f})',
            ]
        lines[2:2] = view_lines + ['']

        lines += [
            '',
            f'frame poses in {FIXED_FRAME} (tf2 lookup, deg)',
            f'{"frame":<22s}{"x [m]":>9s}{"y [m]":>9s}{"z [m]":>9s}'
            f'{"roll":>9s}{"pitch":>9s}{"yaw":>9s}',
        ]
        tf_age = None
        for frame, label in POSE_FRAMES:
            result = self._pose(frame)
            if result is None:
                values = '       --       --       --       --       --       --'
            else:
                values, age = result
                tf_age = age if tf_age is None else min(tf_age, age)
            lines.append(f'{label:<22s}{values}')

        lines += [
            '',
            'RViz viewport params (/rviz_view, from the RViz View Publisher panel)',
        ]
        view = self.node.rviz_view
        if view is None:
            lines.append('  waiting for /rviz_view ...')
        else:
            now = self.node.get_clock().now()
            age = (now - Time.from_msg(view.header.stamp)).nanoseconds * 1e-9
            age = max(0.0, age)
            lines.append(
                f'  frame {view.header.frame_id or "(empty)"}   '
                f'controller {view.view_controller or "(unknown)"}   '
                f'projection {view.projection or "(unknown)"}')
            lines.append(
                f'  viewport {view.viewport_width}x{view.viewport_height} px   '
                f'aspect {view.aspect_ratio:.4f}   '
                f'fov_y {math.degrees(view.fov_y):.2f} deg')
            lines.append(
                f'  eye     {view.eye.x:+.6f} {view.eye.y:+.6f} {view.eye.z:+.6f} m')
            lines.append(
                f'  forward {view.forward.x:+.6f} {view.forward.y:+.6f} '
                f'{view.forward.z:+.6f}')
            lines.append(
                f'  up      {view.up.x:+.6f} {view.up.y:+.6f} {view.up.z:+.6f}')
            extra = ''
            if view.projection == 'orthographic':
                extra = f'   ortho height {view.ortho_height:.4f} m'
            lines.append(
                f'  clip {view.near_clip:.5f} .. {view.far_clip:.3f} m{extra}')
            lines.append(f'  message age {age * 1000.0:.1f} ms')

        lines += ['', self.status_text(tf_age)]
        self.text.setPlainText('\n'.join(lines))

    def status_text(self, tf_age):
        now = self.node.get_clock().now()
        dt = (now - self.node.last_count_time).nanoseconds * 1e-9
        if dt >= 1.0:
            self.js_hz = self.node.joint_state_count / dt
            self.cmd_hz = self.node.command_count / dt
            self.rviz_hz = self.node.rviz_view_count / dt
            self.node.joint_state_count = 0
            self.node.command_count = 0
            self.node.rviz_view_count = 0
            self.node.last_count_time = now
        js_hz = getattr(self, 'js_hz', 0.0)
        cmd_hz = getattr(self, 'cmd_hz', 0.0)
        rviz_hz = getattr(self, 'rviz_hz', 0.0)
        tf = 'no TF' if tf_age is None else f'TF age {tf_age * 1000.0:5.1f} ms'
        return (f'/joint_states {js_hz:5.1f} Hz   '
                f'/joint_commands {cmd_hz:5.1f} Hz   '
                f'/rviz_view {rviz_hz:5.1f} Hz   {tf}')

    def closeEvent(self, event):
        self.timer.stop()
        self.executor.shutdown(timeout_sec=1.0)
        super().closeEvent(event)
        QApplication.instance().quit()


def main(args=None):
    geometry = None
    argv = list(sys.argv)
    for i, arg in enumerate(argv):
        if arg == '-geometry' and i + 1 < len(argv):
            geometry = argv[i + 1]
            del argv[i:i + 2]
            break
    else:
        for arg in argv:
            if re.fullmatch(r'\d+x\d+[+-]\d+[+-]\d+', arg):
                geometry = arg
                argv.remove(arg)
                break

    rclpy.init(args=argv)
    node = Telemetry()
    app = QApplication(argv)
    window = TelemetryWindow(node)
    if geometry:
        match = re.fullmatch(r'(\d+)x(\d+)([+-]\d+)([+-]\d+)', geometry)
        if match:
            width, height, x, y = (int(v) for v in match.groups())
            window.setGeometry(x, y, width, height)
    window.show()
    app.exec_()
    window.timer.stop()
    try:
        window.executor.shutdown(timeout_sec=1.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
