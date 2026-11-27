"""Version H: xyzr target publisher for the MG400 tool flange.

The four sliders are the target flange pose in ``arm_frame_link_offset``:
x, y, z in metres and r = yaw in degrees.  The window is only a target
publisher: pressing Send makes ONE service call to ``/solve_flange_ik``.
The service either resolves the target to joint values (and moves the
displayed robot by publishing ``/joint_states``) or refuses it.  The result
is shown here.

On a refusal the joints are unchanged and the four sliders are automatically
reloaded from the current flange TF.  The ``Set to current`` button does the
same on demand, so the user can always return the sliders to the robot's
current valid readings.

There is deliberately no joint-state slider / joint_state_publisher_gui in
Version H.  The initial slider values are read from the flange TF, so they
start at the robot's initial readings.
"""

import argparse
import math
import re
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from mg400_msgs.srv import InverseSolution
from tf2_ros import Buffer, TransformException, TransformListener

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

BASE_FRAME = 'arm_frame_link_offset'
FLANGE_FRAME = 'mg400_end_effector_flange'
SERVICE_NAME = '/solve_flange_ik'

# slider <-> SI conversion
MM = 1000.0
DEG = 10.0  # 0.1 degree per slider step

SLIDERS = {
    'x': dict(label='x', unit='m', minimum=-500, maximum=500,
              initial=0, display=lambda v: f'{v / MM:+.3f} m'),
    'y': dict(label='y', unit='m', minimum=-500, maximum=500,
              initial=0, display=lambda v: f'{v / MM:+.3f} m'),
    'z': dict(label='z', unit='m', minimum=0, maximum=700,
              initial=0, display=lambda v: f'{v / MM:+.3f} m'),
    'yaw': dict(label='yaw r', unit='deg', minimum=-1800, maximum=1800,
                initial=0, display=lambda v: f'{v / DEG:+.1f} deg'),
}


def quaternion_yaw(q):
    """Yaw of a geometry_msgs quaternion (no kinematics)."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class XyzrNode(Node):
    def __init__(self):
        super().__init__('mg400_xyzr_gui')
        self.client = self.create_client(InverseSolution, SERVICE_NAME)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)


class XyzrWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.future = None
        self.initialized = False

        self.setWindowTitle('MG400 xyzr target  -  tool flange')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.setStyleSheet("""
            QWidget { background: #1e1e1e; color: #e6e6e6; }
            QLabel { color: #e6e6e6; }
            QSlider::groove:horizontal {
                height: 6px; background: #3a3a3a; border-radius: 3px;
            }
            QSlider::handle:horizontal {
                width: 18px; margin: -7px 0; border-radius: 9px;
                background: #5aa9e6;
            }
            QPushButton {
                background: #2d6cdf; color: white; border: none;
                border-radius: 5px; padding: 9px 20px; font-weight: bold;
            }
            QPushButton:disabled { background: #3a3a3a; color: #888; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 10, 14, 10)
        layout.setSpacing(6)

        title = QLabel('Target: tool flange (mg400_end_effector_flange)')
        title.setFont(QFont('DejaVu Sans', 10, QFont.Bold))
        layout.addWidget(title)

        subtitle = QLabel(
            f'Frame: {BASE_FRAME};  xyz in m;  r is yaw (not roll).')
        subtitle.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(subtitle)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)
        self.sliders = {}
        self.value_labels = {}
        for row, (name, spec) in enumerate(SLIDERS.items()):
            label = QLabel(spec['label'])
            label.setMinimumWidth(46)
            label.setFont(QFont('DejaVu Sans Mono', 9))

            slider = QSlider(Qt.Horizontal)
            slider.setRange(spec['minimum'], spec['maximum'])
            slider.setSingleStep(1)
            slider.setValue(spec['initial'])

            value = QLabel(spec['display'](spec['initial']))
            value.setMinimumWidth(92)
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setFont(QFont('DejaVu Sans Mono', 9))

            slider.valueChanged.connect(
                lambda v, n=name: self.value_labels[n].setText(
                    SLIDERS[n]['display'](v)))
            grid.addWidget(label, row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(value, row, 2)
            self.sliders[name] = slider
            self.value_labels[name] = value
        layout.addLayout(grid)

        hint = QLabel(
            'Sliders start at the current flange TF. Change them, then press '
            'Send once. A refusal leaves the joints unchanged and reloads '
            'the current pose; Set to current does the same on demand.')
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(hint)

        buttons = QHBoxLayout()
        self.send_button = QPushButton('Send xyzr')
        self.send_button.setEnabled(False)
        self.send_button.clicked.connect(self.send_target)
        buttons.addWidget(self.send_button)

        self.load_button = QPushButton('Set to current')
        self.load_button.setEnabled(False)
        self.load_button.setToolTip(
            'Set the four sliders to the current valid flange TF readings')
        self.load_button.clicked.connect(self.load_current_clicked)
        buttons.addWidget(self.load_button)
        buttons.addStretch(1)
        layout.addLayout(buttons)

        self.status = QLabel('waiting for flange TF...')
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(32)
        self.status.setStyleSheet('color: #e6c35c;')
        layout.addWidget(self.status)

        self.init_timer = QTimer(self)
        self.init_timer.timeout.connect(self.try_initialize)
        self.init_timer.start(100)

        self.result_timer = QTimer(self)
        self.result_timer.timeout.connect(self.poll_future)
        self.result_timer.start(50)

    # ---------------------------------------------------------------- setup
    def set_status(self, text, color='#e6c35c'):
        self.status.setText(text)
        self.status.setStyleSheet(f'color: {color};')

    def read_flange_pose(self):
        """Return the current flange xyzr from TF, or None."""
        try:
            transform = self.node.tf_buffer.lookup_transform(
                BASE_FRAME, FLANGE_FRAME, Time())
        except TransformException:
            return None
        except Exception:
            return None

        translation = transform.transform.translation
        return {
            'x': translation.x,
            'y': translation.y,
            'z': translation.z,
            'yaw': quaternion_yaw(transform.transform.rotation),
        }

    def apply_pose_to_sliders(self, values):
        """Apply a flange xyzr to the sliders, returning clamped names."""
        clamped = []
        for name, spec in SLIDERS.items():
            if name == 'yaw':
                # TF reports radians; DEG is slider units per degree.
                raw = math.degrees(values[name]) * DEG
            else:
                raw = values[name] * MM
            value = int(round(raw))
            value = max(spec['minimum'], min(spec['maximum'], value))
            if abs(value - raw) > 1.0:
                clamped.append(name)
            self.sliders[name].setValue(value)
        return clamped

    def load_current_pose(self, announce=True):
        """Reload the four sliders from the current flange TF."""
        values = self.read_flange_pose()
        if values is None:
            if announce:
                self.set_status(
                    'cannot read the current flange TF; sliders unchanged',
                    '#e06c6c')
            return False

        clamped = self.apply_pose_to_sliders(values)
        if announce:
            if clamped:
                self.set_status(
                    'sliders set to current flange pose; clamped on: ' +
                    ', '.join(clamped), '#e6c35c')
            else:
                self.set_status(
                    'sliders set to the current flange pose', '#7bc96f')
        return True

    def load_current_clicked(self):
        if self.future is not None:
            return
        self.load_current_pose(announce=True)

    def try_initialize(self):
        if self.initialized:
            self.init_timer.stop()
            return
        values = self.read_flange_pose()
        if values is None:
            return

        clamped = self.apply_pose_to_sliders(values)
        self.initialized = True
        self.init_timer.stop()
        self.send_button.setEnabled(True)
        self.load_button.setEnabled(True)
        if clamped:
            self.set_status(
                'initial TF loaded; clamped on: ' + ', '.join(clamped),
                '#e6c35c')
        else:
            self.set_status(
                'ready - initial flange TF loaded; press Send to keep it',
                '#7bc96f')

    # ---------------------------------------------------------------- send
    def send_target(self):
        if not self.initialized or self.future is not None:
            return
        if not self.node.client.service_is_ready():
            self.set_status(f'service {SERVICE_NAME} is not ready yet')
            return

        request = InverseSolution.Request()
        request.x = self.sliders['x'].value() / MM
        request.y = self.sliders['y'].value() / MM
        request.z = self.sliders['z'].value() / MM
        request.r = self.sliders['yaw'].value() / DEG * math.pi / 180.0
        request.user = 0
        request.tool = 0

        self.future = self.node.client.call_async(request)
        self.send_button.setEnabled(False)
        self.load_button.setEnabled(False)
        self.set_status('solving...')

    def poll_future(self):
        if self.future is None or not self.future.done():
            return
        future = self.future
        self.future = None
        self.send_button.setEnabled(True)
        self.load_button.setEnabled(True)
        try:
            response = future.result()
        except Exception as exception:
            self.set_status(f'service error: {exception}', '#e06c6c')
            return

        if response.error_id == 0:
            self.set_status(
                'OK  j1..j4 = '
                f'{math.degrees(response.j1):+.1f}, '
                f'{math.degrees(response.j2):+.1f}, '
                f'{math.degrees(response.j3):+.1f}, '
                f'{math.degrees(response.j4):+.1f} deg',
                '#7bc96f')
            return

        if response.error_id == 18:
            reason = 'refused: target outside workspace (18)'
        else:
            reason = f'refused: service error {response.error_id}'

        # A refusal leaves the joints untouched.  Return the sliders to the
        # actual current robot pose so the next target starts from reality.
        if self.load_current_pose(announce=False):
            self.set_status(
                f'{reason}; joints unchanged; sliders reset to current pose',
                '#e06c6c')
        else:
            self.set_status(
                f'{reason}; joints unchanged; could not read current TF',
                '#e06c6c')

    # ---------------------------------------------------------------- close
    def closeEvent(self, event):
        self.init_timer.stop()
        self.result_timer.stop()
        try:
            self.node.executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        super().closeEvent(event)
        QApplication.instance().quit()


def main(args=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('-geometry', default=None)
    parsed, remaining = parser.parse_known_args(args)
    geometry = parsed.geometry
    if geometry is None:
        for arg in remaining:
            if re.fullmatch(r'\d+x\d+[+-]\d+[+-]\d+', arg):
                geometry = arg
                remaining.remove(arg)
                break

    rclpy.init(args=remaining)
    node = XyzrNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.executor = executor
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    app = QApplication(remaining)
    window = XyzrWindow(node)
    if geometry:
        match = re.fullmatch(r'(\d+)x(\d+)([+-]\d+)([+-]\d+)', geometry)
        if match:
            width, height, x, y = (int(v) for v in match.groups())
            window.setGeometry(x, y, width, height)
    else:
        window.resize(560, 360)
    window.show()
    app.exec_()

    window.init_timer.stop()
    window.result_timer.stop()
    try:
        executor.shutdown(timeout_sec=1.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
