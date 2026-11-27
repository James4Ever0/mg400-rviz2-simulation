"""Version H: clickable button targets for the button platform.

This is a separate interface from the existing button-contact status window.
Clicking one of the eight numbered buttons derives a tool-tip target at that
button's centre, converts it to a tool-flange target with the existing
``mg400_end_effector_flange -> mg400_tcp`` TF offset, and makes one call to
``/solve_flange_ik``.  The service then either moves the displayed robot or
refuses; the separate status window verifies the resulting contact.

The button layout is the same top-down 4 x 2 layout as the status window:

    robot arm / near
     1 2
     3 4
     5 6
     7 8
    far

The tip target is placed at the button centre xy and at ``PLATE_TOP``
(0.205 m), which is below the red button top (0.213 m) and matches the
Version G contact hint.  The service target is the flange, not the tip, so
the current flange-to-tip TF translation is subtracted from that point.
"""

import argparse
import math
import re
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
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from mg400_bringup import buttons_scene

BASE_FRAME = 'arm_frame_link_offset'
FLANGE_FRAME = 'mg400_end_effector_flange'
TOOL_FRAME = 'mg400_tcp'
SERVICE_NAME = '/solve_flange_ik'

# Touch the button from 8 mm below its top surface; this is the exact hint
# height used by the Version G contact check.
TIP_Z = buttons_scene.BUTTON_TOP_Z - 0.008
TARGET_YAW = 0.0


class ButtonTargetNode(Node):
    def __init__(self):
        super().__init__('mg400_button_target')
        self.client = self.create_client(InverseSolution, SERVICE_NAME)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)


class ButtonTargetWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.future = None
        self.centers = {
            number: (x, y)
            for number, _column, _row, x, y
            in buttons_scene.numbered_button_centers()
        }
        self.buttons = {}

        self.setWindowTitle('MG400 button targets  -  click to send')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.setStyleSheet("""
            QWidget { background: #1e1e1e; color: #e6e6e6; }
            QLabel { color: #e6e6e6; }
            QPushButton {
                background: #2d6cdf; color: white; border: none;
                border-radius: 5px; font-weight: bold;
            }
            QPushButton:hover { background: #4b87e8; }
            QPushButton:disabled { background: #3a3a3a; color: #888; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(5)

        title = QLabel('Button targets')
        title.setFont(QFont('DejaVu Sans', 10, QFont.Bold))
        layout.addWidget(title)

        near = QLabel('robot arm / near')
        near.setAlignment(Qt.AlignCenter)
        near.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(near)

        grid = QGridLayout()
        grid.setHorizontalSpacing(5)
        grid.setVerticalSpacing(5)
        for number, column, row, x, y in buttons_scene.numbered_button_centers():
            button = QPushButton(str(number))
            button.setMinimumSize(94, 54)
            button.setFont(QFont('DejaVu Sans', 16, QFont.Bold))
            button.setToolTip(
                f'button {number}: centre ({x:.4f}, {y:.4f}) m')
            button.clicked.connect(
                lambda _checked=False, n=number: self.send_button(n))
            button.setEnabled(False)
            # x index is the row (near -> far), y index the column.
            grid.addWidget(button, column, row)
            self.buttons[number] = button
        layout.addLayout(grid)

        far = QLabel('far')
        far.setAlignment(Qt.AlignCenter)
        far.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(far)

        note = QLabel('tip at button centre, 8 mm below the top surface; '
                      'r = 0 deg')
        note.setWordWrap(True)
        note.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(note)

        self.target_label = QLabel('click a number to send a target')
        self.target_label.setWordWrap(True)
        self.target_label.setFont(QFont('DejaVu Sans Mono', 7))
        layout.addWidget(self.target_label)

        self.status = QLabel('waiting for /solve_flange_ik ...')
        self.status.setWordWrap(True)
        self.status.setStyleSheet('color: #e6c35c;')
        layout.addWidget(self.status)

        self.ready_timer = QTimer(self)
        self.ready_timer.timeout.connect(self.check_service)
        self.ready_timer.start(100)

        self.result_timer = QTimer(self)
        self.result_timer.timeout.connect(self.poll_future)
        self.result_timer.start(50)

    def set_status(self, text, color='#e6c35c'):
        self.status.setText(text)
        self.status.setStyleSheet(f'color: {color};')

    def set_buttons_enabled(self, enabled):
        for button in self.buttons.values():
            button.setEnabled(enabled)

    def check_service(self):
        if self.future is not None:
            return
        if self.node.client.service_is_ready():
            if not any(button.isEnabled() for button in self.buttons.values()):
                self.set_buttons_enabled(True)
                self.set_status('service ready - click a numbered button',
                                '#7bc96f')
        else:
            self.set_buttons_enabled(False)
            self.set_status('waiting for /solve_flange_ik ...')

    def flange_target(self, number):
        """Return (tip_xyz, flange_xyz, yaw) for a button number, or None."""
        center = self.centers.get(number)
        if center is None:
            return None
        x, y = center
        tip = (x, y, TIP_Z)
        try:
            transform = self.node.tf_buffer.lookup_transform(
                FLANGE_FRAME, TOOL_FRAME, Time())
        except TransformException:
            return None
        except Exception:
            return None

        # p_tcp = p_flange + offset, so p_flange = p_tip - offset.
        offset = transform.transform.translation
        flange = (tip[0] - offset.x, tip[1] - offset.y, tip[2] - offset.z)
        return tip, flange, TARGET_YAW

    def send_button(self, number):
        if self.future is not None:
            return
        if not self.node.client.service_is_ready():
            self.set_status(f'service {SERVICE_NAME} is not ready yet')
            self.check_service()
            return

        derived = self.flange_target(number)
        if derived is None:
            self.set_status(
                f'button {number}: cannot read {FLANGE_FRAME} -> '
                f'{TOOL_FRAME} TF; no request sent', '#e06c6c')
            return

        tip, flange, yaw = derived
        request = InverseSolution.Request()
        request.x = flange[0]
        request.y = flange[1]
        request.z = flange[2]
        request.r = yaw
        request.user = 0
        request.tool = 0

        self.target_label.setText(
            f'button {number}: tip ({tip[0]:+.3f}, {tip[1]:+.3f}, '
            f'{tip[2]:+.3f}) m\n'
            f' flange ({flange[0]:+.3f}, {flange[1]:+.3f}, '
            f'{flange[2]:+.3f}) m  r {math.degrees(yaw):+.1f} deg')
        self.future = self.node.client.call_async(request)
        self.set_buttons_enabled(False)
        self.set_status(f'button {number}: solving...')

    def poll_future(self):
        if self.future is None or not self.future.done():
            return
        future = self.future
        self.future = None
        self.set_buttons_enabled(True)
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
                f'{math.degrees(response.j4):+.1f} deg; '
                'check the contact status window', '#7bc96f')
        elif response.error_id == 18:
            self.set_status(
                'refused: target outside workspace (18); joints unchanged',
                '#e06c6c')
        else:
            self.set_status(
                f'refused: service error {response.error_id}; '
                'joints unchanged', '#e06c6c')

    def closeEvent(self, event):
        self.ready_timer.stop()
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
    node = ButtonTargetNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.executor = executor
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    app = QApplication(remaining)
    window = ButtonTargetWindow(node)
    if geometry:
        match = re.fullmatch(r'(\d+)x(\d+)([+-]\d+)([+-]\d+)', geometry)
        if match:
            width, height, x, y = (int(v) for v in match.groups())
            window.setGeometry(x, y, width, height)
    else:
        window.resize(220, 520)
    window.show()
    app.exec_()

    window.ready_timer.stop()
    window.result_timer.stop()
    try:
        executor.shutdown(timeout_sec=1.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
