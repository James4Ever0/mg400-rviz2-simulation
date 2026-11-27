"""Version H: read-only live contact status for the 2x4 button platform.

The window is a top-down 4 x 2 grid using the same numbering as the labels
rendered on the buttons:

    robot arm
     1 2
     3 4
     5 6
     7 8

A cell is gray while the tool tip is not touching that button, and red when
the tool tip is in contact.  Contact is defined in ``buttons_scene.py``:

* tool tip z is below the button top surface, and
* the tool tip's xy projection is inside the button's circular face.

The tool tip is the existing ``mg400_tcp`` frame in ``arm_frame_link_offset``.
This window only reads TF.  It has no publishers and does not command joints.
"""

import argparse
import re
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QLabel,
    QVBoxLayout,
    QWidget,
)

from mg400_bringup import buttons_scene

BASE_FRAME = 'arm_frame_link_offset'
TOOL_FRAME = 'mg400_tcp'

COLOR_IDLE = '#505050'
COLOR_TOUCHED = '#b83232'
COLOR_UNKNOWN = '#3c3c3c'


class ButtonStatusNode(Node):
    def __init__(self):
        super().__init__('mg400_button_status')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)


class ButtonStatusWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.cells = {}

        self.setWindowTitle('MG400 button contact  -  top view')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.setStyleSheet("""
            QWidget { background: #1e1e1e; color: #e6e6e6; }
            QLabel { color: #e6e6e6; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(5)

        title = QLabel('Button contact status')
        title.setFont(QFont('DejaVu Sans', 10, QFont.Bold))
        layout.addWidget(title)

        near = QLabel('robot arm / near')
        near.setAlignment(Qt.AlignCenter)
        near.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(near)

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(6)
        for number, column, row, _x, _y in buttons_scene.numbered_button_centers():
            cell = QFrame()
            cell.setMinimumSize(110, 58)
            cell.setStyleSheet(
                f'QFrame {{ background: {COLOR_IDLE}; border-radius: 6px; }}')
            cell_layout = QVBoxLayout(cell)
            cell_layout.setContentsMargins(4, 3, 4, 3)
            cell_layout.setSpacing(0)

            number_label = QLabel(str(number))
            number_label.setAlignment(Qt.AlignCenter)
            number_label.setFont(QFont('DejaVu Sans', 18, QFont.Bold))
            number_label.setStyleSheet('background: transparent; color: white;')
            cell_layout.addWidget(number_label)

            state = QLabel('not touched')
            state.setAlignment(Qt.AlignCenter)
            state.setFont(QFont('DejaVu Sans', 7))
            state.setStyleSheet('background: transparent; color: #d0d0d0;')
            cell_layout.addWidget(state)

            # x_index is the row (near -> far), y_index the column.
            grid.addWidget(cell, column, row)
            self.cells[number] = (cell, state)
        layout.addLayout(grid)

        far = QLabel('far')
        far.setAlignment(Qt.AlignCenter)
        far.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(far)

        legend = QLabel('gray = not touched    red = touched')
        legend.setAlignment(Qt.AlignCenter)
        legend.setStyleSheet('color: #9b9b9b;')
        layout.addWidget(legend)

        self.tip_label = QLabel('waiting for tool tip TF ...')
        self.tip_label.setWordWrap(True)
        self.tip_label.setFont(QFont('DejaVu Sans Mono', 8))
        layout.addWidget(self.tip_label)

        self.summary = QLabel('contact: unknown')
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet('color: #e6c35c;')
        layout.addWidget(self.summary)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def set_cell(self, number, touched, known=True):
        cell, state = self.cells[number]
        if not known:
            colour = COLOR_UNKNOWN
            text = 'unknown'
        elif touched:
            colour = COLOR_TOUCHED
            text = 'TOUCHED'
        else:
            colour = COLOR_IDLE
            text = 'not touched'
        cell.setStyleSheet(
            f'QFrame {{ background: {colour}; border-radius: 6px; }}')
        state.setText(text)

    def refresh(self):
        try:
            transform = self.node.tf_buffer.lookup_transform(
                BASE_FRAME, TOOL_FRAME, Time())
        except TransformException:
            for number in self.cells:
                self.set_cell(number, False, known=False)
            self.tip_label.setText('waiting for tool tip TF ...')
            self.summary.setText('contact: unknown')
            self.summary.setStyleSheet('color: #e6c35c;')
            return
        except Exception:
            return

        t = transform.transform.translation
        touched = set(buttons_scene.contacts(t.x, t.y, t.z))
        for number in self.cells:
            self.set_cell(number, number in touched)

        self.tip_label.setText(
            f'tip  x {t.x:+.3f}  y {t.y:+.3f}  z {t.z:+.3f} m\n'
            f'surface z {buttons_scene.BUTTON_TOP_Z:.3f} m  '
            f'radius {buttons_scene.BUTTON_CONTACT_RADIUS * 1000.0:.1f} mm')

        if touched:
            names = ', '.join(str(number) for number in sorted(touched))
            self.summary.setText(f'contact: {names}')
            self.summary.setStyleSheet('color: #ff7b72;')
        else:
            self.summary.setText('contact: none')
            self.summary.setStyleSheet('color: #7bc96f;')

    def closeEvent(self, event):
        self.timer.stop()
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
    node = ButtonStatusNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.executor = executor
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    app = QApplication(remaining)
    window = ButtonStatusWindow(node)
    if geometry:
        match = re.fullmatch(r'(\d+)x(\d+)([+-]\d+)([+-]\d+)', geometry)
        if match:
            width, height, x, y = (int(v) for v in match.groups())
            window.setGeometry(x, y, width, height)
    else:
        window.resize(270, 420)
    window.show()
    app.exec_()

    window.timer.stop()
    try:
        executor.shutdown(timeout_sec=1.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
