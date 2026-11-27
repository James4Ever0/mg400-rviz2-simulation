"""Version I: low-resolution fixed view driven only by /rviz_view.

This is deliberately not a screenshot of RViz.  A small RViz panel plugin,
``mg400_rviz_view/ViewPublisherPanel``, reads the active Ogre camera and
publishes its eye, forward direction, up vector, field of view, clipping
range, projection and viewport size on ``/rviz_view``.  This node puts the
same URDF visuals, static button platform and floor grid into a separately
rendered VTK scene, reproduces those camera parameters, and shows the result
in its own window.

The robot actor poses still come from TF (``arm_frame_link_offset`` ->
each URDF link), because TF is what RViz uses to draw the robot.  The camera
itself is set exclusively from the published RViz parameters; no screenshot,
framebuffer copy or hidden Rviz window is used here.
"""

import math
import re
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from mg400_msgs.msg import RvizView

import vtk
from vtkmodules.util.numpy_support import vtk_to_numpy

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QLabel,
    QPlainTextEdit,
    QVBoxLayout,
    QWidget,
)

from mg400_bringup import buttons_scene
from mg400_bringup.camera_view import build_scene, tf_matrix

FIXED_FRAME = 'arm_frame_link_offset'

# The comparison view is deliberately smaller than the RViz viewport.
MAX_RENDER_WIDTH = 640
MAX_RENDER_HEIGHT = 480


class RvizViewNode(Node):
    """Subscriptions for the scene and the published RViz camera."""

    def __init__(self):
        super().__init__('mg400_rviz_view')
        self.robot_description = None
        self.rviz_view = None
        self.view_count = 0
        self.last_view_time = None

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            String, '/robot_description', self.on_description, qos)
        self.create_subscription(
            RvizView, '/rviz_view', self.on_rviz_view, 10)

    def on_description(self, msg):
        self.robot_description = msg.data

    def on_rviz_view(self, msg):
        self.rviz_view = msg
        self.view_count += 1
        self.last_view_time = self.get_clock().now()


class RvizViewWindow(QWidget):
    """VTK render of the robot from only the published RViz camera params."""

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle(
            'MG400 RViz-params view  -  low-resolution VTK from /rviz_view')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.setStyleSheet('background: #1e1e1e; color: #e6e6e6;')
        self.pixmap = None
        self.render_width = MAX_RENDER_WIDTH
        self.render_height = 360
        self.render_count = 0
        self.last_count = time.monotonic()
        self.rate = 0.0
        self.scene_error = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(4)

        self.image_label = QLabel('waiting for /rviz_view ...')
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setFixedSize(self.render_width, self.render_height)
        self.image_label.setStyleSheet('background: #000000;')
        layout.addWidget(self.image_label, 0)

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setFont(QFont('DejaVu Sans Mono', 9))
        self.text.setMinimumHeight(230)
        self.text.setStyleSheet('background: #1e1e1e; border: none;')
        layout.addWidget(self.text, 1)

        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(0.8627, 0.8627, 0.8627)
        self.ren_win = vtk.vtkRenderWindow()
        self.ren_win.SetOffScreenRendering(1)
        self.ren_win.SetSize(self.render_width, self.render_height)
        self.ren_win.AddRenderer(self.ren)

        self.capture = vtk.vtkWindowToImageFilter()
        self.capture.SetInput(self.ren_win)
        self.capture.SetInputBufferTypeToRGB()

        self.actors = []
        try:
            self.actors = build_scene(node.robot_description)
        except Exception as exc:  # keep the window usable if a mesh is broken
            self.scene_error = str(exc)
            print(f'rviz_view: scene build failed: {exc}', file=sys.stderr)
        for actor, _link, _origin in self.actors:
            self.ren.AddActor(actor)
        self.add_grid()
        self.add_fixture()
        self.add_button_labels()
        print(f'rviz_view: {len(self.actors)} visual actors', flush=True)

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(66)  # 15 Hz
        self.resize(700, 620)

    def add_grid(self):
        """RViz-like floor grid: 1 m cells over the fixed frame's XY plane."""
        for value in np.arange(-5.0, 5.1, 1.0):
            for start, end in [
                    ((value, -5.0, 0.0), (value, 5.0, 0.0)),
                    ((-5.0, value, 0.0), (5.0, value, 0.0))]:
                line = vtk.vtkLineSource()
                line.SetPoint1(*start)
                line.SetPoint2(*end)
                mapper = vtk.vtkPolyDataMapper()
                mapper.SetInputConnection(line.GetOutputPort())
                actor = vtk.vtkActor()
                actor.SetMapper(mapper)
                actor.GetProperty().SetColor(0.62, 0.62, 0.62)
                self.ren.AddActor(actor)

    def add_fixture(self):
        """Add the static platform, legs and buttons to the VTK scene."""
        for primitive in buttons_scene.primitives():
            if primitive['kind'] == 'box':
                size = primitive['size']
                source = vtk.vtkCubeSource()
                source.SetXLength(size[0])
                source.SetYLength(size[1])
                source.SetZLength(size[2])
                source.SetCenter(0.0, 0.0, 0.0)
                mapper = vtk.vtkPolyDataMapper()
                mapper.SetInputConnection(source.GetOutputPort())
                actor = vtk.vtkActor()
                actor.SetMapper(mapper)
            else:
                source = vtk.vtkCylinderSource()
                source.SetRadius(primitive['radius'])
                source.SetHeight(primitive['height'])
                source.SetResolution(32)
                source.SetCenter(0.0, 0.0, 0.0)
                # URDF/marker cylinders are vertical; vtkCylinderSource is +Y.
                transform = vtk.vtkTransform()
                transform.RotateX(90)
                aligned = vtk.vtkTransformPolyDataFilter()
                aligned.SetInputConnection(source.GetOutputPort())
                aligned.SetTransform(transform)
                mapper = vtk.vtkPolyDataMapper()
                mapper.SetInputConnection(aligned.GetOutputPort())
                actor = vtk.vtkActor()
                actor.SetMapper(mapper)
            actor.SetPosition(*primitive['center'])
            actor.GetProperty().SetColor(*primitive['color'])
            actor.GetProperty().SetDiffuse(0.8)
            actor.GetProperty().SetAmbient(0.2)
            self.ren.AddActor(actor)

    def add_button_labels(self):
        """Render the same 1..8 numbering used by RViz and the status window."""
        for number, _column, _row, x, y in buttons_scene.numbered_button_centers():
            label = vtk.vtkBillboardTextActor3D()
            label.SetInput(str(number))
            label.SetPosition(x, y, buttons_scene.BUTTON_TOP_Z + 0.008)
            text = label.GetTextProperty()
            text.SetFontFamilyToArial()
            text.SetFontSize(22)
            text.SetColor(1.0, 1.0, 1.0)
            text.SetBackgroundColor(0.0, 0.0, 0.0)
            text.SetBackgroundOpacity(0.65)
            text.SetFrame(True)
            text.SetFrameColor(0.0, 0.0, 0.0)
            text.SetJustificationToCentered()
            text.SetVerticalJustificationToCentered()
            self.ren.AddActor(label)

    def update_actors(self):
        matrices = {}
        for actor, link, origin in self.actors:
            if link not in matrices:
                try:
                    tf = self.node.buffer.lookup_transform(
                        FIXED_FRAME, link, Time())
                except TransformException:
                    matrices[link] = None
                else:
                    t = tf.transform.translation
                    q = tf.transform.rotation
                    matrices[link] = (
                        tf_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]) @ origin)
            matrix = matrices[link]
            if matrix is None:
                continue
            vtk_matrix = vtk.vtkMatrix4x4()
            for row in range(4):
                for column in range(4):
                    vtk_matrix.SetElement(row, column, float(matrix[row, column]))
            actor.SetUserMatrix(vtk_matrix)

    def _view_in_fixed_frame(self, view):
        """Return eye, forward, up after a possible frame transform."""
        eye = np.array([
            view.eye.x, view.eye.y, view.eye.z], dtype=float)
        forward = np.array([
            view.forward.x, view.forward.y, view.forward.z], dtype=float)
        up = np.array([
            view.up.x, view.up.y, view.up.z], dtype=float)
        frame = view.header.frame_id or FIXED_FRAME
        if frame != FIXED_FRAME:
            tf = self.node.buffer.lookup_transform(
                FIXED_FRAME, frame, Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            matrix = tf_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            eye = matrix[:3, :3] @ eye + matrix[:3, 3]
            forward = matrix[:3, :3] @ forward
            up = matrix[:3, :3] @ up

        n = np.linalg.norm(forward)
        if n < 1e-9:
            forward = np.array([0.0, 0.0, -1.0])
        else:
            forward = forward / n
        n = np.linalg.norm(up)
        if n < 1e-9:
            up = np.array([0.0, 1.0, 0.0])
        else:
            up = up / n
        # VTK dislikes a zero or collinear up vector.
        if abs(float(np.dot(forward, up))) > 0.999:
            up = np.array([0.0, 0.0, 1.0])
            if abs(float(np.dot(forward, up))) > 0.999:
                up = np.array([0.0, 1.0, 0.0])
        return eye, forward, up

    def _set_render_size(self, view):
        width = int(view.viewport_width)
        height = int(view.viewport_height)
        if width <= 0 or height <= 0:
            width, height = 16, 9
        scale = min(
            1.0,
            MAX_RENDER_WIDTH / float(width),
            MAX_RENDER_HEIGHT / float(height))
        new_width = max(160, int(round(width * scale)))
        new_height = max(90, int(round(height * scale)))
        if (new_width, new_height) == (self.render_width, self.render_height):
            return
        self.render_width = new_width
        self.render_height = new_height
        self.ren_win.SetSize(self.render_width, self.render_height)
        self.image_label.setFixedSize(self.render_width, self.render_height)
        self.capture.Modified()

    def update_camera_from_view(self):
        view = self.node.rviz_view
        if view is None:
            return False
        try:
            eye, forward, up = self._view_in_fixed_frame(view)
        except TransformException:
            return False

        self._set_render_size(view)

        camera = self.ren.GetActiveCamera()
        camera.SetPosition(*eye)
        camera.SetFocalPoint(*(eye + forward))
        camera.SetViewUp(*up)

        if view.projection == 'orthographic':
            camera.ParallelProjectionOn()
            ortho = float(view.ortho_height)
            camera.SetParallelScale(max(0.01, ortho / 2.0))
        else:
            camera.ParallelProjectionOff()
            fov = float(view.fov_y)
            if not math.isfinite(fov) or fov <= 0.0:
                fov = math.radians(45.0)
            camera.SetViewAngle(math.degrees(fov))

        near = float(view.near_clip) if math.isfinite(view.near_clip) else 0.01
        far = float(view.far_clip) if math.isfinite(view.far_clip) else 10.0
        camera.SetClippingRange(max(1e-5, near), max(max(1e-4, near), far))
        return True

    def render(self):
        self.ren_win.Render()
        self.capture.Modified()
        self.capture.Update()
        image = self.capture.GetOutput()
        data = vtk_to_numpy(image.GetPointData().GetScalars())
        data = data.reshape(self.render_height, self.render_width, 3)
        # OpenGL framebuffers are bottom-up; QImage expects top-down.
        data = np.ascontiguousarray(np.flipud(data))
        qimage = QImage(
            data.data, self.render_width, self.render_height,
            self.render_width * 3, QImage.Format_RGB888)
        self.pixmap = QPixmap.fromImage(qimage.copy())

    def refresh(self):
        if not rclpy.ok():
            return
        if not self.update_camera_from_view():
            self.update_text(camera_ready=False)
            self.paint()
            return
        try:
            self.update_actors()
            self.render()
            self.render_count += 1
        except TransformException:
            self.update_text(camera_ready=False)
            self.paint()
            return
        except Exception as exc:
            self.scene_error = str(exc)
            print(f'rviz_view: render failed: {exc}', file=sys.stderr)
        self.update_text(camera_ready=True)
        self.paint()

    def update_text(self, camera_ready=True):
        view = self.node.rviz_view
        if view is None or not camera_ready:
            self.text.setPlainText(
                'waiting for /rviz_view and the robot TF ...\n\n'
                'The RViz View Publisher panel publishes the current camera '
                'at 10 Hz.  Start display_camera.launch.py, move the RViz '
                'view, and this window should follow it.')
            return

        now = self.node.get_clock().now()
        age = (now - Time.from_msg(view.header.stamp)).nanoseconds * 1e-9
        age = max(0.0, age)
        lines = [
            'HEADLESS-STYLE VIEW - no RViz screenshot',
            f'source: /rviz_view (RViz panel)   frame: {view.header.frame_id}',
            f'controller: {view.view_controller}   projection: {view.projection}',
            f'viewport: {view.viewport_width}x{view.viewport_height} px   '
            f'aspect {view.aspect_ratio:.4f}',
            f'render:   {self.render_width}x{self.render_height} px (reduced)',
            f'fov_y:    {math.degrees(view.fov_y):.3f} deg   '
            f'clip {view.near_clip:.5f} .. {view.far_clip:.3f} m',
        ]
        if view.projection == 'orthographic':
            lines.append(f'ortho height: {view.ortho_height:.4f} m')
        lines += [
            f'eye:      {view.eye.x:+.6f} {view.eye.y:+.6f} {view.eye.z:+.6f} m',
            f'forward:  {view.forward.x:+.6f} {view.forward.y:+.6f} '
            f'{view.forward.z:+.6f}',
            f'up:       {view.up.x:+.6f} {view.up.y:+.6f} {view.up.z:+.6f}',
            '',
            f'robot pose source: TF {FIXED_FRAME} -> each URDF link',
            f'static scene: URDF visuals + 2x4 button platform + floor grid',
            f'message age: {age * 1000.0:.1f} ms',
        ]
        now_mono = time.monotonic()
        dt = now_mono - self.last_count
        if dt >= 1.0:
            self.rate = self.render_count / dt
            self.render_count = 0
            self.last_count = now_mono
        lines.append(
            f'render {self.rate:4.1f} Hz   camera driven only by /rviz_view')
        if self.scene_error:
            lines.append(f'scene error: {self.scene_error}')
        self.text.setPlainText('\n'.join(lines))

    def paint(self):
        canvas = QPixmap(self.image_label.size())
        canvas.fill(Qt.black)
        painter = QPainter(canvas)
        if self.pixmap is not None:
            scaled = self.pixmap.scaled(
                self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            x0 = (canvas.width() - scaled.width()) // 2
            y0 = (canvas.height() - scaled.height()) // 2
            painter.drawPixmap(x0, y0, scaled)
        else:
            painter.setPen(QPen(Qt.gray, 1))
            painter.drawText(
                canvas.rect(), Qt.AlignCenter, 'waiting for /rviz_view ...')
        painter.end()
        self.image_label.setPixmap(canvas)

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
    node = RvizViewNode()
    deadline = time.monotonic() + 10.0
    while node.robot_description is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.robot_description is None:
        print('rviz_view: no /robot_description after 10 s', file=sys.stderr)

    app = QApplication(argv)
    window = RvizViewWindow(node)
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
