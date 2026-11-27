"""Version I: H wrist-camera view driven only by TF, with numbered buttons.

Version I retains this H camera/button view unchanged; it adds the separate
RViz-parameter view in ``rviz_view.py``.

The image is rendered locally from the URDF visual geometry plus the static 2x4
button platform.  Every robot pose is a tf2 lookup of the frames that
``robot_state_publisher`` publishes from the URDF and ``/joint_states`` - the
same values the telemetry window shows.  There is no Gazebo, no physics, no
joint command and no forward kinematics in this node: it only reads TF and
places the existing meshes.

Version H keeps the Version G billboard numbers (1..8) on every static button
so the camera image can be compared directly with the contact-status window.  The platform
is static scene geometry fixed in ``arm_frame_link_offset`` (see
``buttons_scene.py``); the same description, including the number labels, is
published as a MarkerArray for RViz.  The camera model (resolution and field
of view) is the wrist camera described in
``mg400_description/urdf/tool/camera.urdf.xacro`` (640x480, 90 deg horizontal
FOV).  The only extra math is the standard pinhole projection of
``mg400_tcp`` used to draw the crosshair and the pixel read-out.
"""

import math
import os
import re
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

import vtk
from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy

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

FIXED_FRAME = 'arm_frame_link_offset'
CAMERA_FRAME = 'mg400_camera_optical_frame'
TOOL_FRAME = 'mg400_tcp'
FLANGE_FRAME = 'mg400_end_effector_flange'

# camera.urdf.xacro defaults: fov=1.5708 rad, width=640, height=480
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
HORIZONTAL_FOV = 1.5708
FX = (IMAGE_WIDTH / 2.0) / math.tan(HORIZONTAL_FOV / 2.0)
FY = FX
CX = IMAGE_WIDTH / 2.0
CY = IMAGE_HEIGHT / 2.0

COLLADA_NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def quat_to_rpy(x, y, z, w):
    """Quaternion -> roll, pitch, yaw, with roll=0 at pitch +-90 deg."""
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    if abs(sinp) > 0.999999:
        r02 = 2.0 * (x * z + w * y)
        r12 = 2.0 * (y * z - w * x)
        yaw = math.atan2(r12, r02) if sinp > 0 else math.atan2(-r12, -r02)
        return 0.0, pitch, yaw
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def rpy_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def tf_matrix(translation, rotation):
    x, y, z, w = rotation
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    m = np.eye(4)
    m[:3, :3] = r
    m[:3, 3] = translation
    return m


def xyz_rpy_matrix(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = rpy_matrix(*rpy)
    m[:3, 3] = xyz
    return m


def read_collada(path):
    """Return [(points, triangles, rgb)] with the COLLADA node transforms baked in."""
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as exc:
        print(f'camera_view: cannot read {path}: {exc}', file=sys.stderr)
        return []

    colours = {}
    for effect in root.findall('.//c:library_effects/c:effect', COLLADA_NS):
        diffuse = effect.find('.//c:diffuse/c:color', COLLADA_NS)
        if diffuse is not None:
            colours[effect.get('id')] = tuple(
                float(v) for v in diffuse.text.split()[:3])
    material_colour = {}
    for material in root.findall('.//c:library_materials/c:material', COLLADA_NS):
        instance = material.find('c:instance_effect', COLLADA_NS)
        colour = (0.7, 0.7, 0.7)
        if instance is not None:
            colour = colours.get(instance.get('url').lstrip('#'), colour)
        material_colour[material.get('id')] = colour

    geometries = {}
    for geometry in root.findall('.//c:library_geometries/c:geometry', COLLADA_NS):
        positions = None
        for source in geometry.findall('.//c:source', COLLADA_NS):
            array = source.find('c:float_array', COLLADA_NS)
            if array is not None and source.get('id', '').endswith('-positions'):
                positions = np.array(
                    [float(v) for v in array.text.split()]).reshape(-1, 3)
        if positions is None:
            continue
        parts = []
        for triangles in geometry.findall('.//c:triangles', COLLADA_NS):
            inputs = triangles.findall('c:input', COLLADA_NS)
            offsets = {
                item.get('semantic'): int(item.get('offset', '0'))
                for item in inputs}
            stride = max(offsets.values()) + 1
            vertex_offset = offsets.get('VERTEX', 0)
            p = triangles.find('c:p', COLLADA_NS)
            indices = np.array([int(v) for v in p.text.split()])
            indices = indices.reshape(-1, stride)
            faces = indices[:, vertex_offset].reshape(-1, 3)
            material = triangles.get('material')
            parts.append((faces, material_colour.get(material, (0.7, 0.7, 0.7))))
        geometries[geometry.get('id')] = (positions, parts)

    result = []

    def walk(node, parent):
        matrix = parent
        local = node.find('c:matrix', COLLADA_NS)
        if local is not None:
            matrix = parent @ np.array(
                [float(v) for v in local.text.split()]).reshape(4, 4).T
        for instance in node.findall('c:instance_geometry', COLLADA_NS):
            key = instance.get('url').lstrip('#')
            if key not in geometries:
                continue
            positions, parts = geometries[key]
            points = np.hstack(
                [positions, np.ones((len(positions), 1))]) @ matrix.T
            points = points[:, :3]
            for faces, colour in parts:
                result.append((points, faces, colour))
        for child in node.findall('c:node', COLLADA_NS):
            walk(child, matrix)

    for node in root.findall('.//c:visual_scene/c:node', COLLADA_NS):
        walk(node, np.eye(4))
    return result


class CameraView(Node):
    def __init__(self):
        super().__init__('mg400_camera_view')
        self.robot_description = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            String, '/robot_description', self.on_description, qos)
        self.marker_pub = self.create_publisher(
            MarkerArray, buttons_scene.MARKER_TOPIC, 10)

    def on_description(self, msg):
        self.robot_description = msg.data

    def pose(self, frame, reference=FIXED_FRAME):
        tf = self.buffer.lookup_transform(reference, frame, Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        return (t.x, t.y, t.z), quat_to_rpy(q.x, q.y, q.z, q.w)

    def tool_in_camera(self):
        try:
            tf = self.buffer.lookup_transform(CAMERA_FRAME, TOOL_FRAME, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return t.x, t.y, t.z


def make_actor(points, faces, colour):
    poly = vtk.vtkPolyData()
    vtk_points = vtk.vtkPoints()
    vtk_points.SetData(numpy_to_vtk(points.astype(np.float64), deep=True))
    poly.SetPoints(vtk_points)
    cells = vtk.vtkCellArray()
    for face in faces:
        triangle = vtk.vtkTriangle()
        triangle.GetPointIds().SetId(0, int(face[0]))
        triangle.GetPointIds().SetId(1, int(face[1]))
        triangle.GetPointIds().SetId(2, int(face[2]))
        cells.InsertNextCell(triangle)
    poly.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.ComputePointNormalsOn()
    normals.SplittingOff()
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(normals.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*colour)
    actor.GetProperty().SetDiffuse(0.8)
    actor.GetProperty().SetAmbient(0.2)
    return actor


def make_primitive(geometry, colour):
    if geometry.find('box') is not None:
        size = [float(v) for v in geometry.find('box').get('size').split()]
        source = vtk.vtkCubeSource()
        source.SetXLength(size[0])
        source.SetYLength(size[1])
        source.SetZLength(size[2])
    elif geometry.find('cylinder') is not None:
        cylinder = geometry.find('cylinder')
        source = vtk.vtkCylinderSource()
        source.SetRadius(float(cylinder.get('radius')))
        source.SetHeight(float(cylinder.get('length')))
        source.SetResolution(32)
        source.SetCenter(0, 0, 0)
        # URDF cylinders are aligned with +Z; vtkCylinderSource uses +Y.
        transform = vtk.vtkTransform()
        transform.RotateX(90)
        aligned = vtk.vtkTransformPolyDataFilter()
        aligned.SetInputConnection(source.GetOutputPort())
        aligned.SetTransform(transform)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(aligned.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(*colour)
        actor.GetProperty().SetDiffuse(0.8)
        actor.GetProperty().SetAmbient(0.2)
        return actor
    elif geometry.find('sphere') is not None:
        source = vtk.vtkSphereSource()
        source.SetRadius(float(geometry.find('sphere').get('radius')))
        source.SetThetaResolution(24)
        source.SetPhiResolution(12)
    else:
        return None
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(source.GetOutputPort())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*colour)
    actor.GetProperty().SetDiffuse(0.8)
    actor.GetProperty().SetAmbient(0.2)
    return actor


def build_scene(urdf_text):
    """Create VTK actors for the URDF visuals.  Returns [(actor, link, origin)]."""
    from ament_index_python.packages import get_package_share_directory
    root = ET.fromstring(urdf_text)

    materials = {}
    for material in root.findall('material'):
        colour = material.find('color')
        if colour is not None:
            rgba = [float(v) for v in colour.get('rgba').split()]
            materials[material.get('name')] = tuple(rgba[:3])

    mesh_cache = {}
    actors = []
    for link in root.findall('link'):
        link_name = link.get('name')
        for visual in link.findall('visual'):
            origin = visual.find('origin')
            xyz = np.zeros(3)
            rpy = np.zeros(3)
            if origin is not None:
                if origin.get('xyz'):
                    xyz = np.array([float(v) for v in origin.get('xyz').split()])
                if origin.get('rpy'):
                    rpy = np.array([float(v) for v in origin.get('rpy').split()])
            visual_matrix = xyz_rpy_matrix(xyz, rpy)

            colour = (0.7, 0.7, 0.7)
            material = visual.find('material')
            if material is not None:
                inline = material.find('color')
                if inline is not None:
                    rgba = [float(v) for v in inline.get('rgba').split()]
                    colour = tuple(rgba[:3])
                elif material.get('name') in materials:
                    colour = materials[material.get('name')]

            geometry = visual.find('geometry')
            if geometry is None:
                continue
            mesh = geometry.find('mesh')
            if mesh is not None:
                filename = mesh.get('filename')
                if filename.startswith('package://'):
                    package, relative = filename[len('package://'):].split('/', 1)
                    filename = os.path.join(
                        get_package_share_directory(package), relative)
                if filename not in mesh_cache:
                    mesh_cache[filename] = read_collada(filename)
                scale = np.array([float(v) for v in (mesh.get('scale') or '1 1 1').split()])
                for points, faces, mesh_colour in mesh_cache[filename]:
                    actor = make_actor(points * scale, faces, mesh_colour)
                    actors.append((actor, link_name, visual_matrix))
            else:
                actor = make_primitive(geometry, colour)
                if actor is not None:
                    actors.append((actor, link_name, visual_matrix))
    return actors


class CameraWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle(
            'MG400 camera + 2x4 buttons  -  rendered at TF poses (no simulator)')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.setStyleSheet('background: #1e1e1e; color: #e6e6e6;')
        self.pixmap = None
        self.point = None
        self.render_count = 0
        self.last_count = time.monotonic()
        self.rate = 0.0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(4)

        self.image_label = QLabel('building the URDF scene ...')
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setFixedSize(IMAGE_WIDTH, IMAGE_HEIGHT)
        self.image_label.setStyleSheet('background: #000000;')
        layout.addWidget(self.image_label, 0)

        self.text = QPlainTextEdit()
        self.text.setReadOnly(True)
        self.text.setFont(QFont('DejaVu Sans Mono', 9))
        self.text.setMinimumHeight(260)
        self.text.setStyleSheet('background: #1e1e1e; border: none;')
        layout.addWidget(self.text, 1)

        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(0.86, 0.86, 0.86)
        self.ren_win = vtk.vtkRenderWindow()
        self.ren_win.SetOffScreenRendering(1)
        self.ren_win.SetSize(IMAGE_WIDTH, IMAGE_HEIGHT)
        self.ren_win.AddRenderer(self.ren)

        self.capture = vtk.vtkWindowToImageFilter()
        self.capture.SetInput(self.ren_win)
        self.capture.SetInputBufferTypeToRGB()

        self.actors = []
        self.scene_error = None
        try:
            self.actors = build_scene(node.robot_description)
        except Exception as exc:  # keep the window usable if a mesh is broken
            self.scene_error = str(exc)
            print(f'camera_view: scene build failed: {exc}', file=sys.stderr)
        for actor, _link, _origin in self.actors:
            self.ren.AddActor(actor)
        self.add_grid()
        self.add_fixture()
        self.add_button_labels()
        print(f'camera_view: {len(self.actors)} visual actors', flush=True)

        self.markers = buttons_scene.marker_array(FIXED_FRAME)
        self.marker_timer = QTimer(self)
        self.marker_timer.timeout.connect(self.publish_markers)
        self.marker_timer.start(1000)

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(66)  # 15 Hz, enough for the 10 Hz joint states
        self.resize(700, 820)

    def add_grid(self):
        for value in np.arange(-0.6, 0.61, 0.1):
            for start, end in [
                    ((value, -0.6, 0.0), (value, 0.6, 0.0)),
                    ((-0.6, value, 0.0), (0.6, value, 0.0))]:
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
        """Add the static platform/legs/buttons to the VTK scene."""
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
        """Render readable button numbers above the static button faces."""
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

    def publish_markers(self):
        if not rclpy.ok():
            return
        stamp = self.node.get_clock().now().to_msg()
        for marker in self.markers.markers:
            marker.header.stamp = stamp
        self.node.marker_pub.publish(self.markers)

    def update_camera(self):
        tf = self.node.buffer.lookup_transform(FIXED_FRAME, CAMERA_FRAME, Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        matrix = tf_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        position = matrix[:3, 3]
        forward = matrix[:3, :3] @ np.array([0.0, 0.0, 1.0])
        up = matrix[:3, :3] @ np.array([0.0, -1.0, 0.0])
        camera = self.ren.GetActiveCamera()
        camera.SetPosition(*position)
        camera.SetFocalPoint(*(position + forward))
        camera.SetViewUp(*up)
        camera.SetViewAngle(math.degrees(2.0 * math.atan((IMAGE_HEIGHT / 2.0) / FY)))
        camera.SetClippingRange(0.005, 3.0)

    def update_actors(self):
        matrices = {}
        for actor, link, origin in self.actors:
            if link not in matrices:
                try:
                    tf = self.node.buffer.lookup_transform(FIXED_FRAME, link, Time())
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

    def render(self):
        self.ren_win.Render()
        self.capture.Modified()
        self.capture.Update()
        image = self.capture.GetOutput()
        data = vtk_to_numpy(image.GetPointData().GetScalars())
        data = data.reshape(IMAGE_HEIGHT, IMAGE_WIDTH, 3)
        # OpenGL framebuffers are bottom-up; QImage expects top-down.
        data = np.ascontiguousarray(np.flipud(data))
        qimage = QImage(
            data.data, IMAGE_WIDTH, IMAGE_HEIGHT, IMAGE_WIDTH * 3,
            QImage.Format_RGB888)
        self.pixmap = QPixmap.fromImage(qimage.copy())

    def refresh(self):
        if not rclpy.ok():
            return
        try:
            self.update_actors()
            self.update_camera()
        except TransformException:
            self.point = None
            self.update_text(tf_ready=False)
            self.paint()
            return
        try:
            self.render()
            self.render_count += 1
        except Exception as exc:
            self.scene_error = str(exc)
            print(f'camera_view: render failed: {exc}', file=sys.stderr)
        self.update_text(tf_ready=True)
        self.paint()

    def update_text(self, tf_ready=True):
        if not tf_ready:
            self.text.setPlainText(
                'waiting for TF ...\n\n'
                'The camera pose comes from robot_state_publisher; start the '
                'display launch so /tf and /joint_states exist.')
            return
        lines = [
            f'source: URDF visuals + static button platform, camera = {CAMERA_FRAME}',
            f'        {FIXED_FRAME} (same frames and values as the telemetry window)',
            f'targets: {buttons_scene.BUTTON_ROWS}x{buttons_scene.BUTTON_COLUMNS} buttons, '
            f'platform {buttons_scene.PLATFORM_SIZE[0]:.2f}x'
            f'{buttons_scene.PLATFORM_SIZE[1]:.2f} m',
            f'         centre ({buttons_scene.PLATFORM_CENTER[0]:.2f}, '
            f'{buttons_scene.PLATFORM_CENTER[1]:.2f}, '
            f'{buttons_scene.PLATFORM_CENTER[2]:.2f}) m, '
            f'4 legs to z=0',
            'labels: buttons 1..8, same numbers as the contact status window',
            '',
        ]
        try:
            cam_xyz, cam_rpy = self.node.pose(CAMERA_FRAME)
            lines.append(
                f'camera optical in {FIXED_FRAME}: '
                f'x {cam_xyz[0]:+.4f}  y {cam_xyz[1]:+.4f}  z {cam_xyz[2]:+.4f} m')
            lines.append(
                f'                             roll {math.degrees(cam_rpy[0]):+.2f}  '
                f'pitch {math.degrees(cam_rpy[1]):+.2f}  '
                f'yaw {math.degrees(cam_rpy[2]):+.2f} deg')
            try:
                flange_xyz, _ = self.node.pose(FLANGE_FRAME)
                lines.append(
                    f'flange in {FIXED_FRAME}:       '
                    f'x {flange_xyz[0]:+.4f}  y {flange_xyz[1]:+.4f}  '
                    f'z {flange_xyz[2]:+.4f} m')
            except TransformException:
                pass
        except TransformException:
            lines.append('camera: no TF yet')

        tip = self.node.tool_in_camera()
        if tip is None:
            lines.append('tool tip: no TF yet')
            self.point = None
        else:
            if tip[2] > 0.0:
                u = FX * tip[0] / tip[2] + CX
                v = FY * tip[1] / tip[2] + CY
                self.point = (u, v)
                lines.append(
                    f'tool tip in camera:         '
                    f'X {tip[0]:+.4f}  Y {tip[1]:+.4f}  Z {tip[2]:+.4f} m')
                lines.append(
                    f'pinhole projection:         u {u:7.2f}  v {v:7.2f} px  '
                    f'(image {IMAGE_WIDTH}x{IMAGE_HEIGHT})')
            else:
                self.point = None
                lines.append(
                    f'tool tip in camera:         X {tip[0]:+.4f}  '
                    f'Y {tip[1]:+.4f}  Z {tip[2]:+.4f} m (behind camera)')

        lines.append(
            f'intrinsics:                 fx {FX:.2f}  fy {FY:.2f}  '
            f'cx {CX:.2f}  cy {CY:.2f}  (camera.urdf.xacro)')
        now = time.monotonic()
        dt = now - self.last_count
        if dt >= 1.0:
            self.rate = self.render_count / dt
            self.render_count = 0
            self.last_count = now
        lines.append('')
        lines.append(
            f'render {self.rate:4.1f} Hz   source: TF only, no Gazebo, '
            f'no joint commands')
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
            if self.point is not None:
                u, v = self.point
                sx = scaled.width() / IMAGE_WIDTH
                sy = scaled.height() / IMAGE_HEIGHT
                px, py = x0 + u * sx, y0 + v * sy
                if 0 <= px < canvas.width() and 0 <= py < canvas.height():
                    painter.setPen(QPen(Qt.green, 2))
                    painter.drawLine(int(px) - 12, int(py), int(px) + 12, int(py))
                    painter.drawLine(int(px), int(py) - 12, int(px), int(py) + 12)
                    painter.setPen(QPen(Qt.green, 1))
                    painter.drawText(int(px) + 16, int(py) - 6, 'tool tip')
        else:
            painter.setPen(QPen(Qt.gray, 1))
            painter.drawText(canvas.rect(), Qt.AlignCenter, 'waiting for TF ...')
        painter.end()
        self.image_label.setPixmap(canvas)

    def closeEvent(self, event):
        self.timer.stop()
        self.marker_timer.stop()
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
    node = CameraView()
    deadline = time.monotonic() + 10.0
    while node.robot_description is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.robot_description is None:
        print('camera_view: no /robot_description after 10 s', file=sys.stderr)

    app = QApplication(argv)
    window = CameraWindow(node)
    if geometry:
        match = re.fullmatch(r'(\d+)x(\d+)([+-]\d+)([+-]\d+)', geometry)
        if match:
            width, height, x, y = (int(v) for v in match.groups())
            window.setGeometry(x, y, width, height)
    window.show()
    app.exec_()
    window.timer.stop()
    window.marker_timer.stop()
    try:
        window.executor.shutdown(timeout_sec=1.0)
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
