"""Static 2x4 button platform used by Versions E, F, G and H.

This is scene geometry only.  It is fixed in ``arm_frame_link_offset`` and is
not part of the robot description, the TF tree or the kinematics: no link,
joint or controller is added.  The camera window renders it with VTK and the
same description is published as a MarkerArray for RViz, so both views show
exactly the same platform.

Version G/H numbers the buttons for the top-down view and provides the
contact test used by the button-status window; Version H also uses the
numbered centres for its clickable target window:

    robot arm
     1 2
     3 4
     5 6
     7 8

The four physical rows are the four x positions (near -> far) and the two
columns are the two y positions (negative -> positive).  The numbering is
therefore ``1 + 2 * x_index + y_index``.  In particular the button at
``(0.312, 0.025)`` is number 6.

Layout (metres, in ``arm_frame_link_offset``):

* platform centre (0.30, 0.00, 0.20), plate 0.10 x 0.10 x 0.01,
* four 4 mm legs from the plate corners down to the ground (z = 0),
* 2 rows x 4 columns of buttons, evenly spaced, on the plate top.
"""

import math

from visualization_msgs.msg import Marker, MarkerArray

PLATFORM_CENTER = (0.30, 0.00, 0.20)
PLATFORM_SIZE = (0.10, 0.10, 0.01)
PLATE_TOP = PLATFORM_CENTER[2] + PLATFORM_SIZE[2] / 2.0

LEG_OFFSET = 0.04
LEG_RADIUS = 0.004
LEG_HEIGHT = PLATFORM_CENTER[2] - PLATFORM_SIZE[2] / 2.0

BUTTON_COLUMNS = 4
BUTTON_ROWS = 2
BUTTON_SPACING_X = 0.024
BUTTON_SPACING_Y = 0.050
BUTTON_BASE_RADIUS = 0.010
BUTTON_BASE_HEIGHT = 0.002
BUTTON_RADIUS = 0.0075
BUTTON_HEIGHT = 0.006

# Top of the red button cylinder: the "button surface" for contact detection.
BUTTON_TOP_Z = PLATE_TOP + BUTTON_BASE_HEIGHT + BUTTON_HEIGHT

# Contact is tested in the button's plane: the tool tip is below the surface
# and inside this radius around the button centre.
BUTTON_CONTACT_RADIUS = BUTTON_RADIUS

COLOR_PLATFORM = (0.72, 0.72, 0.72)
COLOR_LEG = (0.24, 0.24, 0.24)
COLOR_BUTTON_BASE = (0.04, 0.04, 0.04)
COLOR_BUTTON = (0.92, 0.20, 0.10)

MARKER_TOPIC = '/mg400_scene_markers'
MARKER_NS = 'mg400_fixture'
BUTTON_LABEL_NS = 'mg400_button_labels'


def button_centers():
    """Yield (column, row, x, y) for the evenly spaced 2x4 button grid."""
    cx, cy, _ = PLATFORM_CENTER
    for row in range(BUTTON_ROWS):
        y = cy + (row - (BUTTON_ROWS - 1) / 2.0) * BUTTON_SPACING_Y
        for column in range(BUTTON_COLUMNS):
            x = cx + (column - (BUTTON_COLUMNS - 1) / 2.0) * BUTTON_SPACING_X
            yield column, row, x, y


def button_number(column, row):
    """Top-down number: 1..8, with button 6 at column 2, row 1."""
    return 1 + 2 * column + row


def numbered_button_centers():
    """Yield (number, column, row, x, y) in the top-down order."""
    for column, row, x, y in button_centers():
        yield button_number(column, row), column, row, x, y


def contacts(x, y, z):
    """Return the sorted button numbers touched by a tool tip at ``(x, y, z)``.

    A button is touched when the tip is below the top surface of the red
    button and its xy projection is inside the button's circular face.
    """
    if z >= BUTTON_TOP_Z:
        return []

    touched = []
    for number, _column, _row, center_x, center_y in numbered_button_centers():
        if math.hypot(x - center_x, y - center_y) <= BUTTON_CONTACT_RADIUS:
            touched.append(number)
    return sorted(touched)


def primitives():
    """Flat description of every static object: boxes and vertical cylinders."""
    yield {
        'kind': 'box',
        'center': PLATFORM_CENTER,
        'size': PLATFORM_SIZE,
        'color': COLOR_PLATFORM,
    }
    for sign_x in (-1.0, 1.0):
        for sign_y in (-1.0, 1.0):
            yield {
                'kind': 'cylinder',
                'center': (
                    PLATFORM_CENTER[0] + sign_x * LEG_OFFSET,
                    PLATFORM_CENTER[1] + sign_y * LEG_OFFSET,
                    LEG_HEIGHT / 2.0,
                ),
                'radius': LEG_RADIUS,
                'height': LEG_HEIGHT,
                'color': COLOR_LEG,
            }
    for _column, _row, x, y in button_centers():
        yield {
            'kind': 'cylinder',
            'center': (x, y, PLATE_TOP + BUTTON_BASE_HEIGHT / 2.0),
            'radius': BUTTON_BASE_RADIUS,
            'height': BUTTON_BASE_HEIGHT,
            'color': COLOR_BUTTON_BASE,
        }
        yield {
            'kind': 'cylinder',
            'center': (
                x, y,
                PLATE_TOP + BUTTON_BASE_HEIGHT + BUTTON_HEIGHT / 2.0),
            'radius': BUTTON_RADIUS,
            'height': BUTTON_HEIGHT,
            'color': COLOR_BUTTON,
        }


def marker_array(frame_id):
    """MarkerArray for RViz, matching primitives() one-for-one."""
    array = MarkerArray()
    for index, primitive in enumerate(primitives()):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.ns = MARKER_NS
        marker.id = index
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.pose.position.x = primitive['center'][0]
        marker.pose.position.y = primitive['center'][1]
        marker.pose.position.z = primitive['center'][2]
        red, green, blue = primitive['color']
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        marker.color.a = 1.0
        if primitive['kind'] == 'box':
            marker.type = Marker.CUBE
            marker.scale.x, marker.scale.y, marker.scale.z = primitive['size']
        else:
            marker.type = Marker.CYLINDER
            diameter = primitive['radius'] * 2.0
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = primitive['height']
        array.markers.append(marker)

    for number, _column, _row, x, y in numbered_button_centers():
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.ns = BUTTON_LABEL_NS
        marker.id = number
        marker.action = Marker.ADD
        marker.type = Marker.TEXT_VIEW_FACING
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = BUTTON_TOP_Z + 0.012
        marker.pose.orientation.w = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.scale.z = 0.012
        marker.text = str(number)
        array.markers.append(marker)
    return array
