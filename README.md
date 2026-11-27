# MG400 Version I - live RViz viewport parameters + separate re-render

ROS 2 Jazzy workspace for the Dobot MG400.  It is derived from the upstream
[HarvestX/MG400_ROS2](https://github.com/HarvestX/MG400_ROS2) ROS 2 port
(branch `experiment/jazzy`) of Dobot's original
[Dobot-Arm/MG400_ROS](https://github.com/Dobot-Arm/MG400_ROS) package.

Version I is a copy of Version H.  It keeps every H window and behaviour:
the numbered buttons, the separate clickable button-target window, the
button-contact status window, the xyzr tool-flange target GUI, the local IK
service, the wrist-camera/button render and the read-only telemetry.  There
is still no joint-state slider GUI, no Gazebo and no hardware command.

Version I adds one observation path and one independent view:

* a **live RViz viewport-parameter publisher** (a small RViz panel plugin),
* a **separate low-resolution VTK view** that re-renders the scene from only
  those published camera parameters,
* a **telemetry entry** showing the latest viewport parameters.

## What is new compared with Version H

* **`mg400_rviz_view/ViewPublisherPanel`** is a C++ RViz panel plugin.  RViz
  does not publish its interactive camera on a ROS topic, and the saved
  `.rviz` file only contains the view at save time.  The panel therefore
  reads the active Ogre camera from RViz's `ViewManager` every 100 ms and
  publishes `mg400_msgs/msg/RvizView` on `/rviz_view`.

* The **telemetry window** now has an `RViz viewport params` section showing
  the fixed frame, view controller, projection, viewport size, FOV, clipping
  range, and eye/forward/up vectors.  It is still read-only.

* **`mg400_rviz_view`** (the Python executable in `mg400_bringup`) opens a
  separate window with a low-resolution VTK render.  Its camera is set only
  from the `/rviz_view` message; it never takes a screenshot or copies the
  RViz framebuffer.

## Retained H interfaces

* **`mg400_button_target`** is a separate QWidget window:

  ```text
  Button targets

  robot arm / near
    1 2
    3 4
    5 6
    7 8
  far
  ```

  Clicking a numbered button:
  1. reads that button's centre x and y from `buttons_scene.py`,
  2. builds a tool-tip target at `(centre_x, centre_y, 0.205)` m with yaw 0,
  3. converts that tip target to the service's tool-flange target by
     subtracting the current `mg400_end_effector_flange -> mg400_tcp` TF
     translation,
  4. calls `/solve_flange_ik` once,
  5. reports the service result and asks the user to check the contact-status
     window.

* The **G contact-status window** shows each numbered button gray while
  clear and red while the tool tip is in contact.  It is separate from the
  clickable target window.

* The **G camera/RViz number labels** are retained so the physical button
  mapping can be checked visually.

* The **F xyzr target GUI** is retained: four sliders, Send, Set to current
  and refusal auto-reset.

## RViz viewport parameter feed

RViz2 has no built-in ROS topic for the current interactive camera.  The
`mg400_rviz_view/ViewPublisherPanel` class in the new `mg400_rviz_view` C++
package is loaded from the `Panels` list in `display.rviz`.  It appears as
`RViz View Publisher` in the left dock and can be collapsed; keep it loaded
so the feed continues.

The topic is:

```text
/rviz_view
mg400_msgs/msg/RvizView
10 Hz
```

The message contains:

| field | meaning |
| --- | --- |
| `header.frame_id` | RViz fixed frame; all vectors are expressed in it |
| `view_controller` | active controller class, normally `rviz_default_plugins/Orbit` |
| `projection` | `perspective` or `orthographic` |
| `eye` | camera position in the fixed frame, metres |
| `forward` | unit camera viewing direction |
| `up` | unit camera up vector |
| `fov_y` | vertical field of view, radians |
| `near_clip`, `far_clip` | Ogre camera clipping range, metres |
| `viewport_width`, `viewport_height` | current RViz render viewport, pixels |
| `aspect_ratio` | width / height |
| `ortho_height` | full vertical orthographic window, metres |

The values are observations only.  The panel never changes the RViz view.

## The low-resolution re-render

`mg400_rviz_view` subscribes to `/rviz_view` and `/robot_description`.  It
builds the same URDF visual actors as the H camera view, adds the static
2 x 4 button platform, numbers and a 1 m floor grid, and places the actors at
their TF poses in `arm_frame_link_offset`.

The camera is driven exclusively by the message:

```text
VTK camera position       <- eye
VTK focal point           <- eye + forward
VTK view up               <- up
VTK view angle            <- fov_y (converted to degrees)
VTK clipping range        <- near_clip .. far_clip
VTK projection            <- projection / ortho_height
```

The output keeps the RViz aspect ratio but is limited to at most 640 x 480,
so the default 1425 x 889 RViz viewport becomes 640 x 399.  If the RViz fixed
frame is changed away from `arm_frame_link_offset`, the camera pose is
transformed into `arm_frame_link_offset` with TF before rendering.  The
renderer is offscreen VTK followed by a QImage in its own Qt window; it does
not read the RViz window.

This is a geometric re-render, not a pixel-identical copy: the URDF meshes,
button platform and grid are recreated with VTK, and the RViz lighting and
any RViz-only display effects are approximated.  It is intended for checking
that the camera pose, projection, FOV and framing are understood correctly.

To inspect the feed manually:

```bash
source ws/install/setup.bash
ROS_DOMAIN_ID=87 ros2 topic hz /rviz_view
ROS_DOMAIN_ID=87 ros2 topic echo --once /rviz_view
```

If the `RViz View Publisher` panel is not loaded, or RViz is not running, the
separate view shows `waiting for /rviz_view` and the telemetry section shows
the same waiting state.

### Check performed in this workspace

With `display_camera.launch.py` running on ROS domain 87:

* `/rviz_view` published at about 10.0 Hz.
* The default Orbit view reported a 1425 x 889 viewport, 45 deg vertical FOV,
  `eye = (-0.2672, +1.1919, +0.5116)`, `forward = (+0.3132, -0.9169,
  -0.2474)` and `up = (+0.0800, -0.2341, +0.9689)`.  The separate render was
  640 x 399, preserving the 1.603 aspect ratio.
* Pressing `Z` in the RViz viewport reset the view and changed the published
  eye to `(+5.0, +5.0, +7.0711)`; the separate view followed that change on
  its next timer tick.  This confirms that it is driven by the live feed, not
  by a saved RViz configuration or a screenshot.

The two-window demo image is `demo/version_I_running.png`.

## Button numbering

The physical platform has four x positions (near the robot to far from it)
and two y positions.  The row index is the x index, 0..3; the column index is
the y index, 0..1.  The number is:

```text
number = 1 + 2 * x_index + y_index
```

This gives:

| x index | near/far | y = -0.025 m | y = +0.025 m |
| --- | --- | --- | --- |
| 0 | near | 1 | 2 |
| 1 | | 3 | 4 |
| 2 | | 5 | 6 |
| 3 | far | 7 | 8 |

In particular, the button at `(0.312, 0.025)` m in
`arm_frame_link_offset` is **button 6**.  The hint point
`(0.309, 0.024, 0.205)` m is within 7.5 mm of that centre and below the
surface, so `buttons_scene.contacts(0.309, 0.024, 0.205)` returns `[6]`.

## Deriving a clicked button target

The button centres come directly from `buttons_scene.numbered_button_centers()`.
For a button at `(x, y)` the H target interface uses:

```text
tip target:    x = button x
               y = button y
               z = 0.205 m     (PLATE_TOP; 8 mm below the button top 0.213)
               yaw = 0.0 rad

flange target: tip target - offset(flange -> tcp)
```

The offset is read from the existing TF frame `mg400_tcp`, not hardcoded.
At the normal tool pose it is approximately `(0, 0, -0.080)` m, so button 6
becomes:

```text
button 6 centre:       (0.312, 0.025) m
tip target:            (0.312, 0.025, 0.205) m, yaw 0
flange service target: (0.312, 0.025, 0.285) m, yaw 0
```

That is a flange target, because `/solve_flange_ik` solves the flange.  The
target window displays both the tip target and the derived flange xyzr
before the response.  Clicking a button sends exactly one request; buttons
are disabled while the request is in flight.

All eight button targets were checked against the running service; each was
reachable and returned `error_id = 0`.  Clicking button 6 requested the tip
target `(0.312, 0.025, 0.205)` and produced an actual tool-tip TF of
`(0.313, 0.025, 0.205)` m (within 1 mm of the centre and well inside the
7.5 mm contact radius); the status window showed button 6 red.

## Contact test and status window

The contact window uses the existing `mg400_tcp` tool tip and the rule from
Version G:

```text
BUTTON_TOP_Z = 0.213 m
BUTTON_RADIUS = 0.0075 m

touched when:
    tip.z < 0.213 m
    hypot(tip.x - button.x, tip.y - button.y) <= 0.0075 m
```

The test lives in `buttons_scene.contacts(x, y, z)`.  The status window
updates at 10 Hz, has no publishers, and never commands joints.  It is
intentionally separate from the clickable target window: the target window
sends, and the status window verifies the resulting contact.

## The xyzr target and IK service (retained from F/G)

The target is the **tool flange**, not the tool tip:

```text
arm_frame_link_offset -> mg400_end_effector_flange
```

| slider | meaning |
| --- | --- |
| x | flange x in `arm_frame_link_offset`, metres |
| y | flange y in `arm_frame_link_offset`, metres |
| z | flange z in `arm_frame_link_offset`, metres |
| r | flange yaw in `arm_frame_link_offset`, radians internally, shown in degrees |

The slider ranges are:

| value | range | resolution |
| --- | --- | --- |
| x, y | -0.500 .. +0.500 m | 1 mm |
| z | 0.000 .. 0.700 m | 1 mm |
| yaw | -180.0 .. +180.0 deg | 0.1 deg |

`mg400_flange_ik` uses the existing API:

```text
MG400IKUtil::InverseKinematics({x, y, z, yaw})
```

It converts the display-frame target into `mg400_origin_link` using the
fixed URDF transform `(-0.005, 0.0, 0.224)`, measures the small
ideal-model/URDF difference at the current pose with TF, calls the existing
IK, maps the four arm angles to eight URDF joints with
`JointHandler::getJointState`, and publishes `/joint_states` at 10 Hz.

The service is:

```text
/solve_flange_ik
```

Type: `mg400_msgs/srv/InverseSolution`.  `user` and `tool` are unused and
are set to 0.

| `error_id` | meaning |
| --- | --- |
| 0 | success; `j1..j4` are valid arm angles in radians |
| 18 | IK refused the target (outside workspace) |
| 1 | service not ready (no current TF) or invalid target |

On success the displayed robot moves.  On refusal the joints are unchanged.
The xyzr GUI resets its sliders to the current valid flange TF after a
refusal; the clickable button interface simply reports the refusal and
leaves the robot where it was.

## Build

```bash
./build.sh
```

This builds ten packages:

```text
mg400_common, mg400_msgs, mg400_description, mg400_interface,
mg400_flange_ik, mg400_plugin_base, mg400_plugin, mg400_node,
mg400_rviz_view, mg400_bringup
```

The `mg400` metapackage, `mg400_joy`, the upstream `mg400_rviz_plugin` and
`mg400_tools` are intentionally not included.  Version I does not need
Gazebo, `ros_gz_sim` or `ros_gz_bridge`.  The new `mg400_rviz_view` package is
only the small RViz panel plugin; it is not the upstream robot plugin.

Requires ROS 2 Jazzy (`/opt/ros/jazzy`), PyQt5, `numpy`, and the VTK Python
bindings (`python3-vtk9`; `import vtk` must work with `/usr/bin/python3`).

## Run

```bash
./run_I.sh
```

The display uses its own ROS domain by default:

* `ROS_DOMAIN_ID=87` - domain 0 carries the `mg400_ws` simulation; Versions
  A/B/C/D/E/F/G/H use 79/80/82/81/83/84/85/86.  Keeping I on 87 prevents its
  `/joint_states`/TF from mixing with another copy.

The equivalent command is:

```bash
source /opt/ros/jazzy/setup.bash
source ws/install/setup.bash
ROS_DOMAIN_ID=87 ros2 launch mg400_bringup display_camera.launch.py
```

The launch starts:

* `robot_state_publisher`,
* the `mg400_flange_ik` service, which publishes the initial zero
  `/joint_states`,
* RViz with the button MarkerArray (including number labels),
* the read-only telemetry window,
* the xyzr target GUI,
* the button contact status window,
* the clickable button target window,
* the camera/button window,
* the separate low-resolution `/rviz_view` re-render window.

The RViz panel plugin is loaded from `display.rviz`; it publishes
`/rviz_view` while RViz is running.

Only one copy should run on a domain: two I copies would both publish
`/joint_states`, and two services would have the same name.

## Windows

| window | initial geometry |
| --- | --- |
| RViz | full screen |
| camera + button platform | `700x820+240+30` |
| telemetry | `760x430+1060+30` |
| xyzr target | `580x420+1060+470` |
| button contact status | `270x420+1640+470` |
| clickable button targets | `220x520+8+470` |
| RViz-params low-resolution view | `640x650+980+390` |

The clickable target window is on the left; the contact status window remains
on the right.  Both are separate from the camera and from each other.  The
new view is also separate; because the desktop is already full of the H
windows, it initially overlaps the lower-right windows and can be moved or
closed independently.

## Initial values and current readings (retained from F/G)

At startup the service publishes zero joint positions.  Once TF is available,
the xyzr GUI reads `mg400_end_effector_flange` and sets its four sliders to
that pose.  `Set to current` reads the flange TF on demand.  A refusal in the
xyzr GUI leaves the joints unchanged and resets the sliders to the current
valid readings.

The clickable target window derives its target on each click, using the
current `flange -> tcp` TF offset, so it does not depend on the xyzr sliders.

## Relationship to the E camera and buttons

The camera window is still a local VTK render of the URDF visuals placed by
TF; it is not a camera sensor and there is no Gazebo.  The 2 x 4 button
platform is still static scene geometry, not a URDF link/joint.  The
platform is at `(0.30, 0.0, 0.20)` m with a 0.10 x 0.10 m plate, four legs to
z = 0, and eight red buttons; the same description, including the number
labels, is published on `/mg400_scene_markers` for RViz.

The Version I RViz-params window uses the same URDF visual geometry and button
platform, but its camera comes from `/rviz_view`; it is an independent VTK
render, not a screenshot of the RViz window.

There is still no hardware controller, no `/joint_commands` publisher and no
Gazebo in this version.  The xyzr service moves the displayed model by
publishing `/joint_states`.  Do not run this display's `/joint_states`
publisher against a real robot.

## Copyright

The MG400 description and the ROS 2 packages are Apache-2.0, copyright
HarvestX Inc. and the Dobot MG400 ROS contributors.  See `LICENSE`.
