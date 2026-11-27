# MG400 Version H — Multi-Instance Headless Environments and Side Camera

**Status:** Reference plan only. Not implemented. H code is unchanged; this file is the only addition.

**Date:** 2026-10-23

**Target workspace:** `/home/ubuntu/Downloads/mg400_versions/MG400_version_H`

**Goal:** make one launchable, instance-scoped MG400 environment that can be spawned several times without shared ROS names, TF frames, service endpoints, joint-state publishers, or camera topics. Add a headless camera stream and a side-by-side camera viewer.

---

## 1. Current H architecture and blockers

H currently launches:

- `robot_state_publisher`
- `mg400_flange_ik`
- RViz
- telemetry window
- xyzr slider GUI
- button contact-status window
- clickable button-target window
- local VTK camera window

Current global names:

| Item | Current name |
|---|---|
| IK service | `/solve_flange_ik` |
| Joint state output | `/joint_states` |
| Robot description input | `/robot_description` |
| Scene markers | `/mg400_scene_markers` |
| Base frame | `arm_frame_link_offset` |
| Flange frame | `mg400_end_effector_flange` |
| Tool tip frame | `mg400_tcp` |
| Camera frame | `mg400_camera_optical_frame` |
| Default ROS domain | `86` |

Problems for multiple instances:

1. Absolute service/topic names collide.
2. Every IK service publishes to the same `/joint_states`.
3. TF frame IDs are identical in a shared domain.
4. Every instance opens GUI windows; there is no headless mode.
5. The camera is a local Qt/VTK window with no image publisher.
6. The camera publishes only `/mg400_scene_markers`; there is no `/camera/image_raw`.
7. The button status is geometric tool-tip contact, not a physical button sensor.
8. H is a kinematic display, not Gazebo physics and not a real hardware controller.

`/solve_flange_ik` also depends on current robot TF from `robot_state_publisher`. It is not a self-contained IK service by itself.

---

## 2. Recommended architecture

### Recommended default

> **One ROS domain for a group of instances, one namespace plus one TF frame prefix per instance, and one external camera viewer.**

Example:

```text
Instance sim_01
  namespace:     /sim_01
  frame prefix:  s01_
  service:       /sim_01/solve_flange_ik
  joint states:  /sim_01/joint_states
  TF:            /sim_01/tf, /sim_01/tf_static
  wrist camera:  /sim_01/camera/wrist/image_raw
  side camera:   /sim_01/camera/side/image_raw
  frames:        s01_arm_frame_link_offset
                 s01_mg400_end_effector_flange
                 s01_mg400_tcp
                 s01_mg400_camera_optical_frame

Instance sim_02
  namespace:     /sim_02
  frame prefix:  s02_
  service:       /sim_02/solve_flange_ik
  ...
```

This lets one viewer subscribe to all camera streams.

### Hard-isolation alternative

> **One ROS domain per instance.**

This is the strongest isolation but creates a viewer problem: one ROS 2 subscriber cannot directly see topics from multiple domains. Options:

- one viewer process per domain,
- or a `domain_bridge` that copies every camera stream into a common viewer domain.

For this project, namespace + frame prefix in one domain is the recommended starting point.

---

## 3. Required naming and parameterization changes

Namespaces only work if there are no hardcoded absolute names.

### 3.1 IK service

Current:

```text
/solve_flange_ik
/joint_states
```

Planned:

- service: relative `solve_flange_ik`
- output: relative `joint_states`
- parameterize:
  - `base_frame`
  - `flange_frame`
  - `tcp_frame`
  - `service_name`
  - `joint_state_topic`

With namespace `/sim_01` the effective names become:

```text
/sim_01/solve_flange_ik
/sim_01/joint_states
```

The service must no longer publish the absolute `/joint_states`.

### 3.2 Python nodes

These files currently use absolute names and must be audited:

- `mg400_bringup/mg400_bringup/xyzr_gui.py`
- `mg400_bringup/mg400_bringup/button_target_gui.py`
- `mg400_bringup/mg400_bringup/telemetry_gui.py`
- `mg400_bringup/mg400_bringup/camera_view.py`
- `mg400_bringup/mg400_bringup/button_status_gui.py`
- `mg400_bringup/mg400_bringup/buttons_scene.py`

Known absolute references:

```text
/solve_flange_ik
/joint_states
/joint_commands
/robot_description
/mg400_scene_markers
```

Headless instances can disable most of these GUIs, but any GUI that remains available per instance must accept namespace and frame parameters.

### 3.3 TF frame prefix

The URDF already supports a `prefix` xacro argument. `rsp.launch.py` currently does not expose it.

Planned change:

- add a `prefix` launch argument to `rsp.launch.py`;
- pass it to `mg400.urdf.xacro`;
- parameterize every frame lookup in the IK service, camera, telemetry, button status, button target, and xyzr GUI.

Example frames with prefix `s01_`:

```text
s01_arm_frame_link_offset
s01_mg400_end_effector_flange
s01_mg400_tcp
s01_mg400_camera_optical_frame
```

Why prefix the frames even though `/tf` is namespaced:

- keeps TF IDs unambiguous in logs, RViz, and external tools;
- avoids accidental global `/tf` subscriptions mixing frames;
- makes multi-instance debugging much easier.

### 3.4 Scene markers

Current `buttons_scene.MARKER_TOPIC` is:

```text
/mg400_scene_markers
```

Planned:

```text
mg400_scene_markers       # relative; becomes /sim_01/mg400_scene_markers
```

The marker frame ID must also use the instance prefix.

---

## 4. Self-contained instance launch

Add a headless launch, planned name:

```text
mg400_bringup/launch/sim_instance.launch.py
```

Planned arguments:

```text
namespace
frame_prefix
instance_id
enable_wrist_camera
enable_side_camera
enable_gui
initial_joint_state
```

Headless default starts only:

- `robot_state_publisher`
- `mg400_flange_ik`
- headless camera renderer
- scene marker publisher, if needed

It must not start:

- RViz
- telemetry GUI
- xyzr GUI
- button status GUI
- button target GUI
- any Qt window

The IK service still needs `robot_state_publisher` and TF. “Self-contained” means the launch starts the whole instance stack, not that the IK service works with no robot state.

If a single deployment unit is desired later, the whole instance can run in one container or supervisor process. The ROS nodes can remain separate processes.

---

## 5. Headless camera plan

The current camera is a **wrist camera GUI**, not a ROS camera sensor. It renders URDF visuals locally with VTK and shows the result in a Qt label. It has no image publisher and no photo service.

### 5.1 Split renderer and GUI

Refactor `camera_view.py` into:

1. **Scene/render core**
   - Builds the VTK scene.
   - Uses TF for robot and camera poses.
   - Does not require Qt for the headless path.

2. **Optional desktop GUI**
   - Keeps the current H camera window behavior.
   - Used only in GUI mode.

3. **Headless camera node**
   - Renders offscreen.
   - Publishes images.

Planned executable:

```text
mg400_camera_render
```

Planned topics per instance:

```text
/sim_01/camera/wrist/image_raw
/sim_01/camera/wrist/camera_info
/sim_01/camera/wrist/image_raw/compressed

/sim_01/camera/side/image_raw
/sim_01/camera/side/camera_info
/sim_01/camera/side/image_raw/compressed
```

Use `sensor_msgs/msg/Image` and `sensor_msgs/msg/CameraInfo`. If `image_transport` is available, publish compressed images as well.

Parameters:

```text
camera_frame
image_width
image_height
publish_rate
camera_name
```

### 5.2 Offscreen rendering

For a truly headless machine, the renderer must work without a visible X display.

Preferred:

- VTK offscreen rendering with EGL or OSMesa:
  - `vtkRenderWindow.SetOffScreenRendering(1)`
  - no Qt window

Fallback:

- `xvfb-run` per instance:
  - still visually headless
  - uses a virtual X server
  - less clean but often more portable

Resolution and rate should be configurable. Multiple 640x480 renders at 10–15 Hz can be CPU-heavy. Use compressed images for the viewer and lower the rate when no viewer is active if needed.

### 5.3 Wrist camera vs fixed side camera

The existing camera is mounted near the tool (`mg400_camera_optical_frame`). It looks down the tool axis and is useful for button contact.

If “camera view of the environment by the side” means a fixed external view, add a **side camera**:

- camera pose fixed in `arm_frame_link_offset` or a world frame;
- looks at the platform centre and robot;
- renders the same VTK scene;
- publishes its own image topic.

Both cameras can share the scene graph and differ only in their VTK camera pose.

### 5.4 Camera viewer

Add a separate viewer process, planned name:

```text
mg400_camera_viewer
```

Recommended behavior:

- Qt window with a grid or tabs.
- One tile per instance.
- Subscribe to each instance’s side camera, wrist camera, or both.
- Label tiles with the instance name.
- Show image status/staleness.
- Optional controls: pause, fit, full-screen, select camera.

Example layout:

```text
+----------------+----------------+
| sim_01 side    | sim_02 side    |
| camera image   | camera image   |
+----------------+----------------+
| sim_01 wrist   | sim_02 wrist   |
+----------------+----------------+
```

The viewer is not part of the headless environment. It can run on a workstation while the environments run on the same host or a headless server.

If instances use separate ROS domains, use `domain_bridge` or one viewer per domain.

---

## 6. Multi-instance orchestration

Planned command pattern:

```bash
ros2 launch mg400_bringup sim_instance.launch.py \
  namespace:=/sim_01 \
  frame_prefix:=s01_ \
  enable_wrist_camera:=true \
  enable_side_camera:=true \
  enable_gui:=false
```

Second instance:

```bash
ros2 launch mg400_bringup sim_instance.launch.py \
  namespace:=/sim_02 \
  frame_prefix:=s02_ \
  enable_wrist_camera:=true \
  enable_side_camera:=true \
  enable_gui:=false
```

External clients call:

```text
/sim_01/solve_flange_ik
/sim_02/solve_flange_ik
```

Each instance owns its own:

```text
/sim_NN/joint_states
/sim_NN/tf
/sim_NN/robot_description
/sim_NN/mg400_scene_markers
/sim_NN/camera/*/image_raw
```

The service target remains the tool flange, not the tool tip. Button targets still derive:

```text
tip target:    (button_x, button_y, 0.205)
flange target: tip target - current flange-to-tcp TF offset
```

with the instance-prefixed frames.

If separate domains are chosen:

```bash
ROS_DOMAIN_ID=101 ros2 launch ... namespace:=/sim_01 ...
ROS_DOMAIN_ID=102 ros2 launch ... namespace:=/sim_02 ...
```

Each domain is fully isolated, but the viewer needs a bridge or one viewer per domain.

---

## 7. Controller and joint-state considerations

H currently has no `ros2_control` controller manager. Its only joint publisher is the IK service’s `/joint_states`.

If controllers are added later:

- namespace the controller manager;
- namespace controller topics and services;
- use unique controller names;
- keep each instance’s `/clock` separate;
- never use absolute `/joint_states`, `/joint_commands`, or controller service names.

For the current H display, the critical output is:

```text
/sim_NN/joint_states
```

and the critical input TF chain is under `/sim_NN/tf`.

---

## 8. Implementation phases

### Phase 0 — Audit and decisions

- [ ] Freeze the current H archive as the baseline.
- [ ] Decide shared domain + namespaces vs separate domains.
- [ ] Decide whether frame prefixes are mandatory.
- [ ] Decide whether the side view means wrist camera, fixed side camera, or both.
- [ ] Decide viewer platform: Qt, web, or RViz-like.

### Phase 1 — Remove global names

- [ ] Change IK service and joint-state topic to relative names.
- [ ] Parameterize all frame names.
- [ ] Make `/robot_description` relative.
- [ ] Make `/mg400_scene_markers` relative.
- [ ] Make GUI service/topic names configurable.
- [ ] Add `prefix` support to `rsp.launch.py`.
- [ ] Add `namespace`/`frame_prefix` launch arguments.

### Phase 2 — Headless instance launch

- [ ] Add `sim_instance.launch.py`.
- [ ] Disable RViz and all Qt windows by default.
- [ ] Verify RSP + IK service work with namespace and prefix.
- [ ] Verify service name and joint-state topic are instance-scoped.

### Phase 3 — Camera renderer

- [ ] Extract the scene/render core from `camera_view.py`.
- [ ] Add headless offscreen VTK rendering.
- [ ] Publish `Image` and `CameraInfo`.
- [ ] Add optional compressed images.
- [ ] Add fixed side camera pose.
- [ ] Verify operation with no `DISPLAY`.

### Phase 4 — Viewer

- [ ] Add `mg400_camera_viewer`.
- [ ] Subscribe to multiple instance camera topics.
- [ ] Add tile layout and instance labels.
- [ ] Handle missing/stale images.
- [ ] Test same-domain multi-instance viewing.

### Phase 5 — Orchestration

- [ ] Add a launcher for N instances.
- [ ] Generate namespaces and frame prefixes automatically.
- [ ] Optionally assign separate domains.
- [ ] Document external Python service endpoints.

### Phase 6 — Isolation and regression tests

- [ ] Start two instances.
- [ ] Call `/sim_01/solve_flange_ik`; verify only sim_01 moves.
- [ ] Verify sim_02 TF and joint states do not change.
- [ ] Verify no bare global endpoints remain.
- [ ] Verify two camera streams.
- [ ] Verify viewer tiles.
- [ ] Re-run single-instance H GUI behavior if retained.

---

## 9. Acceptance criteria

A successful implementation must satisfy all of these:

1. Two or more instances can run at the same time.
2. Each instance has a unique service endpoint.
3. Each instance has a unique joint-state topic.
4. Each instance has unique TF frames and TF topics.
5. Calling one instance’s IK service does not move any other instance.
6. No instance publishes an unnamespaced global service or topic.
7. Each instance exposes a camera image without opening a GUI.
8. A side viewer can display at least two instances simultaneously.
9. The headless instance starts with no display server.
10. Single-instance GUI mode remains available as an optional mode.

---

## 10. Tests planned later

### Endpoint test

```bash
ros2 service list | grep solve_flange_ik
ros2 topic list | grep joint_states
ros2 node list
```

Expected:

```text
/sim_01/solve_flange_ik
/sim_02/solve_flange_ik
/sim_01/joint_states
/sim_02/joint_states
```

No bare `/solve_flange_ik` or `/joint_states`.

### TF test

```text
/sim_01/tf
/sim_02/tf
```

Frames:

```text
s01_mg400_tcp
s02_mg400_tcp
```

Call `/sim_01/solve_flange_ik`, then check only `s01_mg400_tcp` changed.

### Camera test

```text
/sim_01/camera/side/image_raw
/sim_02/camera/side/image_raw
```

Both images must update independently in the viewer.

### Headless test

```bash
DISPLAY= ros2 launch mg400_bringup sim_instance.launch.py ...
```

The stack must still start; the camera renderer must use offscreen VTK or Xvfb.

### Cross-talk test

Call `/sim_02/solve_flange_ik`, then confirm:

- sim_01 joint states unchanged;
- sim_01 TF unchanged;
- sim_01 camera scene unchanged;
- sim_02 camera and TF changed.

---

## 11. Risks and likely failure points

### Highest risk

A forgotten absolute name. One global `/joint_states`, `/solve_flange_ik`, or `/robot_description` can defeat the whole isolation design.

### TF risk

Topic namespaces alone do not rename frame IDs. If frames are not prefixed, shared-domain debugging can become ambiguous, and any global `/tf` subscriber can mix instances.

### Camera risk

Headless VTK may need EGL/OSMesa or Xvfb. Multiple renders may consume significant CPU/GPU. Camera frame synchronization and bandwidth must be considered.

### Scope risk

H is kinematic, not physics. If true physics, collisions, or hardware controllers are required, that is a larger Gazebo/`ros2_control` project, not just a namespace refactor.

### Viewer risk

Separate ROS domains make a single viewer harder. Shared domain + namespaces is the simpler viewer path.

---

## 12. Open decisions

1. Shared domain + namespaces, or one domain per instance?
2. Mandatory frame prefixes, or only namespaces?
3. Wrist camera only, fixed side camera only, or both?
4. Viewer as a Qt app, a web app, or RViz-based?
5. How many simultaneous instances must be supported?
6. What camera resolution and frame rate are acceptable?
7. Do you need true physics later, or only this kinematic display?
8. Should the current H GUI windows remain available as a legacy mode?

---

## 13. Recommended first increment

The smallest useful first step is:

1. Add namespace and frame-prefix parameters to the existing stack.
2. Make `/solve_flange_ik`, `/joint_states`, `/robot_description`, and scene markers relative.
3. Launch two headless instances and verify service/TF isolation.
4. Only then add the headless camera publisher and side viewer.

Do the isolation work before the camera, because it determines every topic and frame name the camera and viewer will use.
