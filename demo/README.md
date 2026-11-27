# Version H and Version I demo images

## Version H

`version_H_running.png` is a composite of two screenshots from the final
Version H run on ROS domain 86:

* left: the new clickable button-target window, after clicking **button 6**.
  It shows the derived tip target `(0.312, 0.025, 0.205) m` and the flange
  request `(0.312, 0.025, 0.285) m`, with `r = 0 deg`.
* right: the retained button-contact status window after the same click.
  Button **6** is red, confirming contact; the other buttons stay gray.

The target and status windows are separate interfaces.  The target window
sends one `/solve_flange_ik` request per click; the status window only reads
the tool-tip TF and never commands the robot.

## Version I

`version_I_running.png` is a composite from the Version I run on ROS domain
87:

* left: the live RViz viewport (the `RViz View Publisher` panel is in the
  RViz left dock, outside this crop).
* right: the separate low-resolution VTK window.  Its image and the printed
  eye/forward/up/FOV/clip values are produced from the `/rviz_view` message
  only; it is not an RViz screenshot.

The default view was 1425 x 889 in RViz and is re-rendered at 640 x 399 to
preserve the aspect ratio.  Pressing `Z` in the RViz viewport changed the
published eye to `(+5, +5, +7.0711)` m and the separate view followed on its
next timer tick, confirming the live parameter feed.
