# Live camera/viewport state read from the current RViz view controller.
# The header frame is RViz's fixed frame, so eye/forward/up are expressed in
# that frame.  This message is published by the mg400_rviz_view panel plugin.

std_msgs/Header header

# View controller class, for example rviz_default_plugins/Orbit.
string view_controller

# "perspective" or "orthographic".
string projection

# Ogre camera pose in header.frame_id.
geometry_msgs/Vector3 eye
geometry_msgs/Vector3 forward
geometry_msgs/Vector3 up

# Vertical field of view in radians (perspective projection).
float64 fov_y
float64 near_clip
float64 far_clip

# Render viewport dimensions and derived aspect ratio.
uint32 viewport_width
uint32 viewport_height
float64 aspect_ratio

# Full vertical extent of the orthographic window; zero for perspective.
float64 ortho_height
