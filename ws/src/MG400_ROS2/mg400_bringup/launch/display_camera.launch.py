"""Version I: Version H plus live RViz viewport params and a re-render.

Version I keeps the E camera + 2x4 button platform and the read-only
telemetry, and adds a separate low-resolution view driven only by the
current RViz camera parameters.  The retained H interfaces are:

* ``mg400_camera_view`` renders the URDF visual geometry at the poses
  published on /tf and looks through ``mg400_camera_optical_frame``,
* the camera window also renders the static 2x4 button platform, its
  numbers and publishes the same MarkerArray for RViz,
* ``mg400_xyzr_gui`` publishes one xyzr tool-flange target per Send click,
* ``mg400_flange_ik`` solves it with the existing ideal-model IK, or refuses;
  on success it publishes /joint_states so the displayed robot moves,
* ``mg400_button_status`` shows each of the eight buttons gray when clear
  and red while the tool tip is in contact,
* ``mg400_button_target`` derives a flange target from a clicked button
  centre and calls the same /solve_flange_ik service,
* the telemetry window remains read-only and still shows the tool tip row,
* ``mg400_rviz_view`` (Python) renders the URDF/button scene from the
  ``/rviz_view`` camera parameters published by the RViz panel plugin,
* the telemetry also displays those viewport parameters.

No Gazebo, no hardware controllers, no /joint_commands.  The camera image
and the numbers are driven by exactly the TF that the telemetry shows.

    ros2 launch mg400_bringup display_camera.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the display, telemetry, camera/button and RViz-params view."""
    bringup = FindPackageShare('mg400_bringup')

    display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'display_telemetry.launch.py'])),
    )

    camera = Node(
        package='mg400_bringup',
        executable='mg400_camera_view',
        name='mg400_camera_view',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('camera_geometry')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_geometry',
            default_value='700x820+240+30',
            description='Initial geometry of the camera view window'),
        display,
        camera,
    ])
