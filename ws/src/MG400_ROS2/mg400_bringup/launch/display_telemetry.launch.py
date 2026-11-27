"""Version I: Version H plus live RViz viewport params and a re-render.

Version I is a copy of Version H.  It keeps robot_state_publisher, RViz, the
read-only telemetry, the camera/button windows, the clickable button-target
window and the xyzr/IK interface.  It adds:

* ``mg400_rviz_view/ViewPublisherPanel`` - a small RViz panel plugin loaded
  by ``display.rviz``; it publishes the active Ogre camera, projection,
  clipping range and viewport size on ``/rviz_view`` at 10 Hz.
* ``mg400_rviz_view`` (Python) - a separate low-resolution VTK window that
  renders the same URDF/button scene from only those published camera
  parameters.  It is not an RViz screenshot.
* the telemetry window now shows the latest ``/rviz_view`` values.

The retained H interfaces are:

* ``mg400_button_target`` - eight buttons in the top-down 4 x 2 layout.
  Clicking one derives a tool-tip target at that button's centre, subtracts
  the current flange-to-tip TF offset to make the service's flange target,
  and calls ``/solve_flange_ik`` once.  The existing contact-status window
  lets the user verify that the clicked button is touched.
* ``mg400_button_status`` - a top-down 4 x 2 grid showing each numbered
  button gray when clear and red when the tool tip is in contact.
* ``mg400_xyzr_gui`` - four sliders (x, y, z, yaw) for the tool flange, a
  one-shot Send button and a Set to current button.
* ``mg400_flange_ik`` - the existing ideal-model IK service, which either
  publishes eight URDF joint positions or refuses.

The service target is the FLANGE (not the tool tip), expressed in
``arm_frame_link_offset``; ``r`` is yaw.  The RViz camera is read in the
fixed frame; the re-render transforms it to ``arm_frame_link_offset`` if the
RViz fixed frame is changed.

    ros2 launch mg400_bringup display_camera.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the display, telemetry, camera, xyzr, targets, status and view."""
    bringup = FindPackageShare('mg400_bringup')

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'rsp.launch.py'])),
        launch_arguments={'tool': 'true'}.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'rviz.launch.py'])),
        launch_arguments=[
            ('package_name', 'mg400_bringup'),
            ('config_dir', 'rviz'),
            ('rviz_config', 'display.rviz'),
        ],
    )

    telemetry = Node(
        package='mg400_bringup',
        executable='mg400_telemetry',
        name='mg400_telemetry',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('telemetry_geometry')],
    )

    ik_service = Node(
        package='mg400_flange_ik',
        executable='flange_ik_service',
        name='mg400_flange_ik',
        output='screen',
    )

    xyzr_gui = Node(
        package='mg400_bringup',
        executable='mg400_xyzr_gui',
        name='mg400_xyzr_gui',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('xyzr_geometry')],
        on_exit=Shutdown(),
    )

    button_status = Node(
        package='mg400_bringup',
        executable='mg400_button_status',
        name='mg400_button_status',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('button_status_geometry')],
    )

    button_target = Node(
        package='mg400_bringup',
        executable='mg400_button_target',
        name='mg400_button_target',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('button_target_geometry')],
    )

    rviz_view = Node(
        package='mg400_bringup',
        executable='mg400_rviz_view',
        name='mg400_rviz_view',
        output='screen',
        arguments=['-geometry', LaunchConfiguration('rviz_view_geometry')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'telemetry_geometry',
            default_value='760x430+1060+30',
            description='Initial geometry of the telemetry window'),
        DeclareLaunchArgument(
            'xyzr_geometry',
            default_value='580x420+1060+470',
            description='Initial geometry of the xyzr target window'),
        DeclareLaunchArgument(
            'button_status_geometry',
            default_value='270x420+1640+470',
            description='Initial geometry of the button contact window'),
        DeclareLaunchArgument(
            'button_target_geometry',
            default_value='220x520+8+470',
            description='Initial geometry of the clickable button target window'),
        DeclareLaunchArgument(
            'rviz_view_geometry',
            default_value='640x650+980+390',
            description='Initial geometry of the RViz-params low-resolution view'),
        rsp,
        ik_service,
        rviz,
        telemetry,
        xyzr_gui,
        button_status,
        button_target,
        rviz_view,
    ])
