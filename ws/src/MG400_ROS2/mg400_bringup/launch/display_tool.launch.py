"""Version A: stock MG400 kinematics + probe and wrist camera on the flange.

The robot description is generated from the same xacro as the stock display,
with only ``tool:=true`` added: the probe and camera are fixed links on
``mg400_end_effector_flange``.  No joint origin, axis or limit is changed, and
nothing is simulated; this is the original RViz pipeline plus the tool.

    ros2 launch mg400_bringup display_tool.launch.py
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
    """Launch rviz with the probe and the wrist camera attached."""
    bringup = FindPackageShare('mg400_bringup')

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'rsp.launch.py'])),
        # sim stays false: no Gazebo, no controllers
        launch_arguments={'tool': 'true'}.items(),
    )

    jsp = Node(
        package='mg400_node',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        on_exit=Shutdown(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'rviz.launch.py'])),
        launch_arguments=[
            ('package_name', 'mg400_bringup'),
            ('config_dir', 'rviz'),
            ('rviz_config', LaunchConfiguration('rviz_config')),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value='display.rviz',
                              description='RViz configuration file'),
        rsp,
        jsp,
        rviz,
    ])
