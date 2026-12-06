"""robot_state_publisher: publishes the URDF and generates the static sensor TFs.

The wheel joint angles come from ugv_base_node's /joint_states topic.
robot_config: geometry file (default: this package's config/robot.yaml).
xacro_file:   URDF to build (default: urdf/ugv.urdf.xacro). A robot can wrap
              ugv.urdf.xacro in its own file, e.g. to add a <ros2_control> block;
              it gets robot_config:= too.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_xacro = PathJoinSubstitution(
        [FindPackageShare('ugv_description'), 'urdf', 'ugv.urdf.xacro'])
    xacro_file = LaunchConfiguration('xacro_file')

    default_config = PathJoinSubstitution(
        [FindPackageShare('ugv_description'), 'config', 'robot.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('robot_config', default_value=default_config),
        DeclareLaunchArgument('xacro_file', default_value=default_xacro),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', xacro_file, ' robot_config:=',
                             LaunchConfiguration('robot_config')]), value_type=str),
            }],
        ),
    ])
