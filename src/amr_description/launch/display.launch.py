"""RViz check for the AMR description.

ros2 launch amr_description display.launch.py
ros2 launch amr_description display.launch.py use_mesh:=false   # boxes/cylinders only
ros2 launch amr_description display.launch.py gui:=false        # no joint slider window
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('amr_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'amr.urdf.xacro'])
    rviz_file = PathJoinSubstitution([pkg, 'rviz', 'display.rviz'])

    use_mesh = LaunchConfiguration('use_mesh')
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_mesh:=', use_mesh]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_mesh', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            condition=IfCondition(gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            condition=UnlessCondition(gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
        ),
    ])
