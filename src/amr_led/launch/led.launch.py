"""
[파이] ros2 launch amr_led led.launch.py
[PC]  ros2 launch amr_led led.launch.py backend:=console     (터미널 미리보기)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="spi"),
        Node(package="amr_led", executable="led_node", name="led_node", output="screen",
             parameters=[PathJoinSubstitution([FindPackageShare("amr_led"), "config", "led.yaml"]),
                         {"backend": LaunchConfiguration("backend")}]),
    ])
