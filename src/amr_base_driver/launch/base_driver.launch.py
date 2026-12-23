import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("amr_base_driver")
    params_file = LaunchConfiguration("params_file")
    port = LaunchConfiguration("port")
    model = LaunchConfiguration("model")

    return LaunchDescription([
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(pkg, "config", "base_driver.yaml")),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("model", default_value="",
                              description="URDF/xacro 경로. 주면 robot_state_publisher 도 실행"),

        Node(package="amr_base_driver", executable="base_driver", name="amr_base_driver",
             output="screen", parameters=[params_file, {"port": port}]),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen",
             condition=IfCondition(PythonExpression(["'", model, "' != ''"])),
             parameters=[{"robot_description":
                          ParameterValue(Command(["xacro ", model]), value_type=str)}]),
    ])
