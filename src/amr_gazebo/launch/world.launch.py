"""
월드만 열기 (로봇 없음)  -- PC

ros2 launch amr_gazebo world.launch.py                        # amr_test (지도 경기장)
ros2 launch amr_gazebo world.launch.py world:=warehouse_a     # 보관 창고
ros2 launch amr_gazebo world.launch.py world:=warehouse_b     # 스마트 물류센터

~/maps/gz_models 를 Gazebo 모델 검색 경로에 넣어서 model://amr_arena 를 찾게 함
"""
import os

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("amr_gazebo")
    world_file = PathJoinSubstitution([pkg, "worlds", [LaunchConfiguration("world"), ".sdf"]])

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="amr_test",
                              description="amr_test | warehouse_a | warehouse_b"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                                  os.path.expanduser("~/maps/gz_models")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={"gz_args": ["-r ", world_file],
                              "on_exit_shutdown": "true"}.items()),
    ])
