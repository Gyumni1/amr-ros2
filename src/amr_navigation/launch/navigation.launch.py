"""
지도 + AMCL(위치 추정) + Nav2 + RViz  -- PC 에서 실행

[파이] ros2 launch amr_bringup robot.launch.py use_ekf:=false
[PC]   ros2 launch amr_navigation navigation.launch.py
       ros2 launch amr_navigation navigation.launch.py map:=$HOME/maps/다른지도.yaml

RViz 사용법
  1) 로봇이 SLAM 시작 위치가 아니면 "2D Pose Estimate" 로 현재 위치/방향 찍기
  2) "Nav2 Goal" 로 목적지 찍기
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("amr_navigation")
    params = LaunchConfiguration("params_file")
    map_yaml = LaunchConfiguration("map")
    use_rviz = LaunchConfiguration("use_rviz")

    lifecycle_nodes = [
        "map_server", "amcl",
        "controller_server", "smoother_server", "planner_server",
        "behavior_server", "velocity_smoother", "bt_navigator", "waypoint_follower",
    ]

    def nav2_node(package, executable, name, remappings=None, extra=None):
        return Node(package=package, executable=executable, name=name, output="screen",
                    parameters=[params] + ([extra] if extra else []),
                    remappings=[("/tf", "tf"), ("/tf_static", "tf_static")] + (remappings or []))

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.expanduser("~/maps/warekouse_map.yaml")),
        DeclareLaunchArgument("params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"])),
        DeclareLaunchArgument("use_rviz", default_value="true"),

        # 지도, 위치 추정
        nav2_node("nav2_map_server", "map_server", "map_server", extra={"yaml_filename": map_yaml}),
        nav2_node("nav2_amcl", "amcl", "amcl"),

        # 경로 계획 / 추종 / 복구
        # 컨트롤러와 복구 동작은 cmd_vel_nav 로 내보내고, velocity_smoother 가 다듬어서 /cmd_vel 로 보냄
        nav2_node("nav2_controller", "controller_server", "controller_server",
                  remappings=[("cmd_vel", "cmd_vel_nav")]),
        nav2_node("nav2_smoother", "smoother_server", "smoother_server"),
        nav2_node("nav2_planner", "planner_server", "planner_server"),
        nav2_node("nav2_behaviors", "behavior_server", "behavior_server",
                  remappings=[("cmd_vel", "cmd_vel_nav")]),
        nav2_node("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother",
                  remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]),
        nav2_node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        nav2_node("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),

        # 위 노드들을 순서대로 켜주는 관리자
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True,
                          "bond_timeout": 10.0, "node_names": lifecycle_nodes}]),

        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(use_rviz),
             arguments=["-d", PathJoinSubstitution([FindPackageShare("nav2_bringup"),
                                                    "rviz", "nav2_default_view.rviz"])]),
    ])
