"""
SLAM: slam_toolbox(online async) + RViz

[파이 + PC 나눠 쓸 때 - 기본]
  파이: ros2 launch amr_bringup robot.launch.py
  PC  : ros2 launch amr_bringup slam.launch.py
[한 컴퓨터에서 로봇까지 다 켤 때]
  ros2 launch amr_bringup slam.launch.py use_robot:=true

(다른 터미널) ros2 run amr_base_driver teleop_key
지도 저장: ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("amr_bringup")
    slam_pkg = FindPackageShare("slam_toolbox")

    servo_port = LaunchConfiguration("servo_port")
    lidar_port = LaunchConfiguration("lidar_port")
    slam_params = LaunchConfiguration("slam_params_file")
    use_rviz = LaunchConfiguration("use_rviz")
    use_robot = LaunchConfiguration("use_robot")                                 # ★ 추가 1

    return LaunchDescription([
        DeclareLaunchArgument("use_robot", default_value="false"),               # ★ 추가 2
        DeclareLaunchArgument("servo_port", default_value="/dev/amr_servo"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/amr_lidar"),
        DeclareLaunchArgument("slam_params_file",
                              default_value=PathJoinSubstitution([bringup, "config", "slam_toolbox.yaml"])),
        DeclareLaunchArgument("use_rviz", default_value="true"),

        # 로봇(드라이버/라이다/URDF): use_robot:=true 일 때만 이 컴퓨터에서 실행
        GroupAction(scoped=True, condition=IfCondition(use_robot), actions=[    # ★ 변경 3
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, "launch", "robot.launch.py"])),
                launch_arguments={"servo_port": servo_port, "lidar_port": lidar_port,
                                  "rviz": "false"}.items()),
        ]),

        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([slam_pkg, "launch", "online_async_launch.py"])),
                launch_arguments={"slam_params_file": slam_params, "use_sim_time": "false"}.items()),
        ]),

        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(use_rviz),
             arguments=["-d", PathJoinSubstitution([bringup, "rviz", "slam.rviz"])]),
    ])