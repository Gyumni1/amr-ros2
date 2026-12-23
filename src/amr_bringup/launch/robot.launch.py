"""
실제 로봇 한 번에 켜기 (라즈베리파이에서)
  URDF + 바퀴 드라이버 + YDLIDAR X4 Pro + IMU(WT61C) + EKF

ros2 launch amr_bringup robot.launch.py
ros2 launch amr_bringup robot.launch.py use_ekf:=false    # EKF 없이 (바퀴 드라이버가 TF 발행)
ros2 launch amr_bringup robot.launch.py use_imu:=false use_ekf:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression  # ★
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("amr_bringup")
    desc = FindPackageShare("amr_description")
    driver = FindPackageShare("amr_base_driver")

    servo_port = LaunchConfiguration("servo_port")
    lidar_port = LaunchConfiguration("lidar_port")
    use_mesh = LaunchConfiguration("use_mesh")
    use_lidar = LaunchConfiguration("use_lidar")
    use_imu = LaunchConfiguration("use_imu")
    use_camera = LaunchConfiguration("use_camera")
    use_led = LaunchConfiguration("use_led")
    use_ekf = LaunchConfiguration("use_ekf")                                    # ★
    rviz = LaunchConfiguration("rviz")

    robot_description = ParameterValue(
        Command(["xacro ", PathJoinSubstitution([desc, "urdf", "amr.urdf.xacro"]),
                 " use_mesh:=", use_mesh]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("servo_port", default_value="/dev/amr_servo"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/amr_lidar"),
        DeclareLaunchArgument("use_mesh", default_value="true"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("use_imu", default_value="true"),
        DeclareLaunchArgument("use_camera", default_value="true",
                                        description="웹캠(C615) 켜기"),   
        DeclareLaunchArgument("use_led", default_value="true"),
        DeclareLaunchArgument("use_ekf", default_value="false"),                 # ★
        DeclareLaunchArgument("rviz", default_value="false"),

        # TF: base_footprint -> base_link -> 바퀴/센서
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen", parameters=[{"robot_description": robot_description}]),

        # /cmd_vel -> 서보, /odom, /joint_states. EKF 를 쓰면 드라이버 TF 는 끔
        Node(package="amr_base_driver", executable="base_driver", name="amr_base_driver",
             output="screen",
             parameters=[PathJoinSubstitution([driver, "config", "base_driver.yaml"]),
                         {"port": servo_port,
                          "publish_tf": PythonExpression(["'", use_ekf, "' != 'true'"])}]),  # ★

        # /scan (frame: laser_link)
        Node(package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node",
             name="ydlidar_ros2_driver_node", output="screen",
             condition=IfCondition(use_lidar),
             parameters=[PathJoinSubstitution([bringup, "config", "ydlidar_x4pro.yaml"]),
                         {"port": lidar_port}]),

        # /imu_data (frame: imu_link) - WitMotion WT61C
        Node(package="witmotion_ros", executable="witmotion_ros_node",
             name="witmotion", output="screen",
             condition=IfCondition(use_imu),
             parameters=[PathJoinSubstitution([bringup, "config", "imu_wt61c.yaml"])]),

        Node(package="usb_cam", executable="usb_cam_node_exe",
             name="usb_cam", namespace="camera", output="screen",
             condition=IfCondition(use_camera),
             parameters=[PathJoinSubstitution([FindPackageShare("amr_bringup"), "config", "camera_c615.yaml"])]),
             
        Node(package="amr_led", executable="led_node", name="led_node", output="screen",
             condition=IfCondition(use_led),
             parameters=[PathJoinSubstitution([FindPackageShare("amr_led"), "config", "led.yaml"])]),

        # ★ 바퀴 + IMU 융합 -> /odometry/filtered, TF odom -> base_footprint
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             output="screen", condition=IfCondition(use_ekf),
             parameters=[PathJoinSubstitution([bringup, "config", "ekf.yaml"])]),

        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(rviz),
             arguments=["-d", PathJoinSubstitution([bringup, "rviz", "robot.rviz"])]),
    ])