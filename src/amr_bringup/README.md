# amr_bringup

URDF + 바퀴 드라이버 + YDLIDAR X4 Pro + slam_toolbox 를 한 번에 켜는 패키지.

```
ros2_ws/src/
├─ amr_description/    (직접 만든 URDF)
├─ amr_base_driver/    (바퀴 드라이버 + teleop_key)
├─ amr_bringup/        (이 패키지)
└─ ydlidar_ros2_driver/ (라이다 드라이버, 소스 빌드)
```

TF 트리: `map → odom → base_footprint → base_link → {left_wheel, right_wheel, laser_link, camera_link, us_*, imu_link}`
- map → odom : slam_toolbox
- odom → base_footprint : amr_base_driver
- 나머지 : robot_state_publisher (URDF)

## 1. 라이다 드라이버 설치 (처음 한 번)
```bash
# SDK
cd ~ && git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK && mkdir -p build && cd build
cmake .. && make -j4 && sudo make install

# ROS 2 드라이버
cd ~/ros2_ws/src && git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
```

## 2. 빌드
```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## 3. 포트 고정 (USB 장치가 2개라 이름이 바뀔 수 있음)
```bash
ls -l /dev/serial/by-id/
```
나온 긴 경로를 그대로 쓰면 꽂는 순서와 상관없이 고정됨:
```bash
SERVO=/dev/serial/by-id/usb-...   # 서보 어댑터
LIDAR=/dev/serial/by-id/usb-...   # 라이다
```

## 4. 로봇 켜기 + 라이다 방향 확인
```bash
ros2 launch amr_bringup robot.launch.py servo_port:=$SERVO lidar_port:=$LIDAR rviz:=true
```
로봇 정면(카메라 쪽) 50 cm 앞에 상자를 두고 RViz 에서 확인:
- 상자 점이 로봇 **앞**에 보이면 OK
- **뒤**에 보이면 → URDF laser_link 의 `rpy="0 0 0"` 를 `rpy="0 0 ${pi}"` 로
- 상자를 로봇 **왼쪽**에 뒀는데 **오른쪽**에 보이면 → `config/ydlidar_x4pro.yaml` 의 `inverted` 를 반대로
- teleop 으로 제자리 회전할 때 벽 점들이 제자리에 머물러야 정상 (같이 돌면 오도메트리 확인)

## 5. SLAM
```bash
# 터미널 1
ros2 launch amr_bringup slam.launch.py servo_port:=$SERVO lidar_port:=$LIDAR
# 터미널 2
ros2 run amr_base_driver teleop_key
```
- 천천히 (직진 0.05~0.1 m/s, 회전 0.3 rad/s 이하), 마지막에 출발 지점으로 돌아오기
- 지도 저장:
```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```
