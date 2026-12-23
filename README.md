# AMR: 리프트가 달린 실내 물류 자율주행 로봇

ROS 2 Jazzy로 만든 차동구동 AMR입니다. 지도를 만들고, 정해진 경로를 따라 자율주행하고, 리프트로 물건을 올리고 내립니다.

<!-- TODO: 로봇 사진이나 주행 GIF -->

## 하드웨어
| 항목 | 내용 |
|---|---|
| 구동 | 차동구동, Feetech STS3215 서보 2개 (ID 1, 2) |
| 리프트 | STS3215 서보 (ID 6), 랙 앤 피니언 |
| 컴퓨터 | Raspberry Pi (로봇), Ubuntu PC (Nav2, UI) |
| 라이다 | YDLIDAR X4 Pro |
| IMU | WitMotion WT61C |
| 카메라 | Logitech C615 |
| LED | 19개 (후방 11, 전방 8) |
| 크기 | 420 x 288 mm |

## 패키지
| 패키지 | 실행 위치 | 역할 |
|---|---|---|
| `amr_description` | 공통 | 로봇 모델(URDF/xacro), 메시 |
| `amr_base_driver` | 로봇 | 바퀴와 리프트 서보 제어, 오도메트리, 비상정지 |
| `amr_bringup` | 로봇/PC | 센서와 드라이버 실행, EKF, SLAM 설정 |
| `amr_led` | 로봇 | 상태별 LED 표시 |
| `amr_navigation` | PC | Nav2 설정, 경로 기록과 주행 |
| `amr_ui_lift` | PC | 지도, 카메라, 목적지, 리프트 조작 화면 |
| `amr_gazebo` | PC | Gazebo 창고 환경 (월드만, 로봇 모델은 아직 없음) |

## 설계에서 신경 쓴 점
- **바퀴 + IMU 융합 (선택):** `robot.launch.py`에 `use_ekf:=true`를 주면 켜집니다. 직진 속도는 바퀴에서, 회전 속도는 IMU 자이로에서 가져옵니다. WT61C는 지자기 센서가 없어 yaw 각도는 쓰지 않습니다. 기본값은 꺼짐이고, 이때는 바퀴 오도메트리만 씁니다.
- **비상정지:** 켜지면 모든 이동 명령을 무시하고, 리프트는 토크를 유지한 채 그 자리에서 멈춥니다.

## 설치
[YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK)를 먼저 빌드하고 설치해야 합니다.

```bash
sudo apt install python3-vcstool
cd amr
vcs import --recursive src < dependencies.repos
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash

# 지도와 경로를 ~/maps 에서 읽으므로 연결해 둔다 (~/maps 가 없을 때만)
ln -s "$PWD/maps" ~/maps
```

로봇에서는 장치 이름을 udev 규칙으로 고정해야 합니다: `/dev/amr_servo`, `/dev/amr_lidar`, `/dev/amr_camera`
<!-- TODO: udev 규칙 파일 추가 -->

리프트 설정은 로봇의 `~/lift_calib.yaml`에 저장됩니다. 예시는 `docs/lift_calib.example.yaml`에 있습니다.

## 실행
```bash
# [로봇] 드라이버, 센서
ros2 launch amr_bringup robot.launch.py

# [PC] 자율주행
ros2 launch amr_navigation navigation.launch.py

# [PC] 조작 화면
ros2 run amr_ui_lift amr_ui
```

| 하고 싶은 일 | 명령 |
|---|---|
| 키보드 조종 | `ros2 run amr_base_driver teleop_key` |
| 지도 만들기 | `ros2 launch amr_bringup slam.launch.py` |
| 경로 기록 | `ros2 run amr_navigation record_route.py` |
| 기록한 경로 주행 | `ros2 run amr_navigation run_route.py` |
| Gazebo 창고 | `ros2 launch amr_gazebo world.launch.py world:=warehouse_b` |

## 폴더
- `src/`: ROS 2 패키지
- `maps/`: 주행 지도와 경로
- `tests/`: 라이다, IMU, 모터를 하나씩 확인한 테스트 코드
- `tools/`: 보조 스크립트
