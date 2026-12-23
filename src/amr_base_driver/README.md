# amr_base_driver

STS3215 서보 2개로 움직이는 차동구동 AMR용 ROS 2 Jazzy 드라이버.

```
teleop_twist_keyboard ──/cmd_vel──▶ amr_base_driver ──USB──▶ Waveshare 어댑터 ──▶ 서보 ID1(L), ID2(R)
                                       ├─▶ /odom, TF(odom → base_link)
                                       ├─▶ /joint_states (바퀴 조인트)
                                       └─▶ /battery_state (서보가 읽은 전압)
```

## 설치
```bash
cd ~/ros2_ws/src
unzip ~/Downloads/amr_base_driver.zip
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y   # python3-serial 등
colcon build --packages-select amr_base_driver --symlink-install
source install/setup.bash
```

## 실행
터미널 1 (드라이버)
```bash
ros2 launch amr_base_driver base_driver.launch.py port:=/dev/ttyUSB0
# URDF 도 같이 띄우려면:  model:=/경로/robot.urdf.xacro
```
터미널 2 (키보드 조종, TurtleBot3 스타일 - 누른 속도를 계속 유지)
```bash
ros2 run amr_base_driver teleop_key
```
- `w` / `x` 직진 속도 +/- (0.01 m/s 단계), `a` / `d` 회전 +/- (0.1 rad/s 단계), `s` 또는 스페이스 정지
- 단계를 크게: `ros2 run amr_base_driver teleop_key --ros-args -p linear_step:=0.02`
- 텔레옵을 끄면 명령이 끊겨서 0.5초 뒤 로봇 자동 정지

(teleop_twist_keyboard 도 쓸 수 있지만, 키를 누를 때만 명령을 보내서 0.5초 뒤 멈춤)

## 확인
```bash
ros2 topic echo /odom --field pose.pose.position
ros2 topic hz /odom              # 약 30 Hz
ros2 topic echo /battery_state --field voltage
```

## 주요 파라미터 (config/base_driver.yaml)
| 이름 | 기본값 | 설명 |
|---|---|---|
| left_sign / right_sign | -1 / 1 | 서보 + 방향이 로봇 전진인지 (테스트로 확인한 값) |
| wheel_radius / wheel_separation | 0.03208 / 0.257722 | xacro 값 |
| right_scale | 1.0 | 직진 쏠림 보정 |
| max_linear / max_angular | 0.12 / 0.8 | 속도 상한 |
| cmd_timeout | 0.5 | cmd_vel 끊기면 정지 |
| base_frame | base_link | URDF 최상위 링크 |
| left_joint / right_joint | left_wheel_joint / right_wheel_joint | URDF 바퀴 조인트 이름 |
| publish_tf | true | 나중에 EKF 쓰면 false |

## 주의
- 드라이버가 `/joint_states` 를 내므로 `joint_state_publisher(_gui)` 는 같이 띄우지 않기
- 시작할 때 서보 모드가 1이 아니면 자동으로 1(연속회전)로 바꿈
- 노드 종료(Ctrl+C) 시 두 바퀴 정지
