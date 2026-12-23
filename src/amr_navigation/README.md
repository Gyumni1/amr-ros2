# amr_navigation

저장한 지도로 Nav2 자율주행 (PC 에서 실행).

```
[파이] ros2 launch amr_bringup robot.launch.py use_ekf:=false
[PC]   ros2 launch amr_navigation navigation.launch.py            # 기본 지도 ~/maps/warekouse_map.yaml
       ros2 launch amr_navigation navigation.launch.py map:=$HOME/maps/xxx.yaml
```
RViz: "2D Pose Estimate"(시작 위치가 SLAM 시작점이 아닐 때) → "Nav2 Goal"

## 고칠 곳
- `config/nav2_params.yaml` 의 `[튜닝]` 표시: 속도, 도착 허용 오차, 장애물 여유(inflation_radius), 시작 위치
- 컨트롤러 바꾸기: `controller_server.FollowPath.plugin` (지금 Regulated Pure Pursuit)
- 플래너 바꾸기: `planner_server.GridBased.plugin` (지금 NavFn)
- 직접 만든 플러그인: 내 패키지에서 빌드한 뒤 plugin 이름만 여기에 적으면 됨 (Nav2 소스 빌드 불필요)

## 데이터 흐름
controller/behavior → /cmd_vel_nav → velocity_smoother → /cmd_vel → (Wi-Fi) → 파이 amr_base_driver
