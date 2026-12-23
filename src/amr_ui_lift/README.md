# amr_ui_lift — AMR 운행 UI (PyQt5, PC)

설치: `sudo apt install python3-pyqt5`
실행 순서: (파이) robot.launch.py → (PC) navigation.launch.py → (PC) `ros2 run amr_ui_lift amr_ui_lift`

- 운행 탭: 카메라, 작은 지도(로봇/목적지/경유지/계획 경로), 목적지 버튼(route.yaml 에서 자동 생성),
  경로 전체 실행(+반복), 정지, 수동 조작(누르는 동안만, 자율주행 중이면 먼저 취소)
- 목적지 편집 탭: 시작 위치/목적지/경유지 편집. 좌표는 숫자 입력, [현재 위치로], 지도 클릭,
  RViz Publish Point 로 넣기. 저장하면 route.yaml.bak_날짜시간 으로 백업 후 저장
- 옵션: --route ~/maps/route.yaml --map ~/maps/warekouse_map.yaml --camera /camera/image_raw/compressed
        --max-linear 0.12 --max-angular 0.8
