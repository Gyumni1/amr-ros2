#!/usr/bin/env python3
"""
AMR 운행 UI (PC 에서 실행, Nav2 가 켜져 있어야 목적지 이동 가능)

ros2 run amr_ui_lift amr_ui
ros2 run amr_ui_lift amr_ui --route ~/maps/route.yaml --map ~/maps/warekouse_map.yaml

[운행] 탭 : 카메라 / 작은 지도 / 목적지 버튼 / 경로 전체 실행(반복) / 정지 / 수동 조작
[목적지 편집] 탭 : 시작 위치, 목적지, 경유지 편집 -> 저장(자동 백업)
   좌표 넣는 방법: 칸을 고르고 (1) 숫자 직접 입력 (2) [현재 위치로] (3) 작은 지도 클릭
                   (4) RViz 'Publish Point' 로 찍기
"""
import argparse
import copy
import math
import os
import signal
import sys
import time

import rclpy
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QPixmap
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QCheckBox, QDoubleSpinBox, QFormLayout,
                             QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
                             QMainWindow, QMessageBox, QPushButton, QSizePolicy, QSlider,
                             QSpinBox, QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout,
                             QWidget)
from rclpy.utilities import remove_ros_args

from amr_ui_lift.map_widget import MapWidget
from amr_ui_lift.route_io import load_route, save_route

STATE_STYLE = {
    "idle": "",
    "active": "background:#2f6fd6; color:white; font-weight:bold;",
    "done": "background:#2e9e4f; color:white;",
    "fail": "background:#d63b2f; color:white;",
}


class MainWindow(QMainWindow):
    def __init__(self, args, bridge, node, worker):
        super().__init__()
        self.args, self.b, self.node, self.worker = args, bridge, node, worker
        self.route_path = os.path.expanduser(args.route)
        self.route = load_route(self.route_path)          # 운행에 쓰는 (저장된) 경로
        self.edit = copy.deepcopy(self.route)             # 편집 중인 경로
        self.dirty = False
        self.robot = None
        self.busy = False
        self.sel = None                                   # 편집 선택: ("start",) ("goal",i) ("wp",i,j)
        self.goal_buttons = []
        self.manual = (0.0, 0.0)

        self.estop = False
        self.done_flag = False                          # 마지막 목적지까지 끝남 -> 초록
        self.led_mode = None
        self.setWindowTitle("AMR 운행")
        self.tabs = QTabWidget()
        self.tabs.addTab(self._run_tab(), "운행")
        self.tabs.addTab(self._edit_tab(), "목적지 편집")
        self.lift = {}                                  # 마지막 /lift/status
        self.lift_cfg_loaded = False
        self.tabs.addTab(self._lift_tab(), "리프트")
        self.setCentralWidget(self.tabs)
        self.resize(1320, 640)

        b = self.b
        b.image.connect(self.on_image)
        b.robot_pose.connect(self.on_robot)
        b.plan.connect(self.map_run.set_path)
        b.clicked_point.connect(self.on_point)
        b.status.connect(self.status.setText)
        b.distance.connect(lambda d: self.dist.setText("" if d < 0 else f"남은 거리 {d:.2f} m"))
        b.goal_state.connect(self.on_goal_state)
        b.busy.connect(self.on_busy)
        b.lift_status.connect(self.on_lift_status)
        b.estop_state.connect(self.on_estop_state)
        b.lift_reply.connect(self.on_lift_reply)
        self.lift_jog_dir = 0
        self.lift_jog_timer = QTimer(self)
        self.lift_jog_timer.timeout.connect(lambda: self.node.lift_jog(self.lift_jog_dir))

        self.manual_timer = QTimer(self)
        self.manual_timer.timeout.connect(lambda: self.node.send_cmd(*self.manual))
        self.led_timer = QTimer(self)                  # LED 노드에 1초 2번 모드 전송 (끊기면 LED 꺼짐)
        self.led_timer.timeout.connect(lambda: self.update_led(force=True))
        self.led_timer.start(500)
        self.rebuild_goal_buttons()
        self.refresh_edit()

    # ======================= 운행 탭 =======================
    def _run_tab(self):
        w = QWidget()
        g = QGridLayout(w)

        self.cam = QLabel("카메라 영상 기다리는 중...\n(/camera/image_raw/compressed)")
        self.cam.setAlignment(Qt.AlignCenter)
        self.cam.setMinimumSize(480, 360)
        self.cam.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.cam.setStyleSheet("background:#111; color:#aaa;")
        g.addWidget(self.cam, 0, 0)

        self.map_run = MapWidget(self.args.map)
        self.map_run.setMinimumSize(360, 360)
        g.addWidget(self.map_run, 0, 1)

        g.addWidget(self._manual_box(), 1, 0, 1, 2)
        g.addWidget(self._control_box(), 0, 2, 2, 1)
        g.setColumnStretch(0, 4)
        g.setColumnStretch(1, 3)
        g.setColumnStretch(2, 0)
        g.setRowStretch(0, 1)
        return w

    def _control_box(self):
        box = QWidget()
        box.setFixedWidth(260)
        v = QVBoxLayout(box)
        f = QFont()
        f.setPointSize(11)
        f.setBold(True)
        self.status = QLabel("대기 중")
        self.status.setFont(f)
        self.status.setWordWrap(True)
        self.dist = QLabel("")
        v.addWidget(self.status)
        v.addWidget(self.dist)

        self.btn_init = QPushButton("시작 위치 설정")
        self.btn_init.setToolTip("route.yaml 의 시작 위치를 AMCL 에 알려줘요 (로봇을 시작 자리에 두고 누르세요)")
        self.btn_init.clicked.connect(self.on_set_initial)
        v.addWidget(self.btn_init)

        gb = QGroupBox("목적지")
        self.goal_grid = QGridLayout(gb)
        v.addWidget(gb)

        self.btn_all = QPushButton("▶ 경로 전체 실행")
        self.btn_all.setMinimumHeight(36)
        self.btn_all.clicked.connect(self.on_run_all)
        v.addWidget(self.btn_all)
        h = QHBoxLayout()
        self.chk_loop = QCheckBox("반복")
        self.spin_count = QSpinBox()
        self.spin_count.setRange(0, 999)
        self.spin_count.setPrefix("횟수 ")
        self.spin_count.setSpecialValueText("횟수 무한")
        h.addWidget(self.chk_loop)
        h.addWidget(self.spin_count)
        v.addLayout(h)

        gl = QGroupBox("리프트")
        gv = QVBoxLayout(gl)
        self.lift_short = QLabel("리프트 상태 기다리는 중...")
        self.lift_short.setWordWrap(True)
        gv.addWidget(self.lift_short)
        hl = QHBoxLayout()
        for text, name in (("▲ 올림", "up"), ("▼ 내림", "down")):
            bb = QPushButton(text)
            bb.setMinimumHeight(34)
            bb.clicked.connect(lambda _=False, n=name: self.node.lift_call(n))
            hl.addWidget(bb)
        gv.addLayout(hl)
        bb = QPushButton("■ 리프트 정지")
        bb.clicked.connect(lambda: self.node.lift_call("stop"))
        gv.addWidget(bb)
        v.addWidget(gl)

        gs = QGroupBox("status")
        gsv = QHBoxLayout(gs)
        self.batt = QSlider(Qt.Horizontal)
        self.batt.setRange(0, 100)
        self.batt.setValue(100)
        self.batt_lbl = QLabel("100%")
        self.batt_lbl.setMinimumWidth(40)
        self.batt.valueChanged.connect(self.on_batt)
        gsv.addWidget(self.batt, 1)
        gsv.addWidget(self.batt_lbl)
        v.addWidget(gs)

        v.addStretch(1)
        self.btn_estop = QPushButton("EMERGENCY")
        self.btn_estop.setMinimumHeight(56)
        self.btn_estop.clicked.connect(self.on_estop_button)
        self._estop_style()
        v.addWidget(self.btn_estop)
        self.btn_stop = QPushButton("■ 정지")
        self.btn_stop.setMinimumHeight(48)
        self.btn_stop.setStyleSheet("background:#c62828; color:white; font-size:16px; font-weight:bold;")
        self.btn_stop.clicked.connect(self.on_stop)
        v.addWidget(self.btn_stop)
        return box

    def _manual_box(self):
        gb = QGroupBox("수동 조작 (누르고 있는 동안만 움직임)")
        h = QHBoxLayout(gb)
        pad = QGridLayout()
        dirs = {"▲": (0, 1, 1.0, 0.0), "▼": (2, 1, -1.0, 0.0),
                "◀": (1, 0, 0.0, 1.0), "▶": (1, 2, 0.0, -1.0)}
        for text, (r, c, lv, av) in dirs.items():
            b = QPushButton(text)
            b.setFixedSize(52, 40)
            b.pressed.connect(lambda lv=lv, av=av: self.manual_start(lv, av))
            b.released.connect(self.manual_stop)
            pad.addWidget(b, r, c)
        stop = QPushButton("■")
        stop.setFixedSize(52, 40)
        stop.clicked.connect(self.on_stop)
        pad.addWidget(stop, 1, 1)
        h.addLayout(pad)

        sv = QVBoxLayout()
        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(10, 100)
        self.speed.setValue(50)
        self.speed_lbl = QLabel()
        self.speed.valueChanged.connect(self._speed_text)
        self._speed_text()
        sv.addWidget(QLabel("속도"))
        sv.addWidget(self.speed)
        sv.addWidget(self.speed_lbl)
        h.addLayout(sv)
        h.addStretch(1)
        return gb

    def _speed_text(self):
        k = self.speed.value() / 100
        self.speed_lbl.setText(f"직진 {self.args.max_linear * k:.3f} m/s / 회전 {self.args.max_angular * k:.2f} rad/s")

    def rebuild_goal_buttons(self):
        for b in self.goal_buttons:
            b.setParent(None)
        self.goal_buttons = []
        for i, g in enumerate(self.route["goals"]):
            b = QPushButton(g["name"])
            b.setMinimumHeight(34)
            b.clicked.connect(lambda _=False, i=i: self.on_goal(i))
            self.goal_grid.addWidget(b, i // 2, i % 2)
            self.goal_buttons.append(b)
        self.map_run.set_route(self.route)
        self.map_run.set_active_goal(-1)
        self.on_busy(self.busy)

    # ----- 운행 동작 -----
    def on_set_initial(self):
        if self.estop_block():
            return
        ip = self.route["initial_pose"]
        self.node.send_initial_pose(ip["x"], ip["y"], ip["yaw"])
        self.status.setText(f"시작 위치 설정: ({ip['x']:.2f}, {ip['y']:.2f}, {math.degrees(ip['yaw']):.0f}°)")

    def on_goal(self, i):
        if self.estop_block():
            return
        for j in range(len(self.goal_buttons)):
            self.on_goal_state(j, "idle")
        self.worker.go_goal(i, copy.deepcopy(self.route["goals"][i]))

    def on_run_all(self):
        if self.estop_block():
            return
        if not self.route["goals"]:
            return
        self.worker.run_all(copy.deepcopy(self.route["goals"]), self.chk_loop.isChecked(),
                            self.spin_count.value())

    def on_stop(self):
        self.manual_stop()
        self.worker.stop()

    def manual_start(self, lv, av):
        if self.estop_block():
            return
        self.done_flag = False
        if self.worker.is_busy:          # 자율주행 중이면 먼저 취소
            self.worker.stop()
            self.status.setText("수동 조작: 자율주행 취소")
        k = self.speed.value() / 100
        self.manual = (lv * self.args.max_linear * k, av * self.args.max_angular * k)
        self.node.send_cmd(*self.manual)
        self.manual_timer.start(100)
        self.update_led()

    def manual_stop(self):
        self.manual_timer.stop()
        self.manual = (0.0, 0.0)
        self.node.send_cmd(0.0, 0.0)
        self.update_led()

    def on_goal_state(self, i, state):
        if 0 <= i < len(self.goal_buttons):
            self.goal_buttons[i].setStyleSheet(STATE_STYLE.get(state, ""))
        if state == "done" and i == len(self.goal_buttons) - 1:
            self.done_flag = True                 # 마지막 목적지 도착 -> 쉬는 상태 (초록)
        if state == "active":
            self.map_run.set_active_goal(i)

    def on_busy(self, busy):
        self.busy = busy
        if busy:
            self.done_flag = False                # 새 주행 시작 -> 초록 끝
        self.update_led()
        for b in self.goal_buttons + [self.btn_all, self.btn_init]:
            b.setEnabled(not busy)
        if not busy:
            self.map_run.set_active_goal(-1)
            self.map_run.set_path([])

    def on_image(self, img):
        self.cam.setPixmap(QPixmap.fromImage(img).scaled(
            self.cam.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def on_robot(self, x, y, yaw):
        self.robot = (x, y, yaw)
        self.map_run.set_robot(x, y, yaw)
        self.map_edit.set_robot(x, y, yaw)

    # ======================= LED / status / 비상정지 =======================
    def led_mode_now(self):
        if self.estop:
            return "emergency"
        if self.batt.value() <= 30:
            return "low_battery"
        if self.busy or self.manual_timer.isActive():
            return "drive"
        if self.done_flag:
            return "done"
        return "idle"

    def update_led(self, force=False):
        m = self.led_mode_now()
        if force or m != self.led_mode:
            self.led_mode = m
            self.node.send_led(m)

    def on_batt(self, v):
        self.batt_lbl.setText(f"{v}%")
        self.batt_lbl.setStyleSheet("color:#e65100; font-weight:bold;" if v <= 30 else "")
        self.update_led()

    def _estop_style(self):
        if self.estop:
            self.btn_estop.setText("비상정지 해제")
            self.btn_estop.setStyleSheet("background:#fdd835; color:black; font-size:16px; font-weight:bold;")
        else:
            self.btn_estop.setText("EMERGENCY")
            self.btn_estop.setStyleSheet("background:#b71c1c; color:white; font-size:18px; font-weight:bold;"
                                         "border:3px solid #ffeb3b;")

    def on_estop_button(self):
        if not self.estop:
            self.set_estop(True)
        elif QMessageBox.question(self, "비상정지 해제", "비상정지를 해제할까요?\n(멈췄던 주행은 자동으로 다시 시작하지 않아요)") \
                == QMessageBox.Yes:
            self.set_estop(False)

    def set_estop(self, on, from_driver=False):
        self.estop = on
        if on:
            self.worker.stop()
            self.manual_stop()
            self.lift_jog_stop()
            self.status.setText("비상정지! 로봇과 리프트를 멈췄어요")
        else:
            self.status.setText("비상정지 해제")
        if not from_driver:
            self.node.send_estop(on)
        self._estop_style()
        self.update_led()

    def on_estop_state(self, on):
        if on != self.estop:                   # 다른 곳에서 바뀐 경우 화면을 맞춤
            self.set_estop(on, from_driver=True)

    def estop_block(self):
        if self.estop:
            self.status.setText("비상정지 중이에요. [비상정지 해제] 후에 하세요")
            return True
        return False

    # ======================= 리프트 탭 =======================
    def _lift_tab(self):
        w = QWidget()
        h = QHBoxLayout(w)
        left = QVBoxLayout()
        h.addLayout(left, 3)
        big = QFont()
        big.setPointSize(22)
        big.setBold(True)
        self.lift_pos_lbl = QLabel("-")
        self.lift_pos_lbl.setFont(big)
        self.lift_pos_lbl.setAlignment(Qt.AlignCenter)
        self.lift_info_lbl = QLabel("-")
        self.lift_info_lbl.setAlignment(Qt.AlignCenter)
        self.lift_msg_lbl = QLabel("")
        self.lift_msg_lbl.setWordWrap(True)
        left.addWidget(self.lift_pos_lbl)
        left.addWidget(self.lift_info_lbl)
        left.addWidget(self.lift_msg_lbl)

        hb = QHBoxLayout()
        for text, name in (("▲ 올림", "up"), ("▼ 내림", "down")):
            bb = QPushButton(text)
            bb.setMinimumHeight(50)
            bb.clicked.connect(lambda _=False, n=name: self.node.lift_call(n))
            hb.addWidget(bb)
        left.addLayout(hb)

        g = QGroupBox("원하는 위치로")
        gh = QHBoxLayout(g)
        self.lift_slider = QSlider(Qt.Horizontal)
        self.lift_slider.setRange(150, 2600)
        self.lift_slider.setValue(1000)
        self.lift_slider_lbl = QLabel()
        self.lift_slider_lbl.setMinimumWidth(150)
        self.lift_slider.valueChanged.connect(self._lift_slider_text)
        self._lift_slider_text()
        bgo = QPushButton("이동")
        bgo.clicked.connect(lambda: self.node.lift_goto(self.lift_slider.value()))
        gh.addWidget(self.lift_slider, 1)
        gh.addWidget(self.lift_slider_lbl)
        gh.addWidget(bgo)
        left.addWidget(g)

        g = QGroupBox("수동 (누르고 있는 동안만)")
        gm = QHBoxLayout(g)
        for text, d in (("▲ 위로", 1), ("▼ 아래로", -1)):
            bb = QPushButton(text)
            bb.setMinimumHeight(42)
            bb.pressed.connect(lambda d=d: self.lift_jog_start(d))
            bb.released.connect(self.lift_jog_stop)
            gm.addWidget(bb)
        left.addWidget(g)

        bs = QPushButton("■ 리프트 정지 (토크 끔)")
        bs.setMinimumHeight(44)
        bs.setStyleSheet("background:#c62828; color:white; font-weight:bold;")
        bs.clicked.connect(lambda: self.node.lift_call("stop"))
        left.addWidget(bs)

        g = QGroupBox("원점 · 분리")
        gg = QVBoxLayout(g)
        gg.addWidget(QLabel("리프트를 다시 넣었으면: 완전히 밀어 넣고 [원점 설정]\n커버를 벗기기 전: [리프트 빼기] (리프트를 손으로 받을 준비)"))
        hh = QHBoxLayout()
        bh = QPushButton("원점 설정 (지금 = 0)")
        bh.clicked.connect(self.lift_set_home)
        bx = QPushButton("리프트 빼기")
        bx.clicked.connect(self.lift_extract)
        hh.addWidget(bh)
        hh.addWidget(bx)
        gg.addLayout(hh)
        left.addWidget(g)
        left.addStretch(1)

        # 설정
        g = QGroupBox("설정 (드라이버의 ~/lift_calib.yaml 에 저장)")
        f = QFormLayout(g)
        self.lift_set = {}
        for key, label, lo, hi, step, suf in (
                ("down", "내림 위치", 0, 4000, 10, " 스텝"), ("up", "올림 위치", 0, 4000, 10, " 스텝"),
                ("min", "수동 최소", 0, 4000, 10, " 스텝"), ("max", "수동 최대", 0, 4000, 10, " 스텝"),
                ("speed", "속도", 50, 1500, 50, " 스텝/초"), ("acc", "가속도", 1, 50, 1, " x100"),
                ("extract", "빼기: 원점에서", 2000, 6000, 100, " 스텝까지"),
                ("extract_speed", "빼기 속도", 50, 800, 50, " 스텝/초"),
                ("steps_per_mm", "1mm 당 (표시용)", 10, 200, 1, " 스텝")):
            sp = QSpinBox()
            sp.setRange(lo, hi)
            sp.setSingleStep(step)
            sp.setSuffix(suf)
            self.lift_set[key] = sp
            f.addRow(label, sp)
        st = QDoubleSpinBox()
        st.setRange(0.3, 5.0)
        st.setSingleStep(0.1)
        st.setSuffix(" 초 (걸림 판단)")
        self.lift_set["stall_time"] = st
        f.addRow("걸림 판단", st)
        cb = QCheckBox("내림 도착하면 토크 끄기")
        self.lift_set["off_after_down"] = cb
        f.addRow("", cb)
        hh = QHBoxLayout()
        bl = QPushButton("드라이버 값 불러오기")
        bl.clicked.connect(lambda: self.lift_load_cfg(force=True))
        bsv = QPushButton("설정 저장")
        bsv.clicked.connect(self.lift_save_cfg)
        hh.addWidget(bl)
        hh.addWidget(bsv)
        f.addRow(hh)
        h.addWidget(g, 2)
        return w

    def _lift_slider_text(self):
        spm = (self.lift.get("cfg") or {}).get("steps_per_mm", 54) or 54
        v = self.lift_slider.value()
        self.lift_slider_lbl.setText(f"{v} 스텝 (≈{v / spm:.1f}mm)")

    def lift_jog_start(self, d):
        if self.estop_block():
            return
        self.lift_jog_dir = d
        self.node.lift_jog(d)
        self.lift_jog_timer.start(100)      # 누르는 동안 10Hz 로 계속 보냄 (끊기면 드라이버가 0.3초 뒤 멈춤)

    def lift_jog_stop(self):
        self.lift_jog_timer.stop()
        self.lift_jog_dir = 0
        self.node.lift_jog(0)

    def lift_set_home(self):
        if QMessageBox.question(self, "리프트 원점", "리프트를 완전히 밀어 넣었나요?") == QMessageBox.Yes:
            self.node.lift_call("set_home")

    def lift_extract(self):
        if QMessageBox.question(self, "리프트 빼기", "리프트를 천천히 끝까지 올려서 랙에서 빼요.\n"
                                "리프트를 손으로 받을 준비가 됐나요?") == QMessageBox.Yes:
            self.node.lift_call("extract")

    def lift_load_cfg(self, force=False):
        cfg = self.lift.get("cfg")
        if not cfg or (self.lift_cfg_loaded and not force):
            return
        for k, wdg in self.lift_set.items():
            if k not in cfg:
                continue
            if isinstance(wdg, QCheckBox):
                wdg.setChecked(bool(cfg[k]))
            else:
                wdg.setValue(type(wdg.value())(cfg[k]))
        self.lift_slider.setRange(int(cfg.get("min", 150)), int(cfg.get("max", 2600)))
        self.lift_cfg_loaded = True

    def lift_save_cfg(self):
        cfg = {k: (w.isChecked() if isinstance(w, QCheckBox) else w.value()) for k, w in self.lift_set.items()}
        if not (cfg["min"] <= cfg["down"] < cfg["up"] <= cfg["max"]):
            self.lift_msg_lbl.setText("최소 ≤ 내림 < 올림 ≤ 최대 가 되도록 해주세요")
            return
        self.node.lift_set_config(cfg)
        self.lift_cfg_loaded = False          # 다음 상태에서 드라이버 값으로 다시 맞춤
        self.lift_msg_lbl.setText("설정을 보냈어요 (드라이버가 저장)")

    def on_lift_status(self, st):
        self.lift = st
        names = {"no_home": "원점 없음", "idle": "대기", "arming": "토크 켜는 중", "moving": "이동 중",
                 "jog": "수동 이동", "error": "오류"}
        state = names.get(st.get("state"), st.get("state"))
        pos = st.get("pos")
        ptxt = "-" if pos is None else f"{pos:+d} 스텝 (≈{st.get('mm')} mm)"
        self.lift_short.setText(state if pos is None else f"{state} | {pos:+d} ({st.get('mm')}mm)")
        bad = st.get("state") in ("no_home", "error")
        self.lift_short.setStyleSheet("color:#c62828; font-weight:bold;" if bad else "")
        self.lift_pos_lbl.setText(ptxt if pos is not None else state)
        self.lift_info_lbl.setText(f"상태 {state} | 서보 값 {st.get('raw')} | 토크 {'켜짐' if st.get('torque') else '꺼짐'}"
                                   f" | 부하 {st.get('load')}% | 전류 {st.get('current_ma')} mA")
        msg = st.get("msg") or ""
        if st.get("last") and st.get("last") not in msg:
            msg += f"\n마지막: {st.get('last')}"
        self.lift_msg_lbl.setText(msg)
        self.lift_msg_lbl.setStyleSheet("color:#c62828; font-weight:bold;" if bad else "")
        self.lift_load_cfg()

    def on_lift_reply(self, ok, message):
        self.status.setText(f"리프트: {message}")
        if not ok:
            QMessageBox.warning(self, "리프트", message)

    # ======================= 편집 탭 =======================
    def _edit_tab(self):
        w = QWidget()
        h = QHBoxLayout(w)
        left = QVBoxLayout()
        h.addLayout(left, 3)

        # 시작 위치
        gb = QGroupBox("시작 위치")
        sh = QHBoxLayout(gb)
        self.ip_spin = []
        for name, rng, dec in (("x", 100, 3), ("y", 100, 3), ("yaw°", 180, 1)):
            s = QDoubleSpinBox()
            s.setRange(-rng, rng)
            s.setDecimals(dec)
            s.setSingleStep(0.01 if dec == 3 else 1.0)
            s.setPrefix(f"{name} ")
            s.valueChanged.connect(self.on_ip_changed)
            sh.addWidget(s)
            self.ip_spin.append(s)
        b = QPushButton("선택")
        b.setToolTip("지도 클릭 / RViz Publish Point 로 시작 위치를 찍으려면 먼저 누르세요")
        b.clicked.connect(lambda: self.select(("start",)))
        sh.addWidget(b)
        b = QPushButton("현재 위치로")
        b.clicked.connect(self.ip_from_robot)
        sh.addWidget(b)
        left.addWidget(gb)

        # 목적지 표
        gb = QGroupBox("목적지 (위에서부터 경로 전체 실행 순서)")
        gv = QVBoxLayout(gb)
        self.tbl_goals = QTableWidget(0, 6)
        self.tbl_goals.setHorizontalHeaderLabels(["이름", "x", "y", "yaw(°)", "대기(초)", "경유지"])
        self._table_common(self.tbl_goals)
        self.tbl_goals.itemChanged.connect(self.on_goal_item)
        self.tbl_goals.currentCellChanged.connect(lambda r, *_: self.on_goal_row(r))
        gv.addWidget(self.tbl_goals)
        gv.addLayout(self._row_buttons(self.goal_add, self.goal_del, self.goal_up, self.goal_down,
                                       self.goal_from_robot))
        left.addWidget(gb, 3)

        # 경유지 표
        self.gb_wp = QGroupBox("경유지")
        wv = QVBoxLayout(self.gb_wp)
        self.tbl_wp = QTableWidget(0, 2)
        self.tbl_wp.setHorizontalHeaderLabels(["x", "y"])
        self._table_common(self.tbl_wp)
        self.tbl_wp.itemChanged.connect(self.on_wp_item)
        self.tbl_wp.currentCellChanged.connect(lambda r, *_: self.on_wp_row(r))
        wv.addWidget(self.tbl_wp)
        wv.addLayout(self._row_buttons(self.wp_add, self.wp_del, self.wp_up, self.wp_down,
                                       self.wp_from_robot))
        left.addWidget(self.gb_wp, 2)

        # 지도 + 저장
        right = QVBoxLayout()
        h.addLayout(right, 2)
        self.map_edit = MapWidget(self.args.map)
        self.map_edit.clicked.connect(self.on_point)
        right.addWidget(self.map_edit, 1)
        hint = QLabel("칸(행)을 고른 뒤 지도를 클릭하거나 RViz 'Publish Point' 로 찍으면 그 좌표가 들어가요.\n"
                      "목적지의 방향(yaw)은 숫자로 입력하거나 [현재 위치로] 를 쓰세요.")
        hint.setWordWrap(True)
        right.addWidget(hint)
        sb = QHBoxLayout()
        self.btn_save = QPushButton("저장 (자동 백업)")
        self.btn_save.clicked.connect(self.on_save)
        self.btn_revert = QPushButton("되돌리기")
        self.btn_revert.clicked.connect(self.on_revert)
        sb.addWidget(self.btn_save)
        sb.addWidget(self.btn_revert)
        right.addLayout(sb)
        self.edit_msg = QLabel(f"파일: {self.route_path}")
        self.edit_msg.setWordWrap(True)
        right.addWidget(self.edit_msg)
        return w

    @staticmethod
    def _table_common(t):
        t.setSelectionBehavior(QAbstractItemView.SelectRows)
        t.setSelectionMode(QAbstractItemView.SingleSelection)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        t.verticalHeader().setVisible(True)

    @staticmethod
    def _row_buttons(add, delete, up, down, here):
        h = QHBoxLayout()
        for text, fn in (("추가", add), ("삭제", delete), ("▲", up), ("▼", down), ("현재 위치로", here)):
            b = QPushButton(text)
            b.clicked.connect(fn)
            h.addWidget(b)
        return h

    # ----- 표 <-> 데이터 -----
    def refresh_edit(self, keep_goal=None, keep_wp=None):
        e = self.edit
        for s, v in zip(self.ip_spin, (e["initial_pose"]["x"], e["initial_pose"]["y"],
                                       math.degrees(e["initial_pose"]["yaw"]))):
            s.blockSignals(True)
            s.setValue(v)
            s.blockSignals(False)
        t = self.tbl_goals
        t.blockSignals(True)
        t.setRowCount(len(e["goals"]))
        for i, g in enumerate(e["goals"]):
            vals = [g["name"], f"{g['pose']['x']:.3f}", f"{g['pose']['y']:.3f}",
                    f"{math.degrees(g['pose'].get('yaw', 0.0)):.1f}", f"{float(g.get('wait', 0.0)):.1f}",
                    str(len(g["waypoints"]))]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c == 5:
                    it.setFlags(it.flags() & ~Qt.ItemIsEditable)
                t.setItem(i, c, it)
        t.blockSignals(False)
        gi = keep_goal if keep_goal is not None else self.cur_goal()
        if gi is not None and 0 <= gi < len(e["goals"]):
            t.selectRow(gi)
        self.refresh_wp(keep_wp)
        self.map_edit.set_route(self.edit)
        self.tabs.setTabText(1, "목적지 편집 *" if self.dirty else "목적지 편집")

    def refresh_wp(self, keep_wp=None):
        gi = self.cur_goal()
        t = self.tbl_wp
        t.blockSignals(True)
        wps = self.edit["goals"][gi]["waypoints"] if gi is not None else []
        t.setRowCount(len(wps))
        for j, w in enumerate(wps):
            t.setItem(j, 0, QTableWidgetItem(f"{w['x']:.3f}"))
            t.setItem(j, 1, QTableWidgetItem(f"{w['y']:.3f}"))
        t.blockSignals(False)
        self.gb_wp.setTitle(f"경유지 - {self.edit['goals'][gi]['name']}" if gi is not None else "경유지")
        if keep_wp is not None and 0 <= keep_wp < len(wps):
            t.selectRow(keep_wp)

    def cur_goal(self):
        r = self.tbl_goals.currentRow()
        return r if 0 <= r < len(self.edit["goals"]) else None

    def cur_wp(self):
        gi = self.cur_goal()
        r = self.tbl_wp.currentRow()
        if gi is None or not (0 <= r < len(self.edit["goals"][gi]["waypoints"])):
            return None
        return r

    def changed(self):
        self.dirty = True
        self.tabs.setTabText(1, "목적지 편집 *")
        self.map_edit.set_route(self.edit)

    def select(self, sel):
        self.sel = sel
        self.map_edit.set_selected(sel)

    def on_goal_row(self, r):
        self.refresh_wp()
        if r >= 0:
            self.select(("goal", r))

    def on_wp_row(self, r):
        gi = self.cur_goal()
        if gi is not None and r >= 0:
            self.select(("wp", gi, r))

    def on_ip_changed(self):
        x, y, yd = (s.value() for s in self.ip_spin)
        self.edit["initial_pose"] = {"x": x, "y": y, "yaw": math.radians(yd)}
        self.changed()

    def on_goal_item(self, it):
        g = self.edit["goals"][it.row()]
        c, txt = it.column(), it.text().strip()
        try:
            if c == 0:
                if not txt:
                    raise ValueError
                g["name"] = txt
            elif c in (1, 2):
                g["pose"]["xy"[c - 1]] = float(txt)
            elif c == 3:
                g["pose"]["yaw"] = math.radians(float(txt))
            elif c == 4:
                g["wait"] = max(0.0, float(txt))
        except ValueError:
            self.edit_msg.setText("숫자(이름은 빈칸 아님)로 입력하세요")
            self.refresh_edit(keep_goal=it.row())
            return
        self.changed()
        if c == 0:
            self.refresh_wp()

    def on_wp_item(self, it):
        gi = self.cur_goal()
        try:
            self.edit["goals"][gi]["waypoints"][it.row()]["xy"[it.column()]] = float(it.text())
        except (ValueError, TypeError):
            self.edit_msg.setText("숫자로 입력하세요")
            self.refresh_wp(keep_wp=it.row())
            return
        self.changed()

    # ----- 좌표 넣기 (지도 클릭 / RViz Publish Point) -----
    def on_point(self, x, y):
        if self.tabs.currentIndex() != 1 or self.sel is None:
            return
        e = self.edit
        if self.sel == ("start",):
            e["initial_pose"]["x"], e["initial_pose"]["y"] = x, y
            self.changed()
            self.refresh_edit()
        elif self.sel[0] == "goal" and self.sel[1] < len(e["goals"]):
            gi = self.sel[1]
            e["goals"][gi]["pose"]["x"], e["goals"][gi]["pose"]["y"] = x, y
            self.changed()
            self.refresh_edit(keep_goal=gi)
        elif self.sel[0] == "wp":
            gi, j = self.sel[1], self.sel[2]
            if gi < len(e["goals"]) and j < len(e["goals"][gi]["waypoints"]):
                e["goals"][gi]["waypoints"][j] = {"x": x, "y": y}
                self.changed()
                self.refresh_edit(keep_goal=gi, keep_wp=j)
                self.select(("wp", gi, j))
        self.edit_msg.setText(f"좌표 입력: ({x:.3f}, {y:.3f})")

    def _need_robot(self):
        if self.robot is None:
            self.edit_msg.setText("로봇 위치를 아직 몰라요 (map→base_footprint TF 가 없음)")
            return False
        return True

    def ip_from_robot(self):
        if self._need_robot():
            x, y, yaw = self.robot
            self.edit["initial_pose"] = {"x": x, "y": y, "yaw": yaw}
            self.changed()
            self.refresh_edit()

    def goal_from_robot(self):
        gi = self.cur_goal()
        if gi is not None and self._need_robot():
            x, y, yaw = self.robot
            self.edit["goals"][gi]["pose"] = {"x": x, "y": y, "yaw": yaw}
            self.changed()
            self.refresh_edit(keep_goal=gi)

    def wp_from_robot(self):
        gi, j = self.cur_goal(), self.cur_wp()
        if gi is not None and j is not None and self._need_robot():
            self.edit["goals"][gi]["waypoints"][j] = {"x": self.robot[0], "y": self.robot[1]}
            self.changed()
            self.refresh_edit(keep_goal=gi, keep_wp=j)

    # ----- 행 추가/삭제/이동 -----
    def _new_xy(self):
        return (self.robot[0], self.robot[1]) if self.robot else (0.0, 0.0)

    def goal_add(self):
        x, y = self._new_xy()
        names = {g["name"] for g in self.edit["goals"]}
        n = len(self.edit["goals"]) + 1
        while f"goal{n}" in names:
            n += 1
        self.edit["goals"].append({"name": f"goal{n}", "waypoints": [],
                                   "pose": {"x": x, "y": y, "yaw": self.robot[2] if self.robot else 0.0},
                                   "wait": 2.0})
        self.changed()
        self.refresh_edit(keep_goal=len(self.edit["goals"]) - 1)

    def goal_del(self):
        gi = self.cur_goal()
        if gi is None:
            return
        name = self.edit["goals"][gi]["name"]
        if QMessageBox.question(self, "삭제", f"'{name}' 을(를) 삭제할까요?") != QMessageBox.Yes:
            return
        del self.edit["goals"][gi]
        self.changed()
        self.refresh_edit(keep_goal=min(gi, len(self.edit["goals"]) - 1))

    def _move(self, lst, i, d):
        j = i + d
        if 0 <= j < len(lst):
            lst[i], lst[j] = lst[j], lst[i]
            return j
        return None

    def goal_up(self):
        self._goal_move(-1)

    def goal_down(self):
        self._goal_move(1)

    def _goal_move(self, d):
        gi = self.cur_goal()
        if gi is not None and (j := self._move(self.edit["goals"], gi, d)) is not None:
            self.changed()
            self.refresh_edit(keep_goal=j)

    def wp_add(self):
        gi = self.cur_goal()
        if gi is None:
            self.edit_msg.setText("먼저 목적지를 고르세요")
            return
        wps = self.edit["goals"][gi]["waypoints"]
        x, y = self._new_xy()
        j = self.cur_wp()
        pos = len(wps) if j is None else j + 1
        wps.insert(pos, {"x": x, "y": y})
        self.changed()
        self.refresh_edit(keep_goal=gi, keep_wp=pos)
        self.select(("wp", gi, pos))

    def wp_del(self):
        gi, j = self.cur_goal(), self.cur_wp()
        if j is not None:
            del self.edit["goals"][gi]["waypoints"][j]
            self.changed()
            self.refresh_edit(keep_goal=gi, keep_wp=min(j, len(self.edit["goals"][gi]["waypoints"]) - 1))

    def wp_up(self):
        self._wp_move(-1)

    def wp_down(self):
        self._wp_move(1)

    def _wp_move(self, d):
        gi, j = self.cur_goal(), self.cur_wp()
        if j is not None and (k := self._move(self.edit["goals"][gi]["waypoints"], j, d)) is not None:
            self.changed()
            self.refresh_edit(keep_goal=gi, keep_wp=k)

    # ----- 저장 / 되돌리기 -----
    def on_save(self):
        if self.busy:
            self.edit_msg.setText("주행 중에는 저장할 수 없어요. 정지 후 저장하세요")
            return
        names = [g["name"] for g in self.edit["goals"]]
        if len(set(names)) != len(names):
            self.edit_msg.setText("목적지 이름이 겹쳐요")
            return
        try:
            backup = save_route(self.route_path, self.edit)
        except Exception as e:
            self.edit_msg.setText(f"저장 실패: {e}")
            return
        self.route = copy.deepcopy(self.edit)
        self.dirty = False
        self.rebuild_goal_buttons()
        self.refresh_edit()
        self.edit_msg.setText(f"저장했어요: {self.route_path}" + (f"\n백업: {backup}" if backup else ""))

    def on_revert(self):
        if self.dirty and QMessageBox.question(self, "되돌리기", "저장 안 한 수정 내용을 버릴까요?") != QMessageBox.Yes:
            return
        self.route = load_route(self.route_path)
        self.edit = copy.deepcopy(self.route)
        self.dirty = False
        self.rebuild_goal_buttons()
        self.refresh_edit()
        self.edit_msg.setText(f"파일에서 다시 읽었어요: {self.route_path}")

    def closeEvent(self, e):
        if self.dirty and QMessageBox.question(self, "종료", "저장 안 한 수정 내용이 있어요. 그래도 끌까요?") != QMessageBox.Yes:
            e.ignore()
            return
        self.manual_stop()
        self.lift_jog_stop()
        self.led_timer.stop()
        self.node.send_led("off")
        if self.worker.is_busy:              # 주행 중이면 Nav2 목표를 취소하고 끝날 때까지 (최대 3초) 기다림
            self.worker.stop()
            end = time.time() + 3.0
            while self.worker.is_busy and time.time() < end:
                QApplication.processEvents()
                time.sleep(0.05)
        self.worker.quit()
        e.accept()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", default="~/maps/route.yaml")
    ap.add_argument("--map", default="~/maps/warekouse_map.yaml")
    ap.add_argument("--camera", default="/camera/image_raw/compressed")
    ap.add_argument("--max-linear", type=float, default=0.12)
    ap.add_argument("--max-angular", type=float, default=0.8)
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    from amr_ui_lift.ros_side import Bridge, NavWorker, RosThread, UiNode  # rclpy 초기화 뒤에 써야 함

    rclpy.init()
    app = QApplication(sys.argv)
    bridge = Bridge()
    node = UiNode(bridge, args.camera)
    worker = NavWorker(bridge)
    ros = RosThread(node)
    win = MainWindow(args, bridge, node, worker)
    win.show()

    signal.signal(signal.SIGINT, lambda *_: win.close())   # 터미널 Ctrl+C 로도 종료
    tick = QTimer()
    tick.start(200)
    tick.timeout.connect(lambda: None)

    code = app.exec_()
    try:
        node.send_cmd(0.0, 0.0)
        ros.shutdown()
        rclpy.try_shutdown()
    except Exception:
        pass
    sys.exit(code)


if __name__ == "__main__":
    main()
