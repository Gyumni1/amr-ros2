"""
리프트 (STS3215, 위치 모드 + 멀티턴) -- amr_base_driver 안에서 바퀴와 같은 버스로 제어

  LiftCore : ROS 없는 제어 로직 (상태 기계, 안전 검사). base_driver 의 loop() 에서 update() 호출
  LiftRos  : ROS 인터페이스 (서비스/토픽) -> LiftCore 호출

ROS 인터페이스 (노드 amr_base_driver 아래)
  서비스 (std_srvs/Trigger):  lift/up  lift/down  lift/stop  lift/set_home  lift/extract
  구독:  lift/goto  (std_msgs/Int32, 원점 기준 스텝)
         lift/jog   (std_msgs/Int8: +1 위 / -1 아래 / 0 멈춤. 0.3초 안 오면 자동 멈춤)
         lift/set_config (std_msgs/String, JSON: {"down":180,"up":2450,...})
  발행:  lift/status (std_msgs/String, JSON, 10Hz)

설정/원점 파일: ~/lift_calib.yaml (PC 의 lift_ui.py 와 같은 형식)
"""
import json
import os
import time

import yaml

REG_MIN_ANGLE, REG_OFFSET, REG_MODE = 9, 31, 33
REG_TORQUE, REG_ACC, REG_GOAL, REG_SPEED, REG_POS = 40, 41, 42, 46, 56

DEFAULTS = {
    "bottom": None, "up_dir": -1,
    "down": 180, "up": 2450, "min": 150, "max": 2600,
    "speed": 400, "acc": 10, "extract": 3300, "extract_speed": 250,
    "steps_per_mm": 54, "stall_time": 1.0, "off_after_down": True,
}
EDITABLE = ("down", "up", "min", "max", "speed", "acc", "extract", "extract_speed",
            "steps_per_mm", "stall_time", "off_after_down")


def u16(b, i=0):
    return b[i] | (b[i + 1] << 8)


def le(v):
    return [v & 0xFF, (v >> 8) & 0xFF]


def sm_dec(v, bit=15):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v & ((1 << bit) - 1)


def sm_enc(x, bit=15):
    return (abs(int(x)) & ((1 << bit) - 1)) | ((1 << bit) if x < 0 else 0)


class LiftCore:
    """state: no_home / idle / arming / moving / jog / error"""

    def __init__(self, bus, sid, cfg_path, log=print):
        self.bus, self.sid, self.log = bus, sid, log
        self.path = os.path.expanduser(cfg_path)
        self.cfg = dict(DEFAULTS)
        try:
            with open(self.path) as f:
                saved = yaml.safe_load(f) or {}
            self.cfg.update({k: v for k, v in saved.items() if k in DEFAULTS})
        except FileNotFoundError:
            pass
        self.state, self.msg = "idle", ""
        self.torque = False
        self.pos = self.load = self.cur = None
        self.motion = None      # dict(goal, name, speed, t0, err0, hist, timeout, kind, peak)
        self.pending = None     # 토크 켜는 중에 대기하는 동작
        self.arm = None         # (t, pos)
        self.jog_t = 0.0
        self.last_result = ""
        self.estop = False

        mode, _ = bus.read(sid, REG_MODE, 1)
        lim, _ = bus.read(sid, REG_MIN_ANGLE, 4)
        if mode is None or lim is None:
            raise IOError(f"lift ID {sid} 응답 없음")
        if mode[0] != 0 or u16(lim, 0) != 0 or u16(lim, 2) != 0:
            self._error(f"서보 설정이 멀티턴 위치 모드가 아니에요 (모드 {mode[0]}, 각도제한 {u16(lim, 0)}~{u16(lim, 2)}). "
                        "PC 의 lift_ui.py [멀티턴 설정] 후 12V 재시작")
            self.bad_setup = True
        else:
            self.bad_setup = False
        self._w(REG_TORQUE, [0])
        self.read()
        self._check_home()

    # ---------- 저수준 ----------
    def _w(self, addr, data):
        try:
            self.bus.write(self.sid, addr, data)
            return True
        except IOError as e:
            self.log(f"lift write 실패: {e}")
            return False

    def read(self):
        d, _ = self.bus.read(self.sid, REG_POS, 15)
        if d is None:
            return False
        self.pos, self.load, self.cur = sm_dec(u16(d, 0)), sm_dec(u16(d, 4), 10), u16(d, 13)
        return True

    def rel(self, pos=None):
        pos = self.pos if pos is None else pos
        if self.cfg["bottom"] is None or pos is None:
            return None
        return (pos - self.cfg["bottom"]) * self.cfg["up_dir"]

    def to_servo(self, r):
        return self.cfg["bottom"] + self.cfg["up_dir"] * int(r)

    def save(self):
        data = dict(self.cfg)
        data["saved"] = time.strftime("%Y-%m-%d %H:%M:%S")
        try:
            with open(self.path, "w") as f:
                yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
        except OSError as e:
            self.log(f"lift 설정 저장 실패: {e}")

    def _error(self, m):
        self.state, self.msg = "error", m
        self.log(f"lift: {m}")

    def _check_home(self):
        if self.bad_setup:
            return
        r = self.rel()
        if r is None:
            self.state, self.msg = "no_home", "원점 없음: 리프트를 완전히 밀어 넣고 원점 설정"
        elif not (-150 <= r <= self.cfg["max"] + 150):
            self.state, self.msg = "no_home", f"위치({r})가 범위 밖: 리프트를 다시 넣었다면 원점 설정"
        elif self.state in ("no_home", "error"):
            self.state, self.msg = "idle", "준비"
        else:
            self.state = "idle"
            if not self.msg:
                self.msg = "준비 (저장된 원점 사용. 리프트를 다시 넣었다면 원점 설정)"

    def _hold_off(self):
        if self.pos is not None:
            self._w(REG_GOAL, le(sm_enc(self.pos)))
        self._w(REG_TORQUE, [0])
        self.torque = False

    # ---------- 명령 (True/False, 메시지) ----------
    def _ready(self, allow_outside=False):
        if self.estop:
            return False, "비상정지 중이에요. 해제한 뒤 다시 하세요"
        if self.bad_setup:
            return False, self.msg
        if self.state == "no_home" and not allow_outside:
            return False, self.msg
        if self.cfg["bottom"] is None:
            return False, "원점 없음"
        return True, ""

    def _start(self, r, name, speed, kind="move", clamp=True, now=None):
        ok, why = self._ready(allow_outside=(kind == "extract"))
        if not ok:
            return False, why
        if clamp:
            r = max(self.cfg["min"], min(int(r), self.cfg["max"]))
        job = {"goal": self.to_servo(r), "rel": r, "name": name, "speed": int(speed), "kind": kind}
        if self.torque:
            self._go(job, now or time.monotonic())
        else:
            self.pending = job
            p = self.pos
            self._w(REG_ACC, [int(self.cfg["acc"])] + le(sm_enc(p)) + le(0) + le(int(speed)))
            self._w(REG_TORQUE, [1])
            self.torque = True
            self.arm = (now or time.monotonic(), p)
            self.state, self.msg = "arming", f"{name}: 토크 켜는 중"
        return True, f"{name}: {r} 스텝으로 이동 시작"

    def _go(self, job, now):
        self._w(REG_SPEED, le(job["speed"]))
        self._w(REG_GOAL, le(sm_enc(job["goal"])))
        dist = abs(job["goal"] - self.pos)
        self.motion = dict(job, t0=now, err0=dist, hist=[(now, self.pos)], peak=0,
                           timeout=dist / max(1, job["speed"]) + 3.0)
        self.state = "jog" if job["kind"] == "jog" else "moving"
        self.msg = f"{job['name']}: {job['rel']} 스텝으로 이동 중"

    def up(self):
        return self._start(self.cfg["up"], "올림", self.cfg["speed"])

    def down(self):
        return self._start(self.cfg["down"], "내림", self.cfg["speed"], kind="down")

    def goto(self, r, speed=None):
        return self._start(r, "이동", speed or self.cfg["speed"])

    def jog(self, d, now=None):
        now = now or time.monotonic()
        if d == 0:
            if self.motion and self.motion["kind"] == "jog":
                self.motion = None
                self._w(REG_GOAL, le(sm_enc(self.pos)))
                self.state, self.msg = "idle", "수동 멈춤 (토크 켜진 채 유지)"
            return True, "jog 멈춤"
        self.jog_t = now
        if self.motion and self.motion["kind"] == "jog":
            return True, "jog 계속"
        return self._start(self.cfg["max"] if d > 0 else self.cfg["min"], "수동", self.cfg["speed"], "jog", now=now)

    def stop(self):
        self.motion = self.pending = self.arm = None
        self._hold_off()
        if self.state not in ("no_home", "error"):
            self.state = "idle"
        self.msg = "정지 (토크 꺼짐)"
        return True, self.msg

    def set_home(self):
        if self.bad_setup:
            return False, self.msg
        self.stop()
        self.read()
        self.cfg["bottom"] = int(self.pos)
        self.save()
        self.state, self.msg = "idle", f"원점 설정 (서보 값 {self.pos})"
        return True, self.msg

    def extract(self):
        ok, m = self._start(self.cfg["extract"], "리프트 빼기", self.cfg["extract_speed"], "extract", clamp=False)
        return ok, ("리프트 빼기 시작. 리프트를 손으로 받으세요" if ok else m)

    def set_config(self, new):
        c = dict(self.cfg)
        for k, v in new.items():
            if k in EDITABLE:
                c[k] = bool(v) if k == "off_after_down" else (float(v) if k == "stall_time" else int(v))
        if not (c["min"] <= c["down"] < c["up"] <= c["max"]):
            return False, "최소 ≤ 내림 < 올림 ≤ 최대 가 아니에요"
        self.cfg = c
        self.save()
        return True, "설정 저장"

    # ---------- 주기 갱신 (base_driver loop 에서) ----------
    def update(self, now=None):
        now = now or time.monotonic()
        if not self.read():
            return
        if self.arm:                                         # 토크 켠 직후 튀는지 확인
            t, p = self.arm
            if abs(self.pos - p) > 30:
                self.arm = self.pending = None
                self._hold_off()
                self._error(f"토크를 켜자마자 {self.pos - p:+d} 스텝 움직여서 껐어요 (서보 설정 확인, 12V 재시작)")
                return
            if now - t >= 0.25:
                job, self.arm, self.pending = self.pending, None, None
                if job:
                    self._go(job, now)
            return
        m = self.motion
        if m is None:
            if self.state in ("idle", "no_home") and not self.torque:
                self._check_home()
            return
        if m["kind"] == "jog" and now - self.jog_t > 0.3:     # UI 신호 끊김 -> 멈춤
            self.jog(0)
            self.msg = "수동: 신호가 끊겨서 멈춤"
            return
        err = abs(m["goal"] - self.pos)
        m["peak"] = max(m["peak"], abs(self.load))
        m["hist"] = [h for h in m["hist"] + [(now, self.pos)] if now - h[0] <= self.cfg["stall_time"]]
        if err <= 8:
            self.motion = None
            dt = now - m["t0"]
            self.last_result = f"{m['name']} 도착 ({dt:.1f}초, 최대 부하 {m['peak'] / 10:.1f}%)"
            self.state, self.msg = "idle", self.last_result
            if m["kind"] == "down" and self.cfg["off_after_down"]:
                self._hold_off()
            if m["kind"] == "extract":
                self._finish_extract(True)
            return
        why = None
        if m["kind"] != "jog" and now - m["t0"] > 0.5 and err > m["err0"] + 30:
            why = "반대 방향으로 움직임"
        elif m["kind"] != "jog" and now - m["t0"] > m["timeout"]:
            why = f"시간 초과 (남은 {err} 스텝)"
        elif now - m["t0"] > self.cfg["stall_time"] and abs(m["hist"][-1][1] - m["hist"][0][1]) < 5:
            why = f"걸림 (남은 {err} 스텝, 부하 {self.load / 10:.1f}%)"
        if why:
            self.motion = None
            self._hold_off()
            if m["kind"] == "extract":
                self._finish_extract(False, why)
                return
            self.last_result = f"{m['name']} 멈춤: {why}"
            self.state, self.msg = "idle", self.last_result + " -> 토크 끔"
            self.log(f"lift: {self.msg}")

    def _finish_extract(self, ok, why=""):
        self._hold_off()
        self.cfg["bottom"] = None
        self.save()
        self.state = "no_home"
        self.msg = "리프트 빼기 끝. 다시 넣은 뒤 원점 설정" + ("" if ok else f" (참고: {why})")
        self.last_result = self.msg

    def status(self):
        r = self.rel()
        return {
            "state": self.state, "msg": self.msg, "pos": r, "raw": self.pos,
            "mm": None if r is None else round(r / max(1, self.cfg["steps_per_mm"]), 1),
            "torque": self.torque, "load": None if self.load is None else self.load / 10,
            "current_ma": None if self.cur is None else round(self.cur * 6.5),
            "target": self.motion["rel"] if self.motion else None,
            "estop": self.estop,
            "last": self.last_result,
            "cfg": {k: self.cfg[k] for k in EDITABLE},
        }

    def set_estop(self, on):
        """비상정지: 움직이던 건 그 자리에서 멈추고 토크는 유지 (물건을 떨어뜨리지 않게)"""
        self.estop = bool(on)
        if on:
            self.motion = self.pending = self.arm = None
            if self.pos is not None and self.torque:
                self._w(REG_GOAL, le(sm_enc(self.pos)))
            self.msg = "비상정지: 그 자리에서 멈춤 (토크 유지)"
        else:
            self.msg = "비상정지 해제"

    def shutdown(self):
        """드라이버 종료: 움직이던 건 그 자리에서 멈춤. 토크는 유지 (물건을 들고 있을 수 있어서)"""
        self.motion = self.pending = self.arm = None
        if self.pos is not None and self.torque:
            self._w(REG_GOAL, le(sm_enc(self.pos)))


class LiftRos:
    """amr_base_driver 노드에 리프트 서비스/토픽을 붙임"""

    def __init__(self, node, core):
        from std_msgs.msg import Int8, Int32, String
        from std_srvs.srv import Trigger

        self.node, self.core = node, core
        self.String = String

        def srv(name, fn):
            def cb(_req, res):
                res.success, res.message = fn()
                node.get_logger().info(f"lift/{name}: {res.message}")
                return res
            node.create_service(Trigger, f"lift/{name}", cb)

        srv("up", core.up)
        srv("down", core.down)
        srv("stop", core.stop)
        srv("set_home", core.set_home)
        srv("extract", core.extract)
        node.create_subscription(Int32, "lift/goto", lambda m: self._log(core.goto(m.data)), 10)
        node.create_subscription(Int8, "lift/jog", lambda m: core.jog(int(m.data)), 10)
        node.create_subscription(String, "lift/set_config", self._on_config, 10)
        self.pub = node.create_publisher(String, "lift/status", 10)
        self.last_pub = 0.0

    def _log(self, r):
        ok, m = r
        (self.node.get_logger().info if ok else self.node.get_logger().warn)(f"lift: {m}")

    def _on_config(self, msg):
        try:
            self._log(self.core.set_config(json.loads(msg.data)))
        except (ValueError, TypeError) as e:
            self.node.get_logger().warn(f"lift/set_config 형식 오류: {e}")

    def update(self):
        try:
            self.core.update()
        except IOError as e:
            self.node.get_logger().warn(f"lift: {e}", throttle_duration_sec=2.0)
        now = time.monotonic()
        if now - self.last_pub >= 0.1:
            self.last_pub = now
            self.pub.publish(self.String(data=json.dumps(self.core.status(), ensure_ascii=False)))
