#!/usr/bin/env python3
"""
STS3215 속도/위치(엔코더) 확인 테스트
정방향 → 역방향으로 일정 시간 돌리면서, interval초마다
원시위치 / 누적위치 / 구간변화 / 평균속도 / 각속도 / rpm / 서보속도 / 누적각을 출력한다.

사용 예:
  python3 sts3215_vel_pos_test.py                                  # 500 step/s, 15초, 3초마다
  python3 sts3215_vel_pos_test.py --speed 1000 --sec 15 --interval 3
  python3 sts3215_vel_pos_test.py --port /dev/ttyACM0 --id 1

  # 정해진 바퀴 수만큼 돌고 멈추기 (정방향 N바퀴 → 역방향 N바퀴로 원위치)
  python3 sts3215_vel_pos_test.py --turn 1
  python3 sts3215_vel_pos_test.py --turn 2 --speed 800

  # 최대 속도 측정 후 80%, 90%로 돌려보기
  python3 sts3215_vel_pos_test.py --max-test
  python3 sts3215_vel_pos_test.py --max-test --wheel-radius 0.033
"""
import argparse
import math
import sys
import time

import scservo_sdk as scs

# ---- STS3215 메모리 테이블 (주요 주소) ----
ADDR_ID = 5            # EEPROM
ADDR_BAUD = 6          # EEPROM (0 = 1Mbps)
ADDR_MIN_ANGLE = 9     # EEPROM, 2byte
ADDR_MAX_ANGLE = 11    # EEPROM, 2byte
ADDR_MODE = 33         # EEPROM (0=위치, 1=속도/휠, 2=PWM, 3=스텝)
ADDR_TORQUE = 40       # RAM
ADDR_ACC = 41          # RAM
ADDR_GOAL_POS = 42     # RAM, 2byte
ADDR_GOAL_SPEED = 46   # RAM, 2byte (step/s, bit15 = 부호)
ADDR_LOCK = 55         # RAM (0 = EEPROM 쓰기 허용, 1 = 잠금)
ADDR_PRES_POS = 56     # 2byte, 0~4095 (1회전 = 4096 step)
ADDR_PRES_SPEED = 58   # 2byte, bit15 = 부호
ADDR_PRES_LOAD = 60    # 2byte, bit10 = 부호
ADDR_PRES_VOLT = 62    # 1byte, 0.1V 단위
ADDR_PRES_TEMP = 63    # 1byte, ℃
ADDR_PRES_CURRENT = 69 # 2byte (raw)

MODE_POSITION = 0
MODE_WHEEL = 1


def to_signed(v, bit=15):
    return -(v & ~(1 << bit)) if v & (1 << bit) else v


def from_signed(v, bit=15):
    return (abs(v) | (1 << bit)) if v < 0 else v


class Bus:
    def __init__(self, port, baud):
        self.port = scs.PortHandler(port)
        self.pkt = scs.PacketHandler(0)  # 0 = STS/SMS 프로토콜(리틀엔디안)
        if not self.port.openPort():
            sys.exit(f"[에러] 포트를 열 수 없음: {port} (권한/경로 확인)")
        if not self.port.setBaudRate(baud):
            sys.exit(f"[에러] 보레이트 설정 실패: {baud}")

    def _check(self, comm, err, what):
        if comm != scs.COMM_SUCCESS:
            raise IOError(f"{what} 실패: {self.pkt.getTxRxResult(comm)}")
        if err != 0:
            print(f"[경고] {what}: {self.pkt.getRxPacketError(err)}")

    def _flush(self):
        """늦게 도착한 응답이 다음 읽기에 섞이지 않도록 수신 버퍼 비우기"""
        time.sleep(0.05)
        self.port.ser.reset_input_buffer()

    def ping(self, sid):
        model, comm, err = self.pkt.ping(self.port, sid)
        return model if comm == scs.COMM_SUCCESS else None

    def w1(self, sid, addr, val):
        comm, err = self.pkt.write1ByteTxRx(self.port, sid, addr, val)
        self._check(comm, err, f"write1(id={sid}, addr={addr})")

    def w2(self, sid, addr, val):
        comm, err = self.pkt.write2ByteTxRx(self.port, sid, addr, val)
        self._check(comm, err, f"write2(id={sid}, addr={addr})")

    def r1(self, sid, addr):
        val, comm, err = self.pkt.read1ByteTxRx(self.port, sid, addr)
        self._check(comm, err, f"read1(id={sid}, addr={addr})")
        return val

    def r2(self, sid, addr):
        val, comm, err = self.pkt.read2ByteTxRx(self.port, sid, addr)
        self._check(comm, err, f"read2(id={sid}, addr={addr})")
        return val

    # ---- [v2 추가] EEPROM 쓰기: 응답 대신 "다시 읽어서" 확인 ----
    def write_eeprom(self, sid, addr, val, retries=3):
        for i in range(retries):
            self.pkt.write1ByteTxRx(self.port, sid, addr, val)  # 응답은 확인 안 함
            self._flush()
            try:
                if self.r1(sid, addr) == val:
                    return
            except IOError:
                pass
            print(f"[재시도 {i + 1}] addr={addr} 쓰기 확인 실패")
        raise IOError(f"EEPROM 쓰기 실패: id={sid}, addr={addr}, val={val}")

    # ---- [v2 수정] 이미 같은 모드면 건너뛰고, EEPROM 쓰기는 write_eeprom 사용 ----
    def set_mode(self, sid, mode):
        if self.r1(sid, ADDR_MODE) == mode:
            return
        self.w1(sid, ADDR_TORQUE, 0)
        self.w1(sid, ADDR_LOCK, 0)
        self.write_eeprom(sid, ADDR_MODE, mode)
        self.w1(sid, ADDR_LOCK, 1)

    def close(self):
        self.port.closePort()


STEP_TO_RAD = 2 * math.pi / 4096


def cmd_log(bus, args):
    sid = args.id
    bus.set_mode(sid, MODE_WHEEL)
    bus.w1(sid, ADDR_ACC, 50)
    bus.w1(sid, ADDR_TORQUE, 1)
    try:
        for spd in [args.speed, -args.speed]:
            name = "정방향" if spd > 0 else "역방향"
            print(f"\n===== {name} | 목표 {spd} step/s = {spd * STEP_TO_RAD:.3f} rad/s"
                  f" = {spd * 60 / 4096:.2f} rpm | {args.sec:g}초 =====")
            print(" 시간[s] | 원시위치 | 누적[step] | 구간변화[step] | 평균속도[step/s] "
                  "| 각속도[rad/s] |  rpm  | 서보속도[step/s] | 누적각[deg]")

            last_raw = bus.r2(sid, ADDR_PRES_POS)
            accum = 0          # 4095→0 넘어감을 보정한 누적 step
            seg_start = 0      # 구간 시작 시점의 누적값
            bus.w2(sid, ADDR_GOAL_SPEED, from_signed(spd))
            t0 = t_seg = time.time()
            next_print = args.interval

            while True:
                now = time.time()
                el = now - t0
                raw = bus.r2(sid, ADDR_PRES_POS)
                d = raw - last_raw
                if d > 2048:       # 0 → 4095 로 넘어감 (역방향)
                    d -= 4096
                elif d < -2048:    # 4095 → 0 으로 넘어감 (정방향)
                    d += 4096
                accum += d
                last_raw = raw

                if el >= next_print - 1e-3:
                    seg = accum - seg_start
                    avg = seg / (now - t_seg)
                    v_servo = to_signed(bus.r2(sid, ADDR_PRES_SPEED))
                    print(f"{el:7.1f}  | {raw:7d}  | {accum:9d}  | {seg:+13d}  | {avg:15.1f}  "
                          f"| {avg * STEP_TO_RAD:12.3f}  | {avg * 60 / 4096:5.2f} | {v_servo:15d}  "
                          f"| {accum * 360 / 4096:10.1f}")
                    seg_start, t_seg = accum, now
                    next_print += args.interval
                if el >= args.sec:
                    break
                time.sleep(0.02)

            bus.w2(sid, ADDR_GOAL_SPEED, 0)
            overall = accum / args.sec
            print(f"--- {name} 요약: 총 {accum:+d} step = {accum / 4096:+.3f} 바퀴"
                  f" = {accum * 360 / 4096:+.1f}°, 전체 평균 {overall:.1f} step/s"
                  f" ({overall * STEP_TO_RAD:.3f} rad/s), 목표 대비 {overall / spd * 100:.1f}%")
            time.sleep(1.0)
    finally:
        bus.w2(sid, ADDR_GOAL_SPEED, 0)
        bus.w1(sid, ADDR_TORQUE, 0)
        bus.set_mode(sid, MODE_POSITION)
        print("\n정지, 토크 OFF, 위치 모드로 복귀")


# ---- 정해진 바퀴 수만큼 돌고 멈추기 ----
MIN_SPEED = 40     # 목표 근처에서의 최저 속도 [step/s]
SLOW_GAIN = 3      # 남은 step × 이 값 = 속도 (목표에 가까울수록 느려짐)
STOP_TOL = 2       # 남은 거리가 이 step 이하면 정지


def unwrap(raw, last_raw):
    d = raw - last_raw
    if d > 2048:
        d -= 4096
    elif d < -2048:
        d += 4096
    return d


def move_turns(bus, sid, turns, max_speed, label):
    target = int(round(turns * 4096))
    direction = 1 if target > 0 else -1
    start_raw = last_raw = bus.r2(sid, ADDR_PRES_POS)
    accum = 0
    t0 = time.time()
    timeout = abs(target) / MIN_SPEED + 5
    print(f"\n===== {label}: 목표 {target:+d} step ({turns:+g}바퀴), 시작 원시위치 {start_raw} =====")

    while True:
        raw = bus.r2(sid, ADDR_PRES_POS)
        accum += unwrap(raw, last_raw)
        last_raw = raw
        remaining = target - accum
        if remaining * direction <= STOP_TOL:
            break
        spd = min(max_speed, max(MIN_SPEED, int(abs(remaining) * SLOW_GAIN)))
        bus.w2(sid, ADDR_GOAL_SPEED, from_signed(direction * spd))
        print(f"   누적={accum:+6d}  남은={remaining:+6d}  명령속도={direction * spd:+5d}", end="\r")
        if time.time() - t0 > timeout:
            raise RuntimeError("시간 초과: 서보가 목표까지 가지 못함")
        time.sleep(0.01)

    bus.w2(sid, ADDR_GOAL_SPEED, 0)
    elapsed = time.time() - t0
    time.sleep(0.5)                          # 완전히 멈춘 뒤 최종 위치 측정
    raw = bus.r2(sid, ADDR_PRES_POS)
    accum += unwrap(raw, last_raw)
    err = accum - target
    print()
    print(f"   걸린 시간 {elapsed:.2f}s | 최종 원시위치 {raw} | 실제 {accum:+d} step"
          f" | 오차 {err:+d} step ({err * 360 / 4096:+.2f}°)")
    return raw


def cmd_turn(bus, args):
    sid = args.id
    bus.set_mode(sid, MODE_WHEEL)
    bus.w1(sid, ADDR_ACC, 50)
    bus.w1(sid, ADDR_TORQUE, 1)
    try:
        start = bus.r2(sid, ADDR_PRES_POS)
        move_turns(bus, sid, args.turn, args.speed, "정방향")
        time.sleep(1.0)
        end = move_turns(bus, sid, -args.turn, args.speed, "역방향")
        back = unwrap(end, start)
        print(f"\n--- 원위치 비교: 출발 {start} → 복귀 {end} (차이 {back:+d} step, {back * 360 / 4096:+.2f}°)")
    finally:
        bus.w2(sid, ADDR_GOAL_SPEED, 0)
        bus.w1(sid, ADDR_TORQUE, 0)
        bus.set_mode(sid, MODE_POSITION)
        print("\n정지, 토크 OFF, 위치 모드로 복귀")


# ---- 최대 속도 측정 + 80% / 90% 확인 ----
def measure_speed(bus, sid, cmd, sec, settle=1.0):
    """cmd 속도로 돌리고, 가속(settle초) 이후 sec초 동안의 평균 속도를 위치 변화로 계산"""
    bus.w2(sid, ADDR_GOAL_SPEED, from_signed(cmd))
    last_raw = bus.r2(sid, ADDR_PRES_POS)
    accum = 0
    t0 = time.time()
    start_accum = t_start = None
    while True:
        now = time.time()
        raw = bus.r2(sid, ADDR_PRES_POS)
        accum += unwrap(raw, last_raw)
        last_raw = raw
        el = now - t0
        if start_accum is None and el >= settle:
            start_accum, t_start = accum, now
        if el >= settle + sec:
            return (accum - start_accum) / (now - t_start)
        time.sleep(0.01)


def speed_row(label, cmd, meas, radius):
    rad_s = meas * STEP_TO_RAD
    line = (f"{label:>8} | 명령 {cmd:6d} | 측정 {meas:8.1f} step/s | {rad_s:6.2f} rad/s"
            f" | {meas * 60 / 4096:6.1f} rpm | 명령 대비 {meas / cmd * 100:5.1f}%")
    if radius:
        line += f" | 바퀴 {rad_s * radius:5.3f} m/s"
    print(line)


def cmd_max(bus, args):
    sid = args.id
    radius = args.wheel_radius
    bus.set_mode(sid, MODE_WHEEL)
    bus.w1(sid, ADDR_ACC, 50)
    bus.w1(sid, ADDR_TORQUE, 1)
    try:
        print("===== 1단계: 명령 속도를 올리며 최대 속도 찾기 (각 2초) =====")
        best, prev = 0.0, 0.0
        for cmd in range(1000, args.sweep_max + 1, 1000):
            meas = measure_speed(bus, sid, cmd, 2.0)
            speed_row("스윕", cmd, meas, radius)
            best = max(best, meas)
            # 명령의 90%도 못 따라가고, 이전보다 3% 미만으로만 늘면 → 최대 속도 도달
            if meas < cmd * 0.9 and meas < prev * 1.03:
                print("   → 더 이상 빨라지지 않음: 최대 속도 도달")
                break
            prev = meas

        print(f"\n측정된 최대 속도: {best:.1f} step/s = {best * STEP_TO_RAD:.2f} rad/s"
              f" = {best * 60 / 4096:.1f} rpm (전압 {bus.r1(sid, ADDR_PRES_VOLT) / 10:.1f}V 기준)")

        print("\n===== 2단계: 최대 속도의 80% / 90%로 회전 (각 5초) =====")
        for pct in (80, 90):
            cmd = int(best * pct / 100)
            meas = measure_speed(bus, sid, cmd, 5.0)
            speed_row(f"{pct}%", cmd, meas, radius)

        bus.w2(sid, ADDR_GOAL_SPEED, 0)
        time.sleep(0.5)
        print(f"\n종료 후 온도 {bus.r1(sid, ADDR_PRES_TEMP)}℃, 전압 {bus.r1(sid, ADDR_PRES_VOLT) / 10:.1f}V")
    finally:
        bus.w2(sid, ADDR_GOAL_SPEED, 0)
        bus.w1(sid, ADDR_TORQUE, 0)
        bus.set_mode(sid, MODE_POSITION)
        print("\n정지, 토크 OFF, 위치 모드로 복귀")


def main():
    ap = argparse.ArgumentParser(description="STS3215 속도/위치 확인 테스트")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--speed", type=int, default=500, help="목표 속도 [step/s]")
    ap.add_argument("--sec", type=float, default=15.0, help="한 방향 회전 시간 [s]")
    ap.add_argument("--interval", type=float, default=3.0, help="출력 간격 [s]")
    ap.add_argument("--turn", type=float, default=None,
                    help="지정하면 그 바퀴 수만큼만 돌고 멈춤 (예: 1, 0.5, 2)")
    ap.add_argument("--max-test", action="store_true",
                    help="최대 속도를 측정한 뒤 80%%, 90%%로 돌려봄")
    ap.add_argument("--sweep-max", type=int, default=10000,
                    help="최대 속도 탐색 시 올려볼 명령 상한 [step/s]")
    ap.add_argument("--wheel-radius", type=float, default=None,
                    help="바퀴 반지름 [m]. 주면 선속도(m/s)도 표시")
    args = ap.parse_args()

    bus = Bus(args.port, args.baud)
    try:
        if args.max_test:
            cmd_max(bus, args)
        elif args.turn is not None:
            cmd_turn(bus, args)
        else:
            cmd_log(bus, args)
    finally:
        bus.close()


if __name__ == "__main__":
    main()