#!/usr/bin/env python3
"""
STS3215 단일 서보 동작 확인 스크립트
의존성: pip install feetech-servo-sdk   (import 이름: scservo_sdk)

사용 예:
  python3 sts3215_test.py --port /dev/ttyACM0 scan
  python3 sts3215_test.py --port /dev/ttyACM0 --id 1 info
  python3 sts3215_test.py --port /dev/ttyACM0 --id 1 pos
  python3 sts3215_test.py --port /dev/ttyACM0 --id 1 wheel --speed 500 --sec 3
  python3 sts3215_test.py --port /dev/ttyACM0 --id 1 setid --new 2
"""
import argparse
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

    def set_mode(self, sid, mode):
        """운전 모드는 EEPROM 값 → 토크 OFF, 잠금 해제 후 쓰고 다시 잠금."""
        self.w1(sid, ADDR_TORQUE, 0)
        self.w1(sid, ADDR_LOCK, 0)
        self.w1(sid, ADDR_MODE, mode)
        self.w1(sid, ADDR_LOCK, 1)

    def close(self):
        self.port.closePort()


def cmd_scan(bus, args):
    print(f"ID 0~{args.max_id} 스캔 중...")
    found = []
    for sid in range(0, args.max_id + 1):
        model = bus.ping(sid)
        if model is not None:
            print(f"  발견: ID={sid}, model={model}")
            found.append(sid)
    if not found:
        print("응답 없음 → 전원/케이블/보레이트/점퍼(Waveshare는 B 위치) 확인")


def cmd_info(bus, args):
    sid = args.id
    if bus.ping(sid) is None:
        sys.exit(f"[에러] ID {sid} 응답 없음")
    print(f"ID               : {sid}")
    print(f"모드             : {bus.r1(sid, ADDR_MODE)} (0=위치, 1=휠)")
    print(f"각도 제한        : {bus.r2(sid, ADDR_MIN_ANGLE)} ~ {bus.r2(sid, ADDR_MAX_ANGLE)}")
    print(f"현재 위치        : {bus.r2(sid, ADDR_PRES_POS)} / 4095")
    print(f"현재 속도        : {to_signed(bus.r2(sid, ADDR_PRES_SPEED))} step/s")
    print(f"현재 부하        : {to_signed(bus.r2(sid, ADDR_PRES_LOAD), 10)} (raw)")
    print(f"전압             : {bus.r1(sid, ADDR_PRES_VOLT) / 10:.1f} V")
    print(f"온도             : {bus.r1(sid, ADDR_PRES_TEMP)} ℃")
    print(f"전류             : {bus.r2(sid, ADDR_PRES_CURRENT)} (raw)")


def cmd_pos(bus, args):
    sid = args.id
    bus.set_mode(sid, MODE_POSITION)
    bus.w1(sid, ADDR_ACC, 50)
    bus.w2(sid, ADDR_GOAL_SPEED, 1000)
    bus.w1(sid, ADDR_TORQUE, 1)
    try:
        for target in [2048, 2048 + 512, 2048 - 512, 2048]:
            print(f"→ 목표 {target}")
            bus.w2(sid, ADDR_GOAL_POS, target)
            t0 = time.time()
            while time.time() - t0 < 1.5:
                print(f"   위치={bus.r2(sid, ADDR_PRES_POS)}", end="\r")
                time.sleep(0.05)
            print()
    finally:
        bus.w1(sid, ADDR_TORQUE, 0)
        print("토크 OFF")


def cmd_wheel(bus, args):
    sid = args.id
    bus.set_mode(sid, MODE_WHEEL)
    bus.w1(sid, ADDR_ACC, 50)
    bus.w1(sid, ADDR_TORQUE, 1)
    try:
        for spd in [args.speed, -args.speed]:
            print(f"→ 목표 속도 {spd} step/s (≈ {spd * 60 / 4096:.1f} rpm)")
            bus.w2(sid, ADDR_GOAL_SPEED, from_signed(spd))
            t0 = time.time()
            while time.time() - t0 < args.sec:
                p = bus.r2(sid, ADDR_PRES_POS)
                v = to_signed(bus.r2(sid, ADDR_PRES_SPEED))
                print(f"   위치={p:4d}  속도={v:5d}", end="\r")
                time.sleep(0.05)
            print()
            bus.w2(sid, ADDR_GOAL_SPEED, 0)
            time.sleep(0.5)
    finally:
        bus.w2(sid, ADDR_GOAL_SPEED, 0)
        bus.w1(sid, ADDR_TORQUE, 0)
        if not args.keep_wheel:
            bus.set_mode(sid, MODE_POSITION)
            print("정지, 토크 OFF, 위치 모드로 복귀")
        else:
            print("정지, 토크 OFF (휠 모드 유지)")


def cmd_setid(bus, args):
    old, new = args.id, args.new
    if bus.ping(old) is None:
        sys.exit(f"[에러] ID {old} 응답 없음")
    if bus.ping(new) is not None:
        sys.exit(f"[에러] ID {new} 가 이미 버스에 있음")
    bus.w1(old, ADDR_TORQUE, 0)
    bus.w1(old, ADDR_LOCK, 0)
    bus.w1(old, ADDR_ID, new)
    time.sleep(0.05)
    bus.w1(new, ADDR_LOCK, 1)  # 이제부터는 새 ID로 응답
    print(f"ID 변경 완료: {old} → {new}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--id", type=int, default=1)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("scan"); s.add_argument("--max-id", type=int, default=20)
    sub.add_parser("info")
    sub.add_parser("pos")
    w = sub.add_parser("wheel")
    w.add_argument("--speed", type=int, default=500)
    w.add_argument("--sec", type=float, default=3.0)
    w.add_argument("--keep-wheel", action="store_true")
    i = sub.add_parser("setid"); i.add_argument("--new", type=int, required=True)
    args = ap.parse_args()

    bus = Bus(args.port, args.baud)
    try:
        {"scan": cmd_scan, "info": cmd_info, "pos": cmd_pos,
         "wheel": cmd_wheel, "setid": cmd_setid}[args.cmd](bus, args)
    finally:
        bus.close()


if __name__ == "__main__":
    main()
