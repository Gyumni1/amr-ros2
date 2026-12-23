"""Feetech STS 시리즈 (STS3215) 시리얼 버스 통신 - pyserial 만 사용"""
import time

import serial

# 컨트롤 테이블 (STS, little-endian)
ADDR_MODEL = 3
ADDR_MODE = 33          # EEPROM: 1 = 연속회전(속도 폐루프)
ADDR_TORQUE = 40
ADDR_ACC = 41
ADDR_GOAL_SPEED = 46
ADDR_LOCK = 55
ADDR_POS = 56

INST_PING, INST_READ, INST_WRITE, INST_SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
BROADCAST_ID = 0xFE
STEPS_PER_REV = 4096

ERR_BITS = {0: "voltage", 1: "sensor", 2: "overheat", 3: "overcurrent", 5: "overload"}


def decode_err(e):
    return ",".join(n for b, n in ERR_BITS.items() if e & (1 << b)) or "OK"


def encode_speed(speed):
    raw = min(abs(int(speed)), 0x7FFF)
    return raw | 0x8000 if speed < 0 else raw


class StsBus:
    def __init__(self, port, baud=1_000_000):
        self.ser = serial.Serial(port, baud, timeout=0.005)
        self._last = b""

    def close(self):
        self.ser.close()

    # ---- packet ----
    def _send(self, sid, inst, params=b""):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        self._last = body + bytes([(~sum(body)) & 0xFF])
        self.ser.reset_input_buffer()
        self.ser.write(b"\xff\xff" + self._last)
        self.ser.flush()

    def _recv(self, sid, wait=0.02):
        deadline = time.monotonic() + wait
        buf = b""
        while time.monotonic() < deadline:
            n = self.ser.in_waiting
            buf += self.ser.read(n if n else 1)
            while True:
                i = buf.find(b"\xff\xff")
                if i < 0 or len(buf) < i + 4:
                    break
                ln = buf[i + 3]
                if ln < 2 or ln > 60:
                    buf = buf[i + 2:]
                    continue
                end = i + 4 + ln
                if len(buf) < end:
                    break
                pkt = buf[i + 2:end]
                buf = buf[end:]
                if pkt == self._last:                     # TX 에코
                    continue
                if (~sum(pkt[:-1])) & 0xFF != pkt[-1] or pkt[0] != sid:
                    continue
                return pkt[2], pkt[3:-1]
        return None

    # ---- basic ops ----
    def ping(self, sid):
        self._send(sid, INST_PING)
        return self._recv(sid, wait=0.01) is not None

    def read(self, sid, addr, n):
        self._send(sid, INST_READ, [addr, n])
        r = self._recv(sid)
        if r is None or len(r[1]) != n:
            return None, None
        return r[1], r[0]

    def write(self, sid, addr, data, need_reply=True):
        self._send(sid, INST_WRITE, bytes([addr]) + bytes(data))
        r = self._recv(sid)
        if r is None and need_reply:
            raise IOError(f"ID {sid}: no reply (write addr {addr})")
        return r

    def w8(self, sid, addr, v):
        return self.write(sid, addr, [v & 0xFF])

    def r8(self, sid, addr):
        d, _ = self.read(sid, addr, 1)
        return None if d is None else d[0]

    def sync_write(self, addr, items):
        """items: [(id, bytes), ...] 모든 서보에 한 패킷으로 동시에 (응답 없음)"""
        n = len(items[0][1])
        params = bytes([addr, n])
        for sid, data in items:
            params += bytes([sid]) + bytes(data)
        self._send(BROADCAST_ID, INST_SYNC_WRITE, params)

    # ---- high level ----
    def ensure_wheel_mode(self, sid):
        """모드가 1이 아니면 1로 변경. 변경했으면 True"""
        mode = self.r8(sid, ADDR_MODE)
        if mode is None:
            raise IOError(f"ID {sid}: no reply")
        if mode == 1:
            return False
        self.w8(sid, ADDR_TORQUE, 0)
        self.w8(sid, ADDR_LOCK, 0)
        self.w8(sid, ADDR_MODE, 1)
        self.w8(sid, ADDR_LOCK, 1)
        return True

    def set_speeds(self, id_speed):
        """[(id, step/s), ...] 동시에 속도 명령"""
        items = []
        for sid, spd in id_speed:
            raw = encode_speed(spd)
            items.append((sid, [raw & 0xFF, raw >> 8]))
        self.sync_write(ADDR_GOAL_SPEED, items)

    def read_state(self, sid):
        """pos(0~4095), speed(step/s), load(%), volt(V), temp(C), current(mA), err"""
        d, err = self.read(sid, ADDR_POS, 15)
        if d is None:
            return None

        def g(a):
            return d[a - ADDR_POS] | (d[a - ADDR_POS + 1] << 8)

        spd = g(58)
        load = g(60)
        return {
            "pos": g(56),
            "speed": -(spd & 0x7FFF) if spd & 0x8000 else spd,
            "load": (-(load & 0x3FF) if load & 0x400 else load) / 10.0,
            "volt": d[62 - ADDR_POS] / 10.0,
            "temp": d[63 - ADDR_POS],
            "current": (g(69) & 0x7FFF) * 6.5,
            "err": err,
        }
