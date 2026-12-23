"""차동구동 계산 (ROS 의존성 없음 - 단독 테스트 가능)"""
import math

STEPS_PER_REV = 4096


class DiffDrive:
    def __init__(self, wheel_radius, wheel_separation, left_sign=-1, right_sign=1,
                 right_scale=1.0, max_wheel_steps=3000):
        self.r = wheel_radius
        self.L = wheel_separation
        self.left_sign = left_sign      # 서보 + 방향이 로봇 전진이면 +1, 후진이면 -1
        self.right_sign = right_sign
        self.right_scale = right_scale  # 오른쪽 바퀴 유효 반지름 보정 (1.0 = 보정 없음)
        self.max_wheel_steps = max_wheel_steps
        self.m_per_step = 2 * math.pi * wheel_radius / STEPS_PER_REV

    # cmd_vel -> 서보 명령
    def twist_to_steps(self, v, w):
        """v [m/s], w [rad/s] -> (left_cmd, right_cmd) step/s (서보 부호 포함)"""
        vl = v - w * self.L / 2.0
        vr = v + w * self.L / 2.0
        sl = vl / self.m_per_step
        sr = vr / self.m_per_step * self.right_scale
        # 한쪽이라도 최고속을 넘으면 둘 다 같은 비율로 줄여서 곡률 유지
        peak = max(abs(sl), abs(sr))
        if peak > self.max_wheel_steps:
            k = self.max_wheel_steps / peak
            sl *= k
            sr *= k
        return int(round(sl * self.left_sign)), int(round(sr * self.right_sign))

    # 엔코더 -> 바퀴 이동 거리
    @staticmethod
    def wrap_delta(p0, p1):
        return (p1 - p0 + 2048) % 4096 - 2048

    def wheel_dist(self, d_left_steps, d_right_steps):
        """서보 step 변화 -> 전진 방향 기준 바퀴 이동 거리 [m]"""
        dl = d_left_steps * self.left_sign * self.m_per_step
        dr = d_right_steps * self.right_sign * self.m_per_step / self.right_scale
        return dl, dr


class Odometry2D:
    def __init__(self, wheel_separation):
        self.L = wheel_separation
        self.x = self.y = self.th = 0.0

    def update(self, dl, dr):
        """바퀴 이동 거리 -> 위치 적분. (ds, dth) 반환"""
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.L
        mid = self.th + dth / 2.0       # 중간 각도로 적분 (2차 정확도)
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        return ds, dth
