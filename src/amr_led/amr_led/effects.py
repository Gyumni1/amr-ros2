"""
LED 효과 (ROS 와 무관, 시간 t 를 넣으면 19개 색을 돌려줌)

배치: 파이 -> 후방 11개(0~10) -> 전방 8개(11~18)
모드:
  idle        청록
  drive       푸른빛 흰색
  done        초록
  low_battery 주황 빠른 깜빡임
  emergency   빨강
  off         꺼짐
켜짐 인사: 후방은 바로 켜지고, 전방 8개만 가운데부터 좌우 대칭으로 차오르는 애니메이션 (부드럽게 페이드)
"""

COLORS = {
    "idle": (140, 255, 220),
    "drive": (170, 200, 255),
    "done": (0, 255, 60),
    "low_battery": (255, 100, 0),
    "emergency": (255, 0, 0),
    "off": (0, 0, 0),
}

# 전방 8개 켜짐 순서 (사용자 요청 그대로)
GREET = [
    "□□□■■□□□", "□□■■■■□□", "□■■■■■■□", "■■■■■■■■",
    "■■■□□■■■", "■■□□□□■■", "■□□□□□□■",
    "□□□■■□□□", "□□■■■■□□", "□■■■■■■□", "■■■■■■■■",
]


class Effects:
    def __init__(self, rear=11, front=8, frame_time=0.45, fade=0.2, blink_hz=4.0, colors=None):
        self.rear, self.front = rear, front
        self.n = rear + front
        self.frame_time, self.fade, self.blink_hz = frame_time, fade, blink_hz
        self.colors = dict(COLORS)
        if colors:
            self.colors.update(colors)
        self.level = [0.0] * self.n          # LED 별 현재 밝기 0~1 (페이드용)
        self.greet_t0 = None
        self.last_t = None

    @property
    def greet_time(self):
        return len(GREET) * self.frame_time

    def start_greet(self, t):
        self.greet_t0 = t

    def greeting(self, t):
        return self.greet_t0 is not None and t - self.greet_t0 < self.greet_time

    def _targets(self, mode, t):
        """LED 별 (색, 목표 밝기)"""
        color = self.colors.get(mode, (0, 0, 0))
        on = 0.0 if mode == "off" else 1.0
        if mode == "low_battery" and (t * self.blink_hz) % 1.0 >= 0.5:
            on = 0.0
        tgt = [on] * self.n
        if self.greeting(t) and mode != "emergency":
            frame = GREET[int((t - self.greet_t0) / self.frame_time)]
            for i, ch in enumerate(frame[:self.front]):
                tgt[self.rear + i] = 1.0 if ch == "■" else 0.0
            color = self.colors["idle"] if mode in ("idle", "off") else color
        return color, tgt

    def render(self, mode, t, brightness=0.3):
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        color, tgt = self._targets(mode, t)
        instant = mode in ("low_battery", "emergency")       # 깜빡임/비상은 즉시
        step = 1.0 if instant or self.fade <= 0 else dt / self.fade
        out = []
        for i in range(self.n):
            d = tgt[i] - self.level[i]
            self.level[i] += max(-step, min(step, d))
            k = self.level[i] * brightness
            out.append(tuple(int(c * k + 0.5) for c in color))
        return out
