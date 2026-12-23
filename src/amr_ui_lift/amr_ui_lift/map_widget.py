"""
작은 지도 위젯 (SLAM 지도 + 로봇 위치 + 목적지/경유지 + Nav2 계획 경로)

- 지도의 '알 수 없음(회색)' 영역은 잘라내고 실제로 본 부분만 크게 보여줌
- 클릭하면 clicked(x, y) 신호 (map 좌표, m)
"""
import math
import os

import yaml
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QSizePolicy, QWidget


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    w, h = int(tokens[1]), int(tokens[2])
    i += 1
    if tokens[0] == b"P5":
        px = data[i:i + w * h]
    else:
        px = bytes(int(v) for v in data[i:].split()[: w * h])
    return w, h, px


class MapWidget(QWidget):
    clicked = pyqtSignal(float, float)

    def __init__(self, map_yaml, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(220, 220)
        self.image = None
        self.err = None
        self.robot = None          # (x, y, yaw)
        self.path = []             # [(x, y)]
        self.route = None
        self.active_goal = -1      # 강조할 목적지 index
        self.selected = None       # ("goal", i) / ("wp", i, j) / ("start",) 편집 탭 선택 표시
        try:
            self._load(os.path.expanduser(map_yaml))
        except Exception as e:  # 지도 없어도 프로그램은 동작
            self.err = f"지도를 못 읽었어요: {e}"

    # ---------- 지도 ----------
    def _load(self, map_yaml):
        with open(map_yaml) as f:
            meta = yaml.safe_load(f)
        img = meta["image"]
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(map_yaml), img)
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        w, h, px = read_pgm(img)
        self.w, self.h = w, h
        # 칸 색: 벽 진한 회색, 빈 곳 흰색, 모름 연회색
        rgb = bytearray()
        known_r, known_c = [], []
        for r in range(h):
            row = px[r * w:(r + 1) * w]
            for c, v in enumerate(row):
                if v < 100:
                    rgb += b"\x3c\x3c\x46"
                elif v > 230:
                    rgb += b"\xff\xff\xff"
                else:
                    rgb += b"\xdc\xdc\xdc"
                    continue
                known_r.append(r)
                known_c.append(c)
        self._rgb = bytes(rgb)
        self.image = QImage(self._rgb, w, h, 3 * w, QImage.Format_RGB888)
        # 보여줄 범위: 가장 큰 벽 덩어리(경기장) 둘레 + 여백 0.5 m
        #  (경기장 밖으로 새어 나간 라이다 점들 때문에 지도가 작게 보이지 않게)
        box = self._largest_wall_box(px, w, h)
        if box is None and known_r:
            box = (min(known_c), min(known_r), max(known_c), max(known_r))
        if box is None:
            box = (0, 0, w - 1, h - 1)
        m = int(round(0.5 / self.res))
        c0, r0, c1, r1 = box
        self.crop = QRectF(max(0, c0 - m), max(0, r0 - m), 0, 0)
        self.crop.setRight(min(w, c1 + m + 1))
        self.crop.setBottom(min(h, r1 + m + 1))

    @staticmethod
    def _largest_wall_box(px, w, h):
        occ = bytearray(1 if v < 100 else 0 for v in px)
        seen = bytearray(w * h)
        best, best_box = 0, None
        for start in range(w * h):
            if not occ[start] or seen[start]:
                continue
            seen[start] = 1
            stack = [start]
            n, c0, r0, c1, r1 = 0, w, h, -1, -1
            while stack:
                k = stack.pop()
                r, c = divmod(k, w)
                n += 1
                c0, c1, r0, r1 = min(c0, c), max(c1, c), min(r0, r), max(r1, r)
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        rr, cc = r + dr, c + dc
                        if 0 <= rr < h and 0 <= cc < w:
                            kk = rr * w + cc
                            if occ[kk] and not seen[kk]:
                                seen[kk] = 1
                                stack.append(kk)
            if n > best:
                best, best_box = n, (c0, r0, c1, r1)
        return best_box if best >= 20 else None

    # ---------- 좌표 변환 ----------
    def _geom(self):
        cw, ch = self.crop.width(), self.crop.height()
        s = min(self.width() / cw, self.height() / ch)
        offx = (self.width() - cw * s) / 2
        offy = (self.height() - ch * s) / 2
        return s, offx, offy

    def to_widget(self, x, y):
        s, offx, offy = self._geom()
        pc = (x - self.ox) / self.res
        pr = self.h - (y - self.oy) / self.res
        return QPointF(offx + (pc - self.crop.left()) * s, offy + (pr - self.crop.top()) * s)

    def to_world(self, wx, wy):
        s, offx, offy = self._geom()
        pc = (wx - offx) / s + self.crop.left()
        pr = (wy - offy) / s + self.crop.top()
        return self.ox + pc * self.res, self.oy + (self.h - pr) * self.res

    # ---------- 갱신 ----------
    def set_robot(self, x, y, yaw):
        self.robot = (x, y, yaw)
        self.update()

    def set_path(self, pts):
        self.path = pts
        self.update()

    def set_route(self, route):
        self.route = route
        self.update()

    def set_active_goal(self, i):
        self.active_goal = i
        self.update()

    def set_selected(self, sel):
        self.selected = sel
        self.update()

    # ---------- 그리기 ----------
    def mousePressEvent(self, e):
        if self.image is not None and e.button() == Qt.LeftButton:
            x, y = self.to_world(e.x(), e.y())
            self.clicked.emit(x, y)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(220, 220, 220))
        if self.image is None:
            p.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap, self.err or "지도 없음")
            return
        s, offx, offy = self._geom()
        target = QRectF(offx, offy, self.crop.width() * s, self.crop.height() * s)
        p.drawImage(target, self.image, self.crop)
        px_per_m = s / self.res

        if len(self.path) > 1:  # Nav2 계획 경로
            p.setPen(QPen(QColor(0, 170, 90), 2))
            p.drawPolyline(QPolygonF([self.to_widget(x, y) for x, y in self.path]))

        if self.route:
            f = QFont()
            f.setPointSize(8)
            p.setFont(f)
            ip = self.route.get("initial_pose")
            if ip:
                self._pose_mark(p, ip["x"], ip["y"], ip["yaw"], QColor(30, 180, 60), "시작",
                                self.selected == ("start",))
            for gi, g in enumerate(self.route.get("goals") or []):
                pts = [self.to_widget(w["x"], w["y"]) for w in g["waypoints"]]
                gp = self.to_widget(g["pose"]["x"], g["pose"]["y"])
                p.setPen(QPen(QColor(120, 120, 200), 1, Qt.DashLine))
                p.drawPolyline(QPolygonF(pts + [gp]))
                for wi, q in enumerate(pts):
                    sel = self.selected == ("wp", gi, wi)
                    p.setPen(QPen(QColor(200, 0, 0) if sel else QColor(120, 90, 0), 2 if sel else 1))
                    p.setBrush(QColor(240, 190, 20))
                    p.drawEllipse(q, 4, 4)
                col = QColor(255, 120, 0) if gi == self.active_goal else QColor(30, 80, 230)
                self._pose_mark(p, g["pose"]["x"], g["pose"]["y"], g["pose"].get("yaw", 0.0), col,
                                g.get("name", ""), self.selected == ("goal", gi))

        if self.robot:  # 로봇: 원(몸체 대략 크기) + 방향 화살표
            x, y, yaw = self.robot
            c = self.to_widget(x, y)
            r = 0.21 * px_per_m
            p.setPen(QPen(QColor(200, 0, 0), 2))
            p.setBrush(QColor(255, 60, 60, 90))
            p.drawEllipse(c, r, r)
            tip = self.to_widget(x + 0.3 * math.cos(yaw), y + 0.3 * math.sin(yaw))
            p.drawLine(c, tip)
        p.end()

    def _pose_mark(self, p, x, y, yaw, color, label, selected):
        c = self.to_widget(x, y)
        tip = self.to_widget(x + 0.2 * math.cos(yaw), y + 0.2 * math.sin(yaw))
        p.setPen(QPen(QColor(200, 0, 0) if selected else color.darker(130), 3 if selected else 1))
        p.setBrush(color)
        p.drawEllipse(c, 6, 6)
        p.setPen(QPen(color, 2))
        p.drawLine(c, tip)
        p.setPen(QColor(20, 20, 20))
        p.drawText(c + QPointF(8, -6), label)
