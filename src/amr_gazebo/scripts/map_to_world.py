#!/usr/bin/env python3
"""
SLAM 지도(.yaml + .pgm) 의 벽(검은 칸) -> Gazebo 모델 'amr_arena' 로 변환

- 모델 좌표 = 지도(map) 좌표 (모델을 월드 원점에 두면 지도와 딱 겹침)
- route.yaml 이 있으면 시작 위치(초록), 목적지(파랑), 경유지(노랑)를 바닥에 원판으로 표시
  (보이기만 하고 충돌/라이다에는 안 잡힘 -> 좌표가 맞는지 눈으로 확인용)

ros2 run amr_gazebo map_to_world.py
ros2 run amr_gazebo map_to_world.py --map ~/maps/다른지도.yaml --height 0.3
ros2 run amr_gazebo map_to_world.py --no-route          # 표시 원판 없이

결과: ~/maps/gz_models/amr_arena/{model.config, model.sdf}
"""
import argparse
import math
import os
import sys

import yaml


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
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    i += 1
    if magic == b"P5":
        if maxval > 255:
            sys.exit("16비트 PGM 은 지원 안 해요")
        px = data[i:i + w * h]
    elif magic == b"P2":
        px = bytes(int(v) for v in data[i:].split()[: w * h])
    else:
        sys.exit(f"PGM 이 아니에요: {magic}")
    return w, h, maxval, [px[r * w:(r + 1) * w] for r in range(h)]


def occupied_grid(meta, rows, maxval):
    negate = int(meta.get("negate", 0))
    thr = float(meta.get("occupied_thresh", 0.65))
    return [[(v / maxval if negate else (maxval - v) / maxval) > thr for v in row] for row in rows]


def remove_specks(grid, min_cells):
    """min_cells 보다 작은 점 덩어리(라이다 노이즈)는 지움"""
    if min_cells <= 1:
        return grid
    h, w = len(grid), len(grid[0])
    seen = [[False] * w for _ in range(h)]
    for r in range(h):
        for c in range(w):
            if not grid[r][c] or seen[r][c]:
                continue
            stack, comp = [(r, c)], []
            seen[r][c] = True
            while stack:
                y, x = stack.pop()
                comp.append((y, x))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        ny, nx = y + dy, x + dx
                        if 0 <= ny < h and 0 <= nx < w and grid[ny][nx] and not seen[ny][nx]:
                            seen[ny][nx] = True
                            stack.append((ny, nx))
            if len(comp) < min_cells:
                for y, x in comp:
                    grid[y][x] = False
    return grid


def to_rects(grid):
    """막힌 칸들을 직사각형으로 합침 -> [(row0, row1, col0, col1)] (끝은 미포함)"""
    rects, active = [], {}
    width = len(grid[0])
    for r, row in enumerate(grid + [[False] * width]):
        runs, c = set(), 0
        while c < width:
            if row[c]:
                s = c
                while c < width and row[c]:
                    c += 1
                runs.add((s, c))
            else:
                c += 1
        for key in list(active):
            if key not in runs:
                rects.append((active.pop(key), r, key[0], key[1]))
        for key in runs:
            active.setdefault(key, r)
    return rects


WALL = """      <collision name="wall_c{i}"><pose>{x:.4f} {y:.4f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} {h:.3f}</size></box></geometry></collision>
      <visual name="wall_v{i}"><pose>{x:.4f} {y:.4f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.4f} {sy:.4f} {h:.3f}</size></box></geometry>
        <material><ambient>0.95 0.95 0.92 1</ambient><diffuse>0.95 0.95 0.92 1</diffuse></material></visual>
"""

DISC = """      <visual name="{name}"><pose>{x:.3f} {y:.3f} 0.002 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>0.002</length></cylinder></geometry>
        <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>
"""

ARROW = """      <visual name="{name}"><pose>{x:.3f} {y:.3f} 0.004 0 0 {yaw:.4f}</pose><geometry><box><size>0.18 0.03 0.002</size></box></geometry>
        <material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>
"""

GREEN, BLUE, YELLOW = "0.1 0.8 0.2", "0.1 0.3 0.95", "0.95 0.8 0.1"


def route_marks(route_file):
    path = os.path.expanduser(route_file)
    if not os.path.exists(path):
        print(f"(route 표시 생략: {path} 없음)")
        return ""
    with open(path) as f:
        route = yaml.safe_load(f) or {}
    out = []

    def pose_mark(name, p, color):
        yaw = float(p.get("yaw", 0.0))
        out.append(DISC.format(name=name, x=p["x"], y=p["y"], r=0.06, c=color))
        # 방향 화살표: 원판 중심에서 앞쪽으로 9cm 나온 막대
        out.append(ARROW.format(name=name + "_dir", x=p["x"] + 0.09 * math.cos(yaw),
                                y=p["y"] + 0.09 * math.sin(yaw), yaw=yaw, c=color))

    if "initial_pose" in route:
        pose_mark("mark_start", route["initial_pose"], GREEN)
    for gi, g in enumerate(route.get("goals") or []):
        pose_mark(f"mark_goal{gi}", g["pose"], BLUE)
        for wi, w in enumerate(g.get("waypoints") or []):
            out.append(DISC.format(name=f"mark_goal{gi}_wp{wi}", x=w["x"], y=w["y"], r=0.035, c=YELLOW))
    print(f"route 표시: {path} (시작 1, 목적지 {len(route.get('goals') or [])})")
    return "".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="~/maps/warekouse_map.yaml")
    ap.add_argument("--out", default="~/maps/gz_models/amr_arena")
    ap.add_argument("--height", type=float, default=0.3, help="경기장 벽 높이 (m)")
    ap.add_argument("--min-cells", type=int, default=3, help="이보다 작은 점 덩어리는 노이즈로 보고 지움")
    ap.add_argument("--route", default="~/maps/route.yaml")
    ap.add_argument("--no-route", action="store_true")
    a = ap.parse_args()

    map_yaml = os.path.expanduser(a.map)
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    img = meta["image"]
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(map_yaml), img)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])

    w, h, maxval, rows = read_pgm(img)
    grid = remove_specks(occupied_grid(meta, rows, maxval), a.min_cells)
    rects = to_rects(grid)

    walls = []
    xs, ys = [], []
    for i, (r0, r1, c0, c1) in enumerate(rects):
        x = ox + (c0 + c1) / 2 * res
        y = oy + (h - (r0 + r1) / 2) * res
        sx, sy = (c1 - c0) * res, (r1 - r0) * res
        xs += [x - sx / 2, x + sx / 2]
        ys += [y - sy / 2, y + sy / 2]
        walls.append(WALL.format(i=i, x=x, y=y, z=a.height / 2, sx=sx, sy=sy, h=a.height))

    marks = "" if a.no_route else route_marks(a.route)

    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "model.config"), "w") as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>amr_arena</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>Demo arena walls generated from the SLAM map (map frame)</description>
</model>
""")
    with open(os.path.join(out, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<!-- map_to_world.py 가 {os.path.basename(map_yaml)} 에서 만든 파일 (직접 고치지 말고 다시 생성) -->
<sdf version="1.8">
  <model name="amr_arena">
    <static>true</static>
    <link name="walls">
{''.join(walls)}{marks}    </link>
  </model>
</sdf>
""")
    print(f"지도 {w}x{h} 칸, 해상도 {res} m -> 벽 상자 {len(rects)}개, 높이 {a.height} m")
    if xs:
        print(f"벽 범위: x {min(xs):.2f} ~ {max(xs):.2f},  y {min(ys):.2f} ~ {max(ys):.2f}")
    print(f"저장: {out}/model.sdf")


if __name__ == "__main__":
    main()
