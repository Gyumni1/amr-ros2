#!/usr/bin/env python3
"""
config/arena.yaml (곧은 벽 + 기둥) -> Gazebo 모델 'amr_arena'

map_to_world.py 와 같은 이름의 모델을 만들어서, 둘 중 마지막에 실행한 것이 월드에 나와요.
  - make_arena.py   : 깔끔한 곧은 벽 + 원기둥 (기본으로 쓸 것)
  - map_to_world.py : 지도 칸 그대로 (울퉁불퉁, 비교용)

ros2 run amr_gazebo make_arena.py
ros2 run amr_gazebo make_arena.py --arena ~/my_arena.yaml --no-route

결과: ~/maps/gz_models/amr_arena/{model.config, model.sdf}
"""
import argparse
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from map_to_world import route_marks  # noqa: E402  (route.yaml 표시 원판)

COLORS = {
    "grey": "0.78 0.78 0.76",
    "yellow": "0.98 0.78 0.05",
    "black": "0.08 0.08 0.08",
}


def material(c):
    return (f"<material><ambient>{COLORS[c]} 1</ambient><diffuse>{COLORS[c]} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def box(name, x, y, z, yaw, sx, sy, sz, color, collide):
    pose = f"<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>"
    geom = f"<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>"
    out = f'      <visual name="{name}_v">{pose}{geom}{material(color)}</visual>\n'
    if collide:
        out += f'      <collision name="{name}_c">{pose}{geom}</collision>\n'
    return out


def cyl(name, x, y, z, r, h, color, collide):
    pose = f"<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>"
    geom = f"<geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>"
    out = f'      <visual name="{name}_v">{pose}{geom}{material(color)}</visual>\n'
    if collide:
        out += f'      <collision name="{name}_c">{pose}{geom}</collision>\n'
    return out


def wall(w, t, h):
    (x1, y1), (x2, y2) = w["from"], w["to"]
    length = math.hypot(x2 - x1, y2 - y1) + t      # 모서리가 맞물리게 양끝 t/2 씩 연장
    yaw = math.atan2(y2 - y1, x2 - x1)
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    n = w["name"]
    if w.get("style", "outer") == "partition":
        return box(n, cx, cy, h / 2, yaw, length, t, h, "yellow", True)
    stripe = 0.04  # 위쪽 노란 띠
    return (box(n, cx, cy, (h - stripe) / 2, yaw, length, t, h - stripe, "grey", True)
            + box(n + "_stripe", cx, cy, h - stripe / 2, yaw, length, t, stripe, "yellow", True))


def pillar(p):
    x, y, r, h = p["x"], p["y"], p["radius"], p.get("height", 0.4)
    n = p["name"]
    out = cyl(n, x, y, h / 2, r, h, "yellow", True)
    for i, z in enumerate((0.35 * h, 0.75 * h)):   # 검은 띠 2개 (살짝 두껍게, 보이기만)
        out += cyl(f"{n}_band{i}", x, y, z, r + 0.002, 0.04, "black", False)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arena", default=None, help="기본: 패키지의 config/arena.yaml")
    ap.add_argument("--out", default="~/maps/gz_models/amr_arena")
    ap.add_argument("--route", default="~/maps/route.yaml")
    ap.add_argument("--no-route", action="store_true")
    a = ap.parse_args()

    path = a.arena
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("amr_gazebo"), "config", "arena.yaml")
    path = os.path.expanduser(path)
    with open(path) as f:
        spec = yaml.safe_load(f)

    t, h = float(spec.get("wall_thickness", 0.05)), float(spec.get("wall_height", 0.3))
    body = "".join(wall(w, t, h) for w in spec.get("walls") or [])
    body += "".join(pillar(p) for p in spec.get("pillars") or [])
    marks = "" if a.no_route else route_marks(a.route)

    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "model.config"), "w") as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>amr_arena</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>Demo arena (straight walls + pillars) in map frame</description>
</model>
""")
    with open(os.path.join(out, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<!-- make_arena.py 가 {path} 에서 만든 파일 (직접 고치지 말고 arena.yaml 수정 후 다시 생성) -->
<sdf version="1.8">
  <model name="amr_arena">
    <static>true</static>
    <link name="walls">
{body}{marks}    </link>
  </model>
</sdf>
""")
    print(f"경기장: 벽 {len(spec.get('walls') or [])}개, 기둥 {len(spec.get('pillars') or [])}개 "
          f"(두께 {t} m, 높이 {h} m)  <- {path}")
    print(f"저장: {out}/model.sdf")


if __name__ == "__main__":
    main()
