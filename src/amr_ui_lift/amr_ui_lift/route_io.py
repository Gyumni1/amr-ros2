"""
route.yaml 읽기/쓰기 + 경유지 방향 계산 (ROS 없이 동작)

route.yaml 형식 (record_route.py 와 같음)
  initial_pose: {x, y, yaw}
  goals:
    - name: goal1
      waypoints: [{x, y}, ...]
      pose: {x, y, yaw}
      wait: 2.0
"""
import copy
import math
import os
import shutil
import time

import yaml


def load_route(path):
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return {"initial_pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "goals": []}
    with open(path) as f:
        r = yaml.safe_load(f) or {}
    r.setdefault("initial_pose", {"x": 0.0, "y": 0.0, "yaw": 0.0})
    r["goals"] = r.get("goals") or []
    for i, g in enumerate(r["goals"]):
        g.setdefault("name", f"goal{i + 1}")
        g["waypoints"] = g.get("waypoints") or []
        g.setdefault("pose", {"x": 0.0, "y": 0.0, "yaw": 0.0})
        g["pose"].setdefault("yaw", 0.0)
        g.setdefault("wait", 0.0)
    return r


def save_route(path, route):
    """기존 파일을 route.yaml.bak_날짜시간 으로 백업한 뒤 저장. 백업 경로 반환"""
    path = os.path.expanduser(path)
    backup = None
    if os.path.exists(path):
        backup = f"{path}.bak_{time.strftime('%Y%m%d_%H%M%S')}"
        shutil.copy2(path, backup)
    out = copy.deepcopy(route)
    r3 = lambda v: round(float(v), 3)  # noqa: E731
    out["initial_pose"] = {k: r3(out["initial_pose"][k]) for k in ("x", "y", "yaw")}
    for g in out["goals"]:
        g["waypoints"] = [{"x": r3(w["x"]), "y": r3(w["y"])} for w in g["waypoints"]]
        g["pose"] = {k: r3(g["pose"][k]) for k in ("x", "y", "yaw")}
        g["wait"] = r3(g.get("wait", 0.0))
    with open(path, "w") as f:
        yaml.safe_dump(out, f, sort_keys=False, allow_unicode=True)
    return backup


def goal_targets(goal):
    """[(x, y, yaw)] : 경유지는 다음 점을 바라보는 방향, 마지막은 목적지 방향 그대로"""
    pts = [(float(w["x"]), float(w["y"])) for w in goal.get("waypoints") or []]
    g = goal["pose"]
    targets = pts + [(float(g["x"]), float(g["y"]))]
    out = []
    for i, (x, y) in enumerate(pts):
        nx, ny = targets[i + 1]
        out.append((x, y, math.atan2(ny - y, nx - x)))
    out.append((float(g["x"]), float(g["y"]), float(g.get("yaw", 0.0))))
    return out
