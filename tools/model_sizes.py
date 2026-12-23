#!/usr/bin/env python3
"""
내려받은 Gazebo Fuel 모델들의 크기(가로x세로x높이)를 재서 출력 (월드 배치용)

준비 (한 번):
  python3 -m venv ~/venv_mesh && ~/venv_mesh/bin/pip install trimesh pycollada lxml
실행:
  ~/venv_mesh/bin/python ~/model_sizes.py
"""
import glob
import math
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

FUEL = os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org")


def pose_matrix(text):
    v = [float(t) for t in (text or "").split()] + [0.0] * 6
    x, y, z, r, p, yw = v[:6]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yw), math.sin(yw)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, [x, y, z]
    return T


def corners(lo, hi):
    return np.array([[a, b, c, 1.0] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for c in (lo[2], hi[2])])


def resolve(uri, model_dir):
    uri = uri.strip()
    m = re.search(r"/files/(.+)$", uri)            # https://fuel.../files/meshes/x.dae
    if m:
        return os.path.join(model_dir, m.group(1))
    if uri.startswith("model://"):
        rest = uri[len("model://"):].split("/", 1)
        return os.path.join(model_dir, rest[1]) if len(rest) > 1 else model_dir
    if uri.startswith("file://"):
        return uri[len("file://"):]
    return os.path.join(model_dir, uri)


def dae_info(path):
    try:
        head = open(path, "r", errors="ignore").read(4000)
    except OSError:
        return 1.0, "?"
    u = re.search(r'<unit[^>]*meter="([0-9.eE+-]+)"', head)
    a = re.search(r"<up_axis>\s*(\w+)\s*</up_axis>", head)
    return (float(u.group(1)) if u else 1.0), (a.group(1) if a else "Y_UP?")


def geom_bounds(geom, model_dir, notes):
    if geom is None:
        return None
    b = geom.find("box")
    if b is not None:
        s = np.array([float(t) for t in b.findtext("size").split()])
        return -s / 2, s / 2
    c = geom.find("cylinder")
    if c is not None:
        r, l = float(c.findtext("radius")), float(c.findtext("length"))
        return np.array([-r, -r, -l / 2]), np.array([r, r, l / 2])
    s = geom.find("sphere")
    if s is not None:
        r = float(s.findtext("radius"))
        return np.array([-r] * 3), np.array([r] * 3)
    m = geom.find("mesh")
    if m is not None:
        path = resolve(m.findtext("uri"), model_dir)
        scale = np.array([float(t) for t in (m.findtext("scale") or "1 1 1").split()])
        try:
            sc = trimesh.load(path, force="scene")
            lo, hi = sc.bounds
        except Exception as e:
            notes.add(f"메시 못 읽음 {os.path.basename(path)}: {type(e).__name__}")
            return None
        if path.lower().endswith(".dae"):
            unit, up = dae_info(path)
            if unit != 1.0:
                notes.add(f"dae unit={unit}")
            if up.upper() != "Z_UP":
                notes.add(f"dae {up}")
            lo, hi = lo * unit, hi * unit
        return lo * scale, hi * scale
    return None


def measure(sdf_path):
    model_dir = os.path.dirname(sdf_path)
    root = ET.parse(sdf_path).getroot()
    model = root.find("model")
    if model is None:
        return None, {"model 태그 없음"}
    notes, pts = set(), []
    T_model = pose_matrix(model.findtext("pose"))
    for link in model.iter("link"):
        T_link = T_model @ pose_matrix(link.findtext("pose"))
        for vis in link.findall("visual"):
            gb = geom_bounds(vis.find("geometry"), model_dir, notes)
            if gb is None:
                continue
            T = T_link @ pose_matrix(vis.findtext("pose"))
            pts.append((T @ corners(*gb).T).T[:, :3])
    if model.find("include") is not None:
        notes.add("include 포함(일부만 측정)")
    if not pts:
        return None, notes
    allp = np.vstack(pts)
    return (allp.min(0), allp.max(0)), notes


def main():
    rows = []
    for d in sorted(glob.glob(os.path.join(FUEL, "*", "models", "*"))):
        vers = sorted(glob.glob(os.path.join(d, "*")), key=lambda p: int(os.path.basename(p))
                      if os.path.basename(p).isdigit() else -1)
        sdf = os.path.join(vers[-1], "model.sdf") if vers else ""
        owner, name = d.split(os.sep)[-3], os.path.basename(d)
        if not os.path.exists(sdf):
            rows.append(f"{owner}/{name}: model.sdf 없음")
            continue
        try:
            bb, notes = measure(sdf)
        except Exception as e:
            rows.append(f"{owner}/{name}: 오류 {type(e).__name__}: {e}")
            continue
        if bb is None:
            rows.append(f"{owner}/{name}: 측정 불가 {sorted(notes)}")
            continue
        lo, hi = bb
        size = hi - lo
        ctr = (hi + lo) / 2
        rows.append(f"{owner}/{name}: 크기 {size[0]:.2f} x {size[1]:.2f} x {size[2]:.2f} m | "
                    f"중심 ({ctr[0]:+.2f}, {ctr[1]:+.2f}) 바닥z {lo[2]:+.2f}"
                    + (f" | {', '.join(sorted(notes))}" if notes else ""))
    print("\n".join(rows))


if __name__ == "__main__":
    main()
