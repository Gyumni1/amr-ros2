#!/usr/bin/env python3
"""
물류창고 월드 2개를 만드는 생성기 (배치를 바꾸고 싶으면 이 파일의 LAYOUT 부분을 고치고 다시 실행)

  python3 tools/gen_warehouses.py          # worlds/warehouse_a.sdf, worlds/warehouse_b.sdf 다시 생성
  그 다음 colcon build --packages-select amr_gazebo

좌표: 창고 가운데가 (0,0), 창고 크기 20 x 15 m (x -10~10, y -7.5~7.5), 단위 m, yaw 는 rad
Fuel 모델 크기 (model_sizes.py 측정값):
  ShelfD/E 3.92 x 0.88 x 2.61 (긴 쪽 x) | ShelfF 2.12 x 18.05 x 6.53 (긴 쪽 y)
  pallet 1.20 x 0.80 x 0.14 | pallet_box_mobile 1.10 x 0.81 x 1.00 | PalletJackB 1.15 x 0.53 x 0.96
  Packing_Station 0.89 x 2.11 x 1.93 | Handtruck_01 0.44 x 0.38 x 1.18 | cart_model_2 1.27 x 0.57 x 1.16
  ClutteringA 2.15 x 1.98 x 1.06 | ClutteringC 1.77 x 2.05 x 1.72 | 셔터문 7.80 x 0.18 x 2.92
  Lamp 1.0 x 1.0 x 1.52 (모델 원점에서 z 12.5~14.02 에 매달림)
"""
import math
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(HERE, "..", "worlds")
FUEL = "https://fuel.gazebosim.org/1.0"

# 바닥/벽 색 (두 번째 사진 톤: 푸른빛 도는 중간 회색)
FLOOR = "0.40 0.43 0.48"
AISLE = "0.25 0.27 0.31"
YELLOW = "0.95 0.75 0.05"
WHITE = "0.85 0.85 0.85"
WALL_UP = "0.80 0.82 0.85"
WALL_LOW = "0.45 0.48 0.53"

M = {  # 짧은 이름 -> (소유자, Fuel 모델 이름, z 보정, x 보정)
    "shelfD": ("OpenRobotics", "aws_robomaker_warehouse_ShelfD_01", 0.0, 0.0),
    "shelfE": ("OpenRobotics", "aws_robomaker_warehouse_ShelfE_01", 0.0, 0.0),
    "shelfF": ("OpenRobotics", "aws_robomaker_warehouse_ShelfF_01", 0.0, 0.0),
    "jack": ("OpenRobotics", "aws_robomaker_warehouse_PalletJackB_01", 0.0, 0.0),
    "clutterA": ("OpenRobotics", "aws_robomaker_warehouse_ClutteringA_01", 0.0, 0.0),
    "clutterC": ("OpenRobotics", "aws_robomaker_warehouse_ClutteringC_01", 0.0, 0.0),
    "bucket": ("OpenRobotics", "aws_robomaker_warehouse_Bucket_01", 0.0, 0.0),
    "packing": ("OpenRobotics", "Packing_Station", 0.0, 0.0),
    "handtruck": ("OpenRobotics", "Handtruck_01", 0.0, 0.0),
    "person": ("OpenRobotics", "Standing%20person", 0.0, 0.0),
    "female": ("OpenRobotics", "Casual%20female", 0.0, 0.0),
    "pallet": ("MovAi", "pallet", -0.08, 0.0),
    "palletbox": ("MovAi", "pallet_box_mobile", 0.0, 0.0),
    "cart": ("MovAi", "cart_model_2", 0.11, 0.5),
    "door": ("mariaperez", "Industrial%20Garage%20Sectional%20Door", 0.0, 0.0),
}


class World:
    def __init__(self, name, wall_h):
        self.name, self.wall_h = name, wall_h
        self.parts, self.n = [], {}

    def uid(self, base):
        self.n[base] = self.n.get(base, 0) + 1
        return f"{base}_{self.n[base]}"

    def fuel(self, key, x, y, yaw=0.0, z=0.0):
        owner, name, dz, dx = M[key]
        # x 보정은 모델 원점이 가운데가 아닌 것 보정 (yaw 회전 반영)
        x += dx * math.cos(yaw)
        y += dx * math.sin(yaw)
        self.parts.append(
            f"    <include><name>{self.uid(key)}</name><static>true</static>"
            f"<uri>{FUEL}/{owner}/models/{name}</uri>"
            f"<pose>{x:.3f} {y:.3f} {z + dz:.3f} 0 0 {yaw:.4f}</pose></include>\n")

    def lamp(self, x, y):
        owner, name = "OpenRobotics", "aws_robomaker_warehouse_Lamp_01"
        z = self.wall_h - 0.1 - 14.02       # 램프 윗부분이 천장 높이에 오도록
        self.parts.append(
            f"    <include><name>{self.uid('lamp')}</name><static>true</static>"
            f"<uri>{FUEL}/{owner}/models/{name}</uri><pose>{x} {y} {z:.2f} 0 0 0</pose></include>\n")

    def boxes(self, name, items, collide=True):
        """items: [(x, y, z중심, sx, sy, sz, yaw, color)] -> 정적 모델 1개"""
        body = []
        for i, (x, y, z, sx, sy, sz, yaw, col) in enumerate(items):
            pose = f"<pose>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}</pose>"
            geom = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry>"
            mat = f"<material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material>"
            body.append(f"        <visual name=\"v{i}\">{pose}{geom}{mat}</visual>\n")
            if collide:
                body.append(f"        <collision name=\"c{i}\">{pose}{geom}</collision>\n")
        self.parts.append(f"    <model name=\"{name}\"><static>true</static><link name=\"link\">\n"
                          + "".join(body) + "    </link></model>\n")

    def write(self, cam):
        head = f"""<?xml version="1.0"?>
<!-- tools/gen_warehouses.py 로 생성 (직접 고치지 말고 생성기를 고친 뒤 다시 생성) -->
<sdf version="1.8">
  <world name="{self.name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.55 0.57 0.62 1</ambient>
      <background>0.70 0.74 0.80 1</background>
      <shadows>true</shadows>
    </scene>
    <gui fullscreen="0">
      <camera name="user_camera"><pose>{cam}</pose></camera>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.4 -1</direction>
    </light>
"""
        lights = ""
        for i, (x, y) in enumerate([(-5, -3.5), (5, -3.5), (-5, 3.5), (5, 3.5)]):
            lights += f"""    <light type="point" name="indoor_{i}">
      <cast_shadows>false</cast_shadows>
      <pose>{x} {y} {self.wall_h - 0.5} 0 0 0</pose>
      <diffuse>0.35 0.35 0.38 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>14</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.0</quadratic></attenuation>
    </light>
"""
        ground = """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>80 80</size></plane></geometry>
          <material><ambient>0.5 0.52 0.5 1</ambient><diffuse>0.5 0.52 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>
"""
        path = os.path.join(WORLDS, f"{self.name}.sdf")
        with open(path, "w") as f:
            f.write(head + lights + ground + "".join(self.parts) + "  </world>\n</sdf>\n")
        print(f"{path}: Fuel 모델 {sum(1 for p in self.parts if '<include>' in p)}개")


def building(w):
    """바닥 + 벽 4면 (아래 1.2m 는 짙은 띠)"""
    L, W, t, h = 20.0, 15.0, 0.2, w.wall_h
    floor = [(0, 0, 0.0005, L, W, 0.001, 0, FLOOR)]
    w.boxes("floor", floor, collide=False)
    walls = []
    for x, y, sx, sy in [(0, W / 2 + t / 2, L + 2 * t, t), (0, -W / 2 - t / 2, L + 2 * t, t),
                         (L / 2 + t / 2, 0, t, W), (-L / 2 - t / 2, 0, t, W)]:
        walls.append((x, y, 0.6, sx, sy, 1.2, 0, WALL_LOW))
        walls.append((x, y, 1.2 + (h - 1.2) / 2, sx, sy, h - 1.2, 0, WALL_UP))
    w.boxes("building_walls", walls)


def band(items, x0, x1, y0, y1, color=AISLE, edge=YELLOW, z=0.0015):
    """바닥 띠(통로) + 양쪽 노란 선. 길쭉한 방향에 선을 그음"""
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    items.append((cx, cy, z, sx, sy, 0.001, 0, color))
    lw = 0.08
    if sx >= sy:
        for yy in (y0 + lw / 2, y1 - lw / 2):
            items.append((cx, yy, z + 0.001, sx, lw, 0.001, 0, edge))
    else:
        for xx in (x0 + lw / 2, x1 - lw / 2):
            items.append((xx, cy, z + 0.001, lw, sy, 0.001, 0, edge))


def zone(items, x0, x1, y0, y1, color=YELLOW, lw=0.06, z=0.003):
    """바닥에 사각형 테두리 (구역 표시)"""
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    items += [(cx, y0, z, x1 - x0, lw, 0.001, 0, color), (cx, y1, z, x1 - x0, lw, 0.001, 0, color),
              (x0, cy, z, lw, y1 - y0, 0.001, 0, color), (x1, cy, z, lw, y1 - y0, 0.001, 0, color)]


# =========================== A: 보관 창고 ===========================
def warehouse_a():
    w = World("warehouse_a", wall_h=7.0)
    building(w)

    marks = []
    band(marks, -9.9, 9.9, -5.2, -2.8)                 # 메인 통로 (앞쪽, x 방향)
    band(marks, -1.0, 1.0, -2.8, 4.9)                  # 가운데 교차 통로 (y 방향)
    zone(marks, -9.6, -1.6, -7.2, -5.5)                # 팔레트 적재 구역
    zone(marks, 5.3, 9.6, -7.2, -5.5)                  # 자재 구역
    w.boxes("floor_marks", marks, collide=False)

    # 뒤쪽 벽을 따라 높은 랙 1줄 (18 m, 높이 6.5 m)
    w.fuel("shelfF", 0.0, 6.2, yaw=math.pi / 2)

    # 가운데 랙 2쌍 (등을 맞댄 2줄씩), 가운데 교차 통로를 비워둠
    for y_pair in ((2.6, 1.72), (-1.2, -2.08)):
        for x in (-7.0, -3.08, 3.08, 7.0):
            w.fuel("shelfD", x, y_pair[0])
            w.fuel("shelfE", x, y_pair[1], yaw=math.pi)

    # 앞쪽 팔레트 적재 구역
    for i, x in enumerate((-8.8, -7.4, -6.0, -4.6)):
        w.fuel("palletbox", x, -6.35)
    w.fuel("pallet", -3.0, -6.35)
    w.fuel("pallet", -3.0, -6.35, z=0.14)
    w.fuel("pallet", -3.0, -6.35, z=0.28)
    w.fuel("jack", -1.0, -4.0, yaw=0.3)
    w.fuel("clutterA", 6.6, -6.35)
    w.fuel("clutterC", 8.6, -6.35)
    w.fuel("bucket", -9.3, 0.25)

    # 앞쪽 벽 셔터문
    w.fuel("door", 1.5, -7.45)

    for x in (-6.0, 0.0, 6.0):
        for y in (-4.0, 0.3, 4.0):
            w.lamp(x, y)
    w.write(cam="-14 -12.5 11 0 0.5 0.72")


# =========================== B: 스마트 물류센터 ===========================
def conveyor(x0, x1, y, h=0.8, width=0.6, seed=1):
    rnd = random.Random(seed)
    L, cx = x1 - x0, (x0 + x1) / 2
    it = [(cx, y, h - 0.025, L, width, 0.05, 0, "0.12 0.12 0.13")]           # 벨트
    for s in (-1, 1):                                                        # 옆 레일
        it.append((cx, y + s * (width / 2 + 0.03), h + 0.01, L, 0.06, 0.14, 0, "0.55 0.58 0.62"))
    n = int(L // 1.5) + 1
    for i in range(n + 1):                                                   # 다리
        x = x0 + 0.1 + i * (L - 0.2) / n
        for s in (-1, 1):
            it.append((x, y + s * (width / 2 + 0.03), (h - 0.05) / 2, 0.06, 0.06, h - 0.05, 0,
                       "0.35 0.37 0.40"))
    x = x0 + 0.5
    while x < x1 - 0.4:                                                      # 벨트 위 상자
        sx, sy, sz = rnd.uniform(0.3, 0.45), rnd.uniform(0.25, 0.4), rnd.uniform(0.2, 0.35)
        it.append((x, y + rnd.uniform(-0.05, 0.05), h + sz / 2, sx, sy, sz, rnd.uniform(-0.15, 0.15),
                   "0.72 0.55 0.33"))
        x += rnd.uniform(1.0, 1.6)
    return it


def amr(x, y, yaw, i):
    """사진 속 저상형 AMR 느낌의 단순 모델 (보이기만 하는 장식, 센서 없음)"""
    c, s = math.cos(yaw), math.sin(yaw)

    def at(dx, dy):
        return x + dx * c - dy * s, y + dx * s + dy * c

    it = [(x, y, 0.17, 0.95, 0.65, 0.26, yaw, "0.62 0.72 0.80"),             # 몸체 (하늘색 회색)
          (x, y, 0.315, 0.80, 0.55, 0.03, yaw, "0.85 0.87 0.90"),            # 상판
          (x, y, 0.06, 0.97, 0.67, 0.05, yaw, "0.15 0.15 0.17")]             # 아래 범퍼
    fx, fy = at(0.48, 0)
    it.append((fx, fy, 0.17, 0.02, 0.5, 0.05, yaw, YELLOW))                  # 앞 표시등
    return it


def warehouse_b():
    w = World("warehouse_b", wall_h=4.5)
    building(w)

    marks = []
    band(marks, 0.4, 2.4, -7.3, 3.3)                   # 세로 메인 통로 (컨베이어 앞까지)
    band(marks, -9.9, 0.4, -1.2, 0.2)                  # 가로 통로 (AMR 이동)
    zone(marks, -9.7, -4.3, 5.3, 7.3)                  # 입고 구역 (왼쪽 문 앞)
    zone(marks, 3.6, 9.7, 5.3, 7.3)                    # 출고 구역 (오른쪽 문 앞)
    zone(marks, -9.7, -3.0, -7.3, -5.3)                # 팔레트 적재 구역
    for k in range(4):                                 # AMR 충전 칸 4개
        x0 = -9.4 + k * 1.3
        zone(marks, x0, x0 + 1.1, -4.4, -2.6, color=WHITE, lw=0.05)
    w.boxes("floor_marks", marks, collide=False)

    # 뒤쪽 벽 셔터문 2개 (입고/출고)
    w.fuel("door", -5.0, 7.45)
    w.fuel("door", 5.0, 7.45)

    # 입고/출고 구역
    for x in (-9.0, -7.7, -6.4):
        w.fuel("palletbox", x, 6.3)
    w.fuel("handtruck", -5.0, 6.6, yaw=math.pi)
    w.fuel("person", -5.0, 5.8, yaw=-math.pi / 2)
    for x in (4.4, 5.7):
        w.fuel("palletbox", x, 6.3)
    w.fuel("pallet", 7.2, 6.3)
    w.fuel("pallet", 7.2, 6.3, z=0.14)
    w.fuel("handtruck", 8.6, 6.6, yaw=math.pi)

    # 컨베이어 라인 (x -8 ~ 6, y 4.0)
    w.boxes("conveyor_line", conveyor(-8.0, 6.0, 4.0))

    # 포장 구역 (컨베이어 아래쪽), 작업자 2명
    for x in (-7.2, -5.0, -2.8):
        w.fuel("packing", x, 2.35)
    w.fuel("female", -5.0, 0.95, yaw=math.pi / 2)
    w.fuel("person", -2.8, 0.95, yaw=math.pi / 2)

    # 보관 랙 (오른쪽, 긴 쪽을 y 방향으로), 등을 맞댄 2줄 x 2쌍
    for xa, xb in ((3.3, 4.18), (7.0, 7.88)):
        for y in (0.94, -2.98):
            w.fuel("shelfD", xa, y, yaw=math.pi / 2)
            w.fuel("shelfE", xb, y, yaw=-math.pi / 2)

    # AMR 충전 칸에 3대 + 통로에 1대 (카트를 끄는 모습)
    robots = []
    for k, x in enumerate((-8.85, -7.55, -6.25)):
        robots += amr(x, -3.5, math.pi / 2, k)
    robots += amr(-2.2, -0.5, 0.0, 3)
    w.boxes("amr_fleet", robots)
    w.fuel("cart", -3.6, -0.5)                       # AMR 뒤의 카트
    w.fuel("cart", -4.1, -3.5, yaw=math.pi / 2)

    # 팔레트 적재 구역
    for x in (-9.0, -7.7, -6.4):
        w.fuel("palletbox", x, -6.3)
    w.fuel("jack", -4.6, -6.3)
    w.fuel("clutterA", 6.0, -6.3)

    for x in (-6.0, 0.0, 6.0):
        for y in (-4.0, 0.0, 4.0):
            w.lamp(x, y)
    w.write(cam="-14 -12.5 10 0 0.5 0.72")


if __name__ == "__main__":
    warehouse_a()
    warehouse_b()
