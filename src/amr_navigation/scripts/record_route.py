#!/usr/bin/env python3
"""
경로 기록 도구 (PC 에서, Nav2 가 켜진 상태에서 실행)

로봇을 teleop 으로 원하는 자리에 옮긴 뒤 키를 눌러 현재 위치(AMCL)를 저장.
RViz 의 "Publish Point" 로 지도를 클릭하면 그 점이 경유지로 추가됨.

  i : 지금 위치를 시작 위치(initial_pose)로 저장
  w : 지금 위치를 경유지로 추가
  g : 지금 위치를 목적지로 저장 (그 전까지 모은 경유지가 이 목적지에 붙음)
  u : 마지막 경유지 취소
  p : 지금 위치 출력
  l : 지금까지 기록한 경로 보기
  s : 저장
  q : 저장하고 끝내기

ros2 run amr_navigation record_route.py                 # ~/maps/route.yaml 에 저장
ros2 run amr_navigation record_route.py --file ~/maps/route2.yaml
"""
import argparse
import math
import os
import threading

import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self):
        super().__init__("route_recorder")
        self.pose = None
        self.pending = []
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_pose, 10)
        self.create_subscription(PointStamped, "clicked_point", self.on_click, 10)

    def on_pose(self, m):
        p = m.pose.pose
        self.pose = (round(p.position.x, 3), round(p.position.y, 3), round(yaw_of(p.orientation), 3))

    def on_click(self, m):
        wp = {"x": round(m.point.x, 3), "y": round(m.point.y, 3)}
        self.pending.append(wp)
        print(f"\n[클릭] 경유지 추가 {wp}  (대기 중인 경유지 {len(self.pending)}개)\n> ", end="", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", default="~/maps/route.yaml")
    args = ap.parse_args(remove_ros_args()[1:])
    path = os.path.expanduser(args.file)

    rclpy.init()
    node = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    route = {"initial_pose": None, "goals": []}
    if os.path.exists(path):
        with open(path) as f:
            route = yaml.safe_load(f) or route
        print(f"기존 파일을 불러왔어요: {path} (목적지 {len(route.get('goals', []))}개)")

    def save():
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            yaml.safe_dump(route, f, allow_unicode=True, sort_keys=False)
        print(f"저장했어요: {path}")

    def cur():
        if node.pose is None:
            print("아직 /amcl_pose 를 못 받았어요. Nav2 가 켜져 있는지, 로봇을 조금 움직여 보세요.")
        return node.pose

    print(__doc__)
    while rclpy.ok():
        try:
            k = input("> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            k = "q"
        if k == "i" and cur():
            x, y, yaw = node.pose
            route["initial_pose"] = {"x": x, "y": y, "yaw": yaw}
            print(f"시작 위치: {route['initial_pose']}")
        elif k == "w" and cur():
            node.pending.append({"x": node.pose[0], "y": node.pose[1]})
            print(f"경유지 추가 (대기 중 {len(node.pending)}개)")
        elif k == "g" and cur():
            name = input(f"  목적지 이름 [goal{len(route['goals']) + 1}]: ").strip() or f"goal{len(route['goals']) + 1}"
            x, y, yaw = node.pose
            route["goals"].append({"name": name, "waypoints": list(node.pending),
                                   "pose": {"x": x, "y": y, "yaw": yaw}, "wait": 2.0})
            print(f"목적지 '{name}' 저장 (경유지 {len(node.pending)}개 포함)")
            node.pending.clear()
        elif k == "u":
            print(f"취소: {node.pending.pop()}" if node.pending else "취소할 경유지가 없어요")
        elif k == "p" and cur():
            print(f"지금 위치 x={node.pose[0]} y={node.pose[1]} yaw={math.degrees(node.pose[2]):.1f}°")
        elif k == "l":
            print(yaml.safe_dump(route, allow_unicode=True, sort_keys=False))
            if node.pending:
                print(f"(아직 목적지에 안 붙은 경유지 {len(node.pending)}개)")
        elif k == "s":
            save()
        elif k == "q":
            save()
            break

    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
