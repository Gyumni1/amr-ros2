#!/usr/bin/env python3
"""
정해둔 경로대로 자율주행 (PC 에서, Nav2 가 켜진 상태에서 실행)

1) 시작 위치를 route.yaml 의 initial_pose 로 고정해서 AMCL 에 알려줌
2) 목적지를 순서대로: 경유지들을 멈추지 않고 지나서 목적지에 도착 → wait 초 대기 → 다음 목적지

ros2 run amr_navigation run_route.py                       # ~/maps/route.yaml
ros2 run amr_navigation run_route.py --route ~/maps/r2.yaml
ros2 run amr_navigation run_route.py --step                # 목적지마다 Enter 를 눌러야 다음으로
ros2 run amr_navigation run_route.py --loop                # 마지막 목적지 후 처음부터 반복
ros2 run amr_navigation run_route.py --skip-initial        # 시작 위치를 다시 알려주지 않음 (이미 위치를 아는 경우)

Ctrl+C: 현재 이동을 취소하고 멈춤
"""
import argparse
import math
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.utilities import remove_ros_args


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def build_poses(nav, goal):
    """경유지(방향 없음)는 다음 점을 바라보게 방향을 자동 계산, 마지막은 목적지 방향 그대로"""
    pts = [(w["x"], w["y"]) for w in goal.get("waypoints", [])]
    g = goal["pose"]
    targets = pts + [(g["x"], g["y"])]
    poses = []
    for i, (x, y) in enumerate(pts):
        nx, ny = targets[i + 1]
        poses.append(make_pose(nav, x, y, math.atan2(ny - y, nx - x)))
    poses.append(make_pose(nav, g["x"], g["y"], g.get("yaw", 0.0)))
    return poses


def drive(nav, goal):
    poses = build_poses(nav, goal)
    name = goal.get("name", "goal")
    print(f"\n▶ '{name}' 로 출발 (경유지 {len(poses) - 1}개)")
    ok = nav.goToPose(poses[0]) if len(poses) == 1 else nav.goThroughPoses(poses)
    if not ok:
        print("  Nav2 가 목표를 거절했어요")
        return False
    last = 0.0
    try:
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb and time.time() - last > 1.0:
                last = time.time()
                left = getattr(fb, "number_of_poses_remaining", None)
                extra = f", 남은 지점 {left}" if left is not None else ""
                print(f"  남은 거리 {fb.distance_remaining:.2f} m{extra}")
    except KeyboardInterrupt:
        print("\n  취소 요청...")
        nav.cancelTask()
        while not nav.isTaskComplete():
            pass
        raise
    r = nav.getResult()
    if r == TaskResult.SUCCEEDED:
        print(f"✔ '{name}' 도착")
        return True
    print(f"✘ '{name}' 실패: {'취소됨' if r == TaskResult.CANCELED else '실패'}")
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", default="~/maps/route.yaml")
    ap.add_argument("--step", action="store_true")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--skip-initial", action="store_true")
    args = ap.parse_args(remove_ros_args()[1:])

    with open(os.path.expanduser(args.route)) as f:
        route = yaml.safe_load(f)
    goals = route.get("goals", [])
    if not goals:
        print("route 파일에 목적지(goals)가 없어요")
        return

    rclpy.init()
    nav = BasicNavigator()
    try:
        if args.skip_initial:
            nav._waitForNodeToActivate("amcl")
            nav._waitForNodeToActivate("bt_navigator")
        else:
            ip = route["initial_pose"]
            print(f"시작 위치 고정: x={ip['x']} y={ip['y']} yaw={math.degrees(ip['yaw']):.1f}°")
            nav.setInitialPose(make_pose(nav, ip["x"], ip["y"], ip["yaw"]))
            nav.waitUntilNav2Active(localizer="amcl")
        print("Nav2 준비 완료")

        while True:
            for g in goals:
                if args.step:
                    input(f"\nEnter 를 누르면 '{g.get('name')}' 로 출발해요...")
                if not drive(nav, g):
                    print("경로를 중단해요")
                    return
                time.sleep(float(g.get("wait", 0.0)))
            if not args.loop:
                break
        print("\n모든 목적지 완료")
    except KeyboardInterrupt:
        print("멈췄어요")
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
