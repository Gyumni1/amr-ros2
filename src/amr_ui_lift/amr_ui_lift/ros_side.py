"""
ROS 쪽:
- UiNode   : 카메라/계획경로/TF(로봇 위치) 받기, cmd_vel·initialpose 보내기  (백그라운드 스레드에서 spin)
- NavWorker: BasicNavigator 로 목적지 이동 (자기 스레드에서만 navigator 를 씀)
ROS 콜백 -> Qt 화면 은 Bridge 의 신호로 전달 (스레드 안전)
"""
import json
import math
import queue
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Path
from PyQt5.QtCore import QObject, pyqtSignal
from PyQt5.QtGui import QImage
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool, Int8, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from amr_ui_lift.route_io import goal_targets


class Bridge(QObject):
    image = pyqtSignal(QImage)
    robot_pose = pyqtSignal(float, float, float)
    plan = pyqtSignal(list)
    clicked_point = pyqtSignal(float, float)
    status = pyqtSignal(str)               # 상태 문구
    distance = pyqtSignal(float)           # 남은 거리 (m), -1 = 표시 안 함
    goal_state = pyqtSignal(int, str)      # (목적지 index, 'active'|'done'|'fail'|'idle')
    busy = pyqtSignal(bool)
    lift_status = pyqtSignal(dict)         # /lift/status (드라이버가 보내는 JSON)
    lift_reply = pyqtSignal(bool, str)     # 리프트 서비스 응답
    estop_state = pyqtSignal(bool)         # /emergency_stop (드라이버와 같은 값으로 맞춤)


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class UiNode(Node):
    def __init__(self, bridge, camera_topic):
        super().__init__("amr_ui_lift")
        self.b = bridge
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)
        self.create_subscription(CompressedImage, camera_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Path, "plan", self.on_plan, 10)
        self.create_subscription(PointStamped, "clicked_point",
                                 lambda m: self.b.clicked_point.emit(m.point.x, m.point.y), 10)
        # ---- 리프트 (amr_base_driver 의 lift/*) ----
        self.create_subscription(String, "lift/status", self.on_lift_status, 10)
        self.lift_goto_pub = self.create_publisher(Int32, "lift/goto", 10)
        self.lift_jog_pub = self.create_publisher(Int8, "lift/jog", 10)
        self.lift_cfg_pub = self.create_publisher(String, "lift/set_config", 10)
        self.lift_srv = {n: self.create_client(Trigger, f"lift/{n}")
                         for n in ("up", "down", "stop", "set_home", "extract")}

        # ---- LED / 비상정지 ----
        self.led_pub = self.create_publisher(String, "led/mode", 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_pub = self.create_publisher(Bool, "emergency_stop", latched)
        self.create_subscription(Bool, "emergency_stop", lambda m: self.b.estop_state.emit(bool(m.data)), latched)

        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_timer(0.1, self.update_pose)
        self.pose = None

    def on_image(self, msg):
        img = QImage.fromData(bytes(msg.data))
        if not img.isNull():
            self.b.image.emit(img)

    def on_plan(self, msg):
        self.b.plan.emit([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def update_pose(self):
        try:
            t = self.tf_buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (t.transform.translation.x, t.transform.translation.y, yaw)
        self.b.robot_pose.emit(*self.pose)

    # ---- 리프트 ----
    def on_lift_status(self, msg):
        try:
            self.b.lift_status.emit(json.loads(msg.data))
        except ValueError:
            pass

    def lift_call(self, name):
        cli = self.lift_srv[name]
        if not cli.service_is_ready():
            self.b.lift_reply.emit(False, "리프트 서비스 없음 (robot.launch / 드라이버 확인)")
            return
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(
            lambda f: self.b.lift_reply.emit(f.result().success, f.result().message)
            if f.result() else self.b.lift_reply.emit(False, "응답 없음"))

    def lift_goto(self, steps):
        self.lift_goto_pub.publish(Int32(data=int(steps)))

    def lift_jog(self, d):
        self.lift_jog_pub.publish(Int8(data=int(d)))

    def lift_set_config(self, cfg):
        self.lift_cfg_pub.publish(String(data=json.dumps(cfg)))

    def send_led(self, mode):
        self.led_pub.publish(String(data=mode))

    def send_estop(self, on):
        self.estop_pub.publish(Bool(data=bool(on)))
        if on:
            self.send_cmd(0.0, 0.0)

    def send_cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def send_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_to_quat(yaw)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25            # x, y 분산
        cov[35] = 0.0685                  # yaw 분산 (rviz 2D Pose Estimate 와 같음)
        m.pose.covariance = cov
        self.init_pub.publish(m)


def make_pose(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"            # stamp 0 = 최신 TF 사용
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = yaw_to_quat(yaw)
    return p


class NavWorker:
    """UI 에서 명령을 큐에 넣으면, 자기 스레드에서 BasicNavigator 로 실행"""

    def __init__(self, bridge):
        self.b = bridge
        self.q = queue.Queue()
        self.stop_evt = threading.Event()
        self.is_busy = False
        self.nav = BasicNavigator(node_name="amr_ui_navigator")
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    # ----- UI 에서 부르는 함수 (어느 스레드든 OK) -----
    def go_goal(self, idx, goal):
        if not self.is_busy:
            self.q.put(("goal", idx, goal))

    def run_all(self, goals, loop, count):
        if not self.is_busy:
            self.q.put(("all", goals, loop, count))

    def stop(self):
        if self.is_busy:
            self.stop_evt.set()

    def quit(self):
        self.stop_evt.set()
        self.q.put(("quit",))

    # ----- 작업 스레드 -----
    def _loop(self):
        while True:
            cmd = self.q.get()
            if cmd[0] == "quit":
                return
            self.stop_evt.clear()
            self.is_busy = True
            self.b.busy.emit(True)
            try:
                if cmd[0] == "goal":
                    self._one(cmd[1], cmd[2])
                elif cmd[0] == "all":
                    self._all(*cmd[1:])
            except Exception as e:
                self.b.status.emit(f"오류: {e}")
            self.is_busy = False
            self.b.distance.emit(-1.0)
            self.b.busy.emit(False)

    def _one(self, idx, goal):
        r = self._drive(idx, goal)
        self.b.status.emit({True: f"'{goal['name']}' 도착", False: f"'{goal['name']}' 실패",
                            None: "정지했어요"}[r])

    def _all(self, goals, loop, count):
        for i in range(len(goals)):
            self.b.goal_state.emit(i, "idle")
        lap = 0
        while True:
            lap += 1
            for i, g in enumerate(goals):
                r = self._drive(i, g, prefix=f"[{lap}바퀴] " if loop else "")
                if r is None:
                    self.b.status.emit("정지했어요")
                    return
                if r is False:
                    self.b.status.emit(f"'{g['name']}' 실패 → 경로 중단")
                    return
                wait = float(g.get("wait", 0.0))
                end = time.time() + wait
                while time.time() < end:
                    self.b.status.emit(f"'{g['name']}' 도착, 대기 {end - time.time():.0f}초")
                    if self.stop_evt.wait(0.2):
                        self.b.status.emit("정지했어요")
                        return
            if not loop or (count and lap >= count):
                break
            for i in range(len(goals)):
                self.b.goal_state.emit(i, "idle")
        self.b.status.emit("모든 목적지 완료")

    def _drive(self, idx, goal, prefix=""):
        """True 성공 / False 실패 / None 정지됨"""
        nav = self.nav
        poses = [make_pose(*t) for t in goal_targets(goal)]
        client = nav.nav_to_pose_client if len(poses) == 1 else nav.nav_through_poses_client
        if not client.wait_for_server(timeout_sec=2.0):
            self.b.status.emit("Nav2 가 안 켜져 있어요 (navigation.launch.py 확인)")
            return False
        self.b.goal_state.emit(idx, "active")
        self.b.status.emit(f"{prefix}'{goal['name']}' 로 이동 중")
        ok = nav.goToPose(poses[0]) if len(poses) == 1 else nav.goThroughPoses(poses)
        if not ok:
            self.b.goal_state.emit(idx, "fail")
            self.b.status.emit(f"Nav2 가 '{goal['name']}' 목표를 거절했어요")
            return False
        while not nav.isTaskComplete():
            if self.stop_evt.is_set():
                nav.cancelTask()
                while not nav.isTaskComplete():
                    pass
                self.b.goal_state.emit(idx, "idle")
                return None
            fb = nav.getFeedback()
            if fb is not None:
                self.b.distance.emit(float(fb.distance_remaining))
        ok = nav.getResult() == TaskResult.SUCCEEDED
        self.b.goal_state.emit(idx, "done" if ok else "fail")
        return ok


class RosThread:
    """UiNode 를 백그라운드에서 spin"""

    def __init__(self, node):
        self.exec = SingleThreadedExecutor()
        self.exec.add_node(node)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()

    def _spin(self):
        try:
            self.exec.spin()
        except Exception:
            pass

    def shutdown(self):
        self.exec.shutdown()
