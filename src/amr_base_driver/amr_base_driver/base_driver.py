"""
AMR 베이스 드라이버 (ROS 2 Jazzy)
  구독: /cmd_vel (geometry_msgs/Twist, use_stamped:=true 면 TwistStamped)
  발행: /odom, TF(odom -> base_frame), /joint_states (바퀴 2개), /battery_state
  서보: Feetech STS3215 x2 (Waveshare Bus Servo Adapter, 점퍼 B)
  리프트: STS3215 ID 6 (같은 버스, 위치 모드) -> lift/* 서비스·토픽 (lift.py 참고)
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist, TwistStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, JointState
from tf2_ros import TransformBroadcaster

from .kinematics import DiffDrive, Odometry2D
from .lift import LiftCore, LiftRos
from .sts_bus import ADDR_ACC, ADDR_TORQUE, StsBus, decode_err


class BaseDriver(Node):
    def __init__(self):
        super().__init__("amr_base_driver")
        defaults = {
            "port": "/dev/ttyUSB0", "baud": 1000000,
            "left_id": 1, "right_id": 2,
            "left_sign": -1, "right_sign": 1,          # 서보 + 방향 기준 (테스트로 확인한 값)
            "wheel_radius": 0.03208, "wheel_separation": 0.257722,
            "right_scale": 1.0,
            "max_linear": 0.12, "max_angular": 0.8, "max_wheel_steps": 3000,
            "acc": 50, "cmd_timeout": 0.5, "rate": 30.0,
            "use_stamped": False, "publish_tf": True,
            "odom_frame": "odom", "base_frame": "base_footprint",
            "left_joint": "left_wheel_joint", "right_joint": "right_wheel_joint",
            "left_joint_sign": 1, "right_joint_sign": 1,
            "warn_temp": 55,
            "lift_enabled": True, "lift_id": 6, "lift_config": "~/lift_calib.yaml",
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value
        self.P = P

        self.lid, self.rid = P("left_id"), P("right_id")
        self.dd = DiffDrive(P("wheel_radius"), P("wheel_separation"), P("left_sign"),
                            P("right_sign"), P("right_scale"), P("max_wheel_steps"))
        self.odom = Odometry2D(P("wheel_separation"))

        # ---- 서보 초기화 ----
        self.bus = StsBus(P("port"), P("baud"))
        for sid in (self.lid, self.rid):
            if not any(self.bus.ping(sid) for _ in range(3)):   # 3번까지 재시도
                raise RuntimeError(f"servo ID {sid} 응답 없음 ({P('port')}). 12V/점퍼 B/포트 확인")
            if self.bus.ensure_wheel_mode(sid):
                self.get_logger().info(f"ID{sid}: 연속회전 모드(1)로 변경")
            self.bus.w8(sid, ADDR_ACC, P("acc"))
            self.bus.w8(sid, ADDR_TORQUE, 1)
        self.bus.set_speeds([(self.lid, 0), (self.rid, 0)])
        sl, sr = self.bus.read_state(self.lid), self.bus.read_state(self.rid)
        if sl is None or sr is None:
            raise RuntimeError("초기 엔코더 읽기 실패")
        self.prev = (sl["pos"], sr["pos"])
        self.joint_pos = [0.0, 0.0]

        # ---- 리프트 (없거나 응답 없으면 리프트 없이 계속) ----
        self.lift = None
        if P("lift_enabled"):
            try:
                core = LiftCore(self.bus, P("lift_id"), P("lift_config"), log=self.get_logger().info)
                self.lift = LiftRos(self, core)
                self.get_logger().info(f"lift ID{P('lift_id')}: {core.state} - {core.msg}")
            except IOError as e:
                self.get_logger().error(f"리프트 없이 시작: {e}")

        # ---- ROS I/O ----
        self.cmd = (0.0, 0.0)
        self.last_cmd_t = 0.0
        self.last_t = time.monotonic()
        if P("use_stamped"):
            self.create_subscription(TwistStamped, "cmd_vel", lambda m: self.on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        # 비상정지: true 동안 바퀴 0 고정, cmd_vel 무시, 리프트 그 자리 정지(토크 유지). false 로 해제
        self.estop = False
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "emergency_stop", self.on_estop, latched)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.bat_pub = self.create_publisher(BatteryState, "battery_state", 10)
        self.tf = TransformBroadcaster(self) if P("publish_tf") else None
        self.timer = self.create_timer(1.0 / P("rate"), self.loop)
        self.get_logger().info(
            f"ready: {P('port')}  L=ID{self.lid} R=ID{self.rid}  "
            f"max {P('max_linear')} m/s, {P('max_angular')} rad/s")

    def on_estop(self, msg):
        if bool(msg.data) == self.estop:
            return
        self.estop = bool(msg.data)
        self.cmd = (0.0, 0.0)
        if self.lift:
            self.lift.core.set_estop(self.estop)
        (self.get_logger().warn if self.estop else self.get_logger().info)(
            "비상정지!" if self.estop else "비상정지 해제")

    def on_cmd(self, msg):
        if self.estop:
            return
        v = max(-self.P("max_linear"), min(self.P("max_linear"), msg.linear.x))
        w = max(-self.P("max_angular"), min(self.P("max_angular"), msg.angular.z))
        self.cmd = (v, w)
        self.last_cmd_t = time.monotonic()

    def loop(self):
        t = time.monotonic()
        v, w = self.cmd if t - self.last_cmd_t < self.P("cmd_timeout") and not self.estop else (0.0, 0.0)
        cl, cr = self.dd.twist_to_steps(v, w)
        try:
            self.bus.set_speeds([(self.lid, cl), (self.rid, cr)])
            sl, sr = self.bus.read_state(self.lid), self.bus.read_state(self.rid)
        except Exception as e:  # noqa: BLE001  (USB 분리 등)
            self.get_logger().error(f"bus error: {e}", throttle_duration_sec=2.0)
            return
        if sl is None or sr is None:
            self.get_logger().warn("엔코더 읽기 실패 (1회 건너뜀)", throttle_duration_sec=2.0)
            return

        d_l = self.dd.wrap_delta(self.prev[0], sl["pos"])
        d_r = self.dd.wrap_delta(self.prev[1], sr["pos"])
        self.prev = (sl["pos"], sr["pos"])
        dl, dr = self.dd.wheel_dist(d_l, d_r)
        ds, dth = self.odom.update(dl, dr)
        dt = max(t - self.last_t, 1e-3)
        self.last_t = t

        stamp = self.get_clock().now().to_msg()
        self.publish_odom(stamp, ds / dt, dth / dt)
        self.publish_joints(stamp, dl, dr, dt)
        self.publish_battery(stamp, (sl["volt"] + sr["volt"]) / 2)
        self.check_health(sl, sr)
        if self.lift:
            self.lift.update()

    def publish_odom(self, stamp, vx, wz):
        q_z, q_w = math.sin(self.odom.th / 2), math.cos(self.odom.th / 2)
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.P("odom_frame")
        od.child_frame_id = self.P("base_frame")
        od.pose.pose.position.x = self.odom.x
        od.pose.pose.position.y = self.odom.y
        od.pose.pose.orientation.z = q_z
        od.pose.pose.orientation.w = q_w
        od.twist.twist.linear.x = vx
        od.twist.twist.angular.z = wz
        big = 1e6
        od.pose.covariance = [0.001, 0, 0, 0, 0, 0,  0, 0.001, 0, 0, 0, 0,  0, 0, big, 0, 0, 0,
                              0, 0, 0, big, 0, 0,  0, 0, 0, 0, big, 0,  0, 0, 0, 0, 0, 0.01]
        od.twist.covariance = [0.001, 0, 0, 0, 0, 0,  0, big, 0, 0, 0, 0,  0, 0, big, 0, 0, 0,
                               0, 0, 0, big, 0, 0,  0, 0, 0, 0, big, 0,  0, 0, 0, 0, 0, 0.01]
        self.odom_pub.publish(od)
        if self.tf:
            tf = TransformStamped()
            tf.header = od.header
            tf.child_frame_id = od.child_frame_id
            tf.transform.translation.x = self.odom.x
            tf.transform.translation.y = self.odom.y
            tf.transform.rotation.z = q_z
            tf.transform.rotation.w = q_w
            self.tf.sendTransform(tf)

    def publish_joints(self, stamp, dl, dr, dt):
        r = self.P("wheel_radius")
        al = dl / r * self.P("left_joint_sign")
        ar = dr / r * self.P("right_joint_sign")
        self.joint_pos[0] += al
        self.joint_pos[1] += ar
        js = JointState()
        js.header.stamp = stamp
        js.name = [self.P("left_joint"), self.P("right_joint")]
        js.position = list(self.joint_pos)
        js.velocity = [al / dt, ar / dt]
        self.js_pub.publish(js)

    def publish_battery(self, stamp, volt):
        b = BatteryState()
        b.header.stamp = stamp
        b.voltage = float(volt)
        b.present = True
        self.bat_pub.publish(b)

    def check_health(self, sl, sr):
        for name, s in (("LEFT", sl), ("RIGHT", sr)):
            if s["err"]:
                self.get_logger().warn(f"{name} servo error: {decode_err(s['err'])}",
                                       throttle_duration_sec=2.0)
            if s["temp"] >= self.P("warn_temp"):
                self.get_logger().warn(f"{name} temp {s['temp']}C", throttle_duration_sec=5.0)

    def stop(self):
        if self.lift:
            try:
                self.lift.core.shutdown()
            except Exception:  # noqa: BLE001
                pass
        for _ in range(3):
            try:
                self.bus.set_speeds([(self.lid, 0), (self.rid, 0)])
                time.sleep(0.02)
            except Exception:  # noqa: BLE001
                pass
        self.bus.close()


def main():
    rclpy.init()
    node = None
    try:
        node = BaseDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
