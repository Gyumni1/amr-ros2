import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
def yaw(q): return math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
class Acc:                      # -180~180 각도를 누적 회전량으로
    def __init__(s): s.prev = None; s.total = 0.0
    def add(s, y):
        if s.prev is not None: s.total += (y - s.prev + 180) % 360 - 180
        s.prev = y
class N(Node):
    def __init__(s):
        super().__init__('yaw_compare')
        s.w, s.e, s.q = Acc(), Acc(), Acc(); s.gyro = 0.0; s.t = None
        s.create_subscription(Odometry, '/odom', lambda m: s.w.add(yaw(m.pose.pose.orientation)), 10)
        s.create_subscription(Odometry, '/odometry/filtered', lambda m: s.e.add(yaw(m.pose.pose.orientation)), 10)
        s.create_subscription(Imu, '/imu_data', s.imu, qos_profile_sensor_data)
        s.create_timer(0.5, s.show)
    def imu(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if s.t is not None and 0 < t - s.t < 0.5:
            s.gyro += math.degrees(m.angular_velocity.z) * (t - s.t)
        s.t = t; s.q.add(yaw(m.orientation))
    def show(s):
        print(f"바퀴만 {s.w.total:+7.1f}°  EKF {s.e.total:+7.1f}°  "
              f"IMU자이로적분 {s.gyro:+7.1f}°  IMU자체각도 {s.q.total:+7.1f}°", flush=True)
rclpy.init(); rclpy.spin(N())
