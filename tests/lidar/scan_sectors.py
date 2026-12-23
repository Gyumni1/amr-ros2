import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class S(Node):
    def __init__(s):
        super().__init__('scan_sectors'); s.done = False
        s.create_subscription(LaserScan, '/scan', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        if s.done: return
        b = {}
        for i, r in enumerate(m.ranges):
            if math.isinf(r) or math.isnan(r) or not (m.range_min <= r <= m.range_max): continue
            a = math.degrees(m.angle_min + i * m.angle_increment)
            k = int(math.floor(a / 10)) * 10
            b[k] = min(b.get(k, 99), r)
        print(f"angle_min {math.degrees(m.angle_min):.0f}°  angle_max {math.degrees(m.angle_max):.0f}°  점 {len(m.ranges)}개")
        print("  (0°=앞, +90°=왼쪽, -90°=오른쪽, ±180°=뒤)")
        for k in range(-180, 180, 10):
            v = b.get(k)
            txt = "  없음" if v is None else f"{v:5.2f} m " + "#" * min(40, int(v * 10))
            print(f"{k:+5d} ~ {k+10:+5d}°: {txt}")
        s.done = True
rclpy.init(); n = S()
while rclpy.ok() and not n.done: rclpy.spin_once(n)
