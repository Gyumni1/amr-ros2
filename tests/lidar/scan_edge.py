import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
N = 5
class S(Node):
    def __init__(s):
        super().__init__('scan_edge'); s.n = 0; s.b = {}
        s.create_subscription(LaserScan, '/scan', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        for i, r in enumerate(m.ranges):
            if math.isinf(r) or math.isnan(r) or not (m.range_min <= r <= m.range_max): continue
            a = round(math.degrees(m.angle_min + i * m.angle_increment))
            if 90 <= abs(a) <= 125: s.b[a] = min(s.b.get(a, 99), r)
        s.n += 1
    def show(s):
        print(f"스캔 {N}장 기준, 0.3m 보다 가까우면 몸체(★)")
        print(" 각도 |   오른쪽(-)   |   왼쪽(+)")
        for a in range(90, 126):
            def f(v): return "   -    " if v is None else f"{v:5.2f}m{' ★' if v < 0.3 else '  '}"
            print(f" {a:4d}° | {f(s.b.get(-a))}  | {f(s.b.get(a))}")
rclpy.init(); n = S()
while rclpy.ok() and n.n < N: rclpy.spin_once(n)
n.show()
