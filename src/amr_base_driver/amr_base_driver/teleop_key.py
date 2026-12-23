"""
TurtleBot3 스타일 키보드 텔레옵
  - 키를 한 번 누르면 속도가 단계적으로 올라가고, 그 속도를 계속 유지
  - 10Hz 로 /cmd_vel 을 계속 보내므로 드라이버의 0.5초 안전 정지와 같이 써도 끊기지 않음
  - 텔레옵을 끄거나 죽으면 명령이 끊겨서 로봇이 0.5초 뒤 자동 정지
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist, TwistStamped

HELP = """
---------------------------------------------
  AMR 키보드 조종 (TurtleBot3 스타일)
---------------------------------------------
        w
   a    s    d
        x

  w / x : 직진 속도 +/-   (단계 {ls} m/s, 최대 {ml} m/s)
  a / d : 회전 속도 +/-   (단계 {as_} rad/s, 최대 {ma} rad/s)
  s / 스페이스 : 정지
  Ctrl+C : 종료 (정지 명령 보내고 끝남)
---------------------------------------------
"""


def get_key(timeout):
    r, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if r else ""


def clamp(v, lim):
    return max(-lim, min(lim, v))


def main():
    rclpy.init()
    node = rclpy.create_node("amr_teleop_key")
    ml = node.declare_parameter("max_linear", 0.12).value
    ma = node.declare_parameter("max_angular", 0.8).value
    ls = node.declare_parameter("linear_step", 0.01).value
    as_ = node.declare_parameter("angular_step", 0.1).value
    stamped = node.declare_parameter("stamped", False).value
    pub = node.create_publisher(TwistStamped if stamped else Twist, "cmd_vel", 10)

    def send(v, w):
        if stamped:
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            m.twist.linear.x, m.twist.angular.z = v, w
        else:
            m = Twist()
            m.linear.x, m.angular.z = v, w
        pub.publish(m)

    if not sys.stdin.isatty():
        print("터미널에서 직접 실행하세요: ros2 run amr_base_driver teleop_key")
        return
    settings = termios.tcgetattr(sys.stdin)
    lin = ang = 0.0
    print(HELP.format(ls=ls, ml=ml, as_=as_, ma=ma))
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            k = get_key(0.1)
            if k == "w":
                lin = clamp(round(lin + ls, 3), ml)
            elif k == "x":
                lin = clamp(round(lin - ls, 3), ml)
            elif k == "a":
                ang = clamp(round(ang + as_, 3), ma)
            elif k == "d":
                ang = clamp(round(ang - as_, 3), ma)
            elif k in ("s", " "):
                lin = ang = 0.0
            if k:
                print(f"\r직진 {lin:+.2f} m/s   회전 {ang:+.2f} rad/s      ", end="", flush=True)
            send(lin, ang)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            send(0.0, 0.0)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("\n정지 명령 보내고 종료")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
