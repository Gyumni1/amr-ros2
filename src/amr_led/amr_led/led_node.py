#!/usr/bin/env python3
"""
LED 노드 (파이). UI(amr_ui_lift) 가 /led/mode 로 모드를 1초에 2번 보냄
  - UI 가 켜지면(첫 신호) -> 후방 바로 켜짐 + 전방 인사 애니메이션 -> 모드 색
  - UI 신호가 heartbeat_timeout 초 동안 없으면 -> 서서히 꺼짐
  - 모드: idle / drive / done / low_battery / emergency / off

ros2 run amr_led led_node                                    (파이, SPI)
ros2 run amr_led led_node --ros-args -p backend:=console     (PC 터미널 미리보기)
시험: ros2 topic pub -r 2 /led/mode std_msgs/msg/String "{data: idle}"
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from amr_led.effects import COLORS, Effects
from amr_led.strip import make_strip


class LedNode(Node):
    def __init__(self):
        super().__init__("led_node")
        defaults = {
            "backend": "spi", "color_order": "GRB",
            "rear_count": 11, "front_count": 8,
            "brightness": 0.3, "rate": 50.0,
            "frame_time": 0.45,          # 인사 애니메이션 한 단계 (초)
            "fade": 0.2,                 # LED 가 켜지고 꺼지는 부드러움 (초)
            "blink_hz": 4.0,             # 배터리 경고 깜빡임
            "heartbeat_timeout": 3.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        for name, c in COLORS.items():
            if name != "off":
                self.declare_parameter(f"color_{name}", list(c))
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        self.P = P
        colors = {n: tuple(int(x) for x in P(f"color_{n}")) for n in COLORS if n != "off"}
        self.fx = Effects(P("rear_count"), P("front_count"), P("frame_time"), P("fade"), P("blink_hz"), colors)
        self.mode = "off"
        self.last_msg = None
        self.strip = make_strip(P("backend"), self.fx.n, P("color_order"), split=P("rear_count"),
                                label=lambda: self.mode)
        self.create_subscription(String, "led/mode", self.on_mode, 10)
        self.create_timer(1.0 / P("rate"), self.tick)
        self.get_logger().info(f"LED {self.fx.n}개 (후방 {P('rear_count')}, 전방 {P('front_count')}), "
                               f"{P('backend')}, 밝기 {P('brightness')}. UI 신호 기다리는 중")

    def on_mode(self, msg):
        now = time.monotonic()
        mode = msg.data.strip()
        if mode not in COLORS:
            self.get_logger().warn(f"모르는 모드 '{mode}'", throttle_duration_sec=5.0)
            return
        alive_before = self.last_msg is not None and now - self.last_msg < self.P("heartbeat_timeout")
        self.last_msg = now
        if not alive_before and mode != "off":
            self.fx.start_greet(now)                    # UI 가 (다시) 켜짐 -> 인사
            self.get_logger().info("UI 연결: 인사 애니메이션")
        if mode != self.mode:
            self.get_logger().info(f"LED: {self.mode} -> {mode}")
        self.mode = mode

    def tick(self):
        now = time.monotonic()
        if self.last_msg is not None and now - self.last_msg > self.P("heartbeat_timeout") and self.mode != "off":
            self.get_logger().info("UI 신호 없음: LED 끔")
            self.mode = "off"
        try:
            self.strip.show(self.fx.render(self.mode, now, self.P("brightness")))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"LED 출력 실패: {e}", throttle_duration_sec=5.0)

    def destroy_node(self):
        self.strip.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = LedNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
