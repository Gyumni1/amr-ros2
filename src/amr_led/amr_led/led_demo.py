#!/usr/bin/env python3
"""
LED 데모 (ROS 없이): 인사 애니메이션 -> 각 모드를 차례로 보여줌

파이 (실물):  ros2 run amr_led led_demo
PC (터미널):  ros2 run amr_led led_demo --backend console
옵션: --frame-time 0.45  --brightness 0.3  --only greet
"""
import argparse
import time

from amr_led.effects import Effects
from amr_led.strip import make_strip


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="spi", choices=["spi", "console"])
    ap.add_argument("--frame-time", type=float, default=0.45)
    ap.add_argument("--fade", type=float, default=0.2)
    ap.add_argument("--brightness", type=float, default=0.3)
    ap.add_argument("--only", default=None, help="greet / idle / drive / done / low_battery / emergency")
    a = ap.parse_args()

    fx = Effects(frame_time=a.frame_time, fade=a.fade)
    label = {"t": ""}
    strip = make_strip(a.backend, fx.n, split=fx.rear, label=lambda: label["t"])

    def play(mode, secs, greet=False):
        label["t"] = "greet" if greet else mode
        t0 = time.monotonic()
        if greet:
            fx.start_greet(t0)
        while time.monotonic() - t0 < secs:
            strip.show(fx.render(mode, time.monotonic(), a.brightness))
            time.sleep(0.02)

    try:
        if a.only == "greet" or a.only is None:
            play("idle", fx.greet_time + 1.0, greet=True)
        if a.only and a.only != "greet":
            play(a.only, 3600)
        if a.only is None:
            for m in ("drive", "done", "low_battery", "emergency", "idle", "off"):
                play(m, 3.0)
    except KeyboardInterrupt:
        pass
    finally:
        strip.close()


if __name__ == "__main__":
    main()
