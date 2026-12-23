"""
WS2812B 출력 (ROS 와 무관)
  SpiStrip    : 라즈베리파이 SPI MOSI(GPIO10, 핀19). 6.4MHz 에서 SPI 8비트 = WS2812 1비트
  ConsoleStrip: 터미널에 색 점으로 표시 (PC 미리보기)
"""
import sys
import time

_ONE, _ZERO = 0b11111000, 0b11000000
_LUT = [bytes(_ONE if (v >> (7 - i)) & 1 else _ZERO for i in range(8)) for v in range(256)]
_RESET = bytes(60)          # 75us LOW


class SpiStrip:
    def __init__(self, num, order="GRB", bus=0, device=0, hz=6_400_000):
        import spidev
        self.num = num
        self.idx = ["RGB".index(c) for c in order.upper()]
        self.spi = spidev.SpiDev()
        self.spi.open(bus, device)
        self.spi.max_speed_hz = hz
        self.spi.mode = 0

    def show(self, pixels):
        out = bytearray(_RESET)
        for p in pixels:
            for i in self.idx:
                out += _LUT[max(0, min(255, int(p[i])))]
        out += _RESET
        self.spi.writebytes2(out)

    def close(self):
        try:
            self.show([(0, 0, 0)] * self.num)
            self.spi.close()
        except Exception:
            pass


class ConsoleStrip:
    """후방 | 전방 을 나눠서 표시"""

    def __init__(self, num, split=None, fps=20, label=lambda: ""):
        self.num, self.split, self.dt, self.last, self.label = num, split, 1.0 / fps, 0.0, label

    def show(self, pixels):
        now = time.monotonic()
        if now - self.last < self.dt:
            return
        self.last = now
        dots = []
        for i, (r, g, b) in enumerate(pixels):
            if self.split and i == self.split:
                dots.append("\x1b[0m | ")
            k = 255 / max(1, max(r, g, b)) if max(r, g, b) else 0
            r2, g2, b2 = (int(c * k) for c in (r, g, b))      # 화면에서는 밝기 보정해서 보이게
            dots.append(f"\x1b[38;2;{r2};{g2};{b2}m●" if max(r, g, b) > 3 else "\x1b[38;2;60;60;60m○")
        sys.stdout.write("\r" + "".join(dots) + f"\x1b[0m  {self.label():<14}")
        sys.stdout.flush()

    def close(self):
        sys.stdout.write("\x1b[0m\n")


def make_strip(backend, num, order="GRB", split=None, label=lambda: ""):
    if backend == "spi":
        return SpiStrip(num, order)
    return ConsoleStrip(num, split, label=label)
