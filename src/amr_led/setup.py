import os
from glob import glob

from setuptools import setup

package_name = "amr_led"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gyum",
    maintainer_email="you@example.com",
    description="WS2812B status LEDs (rear 11 + front 8) driven by UI mode",
    license="MIT",
    entry_points={
        "console_scripts": [
            "led_node = amr_led.led_node:main",
            "led_demo = amr_led.led_demo:main",
        ],
    },
)
