from setuptools import setup

package_name = "amr_ui_lift"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gyum",
    maintainer_email="you@example.com",
    description="PyQt5 operator UI for the AMR (camera, mini map, goal buttons, manual drive, route editor)",
    license="MIT",
    entry_points={"console_scripts": ["amr_ui = amr_ui_lift.main:main"]},
)
