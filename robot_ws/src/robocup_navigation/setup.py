from glob import glob
from setuptools import find_packages, setup

package_name = "robocup_navigation"

setup(
    name=package_name,
    version="0.5.1",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/web", glob("web/*")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Offline local navigation console integrating WHEELTEC ROS 2 Humble",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "navigation_console = robocup_navigation.server:main",
        "search_vision = robocup_navigation.search_vision:main",
        "mapping_scan_gate = robocup_navigation.mapping_gate:main",
        "depth_floor_calibrate = robocup_navigation.depth_calibrate:main",
        "depth_obstacle_filter = robocup_navigation.depth_node:main",
        "velocity_guard = robocup_navigation.guard:main",
        "keyboard_teleop = robocup_navigation.terminal_teleop:main",
    ]},
)
