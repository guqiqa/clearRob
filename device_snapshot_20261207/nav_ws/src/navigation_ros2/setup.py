from glob import glob
from setuptools import setup

setup(
    name="navigation_ros2",
    version="0.1.0",
    packages=["navigation_ros2", "navigation_stack"],
    package_dir={"navigation_stack": "navigation_stack/navigation_stack"},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/navigation_ros2"]),
        ("share/navigation_ros2", ["package.xml"]),
        ("share/navigation_ros2/config", glob("navigation_stack/config/*.yaml")),
        ("share/navigation_ros2/config", glob("../../config/*.yaml")),
        ("share/navigation_ros2/config", glob("../../config/*.json")),
        ("share/navigation_ros2/launch", glob("../../launch/*.launch.py")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "navigation_node = navigation_ros2.node:main",
        "obstacle_avoidance_replay = navigation_ros2.obstacle_avoidance_replay:main",
        "real_depth_avoidance_replay = navigation_ros2.real_depth_avoidance_replay:main",
        "stereonet_live_depth_bridge = navigation_ros2.live_depth_bridge:main",
        "prototype_canary_runner = navigation_ros2.prototype_canary_runner:main",
    ]},
)
