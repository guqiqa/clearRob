from setuptools import setup

package_name = "demo_mission_manager"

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
    maintainer="ai",
    maintainer_email="root@localhost",
    description="Fixed demo missions for low-speed ground validation",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "demo_mission_manager = demo_mission_manager.node:main",
        ],
    },
)