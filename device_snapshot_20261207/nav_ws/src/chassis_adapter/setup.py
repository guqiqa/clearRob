from setuptools import setup

setup(
    name="chassis_adapter", version="0.1.0", packages=["chassis_adapter"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/chassis_adapter"]),
                ("share/chassis_adapter", ["package.xml"])],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": ["chassis_adapter_node = chassis_adapter.node:main",
                                      "navigation_scenario = chassis_adapter.scenario_node:main"]},
)
