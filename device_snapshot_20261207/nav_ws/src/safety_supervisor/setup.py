from setuptools import setup

setup(
    name="safety_supervisor", version="0.1.0", packages=["safety_supervisor"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/safety_supervisor"]),
                ("share/safety_supervisor", ["package.xml"])],
    install_requires=["setuptools"], zip_safe=True,
    entry_points={"console_scripts": ["safety_supervisor_node = safety_supervisor.node:main"]},
)
