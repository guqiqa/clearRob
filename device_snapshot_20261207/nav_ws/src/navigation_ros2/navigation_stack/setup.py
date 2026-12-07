from setuptools import find_packages, setup

package_name = "navigation_stack"

setup(
    name=package_name,
    version="0.6.0",
    packages=find_packages(),
    py_modules=["run_simulation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/config",
            ["config/operation_profiles.yaml"],
        ),
        (
            "share/" + package_name + "/interfaces",
            ["interfaces/ExecuteMotionTemplate.action"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AIview Dev",
    maintainer_email="aiview@example.com",
    description="Independent navigation geometry and motion template module.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "navigation_simulation_report = run_simulation:main",
        ],
    },
)
