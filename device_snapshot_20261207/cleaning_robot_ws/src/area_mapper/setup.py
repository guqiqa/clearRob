from setuptools import setup

package_name = "area_mapper"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AIview Dev",
    maintainer_email="aiview@example.com",
    description="RTK area collection and export helpers.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "area_mapper_node = area_mapper.area_mapper_node:main",
            "area_mapper_cli = area_mapper.collect_cli:main",
            "area_editor = area_mapper.area_editor:main",
            "sim_fix_pub = area_mapper.sim_fix_pub:main",
        ],
    },
)
