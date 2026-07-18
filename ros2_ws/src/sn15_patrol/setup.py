from setuptools import find_packages, setup

package_name = "sn15_patrol"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/behavior_trees",
            ["behavior_trees/sn15_patrol_replanning.xml"],
        ),
        (
            f"share/{package_name}/patrol_points",
            [
                "patrol_points/default_patrol.txt",
                "patrol_points/service_points.txt",
                "patrol_points/README.md",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SN15",
    maintainer_email="sn15@example.invalid",
    description="Waypoint patrol mission support for the SN15 service robot.",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "sn15_patrol_mission = sn15_patrol.patrol_mission:main",
        ],
    },
)
