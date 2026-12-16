from glob import glob

from setuptools import find_packages, setup

PACKAGE = "drone_nav"

setup(
    name=PACKAGE,
    version="1.0.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml") + glob("config/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Yurii Khomyn",
    description="Autonomous UAV mission in a maze (course project, variant 51)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner_node = drone_nav.nodes.planner_node:main",
            "mission_node = drone_nav.nodes.mission_node:main",
            "obstacle_spawner = drone_nav.nodes.obstacle_spawner:main",
            "save_map = drone_nav.nodes.save_map:main",
            "scan_filter = drone_nav.nodes.scan_filter_node:main",
        ],
    },
)
