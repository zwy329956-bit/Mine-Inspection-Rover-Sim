from setuptools import find_packages, setup

package_name = "lunqu_patrol"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lunqu Team",
    maintainer_email="zwy329956@gmail.com",
    description="Autonomous coal-mine patrol mission & independent local safety supervisor",
    license="MIT",
    entry_points={
        "console_scripts": [
            "safety_supervisor_node = lunqu_patrol.safety_supervisor_node:main",
            "patrol_mission_node = lunqu_patrol.patrol_mission_node:main",
        ],
    },
)
