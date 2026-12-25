from setuptools import find_packages, setup

package_name = "lunqu_agent"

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
    description="Multi-hazard Agent Skill registry and dynamic prediction orchestrator",
    license="MIT",
    entry_points={
        "console_scripts": [
            "agent_ros_node = lunqu_agent.agent_ros_node:main",
        ],
    },
)
