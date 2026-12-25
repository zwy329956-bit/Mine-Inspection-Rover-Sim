from setuptools import find_packages, setup

package_name = "lunqu_hazards"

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
    description="Virtual multi-source mine hazard telemetry, slip monitor, and real-rover HTTP bridge",
    license="MIT",
    entry_points={
        "console_scripts": [
            "hazard_sensor_node = lunqu_hazards.hazard_sensor_node:main",
            "rover_http_bridge = lunqu_hazards.rover_http_bridge:main",
        ],
    },
)
