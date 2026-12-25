import os
from glob import glob
from setuptools import find_packages, setup

package_name = "lunqu_mine_world"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "scenarios"), glob("scenarios/*.yaml")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Lunqu Team",
    maintainer_email="zwy329956@gmail.com",
    description="Procedural complex coal-mine tunnel & multi-hazard SDF world generator",
    license="MIT",
    entry_points={
        "console_scripts": [
            "generate_mine_world = lunqu_mine_world.generate_mine_world:main",
        ],
    },
)
