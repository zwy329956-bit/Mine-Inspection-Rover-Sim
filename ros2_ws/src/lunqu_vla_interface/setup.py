from setuptools import find_packages, setup

package_name = "lunqu_vla_interface"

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
    description="Agent + VLA observation/action protocol and demonstration episode recorder",
    license="MIT",
    entry_points={
        "console_scripts": [
            "episode_recorder = lunqu_vla_interface.episode_recorder:main",
        ],
    },
)
