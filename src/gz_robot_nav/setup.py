from glob import glob

from setuptools import find_packages, setup

package_name = "gz_robot_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jason Chan",
    maintainer_email="230448817+jcczs5@users.noreply.github.com",
    description="Diff-drive robot in Gazebo with lidar waypoint navigation",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "nav_node = gz_robot_nav.nav_node:main",
        ],
    },
)
