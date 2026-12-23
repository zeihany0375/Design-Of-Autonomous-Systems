from glob import glob

from setuptools import find_packages, setup

package_name = "amr_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["*.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/robot", glob("config/robot/*.yaml")),
        ("share/" + package_name + "/config/tasks", glob("config/tasks/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "drive_page = amr_bringup.drive_page:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Launch files and configuration for the robot and the simulation.",
    license="License pending",
)
