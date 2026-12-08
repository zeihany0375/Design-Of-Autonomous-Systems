from glob import glob

from setuptools import find_packages, setup

package_name = "mct443s_navigation"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "b1_sensor_mock = mct443s_navigation.fixtures.mock:main",
        "lane_detection = mct443s_navigation.lane_detection:main",
        "obstacle_detection = mct443s_navigation.obstacle_detection:main",
        "state_estimation = mct443s_navigation.state_estimation:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Perception, state estimation, task behavior, and motion control.",
    license="License pending",
)
