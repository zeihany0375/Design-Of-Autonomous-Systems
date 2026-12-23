from setuptools import find_packages, setup

package_name = "amr_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "lane_detection = amr_perception.lane_detection:main",
        "obstacle_detection = amr_perception.obstacle_detection:main",
        "lane_occupancy = amr_perception.lane_occupancy:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Lane, obstacle and per-lane occupancy detection from camera and LiDAR.",
    license="License pending",
)
