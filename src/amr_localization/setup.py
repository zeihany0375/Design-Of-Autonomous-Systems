from setuptools import find_packages, setup

package_name = "amr_localization"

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
        "state_estimation = amr_localization.state_estimation:main",
        "track_localization = amr_localization.track_localization:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Wheel and gyro odometry, and camera-corrected position on the track.",
    license="License pending",
)
