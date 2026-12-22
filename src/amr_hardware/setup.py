from glob import glob

from setuptools import find_packages, setup

package_name = "amr_hardware"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.xml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "camera_probe = amr_hardware.capture:probe",
        "vision_camera = amr_hardware.camera:main",
        "calibrate_vision = amr_hardware.calibration:main",
        "check_inputs = amr_hardware.check_inputs:main",
        "check_wheels = amr_hardware.check_wheels:main",
        "measure_tilt = amr_hardware.camera_tilt:main",
        "check_vision = amr_hardware.check_vision:main",
        "esp32_bridge = amr_hardware.esp32_bridge:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="ROS interfaces for the physical vehicle and its sensors.",
    license="License pending",
)
