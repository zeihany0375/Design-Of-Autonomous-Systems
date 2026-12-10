"""Install the amr_control package: nodes, tools (as ros2 run executables), config, launch and sim files."""

from glob import glob

from setuptools import find_packages, setup

PACKAGE = "amr_control"

setup(
    name=PACKAGE,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/sim/urdf", glob("sim/urdf/*")),
        (f"share/{PACKAGE}/sim", glob("sim/*.yaml")),
        (f"lib/{PACKAGE}", glob("tools/*.py") + glob("tools/hw/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="WP04 team",
    maintainer_email="wp04@example.com",
    description="WP04 path-tracking controller C1 for the MCT443s AMR.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_tracking_controller = amr_control.path_tracking_controller:main",
            "motor_emulator = amr_control.sim.motor_emulator:main",
            "fake_lane_sensor = amr_control.sim.fake_lane_sensor:main",
            "task2_ref_stub = amr_control.sim.task2_ref_stub:main",
        ],
    },
)
