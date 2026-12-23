from setuptools import find_packages, setup

package_name = "amr_control"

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
        "motion_controller = amr_control.motion_controller:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Path tracking: pure pursuit, LQR and motor feedforward.",
    license="License pending",
)
