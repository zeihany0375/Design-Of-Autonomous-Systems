from setuptools import find_packages, setup

package_name = "amr_planning"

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
        "task_manager = amr_planning.task_manager:main",
    ]},
    zip_safe=True,
    maintainer="MCT443s project team",
    maintainer_email="team@example.com",
    description="Task behavior: when to start, change lane, stop and finish.",
    license="License pending",
)
