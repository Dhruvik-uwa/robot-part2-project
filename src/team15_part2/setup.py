from glob import glob
from setuptools import find_packages, setup

package_name = "team15_part2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team 15",
    maintainer_email="team15@example.com",
    description="AUTO4508 Part 2 Pioneer mission controller.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "mission_controller = team15_part2.mission_controller:main",
            "nmea_gps_node = team15_part2.nmea_gps_node:main",
        ],
    },
)
