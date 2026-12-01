from glob import glob

from setuptools import setup

package = "furi_flight"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml", "README.md"]),
        ("share/" + package + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": ["takeoff_landing = furi_flight.node:main"]},
)
