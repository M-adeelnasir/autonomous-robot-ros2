"""Install the Python adapter and Webots integration resources."""

from glob import glob

from setuptools import find_packages, setup

PACKAGE = "autonav_simulation"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml"]),
        ("share/" + PACKAGE + "/worlds", glob("worlds/*.wbt")),
        ("share/" + PACKAGE + "/config", glob("config/*.urdf")),
        ("share/" + PACKAGE + "/protos/pioneer3", glob("protos/pioneer3/*.*")),
        (
            "share/" + PACKAGE + "/protos/pioneer3/textures",
            glob("protos/pioneer3/textures/*.jpg"),
        ),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="Adeel Nasir",
    maintainer_email="adeelnasirkbw@gmail.com",
    description="AutoNav Webots integration fixtures and controller probe.",
    license="Unspecified",
    entry_points={
        "console_scripts": [
            "check_bridge = autonav_simulation.check_bridge:main",
            "managed_controller = autonav_simulation.managed_controller:main",
        ],
    },
)
