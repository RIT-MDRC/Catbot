from glob import glob

from setuptools import find_packages, setup

setup(
    name="catbot_supervisor",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/catbot_supervisor"]),
        ("share/catbot_supervisor", ["package.xml"]),
        ("share/catbot_supervisor/launch", glob("launch/*.launch.py")),
        # The .foxe extension package is deliberately not installed: its
        # filename carries the panel version, so every version bump would
        # change this package's file set and break incremental builds
        # against a stale build/ staging area. It is installed into
        # Foxglove by hand from the source tree's foxglove/ directory;
        # only the dashboards (stable filenames) ship in the install.
        (
            "share/catbot_supervisor/foxglove",
            glob("foxglove/*.json"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="catbot",
    maintainer_email="hiroto125takeuchi@gmail.com",
    license="MIT",
    description="RPi safety decisions and Orin managed services",
    entry_points={
        "console_scripts": [
            "rpi = catbot_supervisor.node:main",
            "orin = catbot_supervisor.orin:main",
        ]
    },
)
