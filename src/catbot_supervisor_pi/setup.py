from pathlib import Path

from setuptools import find_packages, setup

setup(
    name="catbot_supervisor_pi",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/catbot_supervisor_pi"],
        ),
        ("share/catbot_supervisor_pi", ["package.xml"]),
        (
            "share/catbot_supervisor_pi/launch",
            sorted(str(p) for p in Path("launch").glob("*.launch.py")),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="catbot",
    maintainer_email="hiroto125takeuchi@gmail.com",
    license="MIT",
    description="RPi supervisor node: sole policy-to-Foundation gateway and robot "
    "sequencer",
    entry_points={
        "console_scripts": [
            "rpi = catbot_supervisor_pi.node:main",
        ]
    },
)
