import os
from glob import glob

from setuptools import setup


package_name = "mission_replay"


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ubuntu",
    maintainer_email="ubuntu@todo.todo",
    description="Terminal-side compressed camera recording and offline MP4 export",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_replay_recorder = mission_replay.recorder:main",
            "export_pickup_mp4 = mission_replay.export_mp4:main",
        ],
    },
)

