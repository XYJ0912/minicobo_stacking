from glob import glob
from setuptools import setup


package_name = "yolo_detector"


setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
        (
            "share/" + package_name + "/launch",
            glob("launch/*.launch.py"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="you",
    maintainer_email="you@example.com",
    description="Ultralytics YOLO detector for ROS 2 Humble",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "yolo_node = yolo_detector.yolo_node:main",
        ],
    },
)
