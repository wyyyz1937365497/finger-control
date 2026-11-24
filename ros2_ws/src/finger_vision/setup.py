from setuptools import setup

package_name = "finger_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="finger",
    maintainer_email="dev@example.com",
    description="Camera sources for the finger stack",
    license="MIT",
    entry_points={
        "console_scripts": [
            "camera_node = finger_vision.camera_node:main",
            "aruco_node = finger_vision.aruco_node:main",
        ],
    },
)
