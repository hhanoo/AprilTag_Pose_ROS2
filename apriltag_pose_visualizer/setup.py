from setuptools import find_packages, setup

package_name = "apriltag_pose_visualizer"

setup(
    # [Metadata]
    name=package_name,
    version="3.3.0",
    # [Packages]
    packages=find_packages(exclude=["test"]),
    # [Data files]
    data_files=[
        # Register package with ROS2 index
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        # Install package.xml for dependency management
        ("share/" + package_name, ["package.xml"]),
    ],
    # [Dependencies]
    install_requires=["setuptools"],
    # [Package information]
    zip_safe=True,
    maintainer="hhanoo",
    maintainer_email="woo980711@gmail.com",
    description="AprilTag pose visualizer",
    license="MIT",
    # [Extras]
    extras_require={},
    # [Entry points]
    entry_points={
        "console_scripts": [
            "pose_visualizer_node = apriltag_pose_visualizer.pose_visualizer_node:main",
        ],
    },
)
