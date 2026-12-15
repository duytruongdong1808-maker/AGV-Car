from glob import glob
from setuptools import find_packages, setup

setup(
    name="vehicle_lidar",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/vehicle_lidar"]),
        ("share/vehicle_lidar", ["package.xml", "README.md"]),
        ("share/vehicle_lidar/launch", glob("launch/*.launch.py")),
        ("share/vehicle_lidar/rviz", glob("rviz/*.rviz")),
        # Measured geometry for the footprint filter on the physical robot.
        ("share/vehicle_lidar/config/robot", ["../../../config/robot/robot_params_real.yaml"]),
    ],
    package_data={"vehicle_lidar": [
        "radar.html", "radarApi.js", "usb_callback.sh",
    ]},
    install_requires=["setuptools", "pyserial"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Truong Dong Duy",
    maintainer_email="duy.truongdong1808@hcmut.edu.vn",
    description="ORC LDS02RR USB bridge, radar and LaserScan publisher",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "usb_bridge = vehicle_lidar.usb_bridge:cli",
        "usb_relay = vehicle_lidar.usb_relay:cli",
        "scan_node = vehicle_lidar.scan_node:main",
        "odom_node = vehicle_lidar.odom_node:main",
        "footprint_filter = vehicle_lidar.footprint_filter:main",
        "radar = vehicle_lidar.radar:main",
    ]},
)
