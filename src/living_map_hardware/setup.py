from setuptools import find_packages, setup

package_name = "living_map_hardware"
setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="LivingMap Team",
    maintainer_email="team@example.com",
    description="Robot hardware drivers: ESP32 serial hub, L298N base, LD06 LiDAR, event fusion, victim camera",
    license="Apache-2.0",
    entry_points={"console_scripts": ["serial_hub = living_map_hardware.serial_hub:main", "base_driver = living_map_hardware.base_driver:main", "event_fusion = living_map_hardware.event_fusion:main", "victim_camera = living_map_hardware.victim_camera:main", "motor_test = living_map_hardware.motor_test:main", "gps_anchor_tool = living_map_hardware.gps_anchor_tool:main"]},
)
