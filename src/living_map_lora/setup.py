from setuptools import find_packages, setup

package_name = "living_map_lora"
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
    description="LoRa radio bridge for the beacon mesh (replaces the simulated radio on the real robots)",
    license="Apache-2.0",
    entry_points={"console_scripts": ["lora_bridge = living_map_lora.bridge:main"]},
)
