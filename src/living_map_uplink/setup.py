from setuptools import find_packages, setup

package_name = "living_map_uplink"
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
    description="TCP store-and-forward uplink between gateway and command post",
    license="Apache-2.0",
    entry_points={"console_scripts": ["gateway_uplink = living_map_uplink.nodes:gateway_main", "command_post_uplink = living_map_uplink.nodes:command_post_main"]},
)
