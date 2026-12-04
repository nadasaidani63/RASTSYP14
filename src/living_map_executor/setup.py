from setuptools import find_packages, setup

package_name = "living_map_executor"
setup(
    name=package_name,
    version="0.1.1",
    packages=find_packages(),
    data_files=[("share/ament_index/resource_index/packages", ["resource/"+package_name]), ("share/"+package_name, ["package.xml"])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer="LivingMap Team",
    maintainer_email="team@example.com",
    description="Executor (rescue robot): mission planning from beacon memories, resolve/suspect write-backs",
    license="Apache-2.0",
    entry_points={"console_scripts": {"executor = living_map_executor.node:main"}},
)
