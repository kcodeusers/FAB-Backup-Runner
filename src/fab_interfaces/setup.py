from setuptools import setup

setup(
    name="fab_interfaces",
    version="0.1.0",
    packages=["fab_interfaces"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/fab_interfaces"]),
        ("share/fab_interfaces", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    maintainer="FabFlow",
    maintainer_email="maintainer@example.com",
    description="FabFlow Python jobs over standard ROS 2 messages and services",
    license="UNLICENSED",
)
