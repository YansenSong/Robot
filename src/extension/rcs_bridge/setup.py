from setuptools import setup


setup(
    name="rcs_bridge",
    version="0.1.0",
    packages=["rcs_bridge"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/rcs_bridge"]),
        ("share/rcs_bridge", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="young",
    maintainer_email="young@example.com",
    description="ROS 2 to RCS MQTT bridge",
    license="Apache-2.0",
    entry_points={"console_scripts": ["rcs_bridge = rcs_bridge.node:main"]},
)
