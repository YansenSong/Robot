from setuptools import setup

name = "robot_log_manager"
setup(
    name=name, version="0.1.0", packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/config", ["config/log_config.yaml"]),
        ("share/" + name + "/launch", ["launch/log_manager.launch.py"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": ["robot_log_manager = robot_log_manager.node:main"]},
)
