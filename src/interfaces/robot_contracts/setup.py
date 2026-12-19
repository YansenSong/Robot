from setuptools import setup


setup(
    name="robot_contracts",
    version="0.1.0",
    packages=["robot_contracts"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robot_contracts"]),
        ("share/robot_contracts", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="young",
    maintainer_email="young@example.com",
    description="Shared validation for robot control and provider messages",
    license="Apache-2.0",
)
