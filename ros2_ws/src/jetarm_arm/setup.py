from setuptools import setup

setup(
    name="jetarm_arm",
    version="0.1.0",
    packages=["jetarm_arm"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/jetarm_arm"]),
        ("share/jetarm_arm", ["package.xml"]),
        ("share/jetarm_arm/config", ["config/robot.json"]),
    ],
    entry_points={"console_scripts": [
        "joint_state_node = jetarm_arm.joint_state_node:main",
    ]},
)
