from setuptools import setup

package_name = "apn_ros2_adapter"
setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "apn-ros2-bridge = apn_ros2_adapter.bridge:main",
        "apn-navigation = apn_ros2_adapter.navigation:main",
    ]},
)
