from setuptools import find_packages, setup

package_name = "patrol_ble_mqtt"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Yama Narendra Reddy",
    maintainer_email="yamanarendrareddy@example.com",
    description="BLE GATT health telemetry (SpO2/BP) to MQTT and ROS 2 bridge",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ble_gatt_mqtt_bridge = patrol_ble_mqtt.ble_gatt_mqtt_bridge:main",
        ],
    },
)
