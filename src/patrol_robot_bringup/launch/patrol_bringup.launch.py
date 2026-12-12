import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("patrol_robot_bringup")
    urdf_path = os.path.join(bringup_share, "urdf", "patrol_robot.urdf")
    params_path = os.path.join(bringup_share, "config", "patrol_params.yaml")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    sim_arg = DeclareLaunchArgument(
        "sim",
        default_value="true",
        description="Run in software-in-the-loop simulation mode",
    )
    sim = LaunchConfiguration("sim")

    return LaunchDescription(
        [
            sim_arg,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom_broadcaster",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0",
                    "--roll", "0", "--pitch", "0", "--yaw", "0",
                    "--frame-id", "map", "--child-frame-id", "odom",
                ],
            ),
            Node(
                package="patrol_vision",
                executable="v4l2_camera_node",
                name="v4l2_camera_node",
                parameters=[params_path, {"simulation_mode": sim}],
                output="screen",
            ),
            Node(
                package="patrol_sensors",
                executable="domestic_sensor_sim_node",
                name="domestic_sensor_sim_node",
                condition=IfCondition(sim),
                output="screen",
            ),
            Node(
                package="patrol_sensors",
                executable="esp32_serial_bridge_node",
                name="esp32_serial_bridge_node",
                parameters=[params_path],
                condition=UnlessCondition(sim),
                output="screen",
            ),
            Node(
                package="patrol_sensors",
                executable="tof_ultrasonic_fusion_node",
                name="tof_ultrasonic_fusion_node",
                parameters=[params_path],
                output="screen",
            ),
            Node(
                package="patrol_navigation",
                executable="patrol_controller_node",
                name="patrol_controller_node",
                parameters=[params_path],
                output="screen",
            ),
            Node(
                package="patrol_ble_mqtt",
                executable="ble_gatt_mqtt_bridge",
                name="ble_gatt_mqtt_bridge",
                parameters=[params_path, {"simulation_mode": sim}],
                output="screen",
            ),
        ]
    )
