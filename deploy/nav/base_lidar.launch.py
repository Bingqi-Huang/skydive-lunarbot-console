"""Headless ROS 2 launch for Ranger Mini 3.0 chassis + RS-Helios 16P LiDAR + 360-deg scan + rf2o odom."""

import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    port_name = LaunchConfiguration("port_name", default=os.environ.get("BASE_CAN_IFACE", "can0"))
    robot_model = LaunchConfiguration("robot_model", default="ranger_mini_v3")
    scan_min_height = LaunchConfiguration("scan_min_height", default="-0.05")
    scan_max_height = LaunchConfiguration("scan_max_height", default="1.5")

    return LaunchDescription(
        [
            DeclareLaunchArgument("port_name", default_value=os.environ.get("BASE_CAN_IFACE", "can0")),
            DeclareLaunchArgument("robot_model", default_value="ranger_mini_v3"),
            DeclareLaunchArgument("scan_min_height", default_value="-0.05"),
            DeclareLaunchArgument("scan_max_height", default_value="1.5"),
            Node(
                package="ranger_base",
                executable="ranger_base_node",
                name="ranger_base_node",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "port_name": port_name,
                        "robot_model": robot_model,
                        "odom_frame": "odom",
                        "base_frame": "base_link",
                        "odom_topic_name": "odom",
                        "simulated_robot": False,
                        "publish_odom_tf": False,
                        "update_rate": 50,
                    }
                ],
            ),
            Node(
                package="rslidar_sdk",
                executable="rslidar_sdk_node",
                name="rslidar_sdk_node",
                output="screen",
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_link_to_rslidar_tf",
                arguments=["0.31", "0", "0.05", "0", "0", "0", "1", "base_link", "rslidar"],
            ),
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                name="pointcloud_to_laserscan",
                remappings=[("cloud_in", "/rslidar_points"), ("scan", "/scan")],
                parameters=[
                    {
                        "target_frame": "rslidar",
                        "transform_tolerance": 0.05,
                        "min_height": scan_min_height,
                        "max_height": scan_max_height,
                        # Front 230-deg clear arc (excludes the rear +/-65-deg cone occluded by
                        # the robot's own lift columns/body at r=0.23m behind the front-mounted LiDAR)
                        "angle_min": -2.00,
                        "angle_max": 2.00,
                        "angle_increment": 0.0087,
                        "scan_time": 0.1,
                        "range_min": 0.25,
                        "range_max": 20.0,
                        "use_inf": True,
                        "inf_epsilon": 1.0,
                    }
                ],
            ),
            Node(
                package="rf2o_laser_odometry",
                executable="rf2o_laser_odometry_node",
                name="rf2o_laser_odometry",
                output="screen",
                parameters=[
                    {
                        "laser_scan_topic": "/scan",
                        "odom_topic": "/odom",
                        "publish_tf": True,
                        "base_frame_id": "base_link",
                        "odom_frame_id": "odom",
                        "init_pose_from_topic": "",
                        "freq": 10.0,
                    }
                ],
            ),
        ]
    )
