import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rama_navigation")

    m5_port_arg = DeclareLaunchArgument("m5_port", default_value="/dev/m5stack")
    unilidar_port_arg = DeclareLaunchArgument("unilidar_port", default_value="/dev/unilidar")
    invert_yaw_arg = DeclareLaunchArgument("invert_yaw", default_value="false")
    ground_z_min_arg = DeclareLaunchArgument("ground_z_min", default_value="0.10")
    ceiling_z_max_arg = DeclareLaunchArgument("ceiling_z_max", default_value="1.65")

    xacro_file = os.path.join(pkg_share, "urdf", "robot.urdf.xacro")
    robot_description_config = xacro.process_file(
        xacro_file, mappings={"use_ros2_control": "false"}
    ).toxml()

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_config, "use_sim_time": False}]
    )

    odom_bridge_node = Node(
        package="rama_navigation",
        executable="mapping_odom_bridge.py",
        name="mapping_odom_bridge",
        output="screen",
        parameters=[{
            "serial_port": LaunchConfiguration("m5_port"),
            "baud_rate": 115200,
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "invert_yaw": LaunchConfiguration("invert_yaw"),
            "yaw_scale": 1.0,
            "use_sim_time": False
        }]
    )

    unilidar_node = Node(
        package="unitree_lidar_ros2",
        executable="unitree_lidar_ros2_node",
        name="unitree_lidar_ros2_node",
        output="screen",
        parameters=[{
            "port": LaunchConfiguration("unilidar_port"),
            "rotate_yaw_bias": 0.0,
            "range_scale": 0.001,
            "range_bias": 0.0,
            "range_max": 20.0,
            "range_min": 0.15,
            "cloud_frame": "unilidar_lidar",
            "cloud_topic": "unilidar/cloud",
            "cloud_scan_num": 18,
            "imu_frame": "unilidar_imu",
            "imu_topic": "unilidar/imu",
        }]
    )

    scan_filter_node = Node(
        package="rama_navigation",
        executable="scan_body_filter.py",
        name="scan_body_filter",
        output="screen",
        parameters=[{
            "body_min_x": -0.38,
            "body_max_x": 0.30,
            "body_half_y": 0.28,
            "body_max_z": 1.66,
            "ground_z_min": LaunchConfiguration("ground_z_min"),
            "ceiling_z_max": LaunchConfiguration("ceiling_z_max"),
            "min_range": 0.28,
            "max_range": 12.0,
            "use_sim_time": False
        }]
    )

    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        output="screen",
        parameters=[{
            "port": 8765,
            "address": "0.0.0.0",
            "send_buffer_limit": 10000000,
            "best_effort_qos_topic_whitelist": ["(/scan.*)|(/camera/.*)|(/unilidar/.*)"],
            "use_sim_time": False
        }]
    )

    return LaunchDescription([
        m5_port_arg,
        unilidar_port_arg,
        invert_yaw_arg,
        ground_z_min_arg,
        ceiling_z_max_arg,
        robot_state_publisher_node,
        odom_bridge_node,
        unilidar_node,
        scan_filter_node,
        foxglove_bridge_node
    ])
