from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    livox_share = get_package_share_directory("livox_ros_driver2")
    persistent_config = "/etc/bxi/livox/MID360s_config.json"
    default_config = os.environ.get("BXI_LIVOX_CONFIG_PATH", "").strip()
    if not default_config:
        default_config = (
            persistent_config if os.path.isfile(persistent_config)
            else os.path.join(livox_share, "config", "MID360s_config.json")
        )
    config_path = LaunchConfiguration("livox_config_path")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "livox_config_path",
                default_value=default_config,
            ),
            Node(
                package="bxi_slam_manager",
                executable="bxi_slam_manager",
                name="bxi_slam_manager",
                output="screen",
                parameters=[{"livox_config_path": config_path}],
                respawn=True,
                respawn_delay=3.0,
            ),
        ]
    )
