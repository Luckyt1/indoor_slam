import json
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

################### user configure parameters for ros2 start ###################
xfer_format   = 1    # 0-Pointcloud2(PointXYZRTL), 1-customized pointcloud format
data_src      = 0    # 0-lidar, others-Invalid data src
publish_freq  = LaunchConfiguration("publish_freq")
output_type   = 0
frame_id      = 'livox_frame'
lvx_file_path = '/home/livox/livox_test.lvx'
cmdline_bd_code = 'livox0000000001'

cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
cur_config_path = cur_path + '../config'
default_user_config_path = os.path.join(cur_config_path, 'MID360s_config.json')
persistent_config_path = '/etc/bxi/livox/MID360s_config.json'
if os.path.isfile(persistent_config_path):
    default_user_config_path = persistent_config_path
default_user_config_path = (
    os.environ.get('BXI_LIVOX_CONFIG_PATH', '').strip() or default_user_config_path
)
################### user configure parameters for ros2 end #####################

livox_ros2_params = [
    {"xfer_format": xfer_format},
    {"data_src": data_src},
    {"publish_freq": publish_freq},
    {"output_data_type": output_type},
    {"frame_id": frame_id},
    {"lvx_file_path": lvx_file_path},
    {"user_config_path": LaunchConfiguration("user_config_path")},
    {"cmdline_input_bd_code": cmdline_bd_code}
]


def launch_nodes(context):
    calibration = LaunchConfiguration("dual_scan_config").perform(context)
    dual = os.path.isfile(calibration)
    remappings = []
    if dual:
        with open(calibration, encoding="utf-8") as stream:
            params = yaml.safe_load(stream)["dual_livox_scan"]["ros__parameters"]
        right_ip, left_ip = params["right_ip"], params["left_ip"]
        with open(LaunchConfiguration("user_config_path").perform(context), encoding="utf-8") as stream:
            configured_ips = [device["ip"] for device in json.load(stream)["lidar_configs"]]
        if sorted(configured_ips) != sorted((right_ip, left_ip)) or right_ip == left_ip:
            raise ValueError("Livox JSON must contain the calibrated right and left IPs")
        right = right_ip.replace(".", "_")
        left = left_ip.replace(".", "_")
        remappings = [
            (f"/livox/lidar_{right}", "/livox/lidar"),
            (f"/livox/imu_{right}", "/livox/imu"),
            (f"/livox/lidar_{left}", "/livox/lidar_left"),
            ("/livox/health", "/livox/driver_health"),
        ]
    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[*livox_ros2_params, {"multi_topic": int(dual)}],
        remappings=remappings,
        )

    if not dual:
        return [livox_driver]
    return [
        livox_driver,
        Node(
            package="livox_ros_driver2",
            executable="dual_livox_scan",
            name="dual_livox_scan",
            output="screen",
            parameters=[calibration],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "publish_freq",
            default_value="20.0",
            description="Point cloud publication frequency in Hz",
        ),
        DeclareLaunchArgument(
            "user_config_path",
            default_value=default_user_config_path,
            description="Livox JSON config path; override per robot deployment",
        ),
        DeclareLaunchArgument(
            "dual_scan_config",
            default_value=os.environ.get("BXI_DUAL_SCAN_CONFIG", "/etc/bxi/livox/dual_scan.yaml"),
            description="Enable per-LiDAR scans with the supplied mounting calibration",
        ),
        OpaqueFunction(function=launch_nodes),
    ])
