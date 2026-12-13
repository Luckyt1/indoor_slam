import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static"), ("path", "/debug/path")]
    indoor_root = os.environ.get(
        "BXI_INDOOR_SLAM_ROOT", "/opt/bxi/bxi_rc_slam"
    )
    point_lio_data_dir = os.environ.get(
        "BXI_POINT_LIO_SOURCE_DIR",
        os.path.join(indoor_root, "data"),
    )

    namespace = LaunchConfiguration("namespace")
    use_rviz = LaunchConfiguration("rviz")
    point_lio_cfg_dir = LaunchConfiguration("point_lio_cfg_dir")
    mapping_control = LaunchConfiguration("mapping_control")
    mapping_cloud_topic = LaunchConfiguration("mapping_cloud_topic")
    dual_livox_odometry = LaunchConfiguration("dual_livox_odometry")
    mapping_odometry_topic = LaunchConfiguration("mapping_odometry_topic")
    mapping_robot_frame = LaunchConfiguration("mapping_robot_frame")
    mapping_scan = LaunchConfiguration("mapping_scan")
    mapping_scan_topic = LaunchConfiguration("mapping_scan_topic")
    mapping_scan_target_frame = LaunchConfiguration("mapping_scan_target_frame")
    mapping_output_dir = LaunchConfiguration("mapping_output_dir")
    mapping_resolution = LaunchConfiguration("mapping_resolution")
    mapping_size_x = LaunchConfiguration("mapping_size_x")
    mapping_size_y = LaunchConfiguration("mapping_size_y")
    mapping_origin_x = LaunchConfiguration("mapping_origin_x")
    mapping_origin_y = LaunchConfiguration("mapping_origin_y")
    mapping_grid_expansion_padding = LaunchConfiguration(
        "mapping_grid_expansion_padding"
    )
    mapping_max_grid_expansion_per_frame = LaunchConfiguration(
        "mapping_max_grid_expansion_per_frame"
    )
    mapping_max_live_grid_cells = LaunchConfiguration(
        "mapping_max_live_grid_cells"
    )
    mapping_status_period = LaunchConfiguration("mapping_status_period")
    mapping_map_period = LaunchConfiguration("mapping_map_period")
    mapping_pcd_input_path = LaunchConfiguration("mapping_pcd_input_path")
    map_store_root = LaunchConfiguration("map_store_root")

    point_lio_dir = get_package_share_directory("point_lio")

    declare_namespace = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Namespace for Point-LIO and mapping control nodes",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="True", description="Flag to launch RViz."
    )
    declare_point_lio_cfg_dir = DeclareLaunchArgument(
        "point_lio_cfg_dir",
        default_value=PathJoinSubstitution([point_lio_dir, "config", "mid360.yaml"]),
        description="Path to the Point-LIO config file",
    )
    declare_mapping_control = DeclareLaunchArgument(
        "mapping_control",
        default_value="True",
        description="Whether to start the mapping control node",
    )
    declare_mapping_cloud_topic = DeclareLaunchArgument(
        "mapping_cloud_topic",
        default_value="/cloud_registered",
        description="Point-LIO observations used by FreeDOM and the live scan",
    )
    declare_dual_livox_odometry = DeclareLaunchArgument(
        "dual_livox_odometry",
        default_value="false",
        description="Use both calibrated Livox sensors to estimate odometry",
    )
    declare_mapping_odometry_topic = DeclareLaunchArgument(
        "mapping_odometry_topic",
        default_value="/aft_mapped_to_init",
        description="Point-LIO odometry used for the live App robot pose",
    )
    declare_mapping_robot_frame = DeclareLaunchArgument(
        "mapping_robot_frame",
        default_value="base_link",
        description="REP-103 robot frame shared by mapping and navigation",
    )
    declare_mapping_scan = DeclareLaunchArgument(
        "mapping_scan",
        default_value="True",
        description="Publish a lightweight 2D laser scan for the live App view",
    )
    declare_mapping_scan_topic = DeclareLaunchArgument(
        "mapping_scan_topic",
        default_value="/scan",
        description="LaserScan topic published during mapping",
    )
    declare_mapping_scan_target_frame = DeclareLaunchArgument(
        "mapping_scan_target_frame",
        default_value="base_link",
        description="Frame used by the mapping-time 2D laser scan",
    )
    declare_mapping_output_dir = DeclareLaunchArgument(
        "mapping_output_dir",
        default_value=os.path.join(indoor_root, "data", "maps"),
        description="Directory where saved .pgm and .yaml maps are written",
    )
    declare_mapping_resolution = DeclareLaunchArgument(
        "mapping_resolution",
        default_value="0.05",
        description="Saved occupancy map resolution in meters per cell",
    )
    declare_mapping_size_x = DeclareLaunchArgument(
        "mapping_size_x",
        default_value="100.0",
        description="Saved occupancy map width in meters",
    )
    declare_mapping_size_y = DeclareLaunchArgument(
        "mapping_size_y",
        default_value="100.0",
        description="Saved occupancy map height in meters",
    )
    declare_mapping_origin_x = DeclareLaunchArgument(
        "mapping_origin_x",
        default_value="-50.0",
        description="Saved occupancy map origin x in meters",
    )
    declare_mapping_origin_y = DeclareLaunchArgument(
        "mapping_origin_y",
        default_value="-50.0",
        description="Saved occupancy map origin y in meters",
    )
    declare_mapping_grid_expansion_padding = DeclareLaunchArgument(
        "mapping_grid_expansion_padding",
        default_value="5.0",
        description="Extra meters reserved whenever an extended map grows",
    )
    declare_mapping_max_grid_expansion_per_frame = DeclareLaunchArgument(
        "mapping_max_grid_expansion_per_frame",
        default_value="40.0",
        description="Maximum distance beyond the current grid used for one-frame growth",
    )
    declare_mapping_max_live_grid_cells = DeclareLaunchArgument(
        "mapping_max_live_grid_cells",
        default_value="4000000",
        description="Hard capacity limit for the live mapping grid",
    )
    declare_mapping_status_period = DeclareLaunchArgument(
        "mapping_status_period",
        default_value="1.0",
        description="Seconds between /mapping/status publications",
    )
    declare_mapping_map_period = DeclareLaunchArgument(
        "mapping_map_period",
        default_value="0.5",
        description="Seconds between live /map preview publications",
    )
    declare_mapping_pcd_input_path = DeclareLaunchArgument(
        "mapping_pcd_input_path",
        default_value=os.path.join(point_lio_data_dir, "PCD", "scans.pcd"),
        description="Filtered FreeDOM PCD snapshot written when /mapping/save is called",
    )
    declare_map_store_root = DeclareLaunchArgument(
        "map_store_root",
        default_value="/var/lib/bxi/maps",
        description="Robot-side versioned map bundle root",
    )
    fusion_params = {"fusion.enabled": ParameterValue(dual_livox_odometry, value_type=bool)}
    freedom_params = {"input_topic": mapping_cloud_topic, "output_path": mapping_pcd_input_path}
    dual_scan_config = os.environ.get("BXI_DUAL_SCAN_CONFIG", "/etc/bxi/livox/dual_scan.yaml")
    if os.path.isfile(dual_scan_config):
        with open(dual_scan_config, encoding="utf-8") as stream:
            calibration = yaml.safe_load(stream)["dual_livox_scan"]["ros__parameters"]
        left, right = calibration["left"], calibration["right"]
        if calibration["base_frame"] == "base_link":
            fusion_params.update({
                "fusion.left_topic": "/livox/lidar_left",
                "fusion.left_xyz": [float(value) for value in left["xyz"]],
                "fusion.left_rpy": [float(value) for value in left["rpy"]],
                "fusion.right_xyz": [float(value) for value in right["xyz"]],
                "fusion.right_rpy": [float(value) for value in right["rpy"]],
            })
        freedom_params.update({
            "input_topic": "/cloud_registered_body",
            "left_input_topic": "/livox/lidar_left",
            "left_xyz": [float(value) for value in left["xyz"]],
            "left_rpy": [float(value) for value in left["rpy"]],
        })

    start_point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        namespace=namespace,
        parameters=[point_lio_cfg_dir, fusion_params],
        remappings=remappings,
        output="screen",
    )

    # Point-LIO publishes odom -> body_raw for the upside-down LiDAR/IMU.
    # Publish the mounting correction with Point-LIO itself so mapping,
    # extension and navigation all consume one canonical base_link frame.
    body_raw_to_base_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="body_raw_to_base_link",
        output="screen",
        arguments=[
            "--x",
            "0",
            "--y",
            "0",
            "--z",
            "0",
            "--roll",
            "3.14159265",
            "--pitch",
            "0",
            "--yaw",
            "0",
            "--frame-id",
            "body_raw",
            "--child-frame-id",
            "base_link",
        ],
    )

    start_freedom_node = Node(
        condition=IfCondition(mapping_control),
        package="point_lio",
        executable="freedom_mapping_node",
        namespace=namespace,
        name="freedom_mapping",
        parameters=[
            PathJoinSubstitution([point_lio_dir, "config", "freedom_mapping.yaml"]),
            freedom_params,
        ],
        remappings=remappings,
        output="screen",
    )

    start_mapping_control_node = Node(
        condition=IfCondition(mapping_control),
        package="point_lio",
        executable="mapping_control_node.py",
        namespace=namespace,
        name="mapping_control_node",
        output="screen",
        arguments=[
            "--freedom-node",
            "freedom_mapping",
            "--scan-context-node",
            "scan_context_mapping",
            "--odometry-topic",
            mapping_odometry_topic,
            "--robot-frame",
            mapping_robot_frame,
            "--output-dir",
            mapping_output_dir,
            "--resolution",
            mapping_resolution,
            "--size-x",
            mapping_size_x,
            "--size-y",
            mapping_size_y,
            "--origin-x",
            mapping_origin_x,
            "--origin-y",
            mapping_origin_y,
            "--grid-expansion-padding",
            mapping_grid_expansion_padding,
            "--max-grid-expansion-per-frame",
            mapping_max_grid_expansion_per_frame,
            "--max-live-grid-cells",
            mapping_max_live_grid_cells,
            "--status-period",
            mapping_status_period,
            "--map-period",
            mapping_map_period,
            "--pcd-input-path",
            mapping_pcd_input_path,
            "--map-store-root",
            map_store_root,
        ],
    )

    start_scan_context_node = Node(
        condition=IfCondition(mapping_control),
        package="small_gicp_relocalization",
        executable="scan_context_mapping_node",
        namespace=namespace,
        name="scan_context_mapping",
        parameters=[{"output_path": mapping_pcd_input_path, "odom_frame": "odom"}],
        remappings=remappings,
        output="screen",
    )

    # The live occupancy grid is deliberately capped at 2 Hz because it is a
    # full-grid frame.  Fluid motion in the App comes from this much lighter
    # scan stream, so mapping must not depend on a stale navigation process to
    # provide /scan.
    start_mapping_scan_node = Node(
        condition=IfCondition(mapping_scan),
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="mapping_pointcloud_to_laserscan",
        output="screen",
        remappings=[
            ("cloud_in", mapping_cloud_topic),
            ("scan", mapping_scan_topic),
        ],
        parameters=[{
            "target_frame": mapping_scan_target_frame,
            "transform_tolerance": 0.05,
            "min_height": -1.0,
            "max_height": 0.40,
            "angle_min": -3.141592653589793,
            "angle_max": 3.141592653589793,
            "angle_increment": 0.008726646259971648,
            "scan_time": 0.1,
            "range_min": 0.2,
            "range_max": 10.0,
            "use_inf": True,
            "inf_epsilon": 1.0,
        }],
    )

    start_rviz_node = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        name="rviz",
        remappings=remappings,
        arguments=[
            "-d",
            PathJoinSubstitution([point_lio_dir, "rviz_cfg", "loam_livox"]),
            ".rviz",
        ],
    )

    return LaunchDescription(
        [
            declare_namespace,
            declare_rviz,
            declare_point_lio_cfg_dir,
            declare_mapping_control,
            declare_mapping_cloud_topic,
            declare_dual_livox_odometry,
            declare_mapping_odometry_topic,
            declare_mapping_robot_frame,
            declare_mapping_scan,
            declare_mapping_scan_topic,
            declare_mapping_scan_target_frame,
            declare_mapping_output_dir,
            declare_mapping_resolution,
            declare_mapping_size_x,
            declare_mapping_size_y,
            declare_mapping_origin_x,
            declare_mapping_origin_y,
            declare_mapping_grid_expansion_padding,
            declare_mapping_max_grid_expansion_per_frame,
            declare_mapping_max_live_grid_cells,
            declare_mapping_status_period,
            declare_mapping_map_period,
            declare_mapping_pcd_input_path,
            declare_map_store_root,
            start_point_lio_node,
            body_raw_to_base_link,
            start_mapping_scan_node,
            start_freedom_node,
            start_mapping_control_node,
            start_scan_context_node,
            start_rviz_node,
        ]
    )
