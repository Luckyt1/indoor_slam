"""Nav2 navigation bringup with native MPPI output to Collision Monitor.

MPPI already filters its optimized control sequence.  ELF3 applies the single
shared command-rate limit after all manual/autonomous source arbitration, so a
second Nav2 velocity filter only adds lag. Collision Monitor converts the raw
/cmd_vel command into the gateway's safety-checked /cmd_vel_safe input.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav_share_dir = get_package_share_directory("nav")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = os.path.join(nav_share_dir, "config", "nav2_smac_mppi_params.yaml")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    controller_visualize = LaunchConfiguration("controller_visualize")

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
    ]
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "bt_navigator.ros__parameters.default_nav_to_pose_bt_xml":
                    os.path.join(
                        nav_share_dir, "config", "behavior_trees",
                        "navigate_to_pose_smac_mppi.xml"),
                "bt_navigator.ros__parameters.default_nav_through_poses_bt_xml":
                    os.path.join(
                        nav_share_dir, "config", "behavior_trees",
                        "navigate_through_poses_smac_mppi.xml"),
                "controller_server.ros__parameters.MPPIForward.visualize":
                    controller_visualize,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    def nav_node(package, executable, name=None, extra_remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_params],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + list(extra_remappings),
        )

    load_nodes = [
        # Collision Monitor consumes MPPI's native /cmd_vel output.
        nav_node(
            "nav2_controller",
            "controller_server",
            extra_remappings=[("cmd_vel", "cmd_vel")],
        ),
        nav_node("nav2_planner", "planner_server", "planner_server"),
        nav_node("nav2_behaviors", "behavior_server", "behavior_server"),
        nav_node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "node_names": lifecycle_nodes,
            }],
        ),
    ]

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_respawn", default_value="False"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("controller_visualize", default_value="false"),
        *load_nodes,
    ])
