"""Full Odin-Nav-Stack2 (ONS2) planning bringup for elf3-59.

Replaces Nav2 planner_server (SmacPlanner), controller_server (MPPI),
behavior_server, and bt_navigator with the complete ONS2 stack:
  - sliding_map_node   (/scan_merged + /nav/odom -> /sliding_map, /scan_360)
  - map_planner_node   (/map + /sliding_map -> /map_planner/plan, /validate_path)
  - atomic_move_node   (/atomic_move/{move,turn,align} -> /cmd_vel)
  - neupan_action_node (/scan_360 + /nav/odom + /neupan/nav_path -> /cmd_vel)
  - mission_manager    (path safety + hot-path replan + recovery_contract + alignment)

Output /cmd_vel still flows through collision_monitor -> /cmd_vel_safe ->
nav_cmd_vel_bridge -> control_safety_node -> /cmd_vel_car.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable


ONS2_ROOT = "/opt/bxi/bxi_rc_slam/ons2_ws"
ONS2_INSTALL = os.path.join(ONS2_ROOT, "install")
ONS2_CFG = os.path.join(ONS2_ROOT, "config")
NEUPAN_ROOT = "/opt/bxi/bxi_rc_slam/neupan"


def _ons2_env(extra=None):
    lib_dirs = [
        os.path.join(ONS2_INSTALL, pkg, "lib")
        for pkg in ("nav_interfaces", "atomic_move", "sliding_map", "map_planner", "mission_manager")
    ]
    py_dirs = [
        os.path.join(ONS2_INSTALL, pkg, "local", "lib", "python3.10", "dist-packages")
        for pkg in ("nav_interfaces", "atomic_move")
    ]
    existing_ld = os.environ.get("LD_LIBRARY_PATH", "")
    existing_py = os.environ.get("PYTHONPATH", "")
    env = {
        "LD_LIBRARY_PATH": ":".join(lib_dirs + ([existing_ld] if existing_ld else [])),
        "PYTHONPATH": ":".join(py_dirs + ([existing_py] if existing_py else [])),
        "PYTHONUNBUFFERED": "1",
    }
    if extra:
        env.update(extra)
    return env


def generate_launch_description():
    base_env = _ons2_env()
    neupan_env = _ons2_env({
        "ROS_VERSION": "2",
        "NEUPAN_UPSTREAM_ROS_FILE": os.path.join(NEUPAN_ROOT, "NeuPAN", "neupan", "ros", "neupan_ros.py"),
        "NEUPAN_ROS_CONFIG": os.path.join(NEUPAN_ROOT, "config", "config.yaml"),
    })

    scan_depth_fusion = ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(ONS2_ROOT, "scan_depth_fusion_node.py"),
        ],
        additional_env=base_env,
        output="screen",
    )

    sliding_map = ExecuteProcess(
        cmd=[
            os.path.join(ONS2_INSTALL, "sliding_map", "lib", "sliding_map", "sliding_map_node"),
            "--ros-args", "-r", "__node:=sliding_map_node",
            "--params-file", os.path.join(ONS2_CFG, "sliding_map.yaml"),
        ],
        additional_env=base_env,
        output="screen",
    )

    map_planner = ExecuteProcess(
        cmd=[
            os.path.join(ONS2_INSTALL, "map_planner", "lib", "map_planner", "map_planner_node"),
            "--ros-args", "-r", "__node:=map_planner",
            "--params-file", os.path.join(ONS2_CFG, "map_planner.yaml"),
        ],
        additional_env=base_env,
        output="screen",
    )

    atomic_move = ExecuteProcess(
        cmd=[
            os.path.join(ONS2_INSTALL, "atomic_move", "lib", "atomic_move", "atomic_move_node"),
            "--ros-args", "-r", "__node:=atomic_move",
            "--params-file", os.path.join(ONS2_CFG, "atomic_move.yaml"),
        ],
        additional_env=base_env,
        output="screen",
    )

    neupan_action = ExecuteProcess(
        cmd=[
            os.path.join(NEUPAN_ROOT, "venv", "bin", "python3"),
            os.path.join(ONS2_ROOT, "src", "neupan_ros", "scripts", "neupan_action_node.py"),
        ],
        additional_env=neupan_env,
        output="screen",
    )

    mission_manager = ExecuteProcess(
        cmd=[
            os.path.join(ONS2_INSTALL, "mission_manager", "lib", "mission_manager", "mission_manager_node"),
            "--ros-args", "-r", "__node:=mission_manager",
            "--params-file", os.path.join(ONS2_CFG, "mission_manager.yaml"),
        ],
        additional_env=base_env,
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_respawn", default_value="False"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("controller_visualize", default_value="false"),
        scan_depth_fusion,
        sliding_map,
        map_planner,
        atomic_move,
        neupan_action,
        mission_manager,
    ])
