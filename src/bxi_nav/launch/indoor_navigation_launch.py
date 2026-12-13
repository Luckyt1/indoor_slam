from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    rviz = LaunchConfiguration('rviz')
    controller_visualize = LaunchConfiguration('controller_visualize')
    nav_share_dir = get_package_share_directory('nav')
    scan_params_file = os.path.join(nav_share_dir, 'config', 'scan_params.yaml')
    collision_monitor_params_file = os.path.join(
        nav_share_dir, 'config', 'collision_monitor_params.yaml')
    direct_cmd_vel_nav_launch = os.path.join(
        nav_share_dir, 'launch', 'navigation_direct_cmd_vel_launch.py')
    rviz_config = os.path.join(nav_share_dir, 'config', 'nav2_test.rviz')
    monitor_params = {'use_sim_time': use_sim_time}
    if os.path.isfile(os.environ.get("BXI_DUAL_SCAN_CONFIG", "/etc/bxi/livox/dual_scan.yaml")):
        monitor_params['observation_sources'] = ['right', 'left']
        for side in ('right', 'left'):
            monitor_params[f'{side}.type'] = 'scan'
            monitor_params[f'{side}.topic'] = f'/scan_{side}'
            monitor_params[f'{side}.enabled'] = True
    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Required full path to the selected 2D occupancy map yaml'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='false',
            description='Automatically transition Nav2 lifecycle nodes'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Whether to start RViz'
        ),
        DeclareLaunchArgument(
            'controller_visualize',
            default_value='false',
            description='Publish MPPI trajectories for test visualization'
        ),
        GroupAction(actions=[
            SetRemap(src='/plan', dst='/debug/plan'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(direct_cmd_vel_nav_launch),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'controller_visualize': controller_visualize,
                }.items()),
        ]),
        # Point-LIO publishes its estimator-native twist in the upside-down
        # body_raw frame. Convert that odometry to canonical base_link axes;
        # no pose differentiation or temporal filtering is applied here.
        Node(
            package='nav',
            executable='nav_odom',
            name='nav_odom',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': '/aft_mapped_to_init',
                'output_topic': '/nav/odom',
                'robot_base_frame': 'base_link',
            }],
        ),
        # Keep the near-field safety guard outside Nav2's controller lifecycle:
        # it is the only publisher of /cmd_vel_safe, which the robot gateway
        # accepts.
        Node(
            package='nav',
            executable='collision_monitor_with_status',
            name='collision_monitor',
            output='screen',
            emulate_tty=True,
            parameters=[
                collision_monitor_params_file,
                monitor_params,
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision_monitor',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['collision_monitor'],
            }],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'yaml_filename': map_file,
                }
            ]
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['map_server'],
            }]
        ),
        ExecuteProcess(
            cmd=[
                '/usr/bin/python3',
                '/opt/bxi/bxi_rc_slam/ons2_ws/ons2_app_gateway_node.py',
            ],
            additional_env={
                'LD_LIBRARY_PATH': ':'.join([
                    '/opt/bxi/bxi_rc_slam/ons2_ws/install/nav_interfaces/lib',
                    '/opt/bxi/bxi_rc_slam/ons2_ws/install/atomic_move/lib',
                    os.environ.get('LD_LIBRARY_PATH', ''),
                ]),
                'PYTHONPATH': ':'.join([
                    '/opt/bxi/bxi_rc_slam/ons2_ws/install/nav_interfaces/local/lib/python3.10/dist-packages',
                    '/opt/bxi/bxi_rc_slam/ons2_ws/install/atomic_move/local/lib/python3.10/dist-packages',
                    os.environ.get('PYTHONPATH', ''),
                ]),
                'PYTHONUNBUFFERED': '1',
            },
            output='screen',
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            remappings=[
                ('cloud_in', '/cloud_registered'),
                ('scan', '/scan'),
            ],
            # 该文件同时供 SLAM manager 的独立 scan 节点使用，避免两个入口
            # 的量程悄悄漂移。
            parameters=[scan_params_file, {'use_sim_time': use_sim_time}]
        ),
        Node(
            condition=IfCondition(rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config]
        )
    ])
