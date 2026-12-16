import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rama_navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    default_pcd = os.path.join(pkg_share, 'maps', 'ramabot_fastlio_3d.pcd')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params_3d.yaml')

    pcd_file = LaunchConfiguration('pcd_map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    pcl_localizer_node = Node(
        package='rama_navigation',
        executable='pcl_3d_localizer',
        name='pcl_3d_localizer',
        output='screen',
        parameters=[{
            'pcd_path': pcd_file,
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'floor_z_offset': 0.0,
            'obs_z_min': 0.22,
            'obs_z_max': 1.40,
            'map_voxel_leaf': 0.15,
            'scan_voxel_leaf': 0.10,
            'icp_max_corr_dist': 0.65,
            'icp_max_fitness': 0.18,
            'init_x': 0.0,
            'init_y': 0.0,
            'init_yaw': 0.0,
            'use_sim_time': use_sim_time
        }]
    )

    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': 'true',
            'use_composition': 'False'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('pcd_map', default_value=default_pcd),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        pcl_localizer_node,
        nav2_navigation
    ])
