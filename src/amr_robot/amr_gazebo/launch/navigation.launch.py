import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_amr_gazebo = get_package_share_directory('amr_gazebo')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(pkg_amr_gazebo, 'maps', 'mi_mapa_amr.yaml')
    params_file = os.path.join(pkg_amr_gazebo, 'config', 'nav2_params.yaml')

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'map': map_file,
            'params_file': params_file,
        }.items()
    )

    return LaunchDescription([
        nav2_launch
    ])
