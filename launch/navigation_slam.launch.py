import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """Wrapper launch file delegating to amr_gazebo/launch/navigation_slam.launch.py."""
    installed_launch = ''
    try:
        pkg_amr_gazebo = get_package_share_directory('amr_gazebo')
        installed_launch = os.path.join(
            pkg_amr_gazebo, 'launch', 'navigation_slam.launch.py'
        )
    except Exception:
        installed_launch = ''

    if os.path.isfile(installed_launch):
        target_launch = installed_launch
    else:
        target_launch = os.path.normpath(
            os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                '..',
                'src',
                'amr_robot',
                'amr_gazebo',
                'launch',
                'navigation_slam.launch.py',
            )
        )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(target_launch)
        )
    ])
