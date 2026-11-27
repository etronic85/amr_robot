import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_amr_gazebo = get_package_share_directory('amr_gazebo')
    pkg_amr_description = get_package_share_directory('amr_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')

    # Declare configurable launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_amr_gazebo, 'worlds', 'habitacion_10x10.sdf'),
        description='Full path to the Gazebo SDF world file to load',
    )
    declare_slam_params_file = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(
            pkg_amr_gazebo, 'config', 'mapper_params_online_async.yaml'
        ),
        description='Full path to the ROS 2 parameters file for slam_toolbox',
    )
    declare_nav2_params_file = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(
            pkg_amr_gazebo, 'config', 'nav2_slam_params.yaml'
        ),
        description='Full path to the ROS 2 parameters file for Nav2',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_amr_gazebo, 'config', 'slam_nav2.rviz'),
        description='Full path to the RViz2 config file',
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 for SLAM and Nav2 visualization if true',
    )
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo Harmonic headless server-only (-r -s) if true',
    )

    # 1. Robot State Publisher (directly from xacro, without display.launch.py)
    xacro_file = os.path.join(pkg_amr_description, 'urdf', 'robot.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str,
    )
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': use_sim_time_bool,
            }
        ],
    )

    # 2. Gazebo Harmonic (ros_gz_sim)
    gz_flags = PythonExpression(
        ["'-r -s ' if '", headless, "'.lower() == 'true' else '-r '"]
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [gz_flags, world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # 3. Spawn robot into Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'mi_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.15',
        ],
        output='screen',
    )

    # 4. ROS-Gazebo Bridge (clock, cmd_vel, odom, scan, tf, joint_states)
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/model/mi_robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ],
        remappings=[
            ('/model/mi_robot/tf', '/tf'),
        ],
        parameters=[{'use_sim_time': use_sim_time_bool}],
        output='screen',
    )

    # 5. SLAM Toolbox (online_async) - delayed until clock, tf, and scan are live
    slam_toolbox = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        pkg_slam_toolbox, 'launch', 'online_async_launch.py'
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam_params_file': slam_params_file,
                    'autostart': 'true',
                    'use_lifecycle_manager': 'false',
                }.items(),
            )
        ],
    )

    # 6. Nav2 (navigation_launch.py only, no AMCL/map_server) - delayed after SLAM
    nav2 = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        pkg_nav2_bringup, 'launch', 'navigation_launch.py'
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params_file,
                    'autostart': 'true',
                }.items(),
            )
        ],
    )

    # 7. RViz2 (optional via use_rviz)
    rviz2 = TimerAction(
        period=5.0,
        actions=[
            Node(
                condition=IfCondition(use_rviz),
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': use_sim_time_bool}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        declare_slam_params_file,
        declare_nav2_params_file,
        declare_rviz_config,
        declare_use_rviz,
        declare_headless,
        robot_state_publisher,
        gazebo,
        spawn_robot,
        ros_gz_bridge,
        slam_toolbox,
        nav2,
        rviz2,
    ])
