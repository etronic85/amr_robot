import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():

    # Rutas del paquete y archivos
    pkg_description = get_package_share_directory('amr_description')
    xacro_file = os.path.join(pkg_description, 'urdf', 'robot.urdf.xacro')

    # Procesar el archivo Xacro usando el comando nativo
    robot_description_config = Command(['xacro ', xacro_file])
    
    # Parámetros para los nodos
    params = {'robot_description': robot_description_config}

    # Nodo Robot State Publisher (publica los links del robot)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    # Nodo Joint State Publisher GUI (te da barritas para mover las ruedas si querés)
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen'
    )

    # Nodo RViz2 para la visualización gráfica
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg_description, 'config', 'view_robot.rviz')]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
