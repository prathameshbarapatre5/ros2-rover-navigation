import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'rover_waypoint_nav'
    pkg_dir = get_package_share_directory(pkg_name)
    
    # Process the URDF template via xacro
    xacro_file = os.path.join(pkg_dir, 'urdf', 'rover.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toxml()
    
    world_file = os.path.join(pkg_dir, 'worlds', 'rover.world')

    # Embed identical external Gazebo startup parameters
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'rover', '-z', '0.2'],
        output='screen'
    )

    # Initialize dynamic waypoint generation node
    waypoint_node = Node(
        package=pkg_name,
        executable='waypoint_node',
        output='screen',
        parameters=[{
            'waypoints_x': [2.0, 2.0, 0.0, 0.0],
            'waypoints_y': [0.0, -2.0, -2.0, 0.0]
        }]
    )
    
    return LaunchDescription([
        gazebo,
        node_robot_state_publisher,
        spawn_entity,
        waypoint_node
    ])
