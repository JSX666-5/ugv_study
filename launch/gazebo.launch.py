from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo_ros'),
                    'launch',
                    'gazebo.launch.py',
                ])
            ]),
            launch_arguments={
                'world_name': '/usr/share/gazebo-11/worlds/empty_world.world',
                'paused': 'false',
                'use_sim_time': 'true',
                'headless': 'false',
                'debug': 'false',
            }.items(),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0',
                       'base_link', 'base_footprint'],
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_urdf',
            arguments=[
                '-file',
                PathJoinSubstitution([
                    FindPackageShare('tjark_agv'), 'urdf', 'tjark_agv.urdf']),
                '-entity', 'tjark_agv',
            ],
            output='screen',
        ),
    ])
