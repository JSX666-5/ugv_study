from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Process xacro to get robot description XML
    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        PathJoinSubstitution([
            FindPackageShare('tjark_agv'), 'urdf', 'tjark_agv.xacro'
        ]),
    ])

    return LaunchDescription([
        # Start Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo_ros'),
                    'launch',
                    'gazebo.launch.py',
                ])
            ]),
            launch_arguments={
                'world_name': '/usr/share/gazebo-11/worlds/cafe.world',
                'paused': 'false',
                'use_sim_time': 'true',
                'headless': 'false',
                'debug': 'false',
            }.items(),
        ),

        # Publish robot state from xacro description
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}],
            output='screen',
        ),

        # Spawn robot in Gazebo
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name='spawn_urdf',
            arguments=[
                '-x', '1.40',
                '-y', '3.125',
                '-z', '0.4',
                '-R', '0',
                '-P', '0',
                '-Y', '0',
                '-entity', 'tjark_agv',
                '-topic', 'robot_description',
            ],
            output='screen',
        ),
    ])
