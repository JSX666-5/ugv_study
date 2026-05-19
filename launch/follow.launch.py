from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetParameter
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('tjark_agv')

    robot_description = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([pkg, 'urdf', 'tjark_agv.xacro']),
    ])

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),

        # 1. Gazebo with custom world (obstacles + pedestrians)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py',
                ])
            ]),
            launch_arguments={
                'world': PathJoinSubstitution([pkg, 'worlds', 'follow_world.world']),
                'paused': 'false',
                'use_sim_time': 'true',
                'headless': 'false',
                'debug': 'false',
            }.items(),
        ),

        # 2. Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),

        # 3. Spawn robot in Gazebo
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-x', '0', '-y', '0', '-z', '0.4', '-Y', '0',
                '-entity', 'tjark_agv',
                '-topic', 'robot_description',
            ],
            output='screen',
        ),

        # 4. Static transform
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
        ),

        # 5. Create 3 pedestrians with crossing trajectories
        Node(
            package='tjark_agv',
            executable='pedestrian_simulator',
            name='pedestrian_simulator',
            parameters=[PathJoinSubstitution([pkg, 'config', 'follow_params.yaml'])],
            output='screen',
        ),

        # 6. Simulate vision detection with occlusion
        Node(
            package='tjark_agv',
            executable='person_detector',
            name='person_detector',
            parameters=[PathJoinSubstitution([pkg, 'config', 'follow_params.yaml'])],
            output='screen',
        ),

        # 7. Multi-object tracker with Kalman filter
        Node(
            package='tjark_agv',
            executable='multi_object_tracker',
            name='multi_object_tracker',
            parameters=[PathJoinSubstitution([pkg, 'config', 'follow_params.yaml'])],
            output='screen',
        ),

        # 8. Follow controller with obstacle avoidance
        Node(
            package='tjark_agv',
            executable='follow_controller',
            name='follow_controller',
            parameters=[PathJoinSubstitution([pkg, 'config', 'follow_params.yaml'])],
            output='screen',
        ),
    ])
