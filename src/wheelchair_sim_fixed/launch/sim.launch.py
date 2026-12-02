import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('wheelchair_sim_fixed')
    gazebo_pkg = get_package_share_directory('gazebo_ros')

    xacro_file = os.path.join(
        pkg, 'urdf', 'wheelchair.urdf.xacro'
    )

    world_file = os.path.join(
        pkg, 'worlds', 'indoor_test.world'
    )

    robot_description = ParameterValue(
        Command(['xacro', ' ', xacro_file]),
        value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            'verbose': 'true'
        }.items()
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'wheelchair',
            '-x', '0',
            '-y', '0',
            '-z', '0.01'
        ],
        output='screen'
    )

    obstacle_detection = Node(
        package='wheelchair_sim_fixed',
        executable='obstacle_detection.py',
        name='obstacle_detection',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    safety_controller = Node(
        package='wheelchair_sim_fixed',
        executable='safety_controller.py',
        name='safety_controller',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        state_publisher,
        TimerAction(period=3.0, actions=[spawn]),
        obstacle_detection,
        safety_controller
    ])
