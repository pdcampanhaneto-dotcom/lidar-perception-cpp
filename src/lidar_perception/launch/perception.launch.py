from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_share = FindPackageShare(
        'lidar_perception'
    )

    input_topic = LaunchConfiguration('input_topic')

    return LaunchDescription([

        DeclareLaunchArgument(
            'input_topic',
            default_value='/framingLIDAR'
        ),

        # Mock sequencial
        ExecuteProcess(
            cmd=[
                'python3',
                PathJoinSubstitution([
                    package_share,
                    'scripts',
                    'artificial_framing_lidar.py'
                ])
            ],
            output='screen'
        ),

        # Pipeline C++
        Node(
            package='lidar_perception',
            executable='lidar_node',
            output='screen',
            remappings=[
                ('/artificialLIDAR', input_topic)
            ]
        ),

        # Visualização
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=[
                '-d',
                PathJoinSubstitution([
                    package_share,
                    'rviz',
                    'perception.rviz'
                ])
            ],
            remappings=[
                ('/artificialLIDAR', input_topic)
            ],
            output='screen'
        )

    ])
