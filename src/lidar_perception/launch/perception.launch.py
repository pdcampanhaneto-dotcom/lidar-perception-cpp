
from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess
)

from launch.conditions import IfCondition

from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution
)

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import ParameterValue

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_share = FindPackageShare(
        'lidar_perception'
    )

    input_topic = LaunchConfiguration('input_topic')

    ground_method = LaunchConfiguration('ground_method')

    roi_first = LaunchConfiguration('roi_first')

    th_dist = LaunchConfiguration('th_dist')

    sensor_height = LaunchConfiguration('sensor_height')

    min_range = LaunchConfiguration('min_range')

    max_range = LaunchConfiguration('max_range')

    use_mock = LaunchConfiguration('use_mock')

    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([

        # Argumentos do launch

        DeclareLaunchArgument(
            'input_topic',
            default_value='/framingLIDAR'
        ),

        DeclareLaunchArgument(
            'ground_method',
            default_value='mlesac',
            choices=['mlesac', 'patchwork']
        ),

        DeclareLaunchArgument(
            'roi_first',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'th_dist',
            default_value='0.03'
        ),

        DeclareLaunchArgument(
            'sensor_height',
            default_value='0.716'
        ),

        DeclareLaunchArgument(
            'min_range',
            default_value='0.5'
        ),

        DeclareLaunchArgument(
            'max_range',
            default_value='20.0'
        ),

        DeclareLaunchArgument(
            'use_mock',
            default_value='true'
        ),

        DeclareLaunchArgument(
            'use_rviz',
            default_value='true'
        ),

        # Mock sequencial

        ExecuteProcess(
            condition=IfCondition(use_mock),
            cmd=[
                'python3',
                PathJoinSubstitution([
                    package_share,
                    'scripts',
                    'artificial_framing_lidar.py'
                ]),
                '--ros-args',
                '-r',
                ['framingLIDAR:=', input_topic]
            ],
            output='screen'
        ),

        # Pipeline C++

        Node(
            package='lidar_perception',
            executable='lidar_node',
            output='screen',

            parameters=[{
                'ground_method': ParameterValue(
                    ground_method,
                    value_type=str
                ),

                'patchwork.roi_first': ParameterValue(
                    roi_first,
                    value_type=bool
                ),

                'patchwork.th_dist': ParameterValue(
                    th_dist,
                    value_type=float
                ),

                'patchwork.sensor_height': ParameterValue(
                    sensor_height,
                    value_type=float
                ),

                'patchwork.min_range': ParameterValue(
                    min_range,
                    value_type=float
                ),

                'patchwork.max_range': ParameterValue(
                    max_range,
                    value_type=float
                ),

                'patchwork.enable_rnr': False
            }],

            remappings=[
                ('/artificialLIDAR', input_topic)
            ]
        ),

        # Visualizacao

        Node(
            condition=IfCondition(use_rviz),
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
