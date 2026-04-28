from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    sim_time_publisher = Node(
        package='sim_time_publisher',
        executable='sim_time_publisher_node',
        name='sim_time_publisher',
        parameters=[{
            'clock_rate': 10.0,
            'clock_multiplier': 1.0,
            'use_clock_multiplier': True,
            'use_sim_time': False
        }],
    )
    # Launch battery launch file
    battery_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('battery_model'),
                'launch',
                'battery.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': 'false',
        }.items()
    )

    # Launch loads launch file
    loads_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('loads_model'),
                'launch',
                'loads.launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': 'false',
        }.items()
    )

    return LaunchDescription([
        sim_time_publisher,
        battery_launch,
        loads_launch,
    ])
