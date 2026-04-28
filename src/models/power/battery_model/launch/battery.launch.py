from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Function that creates launch file for battery model with dummy data
def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    battery_node = Node(
        package='battery_model',
        executable='battery',
        name='battery_node',
        output='screen',
        parameters=[{
            'battery_capacity_J': 360000.0,
            'internal_battery_resistance_per_cell_Ohms': 0.005,
            'integration_type': 'trapezoidal',
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    return LaunchDescription([
        use_sim_time_arg,
        battery_node
    ])
