from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


# Function that creates launch file for load model with dummy data
def generate_launch_description():

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    return LaunchDescription([
        use_sim_time_arg,
        Node(
            package='loads_model',
            executable='loads',
            name='loads_and_solar',
            parameters=[{
                'seed': 452701,
                'max_power_left_w': 15.0,
                'max_power_right_w': 15.0,
                'max_power_umbilical_connection_w': 45.0,
                'normal_distribution_loads': ['flight_computer', 'payload_computer', 'camera',
                                              'heater', 'science_instrument'],
                'flight_computer_max_w': 4.0,
                'flight_computer_nominal_w': 3.0,
                'flight_computer_std_dev_w': 0.5,
                'payload_computer_max_w': 45.0,
                'payload_computer_nominal_w': 20.0,
                'payload_computer_std_dev_w': 10.0,
                'camera_max_w': 10.0,
                'camera_nominal_w': 2.5,
                'camera_std_dev_w': 5.0,
                'heater_max_w': 45.0,
                'heater_nominal_w': 20.0,
                'heater_std_dev_w': 15.0,
                'science_instrument_max_w': 10.0,
                'science_instrument_nominal_w': 5.0,
                'science_instrument_std_dev_w': 3.0,
                'external_loads_topics_list': ['/motor_fl_power_draw_w', '/motor_fr_power_draw_w',
                                               '/motor_br_power_draw_w', '/motor_bl_power_draw_w'],
                '12V_rail_loads': ['heater', 'payload_computer', 'motor'],
                '5V_rail_loads': ['camera', 'science_instrument'],
                '3_3V_rail_loads': ['flight_computer'],
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'use_simulated_loads': True
            }]
        )
    ])
