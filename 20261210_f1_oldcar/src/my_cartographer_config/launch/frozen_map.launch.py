"""Load a saved Cartographer map and wait for an explicit trajectory request."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start Cartographer with the saved trajectory frozen and publish its grid."""
    config_dir = Path(get_package_share_directory('my_cartographer_config')) / 'config'
    parameters = [{
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
    }]
    return LaunchDescription([
        DeclareLaunchArgument('pbstream', description='Absolute path to the saved map state.'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=parameters,
            remappings=[('scan', '/scan'), ('imu', '/sensors/imu/raw')],
            arguments=[
                '-configuration_directory', str(config_dir),
                '-configuration_basename', 'hokuyo_2d_localization.lua',
                '-load_state_filename', LaunchConfiguration('pbstream'),
                '-load_frozen_state=true',
                '-start_trajectory_with_default_topics=false',
            ],
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=parameters,
            arguments=['-resolution=0.05', '-include_unfrozen_submaps=false'],
        ),
    ])
