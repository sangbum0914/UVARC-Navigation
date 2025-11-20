from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    fast_lio_package_path = get_package_share_directory('fast_lio')
    fast_lio_default_config_path = os.path.join(fast_lio_package_path, 'config')
    fast_lio_default_rviz_config_path = os.path.join(
        fast_lio_package_path, 'rviz', 'fastlio.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    fast_lio_config_path = LaunchConfiguration('config_path')
    fast_lio_config_file = LaunchConfiguration('config_file')
    fast_lio_rviz_use = LaunchConfiguration('rviz')
    fast_lio_rviz_cfg = LaunchConfiguration('rviz_cfg')

    declare_fast_lio_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_fast_lio_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=fast_lio_default_config_path,
        description='Yaml config file path'
    )
    declare_fast_lio_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='avia.yaml',
        description='Config file'
    )
    declare_fast_lio_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_fast_lio_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=fast_lio_default_rviz_config_path,
        description='RViz config file path'
    )

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([fast_lio_config_path, fast_lio_config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )

    fast_lio_rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', fast_lio_rviz_cfg],
        condition=IfCondition(fast_lio_rviz_use),
        output='screen'
    )

    ld = LaunchDescription()

    ld.add_action(declare_fast_lio_use_sim_time_cmd)
    ld.add_action(declare_fast_lio_config_path_cmd)
    ld.add_action(declare_fast_lio_config_file_cmd)
    # ld.add_action(declare_fast_lio_rviz_cmd)
    # ld.add_action(declare_fast_lio_rviz_config_path_cmd)
    ld.add_action(fast_lio_node)
    # ld.add_action(fast_lio_rviz_node)

    # ld.add_action(estimator_node)
    # ld.add_action(stereo_tracker_node)

    return ld
