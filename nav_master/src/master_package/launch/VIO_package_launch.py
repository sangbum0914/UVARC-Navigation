from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    estimator_node = Node(
        package='estimator',
        executable='estimator_node',
        name='estimator_node',
        parameters=[{
            'P0/attitude': 0.0175,
            'P0/position': 0.01,
            'P0/velocity': 0.1,
            'P0/ba': 0.1962e0,
            'P0/bg': 1e-5,
            'num_init_samples': 100,

            # 'Q/velocity': 2e-1,
            # 'Q/attitude': 8e-3,
            # 'Q/ba': 2.5e-2,
            # 'Q/bg': 1e-5,

            # 'Q/velocity': 0.1,
            # 'Q/attitude': 0.01,
            # 'Q/ba': 0.003,
            # 'Q/bg': 0.0003,

            # uvarc 24 tunning
            'Q/velocity': 1e-4,
            'Q/attitude': 1e-6,
            'Q/ba': 0.003,
            'Q/bg': 0.0003,
            'R_std': 3.0,
            'MinSLW': 3,
            'MaxSLW': 20,
            'chi': 0.99,
            'R_zupt': 0.01,
            'thr_zupt': 0.7,
            'fps': 20.0,
            'MaxDist': 50.0,
            'MinDist': 0.1,
            'CostProp': 40.0
        }],
        remappings=[
            ('imu', '/vectornav/imu')
            # ('imu', '/imu')
        ],
        output='screen',
        emulate_tty=True
    )

    stereo_tracker_node = Node(
        package='stereo_tracker',
        executable='stereo_tracker_node',
        name='stereo_tracker_node',
        parameters=[{
            'max_cnt': 500,
            'min_dist': 20,
            'window_size': 20
        }],
        remappings=[
            ('left_img', '/left/image_raw'),
            ('right_img', '/right/image_raw')
        ],
        output='screen',
        emulate_tty=True
    )

    ld = LaunchDescription()

    ld.add_action(estimator_node)
    ld.add_action(stereo_tracker_node)

    return ld
