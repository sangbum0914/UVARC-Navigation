from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='estimator',
            executable='estimator_node',
            name='estimator_node',
            parameters=[{
                'P0/attitude': 0.0175,
                'P0/position': 0.01,
                'P0/velocity': 0.1,
                'P0/ba': 0.1962e0,
                'P0/bg': 1e-5,
                'num_init_samples': 1000,
                # 'Q/velocity': 1e-2,
                # 'Q/attitude': 4e-4,
                # 'Q/ba': 2.5e-5,
                # 'Q/bg': 1e-7,
                'Q/velocity': 2e-3,
                'Q/attitude': 8e-4,
                'Q/ba': 2.5e-4,
                'Q/bg': 1e-7,
                'MinSLW': 3,
                'MaxSLW': 8,
                'R_std': 6.0,
                'chi': 0.99,
                'R_zupt': 0.01,
                'thr_zupt': 0.7,
                'fps': 30.0,
                'MaxDist': 10.0,
                'MinDist': 0.1,
                'CostProp': 40.0
            }],
            remappings=[
                ('imu', '/vectornav/imu')
                # ('imu', '/vectornav/IMU')
            ],
            output='screen',
            emulate_tty=True
        ),
        Node(
            package='stereo_tracker',
            executable='stereo_tracker_node',
            name='stereo_tracker_node',
            parameters=[{
                'max_cnt': 250,
                'min_dist': 20,
                'window_size': 20
            }],
            remappings=[
                ('left_img', '/left/image_rect'),
                ('right_img', '/right/image_rect')
                # ('left_img', '/camera_array/cam0/image_raw'),
                # ('right_img', '/camera_array/cam1/image_raw')
            ],
            output='screen',
            emulate_tty=True
        ),
    ])
