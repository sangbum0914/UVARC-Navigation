from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

import launch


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


    rviz_config_path = os.path.join(get_package_share_directory('master_package'), 'config/rviz_config.rviz')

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

    nav_manager_config_path = os.path.join(get_package_share_directory('master_package'), 'config', 'C_track_exp.yaml')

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
        output='screen'
    )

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
            'num_init_samples': 1000,

            # 'Q/velocity': 2e-3,
            # 'Q/attitude': 8e-4,
            # 'Q/ba': 2.5e-4,
            # 'Q/bg': 1e-7,
            
            'Q/velocity': 0.1,
            'Q/attitude': 0.01,
            'Q/ba': 0.003,
            'Q/bg': 0.0003,

            'MinSLW': 3,
            'MaxSLW': 20,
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

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )


    # ROS parameter
    # imu_topic_arg = DeclareLaunchArgument('imu_topic', default_value = '/fmu/out/sensor_combined', description = '')
    imu_topic_arg = DeclareLaunchArgument('imu_topic', default_value = '/vectornav/imu', description = '')
    gps_topic_arg = DeclareLaunchArgument('gps_topic', default_value = '/fmu/out/vehicle_gps_position', description = '')
    est_save_dir_arg = DeclareLaunchArgument('est_save_dir', default_value = '/home/incsl/Desktop/estimation_result.txt', description = '')

    # EKF parameter
    P_init_position_arg = DeclareLaunchArgument('P_init_position', default_value = '1.0e-10', description = 'standard deviation')
    P_init_velocity_arg = DeclareLaunchArgument('P_init_velocity', default_value = '1.0e-10', description = 'standard deviation')
    P_init_attitude_arg = DeclareLaunchArgument('P_init_attitude',default_value = '1.0e-10', description = 'standard deviation')
    P_init_accel_bias_arg = DeclareLaunchArgument('P_init_accel_bias', default_value = '0.02', description = 'standard deviation')
    P_init_gyro_bias_arg = DeclareLaunchArgument('P_init_gyro_bias', default_value = '5.236e-8', description = 'standard deviation')

    velocity_rw_arg = DeclareLaunchArgument('velocity_rw', default_value = '0.03', description = 'standard deviation')
    angular_rw_arg = DeclareLaunchArgument('angular_rw', default_value = '0.0035', description = 'standard deviation')
    accel_bias_rw_arg = DeclareLaunchArgument('accel_bias_rw', default_value = '0.00001', description = 'standard deviation')
    gyro_bias_rw_arg = DeclareLaunchArgument('gyro_bias_rw', default_value = '1.7453e-7', description = 'standard deviation')
    gps_noise_arg = DeclareLaunchArgument('gps_noise', default_value = '0.1', description = 'standard deviation')

    # Simulation scenario
    ros2_pub_rate_arg = DeclareLaunchArgument('ros2_pub_rate', default_value = '30', description = 'Hz')
    coarse_alignment_window_size_arg = DeclareLaunchArgument('coarse_alignment_window_size', default_value = '300', description = '')

    incsl_node = Node(
        package='ins_gps_viet',
        executable='incsl',
        output='screen',
        parameters=[{
            'imu_topic': launch.substitutions.LaunchConfiguration('imu_topic'),
            'gps_topic': launch.substitutions.LaunchConfiguration('gps_topic'),
            'est_save_dir': launch.substitutions.LaunchConfiguration('est_save_dir'),
            'ros2_pub_rate': launch.substitutions.LaunchConfiguration('ros2_pub_rate'),
            'coarse_alignment_window_size': launch.substitutions.LaunchConfiguration('coarse_alignment_window_size'),
            'velocity_rw': launch.substitutions.LaunchConfiguration('velocity_rw'),
            'angular_rw': launch.substitutions.LaunchConfiguration('angular_rw'),
            'accel_bias_rw': launch.substitutions.LaunchConfiguration('accel_bias_rw'),
            'gyro_bias_rw': launch.substitutions.LaunchConfiguration('gyro_bias_rw'),
            'gps_noise': launch.substitutions.LaunchConfiguration('gps_noise'),
            'P_init_position': launch.substitutions.LaunchConfiguration('P_init_position'),
            'P_init_velocity': launch.substitutions.LaunchConfiguration('P_init_velocity'),
            'P_init_attitude': launch.substitutions.LaunchConfiguration('P_init_attitude'),
            'P_init_accel_bias': launch.substitutions.LaunchConfiguration('P_init_accel_bias'),
            'P_init_gyro_bias': launch.substitutions.LaunchConfiguration('P_init_gyro_bias'),
        }])



    nav_manager_node = Node(
        package='master_package',
        executable='nav_manager_uvarc',
        name='nav_manager',
        parameters=[nav_manager_config_path],
        output='screen'
    )

    ld = LaunchDescription()
    
    # LIO node start 
    # ld.add_action(declare_fast_lio_use_sim_time_cmd)
    # ld.add_action(declare_fast_lio_config_path_cmd)
    # ld.add_action(declare_fast_lio_config_file_cmd)
    # ld.add_action(fast_lio_node)
    ## LIO viz node
    # ld.add_action(declare_fast_lio_rviz_cmd)
    # ld.add_action(declare_fast_lio_rviz_config_path_cmd)
    # ld.add_action(fast_lio_rviz_node)

    # VIO node start
    # ld.add_action(estimator_node)
    # ld.add_action(stereo_tracker_node)

    # INS/GNSS node start
    ld.add_action(imu_topic_arg)
    ld.add_action(gps_topic_arg)
    ld.add_action(est_save_dir_arg)
    ld.add_action(ros2_pub_rate_arg)
    ld.add_action(coarse_alignment_window_size_arg)
    ld.add_action(velocity_rw_arg)
    ld.add_action(angular_rw_arg)
    ld.add_action(accel_bias_rw_arg)
    ld.add_action(gyro_bias_rw_arg)
    ld.add_action(gps_noise_arg)
    ld.add_action(P_init_position_arg)
    ld.add_action(P_init_attitude_arg)
    ld.add_action(P_init_velocity_arg)
    ld.add_action(P_init_gyro_bias_arg)
    ld.add_action(P_init_accel_bias_arg)
    ld.add_action(incsl_node)

    ld.add_action(nav_manager_node)
    ld.add_action(rviz_node)

    
    return ld
