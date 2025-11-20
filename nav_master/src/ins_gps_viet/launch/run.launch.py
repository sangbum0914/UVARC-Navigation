# This file is part of DeRO: Dead Reckoning Based on Radar Odometry
# With Accelerometers Aided for Robot Localization.
# Copyright (C) 2024 Hoang Viet Do  <hoangvietdo@sju.ac.kr>

# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
#(at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https:##www.gnu.org#licenses#>.

import os
import launch
import launch_ros.actions

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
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

    return LaunchDescription([
        imu_topic_arg,
        gps_topic_arg,
        est_save_dir_arg,
        ros2_pub_rate_arg,
        coarse_alignment_window_size_arg,
        velocity_rw_arg,
        angular_rw_arg,
        accel_bias_rw_arg,
        gyro_bias_rw_arg,
        gps_noise_arg,
        P_init_position_arg,
        P_init_attitude_arg,
        P_init_velocity_arg,
        P_init_gyro_bias_arg,
        P_init_accel_bias_arg,
        incsl_node,
    ])
